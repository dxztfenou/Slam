#include "TrackingV3/Backend/CudaTsdfKernelApi.h"

#ifdef AIDITE_SLAM_TRACKING_V3_WITH_CUDA

#include <cuda_runtime.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>

namespace aidite::slam::tracking_v3 {

namespace {

__device__ bool isFinite3(float x, float y, float z)
{
    return isfinite(x) && isfinite(y) && isfinite(z);
}

__device__ bool hasOccupiedNeighbor(const float* weight,
                                    int vx,
                                    int vy,
                                    int vz,
                                    int gridDimX,
                                    int gridDimY,
                                    int gridDimZ,
                                    std::size_t voxelCapacity)
{
    for (int dz = -1; dz <= 1; ++dz) {
        const int nz = vz + dz;
        if (nz < 0 || nz >= gridDimZ) {
            continue;
        }
        for (int dy = -1; dy <= 1; ++dy) {
            const int ny = vy + dy;
            if (ny < 0 || ny >= gridDimY) {
                continue;
            }
            for (int dx = -1; dx <= 1; ++dx) {
                const int nx = vx + dx;
                if (nx < 0 || nx >= gridDimX) {
                    continue;
                }
                const std::size_t neighborIndex =
                    (static_cast<std::size_t>(nz) *
                         static_cast<std::size_t>(gridDimY) +
                     static_cast<std::size_t>(ny)) *
                        static_cast<std::size_t>(gridDimX) +
                    static_cast<std::size_t>(nx);
                if (neighborIndex < voxelCapacity &&
                    weight[neighborIndex] > 0.0F) {
                    return true;
                }
            }
        }
    }
    return false;
}

__device__ bool voxelIndex3D(int vx,
                             int vy,
                             int vz,
                             int gridDimX,
                             int gridDimY,
                             int gridDimZ,
                             std::size_t voxelCapacity,
                             std::size_t& index)
{
    if (vx < 0 || vy < 0 || vz < 0 ||
        vx >= gridDimX || vy >= gridDimY || vz >= gridDimZ) {
        return false;
    }
    index = (static_cast<std::size_t>(vz) *
                 static_cast<std::size_t>(gridDimY) +
             static_cast<std::size_t>(vy)) *
                static_cast<std::size_t>(gridDimX) +
            static_cast<std::size_t>(vx);
    return index < voxelCapacity;
}

__device__ bool averageTsdfAtVoxel(const int* tsdf,
                                   const float* weight,
                                   int vx,
                                   int vy,
                                   int vz,
                                   int gridDimX,
                                   int gridDimY,
                                   int gridDimZ,
                                   std::size_t voxelCapacity,
                                   float& value)
{
    std::size_t index = 0U;
    if (!voxelIndex3D(vx,
                      vy,
                      vz,
                      gridDimX,
                      gridDimY,
                      gridDimZ,
                      voxelCapacity,
                      index) ||
        weight[index] <= 0.0F) {
        return false;
    }
    value = static_cast<float>(tsdf[index]) / (kTsdfFixedScale * fmaxf(weight[index], 1.0e-6F));
    return isfinite(value);
}

__device__ bool estimateTsdfGradientMap(const int* tsdf,
                                        const float* weight,
                                        float mx,
                                        float my,
                                        float mz,
                                        float originX,
                                        float originY,
                                        float originZ,
                                        float voxelSizeMm,
                                        int gridDimX,
                                        int gridDimY,
                                        int gridDimZ,
                                        std::size_t voxelCapacity,
                                        float& gx,
                                        float& gy,
                                        float& gz)
{
    const int vx = static_cast<int>(floorf((mx - originX) / voxelSizeMm));
    const int vy = static_cast<int>(floorf((my - originY) / voxelSizeMm));
    const int vz = static_cast<int>(floorf((mz - originZ) / voxelSizeMm));
    float xp = 0.0F;
    float xm = 0.0F;
    float yp = 0.0F;
    float ym = 0.0F;
    float zp = 0.0F;
    float zm = 0.0F;
    const bool hasX =
        averageTsdfAtVoxel(tsdf, weight, vx + 1, vy, vz, gridDimX, gridDimY, gridDimZ, voxelCapacity, xp) &&
        averageTsdfAtVoxel(tsdf, weight, vx - 1, vy, vz, gridDimX, gridDimY, gridDimZ, voxelCapacity, xm);
    const bool hasY =
        averageTsdfAtVoxel(tsdf, weight, vx, vy + 1, vz, gridDimX, gridDimY, gridDimZ, voxelCapacity, yp) &&
        averageTsdfAtVoxel(tsdf, weight, vx, vy - 1, vz, gridDimX, gridDimY, gridDimZ, voxelCapacity, ym);
    const bool hasZ =
        averageTsdfAtVoxel(tsdf, weight, vx, vy, vz + 1, gridDimX, gridDimY, gridDimZ, voxelCapacity, zp) &&
        averageTsdfAtVoxel(tsdf, weight, vx, vy, vz - 1, gridDimX, gridDimY, gridDimZ, voxelCapacity, zm);
    gx = hasX ? (xp - xm) : 0.0F;
    gy = hasY ? (yp - ym) : 0.0F;
    gz = hasZ ? (zp - zm) : 0.0F;
    const float norm2 = gx * gx + gy * gy + gz * gz;
    if (norm2 < 1.0e-8F || !isFinite3(gx, gy, gz)) {
        return false;
    }
    const float invNorm = rsqrtf(norm2);
    gx *= invNorm;
    gy *= invNorm;
    gz *= invNorm;
    return true;
}

__device__ void addLuminance(unsigned int* voxel, unsigned int luma)
{
    // Exact integer sum/count; overflow is an absorbing state independent of scheduling.
    unsigned int previous = atomicCAS(voxel, 0U, 0U);
    while (previous != kLumaOverflow) {
        const auto updated = (previous >> kLumaCountShift) == 4095U
            ? kLumaOverflow : previous + (1U << kLumaCountShift) + luma;
        const auto observed = atomicCAS(voxel, previous, updated);
        if (observed == previous) {
            return;
        }
        previous = observed;
    }
}

__device__ float3 load3(const float* values, int stride, int i)
{
    const float* p = values + static_cast<std::size_t>(i) * stride;
    return make_float3(p[0], p[1], p[2]);
}

__device__ float dot3(float3 a, float3 b)
{
    return a.x * b.x + a.y * b.y + a.z * b.z;
}

__device__ float3 sub3(float3 a, float3 b)
{
    return make_float3(a.x - b.x, a.y - b.y, a.z - b.z);
}

__device__ bool readIntegrationPoint(const CudaTsdfSurfaceStateDeviceInput& in,
                                     int i, float3& point)
{
    if (in.validity && !in.validity[i]) {
        return false;
    }
    point = load3(in.positions, static_cast<int>(in.positionStrideFloats), i);
    return isFinite3(point.x, point.y, point.z) && point.z > 0.0F;
}

__global__ void findIntegrationBounds(CudaTsdfSurfaceStateDeviceInput in)
{
    const int i = blockIdx.x * blockDim.x + threadIdx.x;
    float3 p;
    const bool valid = i < in.pointCount && readIntegrationPoint(in, i, p);
    const auto* m = in.frameToMap;
    const int dim[] = {in.gridDimX, in.gridDimY, in.gridDimZ};
    const float radius = 2.5F * in.truncationDistanceMm;
    for (int k = 0; k < 3; ++k) {
        int lo = dim[k], hi = -1;
        if (valid) {
            const float v = (m[0] * p.x + m[1] * p.y + m[2] * p.z +
                             m[3] - in.origin[k]) / in.voxelSizeMm;
            lo = __float2int_rd(fmaxf(0.0F, fminf(dim[k], v - radius / in.voxelSizeMm)));
            hi = __float2int_ru(fmaxf(-1.0F, fminf(dim[k] - 1, v + radius / in.voxelSizeMm)));
        }
        for (int o = 16; o > 0; o >>= 1) {
            lo = min(lo, __shfl_down_sync(0xffffffffU, lo, o));
            hi = max(hi, __shfl_down_sync(0xffffffffU, hi, o));
        }
        if ((threadIdx.x & 31) == 0) {
            atomicMin(in.integrationCounters + 3 + k, lo);
            atomicMax(in.integrationCounters + 6 + k, hi);
        }
        m += 4;
    }
    const auto votes = __ballot_sync(0xffffffffU, valid);
    if ((threadIdx.x & 31) == 0) {
        atomicAdd(in.integrationCounters, __popc(votes));
    }
}

__device__ unsigned int sampleSurfaceLuma(const CudaTsdfSurfaceStateDeviceInput& in,
                                          float3 point, float3 normal)
{
    const float u = in.fx * point.x / point.z + in.cx;
    const float v = in.fy * point.y / point.z + in.cy;
    if (!(point.z > 0.0F && u >= 0.0F && u < in.width - 1 &&
          v >= 0.0F && v < in.height - 1)) {
        return 0U;
    }
    const int x = __float2int_rd(u), y = __float2int_rd(v);
    const float dx = u - x, dy = v - y;
    const float coeff[] = {(1.0F - dx) * (1.0F - dy), dx * (1.0F - dy),
                           (1.0F - dx) * dy, dx * dy};
    float value = 0.0F;
    for (int corner = 0; corner < 4; ++corner) {
        const int i = (y + (corner >> 1)) * in.width + x + (corner & 1);
        float3 observed;
        if (!readIntegrationPoint(in, i, observed) ||
            fabsf(dot3(normal, sub3(observed, point))) > 0.23F) {
            return 0U;
        }
        const auto* rgb = in.colors + static_cast<std::size_t>(i) * 3U;
        const auto luma = (77U * rgb[0] + 150U * rgb[1] + 29U * rgb[2] + 128U) >> 8U;
        if (luma <= 4U || luma >= 252U) {
            return 0U;
        }
        value += coeff[corner] * luma;
    }
    return __float2uint_rn(value);
}

__device__ bool interpolateIntegration(const CudaTsdfSurfaceStateDeviceInput& in,
                                        float3 cameraPoint, float& sdf, unsigned int& luma)
{
    if (cameraPoint.z <= 0.0F) {
        return false;
    }
    const float u = in.fx * cameraPoint.x / cameraPoint.z + in.cx;
    const float v = in.fy * cameraPoint.y / cameraPoint.z + in.cy;
    if (!(u >= 0.0F && u < in.width - 1 && v >= 0.0F && v < in.height - 1)) {
        return false;
    }
    const int x = __float2int_rd(u), y = __float2int_rd(v);
    const float dx = u - x, dy = v - y;
    const float coeff[] = {(1.0F-dx)*(1.0F-dy), dx*(1.0F-dy), (1.0F-dx)*dy, dx*dy};
    const int nearest = __float2int_rn(v) * in.width + __float2int_rn(u);
    float3 center;
    if (!readIntegrationPoint(in, nearest, center) ||
        fabsf(center.z - cameraPoint.z) > 2.5F * in.truncationDistanceMm) {
        return false;
    }
    float3 normal = in.normals ? load3(in.normals, static_cast<int>(in.normalStrideFloats), nearest)
                               : make_float3(0.0F, 0.0F, -1.0F);
    const float n2 = dot3(normal, normal);
    if (!(n2 > 0.001F && isfinite(n2))) {
        return false;
    }
    const float incidence = dot3(normal, center);
    if (incidence * incidence < 0.08F * n2 * dot3(center, center)) {
        return false;
    }
    const float normalScale = copysignf(rsqrtf(n2), -incidence);
    float depth = 0.0F;
    for (int corner = 0; corner < 4; ++corner) {
        const int j = (y + (corner >> 1)) * in.width + x + (corner & 1);
        float3 sample;
        if (!readIntegrationPoint(in, j, sample) ||
            fabsf(dot3(normal, sub3(sample, center)) * normalScale) > 0.23F) {
            return false;
        }
        depth += coeff[corner] * sample.z;
    }
    // The two points lie on the same ray, so their normal difference is scalar.
    sdf = (1.0F - depth / cameraPoint.z) * dot3(normal, cameraPoint) * normalScale;
    luma = 0U;
    if (in.colors && fabsf(sdf) < 0.55F * in.truncationDistanceMm) {
        // Store surface luminance along the normal, rather than along the viewing ray.
        const float3 unit = make_float3(normal.x * normalScale, normal.y * normalScale,
                                        normal.z * normalScale);
        const auto surface = sub3(cameraPoint, make_float3(unit.x * sdf, unit.y * sdf, unit.z * sdf));
        luma = sampleSurfaceLuma(in, surface, unit);
    }
    return fabsf(sdf) < in.truncationDistanceMm;
}

__global__ void integrateProjectedVoxels(CudaTsdfSurfaceStateDeviceInput in)
{
    const int* bounds = in.integrationCounters + 3;
    const int sx = bounds[3] - bounds[0] + 1;
    const int sy = bounds[4] - bounds[1] + 1;
    const int sz = bounds[5] - bounds[2] + 1;
    if (sx <= 0 || sy <= 0 || sz <= 0) {
        return;
    }
    auto* tsdf = static_cast<int*>(in.tsdf);
    auto* weights = static_cast<float*>(in.weight);
    const auto* m = in.frameToMap;
    const auto volume = static_cast<std::size_t>(sx) * sy * sz;
    int updates = 0;
    for (auto i = static_cast<std::size_t>(blockIdx.x * blockDim.x + threadIdx.x);
         i < volume; i += blockDim.x * gridDim.x) {
        const int x = static_cast<int>(i % sx) + bounds[0];
        const int y = static_cast<int>((i / sx) % sy) + bounds[1];
        const int z = static_cast<int>(i / (static_cast<std::size_t>(sx) * sy)) + bounds[2];
        const float3 q = make_float3(in.origin[0] + (x + 0.5F) * in.voxelSizeMm - m[3],
                                     in.origin[1] + (y + 0.5F) * in.voxelSizeMm - m[7],
                                     in.origin[2] + (z + 0.5F) * in.voxelSizeMm - m[11]);
        const float3 cameraPoint = make_float3(m[0] * q.x + m[4] * q.y + m[8] * q.z,
                                               m[1] * q.x + m[5] * q.y + m[9] * q.z,
                                               m[2] * q.x + m[6] * q.y + m[10] * q.z);
        float sdf;
        unsigned int luma;
        if (!interpolateIntegration(in, cameraPoint, sdf, luma)) {
            continue;
        }
        const auto index = (static_cast<std::size_t>(z) * in.gridDimY + y) * in.gridDimX + x;
        if (weights[index] < 4095.0F) {
            tsdf[index] += __float2int_rn((sdf / in.truncationDistanceMm) * kTsdfFixedScale);
            weights[index] += 1.0F;
        }
        if (luma != 0U) {
            addLuminance(in.luminance + index, luma);
        }
        ++updates;
    }
    for (int o = 16; o > 0; o >>= 1) {
        updates += __shfl_down_sync(0xffffffffU, updates, o);
    }
    if ((threadIdx.x & 31) == 0) {
        atomicAdd(in.integrationCounters + 1, updates);
    }
}

__global__ void integrateAcceptedFrameKernel(const float* positions,
                                             const unsigned char* validity,
                                             const unsigned char* colors,
                                             const float* normals,
                                             std::size_t pointCount,
                                             std::size_t positionStrideFloats,
                                             std::size_t normalStrideFloats,
                                             int* tsdf,
                                              float* weight,
                                              unsigned int* luminance,
                                              std::size_t voxelCapacity,
                                              float voxelSizeMm,
                                              float truncationDistanceMm,
                                              int gridDimX,
                                             int gridDimY,
                                             int gridDimZ,
                                             float originX,
                                             float originY,
                                             float originZ,
                                             float m00,
                                             float m01,
                                             float m02,
                                             float m03,
                                             float m10,
                                             float m11,
                                             float m12,
                                             float m13,
                                             float m20,
                                             float m21,
                                             float m22,
                                             float m23,
                                             int* counters)
{
    const std::size_t index =
        static_cast<std::size_t>(blockIdx.x) * static_cast<std::size_t>(blockDim.x) +
        static_cast<std::size_t>(threadIdx.x);
    if (index >= pointCount) {
        return;
    }

    if (validity != nullptr && validity[index] == 0U) {
        atomicAdd(&counters[2], 1);
        return;
    }

    const std::size_t base = index * positionStrideFloats;
    const float px = positions[base];
    const float py = positions[base + 1U];
    const float pz = positions[base + 2U];
    if (!isFinite3(px, py, pz) || fabsf(pz) < 1.0e-6F) {
        atomicAdd(&counters[2], 1);
        return;
    }

    if (truncationDistanceMm < voxelSizeMm) {
        atomicAdd(&counters[2], 1);
        return;
    }

    atomicAdd(&counters[0], 1);
    unsigned int luma = 0U;
    if (colors) {
        const auto* rgb = colors + 3U * index;
        luma = (77U * rgb[0] + 150U * rgb[1] + 29U * rgb[2] + 128U) >> 8U;
    }
    float3 planeNormal{};
    bool usePlane = false;
    if (luminance && normals) {
        const auto* n = normals + index * normalStrideFloats;
        const float len2 = n[0] * n[0] + n[1] * n[1] + n[2] * n[2];
        if (len2 > 1.0e-6F && isfinite(len2)) {
            const float range = sqrtf(px * px + py * py + pz * pz);
            const float invLen = rsqrtf(len2);
            const float facing = (n[0] * px + n[1] * py + n[2] * pz) * invLen;
            if (fabsf(facing) > 0.25F * range) {
                const float orient = facing < 0.0F ? invLen : -invLen;
                planeNormal = make_float3(
                    orient * (m00 * n[0] + m01 * n[1] + m02 * n[2]),
                    orient * (m10 * n[0] + m11 * n[1] + m12 * n[2]),
                    orient * (m20 * n[0] + m21 * n[1] + m22 * n[2]));
                usePlane = true;
            }
        }
    }
    const float startDepth = fmaxf(voxelSizeMm, pz - truncationDistanceMm);
    const float endDepth = pz + truncationDistanceMm;
    int updated = 0;
    for (float depth = startDepth; depth <= endDepth; depth += voxelSizeMm) {
        const float scale = depth / pz;
        const float sx = px * scale;
        const float sy = py * scale;
        const float sz = depth;
        const float mx = m00 * sx + m01 * sy + m02 * sz + m03;
        const float my = m10 * sx + m11 * sy + m12 * sz + m13;
        const float mz = m20 * sx + m21 * sy + m22 * sz + m23;
        if (!isFinite3(mx, my, mz)) {
            continue;
        }
        const int vx = static_cast<int>(floorf((mx - originX) / voxelSizeMm));
        const int vy = static_cast<int>(floorf((my - originY) / voxelSizeMm));
        const int vz = static_cast<int>(floorf((mz - originZ) / voxelSizeMm));
        std::size_t voxelIndex = 0U;
        if (!voxelIndex3D(vx,
                          vy,
                          vz,
                          gridDimX,
                          gridDimY,
                          gridDimZ,
                          voxelCapacity,
                          voxelIndex)) {
            continue;
        }
        float signedDistance = pz - depth;
        if (luminance) {
            // Store the field at voxel centers, with a view independent zero plane.
            const float dx = originX + (vx + 0.5F) * voxelSizeMm - mx;
            const float dy = originY + (vy + 0.5F) * voxelSizeMm - my;
            const float dz = originZ + (vz + 0.5F) * voxelSizeMm - mz;
            signedDistance -= m02 * dx + m12 * dy + m22 * dz;
            if (usePlane) {
                const float rayScale = 1.0F - scale;
                signedDistance = planeNormal.x * (dx - rayScale * (m00 * px + m01 * py + m02 * pz)) +
                                 planeNormal.y * (dy - rayScale * (m10 * px + m11 * py + m12 * pz)) +
                                 planeNormal.z * (dz - rayScale * (m20 * px + m21 * py + m22 * pz));
            }
            if (colors && luma > 4U && luma < 252U &&
                fabsf(signedDistance) < truncationDistanceMm) {
                addLuminance(&luminance[voxelIndex], luma);
            }
        }
        const float normalized =
            fmaxf(-1.0F, fminf(1.0F, signedDistance / truncationDistanceMm));
        // 32 位定点整型加法满足严格交换律, 消除 warp 调度顺序造成的浮点舍入差异 (与 float 同宽, 0 额外显存开销).
        atomicAdd(&tsdf[voxelIndex], __float2int_rn(normalized * kTsdfFixedScale));
        atomicAdd(&weight[voxelIndex], 1.0F);
        ++updated;
    }
    if (updated > 0) {
        atomicAdd(&counters[1], updated);
    } else {
        atomicAdd(&counters[2], 1);
    }
}

__global__ void buildResidentReferenceKernel(const float* guidePositions,
                                             const float* guideNormals,
                                             const unsigned char* guideValidity,
                                             std::size_t guidePointCount,
                                             std::size_t guidePositionStrideFloats,
                                             std::size_t guideNormalStrideFloats,
                                             int guideWidth,
                                             int guideHeight,
                                             bool useOccupancyFirstHitRaycast,
                                             bool cameraValid,
                                             float fx,
                                             float fy,
                                              float cx,
                                              float cy,
                                              float minDepthMm,
                                              float maxDepthMm,
                                              const int* tsdf,
                                              const float* weight,
                                             std::size_t voxelCapacity,
                                             float voxelSizeMm,
                                             int gridDimX,
                                             int gridDimY,
                                             int gridDimZ,
                                             int subsample,
                                             float originX,
                                             float originY,
                                             float originZ,
                                             float m00,
                                             float m01,
                                             float m02,
                                             float m03,
                                             float m10,
                                             float m11,
                                             float m12,
                                             float m13,
                                             float m20,
                                             float m21,
                                             float m22,
                                             float m23,
                                             float* outputPositions,
                                             float* outputNormals,
                                             unsigned char* outputValidity,
                                             int* counters)
{
    const std::size_t index =
        static_cast<std::size_t>(blockIdx.x) * static_cast<std::size_t>(blockDim.x) +
        static_cast<std::size_t>(threadIdx.x);
    if (index >= guidePointCount) {
        return;
    }

    const std::size_t outBase = index * 3U;
    outputPositions[outBase] = 0.0F;
    outputPositions[outBase + 1U] = 0.0F;
    outputPositions[outBase + 2U] = 0.0F;
    outputNormals[outBase] = 0.0F;
    outputNormals[outBase + 1U] = 0.0F;
    outputNormals[outBase + 2U] = 0.0F;
    outputValidity[index] = 0U;

    atomicAdd(&counters[0], 1);
    if (subsample > 1 && (static_cast<int>(index % static_cast<std::size_t>(subsample)) != 0)) {
        atomicAdd(&counters[2], 1);
        return;
    }
    if (guidePositions == nullptr ||
        guideNormals == nullptr ||
        tsdf == nullptr ||
        weight == nullptr ||
        guidePositionStrideFloats < 3U ||
        guideNormalStrideFloats < 3U) {
        atomicAdd(&counters[2], 1);
        return;
    }

    const std::size_t positionBase = index * guidePositionStrideFloats;
    const float px = guidePositions[positionBase];
    const float py = guidePositions[positionBase + 1U];
    const float pz = guidePositions[positionBase + 2U];

    const std::size_t normalBase = index * guideNormalStrideFloats;
    float nx = guideNormals[normalBase];
    float ny = guideNormals[normalBase + 1U];
    float nz = guideNormals[normalBase + 2U];
    const bool normalValid =
        isFinite3(nx, ny, nz) && (nx * nx + ny * ny + nz * nz) >= 1.0e-8F;

    float outX = px;
    float outY = py;
    float outZ = pz;
    bool hit = false;

    if (cameraValid &&
        guideWidth > 0 &&
        guideHeight > 0 &&
        fabsf(fx) > 1.0e-6F &&
        fabsf(fy) > 1.0e-6F &&
        maxDepthMm > minDepthMm &&
        minDepthMm > 0.0F) {
        const int pixelX =
            static_cast<int>(index % static_cast<std::size_t>(guideWidth));
        const int pixelY =
            static_cast<int>(index / static_cast<std::size_t>(guideWidth));
        if (pixelY < guideHeight) {
            const float rayX = (static_cast<float>(pixelX) - cx) / fx;
            const float rayY = (static_cast<float>(pixelY) - cy) / fy;
            const float rayZ = 1.0F;
            const float stepMm = fmaxf(voxelSizeMm, 1.0e-3F);
            bool hasPreviousTsdf = false;
            float previousTsdf = 0.0F;
            float previousX = 0.0F;
            float previousY = 0.0F;
            float previousZ = 0.0F;
            float bestAbsTsdf = 2.0F;
            float bestX = outX;
            float bestY = outY;
            float bestZ = outZ;
            float bestMx = 0.0F;
            float bestMy = 0.0F;
            float bestMz = 0.0F;
            bool hasBest = false;
            for (float depth = minDepthMm; depth <= maxDepthMm; depth += stepMm) {
                const float candidateX = rayX * depth;
                const float candidateY = rayY * depth;
                const float candidateZ = rayZ * depth;
                const float mx = m00 * candidateX + m01 * candidateY + m02 * candidateZ + m03;
                const float my = m10 * candidateX + m11 * candidateY + m12 * candidateZ + m13;
                const float mz = m20 * candidateX + m21 * candidateY + m22 * candidateZ + m23;
                if (!isFinite3(mx, my, mz)) {
                    continue;
                }
                const int vx = static_cast<int>(floorf((mx - originX) / voxelSizeMm));
                const int vy = static_cast<int>(floorf((my - originY) / voxelSizeMm));
                const int vz = static_cast<int>(floorf((mz - originZ) / voxelSizeMm));
                std::size_t voxelIndex = 0U;
                const bool occupied =
                    voxelIndex3D(vx,
                                  vy,
                                  vz,
                                  gridDimX,
                                  gridDimY,
                                  gridDimZ,
                                  voxelCapacity,
                                  voxelIndex) &&
                    weight[voxelIndex] > 0.0F;
                if (useOccupancyFirstHitRaycast && occupied) {
                    outX = candidateX;
                    outY = candidateY;
                    outZ = candidateZ;
                    bestMx = mx;
                    bestMy = my;
                    bestMz = mz;
                    hit = true;
                    break;
                }
                float currentTsdf = 0.0F;
                if (!useOccupancyFirstHitRaycast &&
                    occupied &&
                    averageTsdfAtVoxel(tsdf,
                                       weight,
                                       vx,
                                       vy,
                                       vz,
                                       gridDimX,
                                       gridDimY,
                                       gridDimZ,
                                       voxelCapacity,
                                       currentTsdf)) {
                    const float absTsdf = fabsf(currentTsdf);
                    if (absTsdf < bestAbsTsdf) {
                        bestAbsTsdf = absTsdf;
                        bestX = candidateX;
                        bestY = candidateY;
                        bestZ = candidateZ;
                        bestMx = mx;
                        bestMy = my;
                        bestMz = mz;
                        hasBest = true;
                    }
                    if (hasPreviousTsdf &&
                        previousTsdf > 0.0F &&
                        currentTsdf <= 0.0F) {
                        const float denom = previousTsdf - currentTsdf;
                        const float alpha =
                            fabsf(denom) > 1.0e-6F
                                ? fmaxf(0.0F, fminf(1.0F, previousTsdf / denom))
                                : 1.0F;
                        outX = previousX + (candidateX - previousX) * alpha;
                        outY = previousY + (candidateY - previousY) * alpha;
                        outZ = previousZ + (candidateZ - previousZ) * alpha;
                        bestMx = m00 * outX + m01 * outY + m02 * outZ + m03;
                        bestMy = m10 * outX + m11 * outY + m12 * outZ + m13;
                        bestMz = m20 * outX + m21 * outY + m22 * outZ + m23;
                        hit = true;
                        break;
                    }
                    previousTsdf = currentTsdf;
                    previousX = candidateX;
                    previousY = candidateY;
                    previousZ = candidateZ;
                    hasPreviousTsdf = true;
                }
            }
            if (!hit && !useOccupancyFirstHitRaycast && hasBest && bestAbsTsdf <= 0.35F) {
                outX = bestX;
                outY = bestY;
                outZ = bestZ;
                hit = true;
            }
            if (hit) {
                float gx = 0.0F;
                float gy = 0.0F;
                float gz = 0.0F;
                if (estimateTsdfGradientMap(tsdf,
                                            weight,
                                            bestMx,
                                            bestMy,
                                            bestMz,
                                            originX,
                                            originY,
                                            originZ,
                                            voxelSizeMm,
                                            gridDimX,
                                            gridDimY,
                                            gridDimZ,
                                            voxelCapacity,
                                            gx,
                                            gy,
                                            gz)) {
                    nx = m00 * gx + m10 * gy + m20 * gz;
                    ny = m01 * gx + m11 * gy + m21 * gz;
                    nz = m02 * gx + m12 * gy + m22 * gz;
                    const float n2 = nx * nx + ny * ny + nz * nz;
                    if (n2 >= 1.0e-8F) {
                        const float invN = rsqrtf(n2);
                        nx *= invN;
                        ny *= invN;
                        nz *= invN;
                    }
                } else if (!normalValid) {
                    const float invNorm =
                        rsqrtf(rayX * rayX + rayY * rayY + rayZ * rayZ);
                    nx = -rayX * invNorm;
                    ny = -rayY * invNorm;
                    nz = -rayZ * invNorm;
                }
            }
        }
    } else if ((guideValidity == nullptr || guideValidity[index] != 0U) &&
               isFinite3(px, py, pz) &&
               fabsf(pz) >= 1.0e-6F &&
               normalValid) {
        const float mx = m00 * px + m01 * py + m02 * pz + m03;
        const float my = m10 * px + m11 * py + m12 * pz + m13;
        const float mz = m20 * px + m21 * py + m22 * pz + m23;
        if (isFinite3(mx, my, mz)) {
            const int vx = static_cast<int>(floorf((mx - originX) / voxelSizeMm));
            const int vy = static_cast<int>(floorf((my - originY) / voxelSizeMm));
            const int vz = static_cast<int>(floorf((mz - originZ) / voxelSizeMm));
            if (vx >= 0 && vy >= 0 && vz >= 0 &&
                vx < gridDimX && vy < gridDimY && vz < gridDimZ) {
                const std::size_t voxelIndex =
                    (static_cast<std::size_t>(vz) * static_cast<std::size_t>(gridDimY) +
                     static_cast<std::size_t>(vy)) *
                        static_cast<std::size_t>(gridDimX) +
                    static_cast<std::size_t>(vx);
                hit = voxelIndex < voxelCapacity &&
                      hasOccupiedNeighbor(weight,
                                          vx,
                                          vy,
                                          vz,
                                          gridDimX,
                                          gridDimY,
                                          gridDimZ,
                                          voxelCapacity);
            }
        }
    }

    if (!hit || !isFinite3(outX, outY, outZ) || outZ <= 0.0F) {
        atomicAdd(&counters[2], 1);
        return;
    }

    outputPositions[outBase] = outX;
    outputPositions[outBase + 1U] = outY;
    outputPositions[outBase + 2U] = outZ;
    outputNormals[outBase] = nx;
    outputNormals[outBase + 1U] = ny;
    outputNormals[outBase + 2U] = nz;
    outputValidity[index] = 1U;
    atomicAdd(&counters[1], 1);
}

} // namespace

TrackingStatusCode integrateAcceptedFrameCuda(CudaTsdfSurfaceStateDeviceInput& input,
                                              CudaTsdfSurfaceStateStats& stats) noexcept
{
    if (input.positions == nullptr ||
        input.tsdf == nullptr ||
        input.weight == nullptr ||
        input.integrationCounters == nullptr ||
        input.pointCount == 0U ||
        input.positionStrideFloats < 3U ||
        input.voxelCapacity == 0U ||
        input.voxelSizeMm <= 0.0F ||
        input.gridDimX <= 0 ||
        input.gridDimY <= 0 ||
        input.gridDimZ <= 0 ||
        input.pointCount > static_cast<std::size_t>(std::numeric_limits<int>::max())) {
        return TrackingStatusCode::InvalidInput;
    }

    const std::size_t positionBytes =
        input.pointCount * input.positionStrideFloats * sizeof(float);
    const std::size_t normalBytes =
        input.normals != nullptr && input.normalStrideFloats >= 3U
            ? input.pointCount * input.normalStrideFloats * sizeof(float)
            : 0U;
    const std::size_t validityBytes =
        input.validity != nullptr ? input.pointCount * sizeof(unsigned char) : 0U;
    const std::size_t colorBytes = input.colors ? input.pointCount * 3U : 0U;
    auto ensureResidentBuffer = [](void** ptr,
                                   std::size_t& capacityBytes,
                                   std::size_t requiredBytes) noexcept {
        if (requiredBytes == 0U) {
            return true;
        }
        if (*ptr != nullptr && capacityBytes >= requiredBytes) {
            return true;
        }
        if (*ptr != nullptr) {
            cudaFree(*ptr);
            *ptr = nullptr;
            capacityBytes = 0U;
        }
        if (cudaMalloc(ptr, requiredBytes) != cudaSuccess) {
            return false;
        }
        capacityBytes = requiredBytes;
        return true;
    };
    if (!ensureResidentBuffer(&input.residentPositions,
                              input.residentPositionCapacityBytes,
                              positionBytes) ||
        (normalBytes > 0U &&
         !ensureResidentBuffer(&input.residentNormals,
                               input.residentNormalCapacityBytes,
                               normalBytes)) ||
        (validityBytes > 0U &&
         !ensureResidentBuffer(&input.residentValidity,
                               input.residentValidityCapacityBytes,
                               validityBytes)) ||
        !ensureResidentBuffer(&input.residentColors,
                              input.residentColorCapacityBytes, colorBytes)) {
        return TrackingStatusCode::DeviceMemory;
    }

    const auto uploadStart = std::chrono::steady_clock::now();
    if (cudaMemcpy(input.residentPositions,
                   input.positions,
                   positionBytes,
                   cudaMemcpyHostToDevice) != cudaSuccess ||
        cudaMemset(input.integrationCounters, 0, 3U * sizeof(int)) != cudaSuccess) {
        return TrackingStatusCode::DeviceUnavailable;
    }
    if (normalBytes > 0U &&
        cudaMemcpy(input.residentNormals,
                   input.normals,
                   normalBytes,
                   cudaMemcpyHostToDevice) != cudaSuccess) {
        return TrackingStatusCode::DeviceUnavailable;
    }
    if (input.validity != nullptr &&
        cudaMemcpy(input.residentValidity,
                   input.validity,
                   validityBytes,
                   cudaMemcpyHostToDevice) != cudaSuccess) {
        return TrackingStatusCode::DeviceUnavailable;
    }
    if (colorBytes != 0U &&
        cudaMemcpy(input.residentColors, input.colors, colorBytes,
                   cudaMemcpyHostToDevice) != cudaSuccess) {
        return TrackingStatusCode::DeviceUnavailable;
    }
    ++stats.residentFrameUploadCount;
    stats.residentFramePointCount = input.pointCount;
    if (normalBytes > 0U) {
        stats.uploadedNormalCount += input.pointCount;
    }
    stats.integrationUploadSeconds += std::chrono::duration<double>(
        std::chrono::steady_clock::now() - uploadStart).count();

    const int blockSize = 256;
    const int gridSize = static_cast<int>(
        (input.pointCount + static_cast<std::size_t>(blockSize) - 1U) /
        static_cast<std::size_t>(blockSize));
    const auto kernelStart = std::chrono::steady_clock::now();
    const bool useProjectedVoxels = input.luminance && input.width > 1 && input.height > 1 &&
        input.fx > 0.0F && input.fy > 0.0F && std::isfinite(input.cx) && std::isfinite(input.cy);
    if (useProjectedVoxels) {
        const int bounds[] = {input.gridDimX, input.gridDimY, input.gridDimZ, -1, -1, -1};
        if (cudaMemcpy(input.integrationCounters + 3, bounds, sizeof(bounds), cudaMemcpyHostToDevice) != cudaSuccess) {
            return TrackingStatusCode::DeviceUnavailable;
        }
        auto device = input;
        device.positions = static_cast<const float*>(input.residentPositions);
        device.normals = normalBytes ? static_cast<const float*>(input.residentNormals) : nullptr;
        device.validity = validityBytes ? static_cast<const unsigned char*>(input.residentValidity) : nullptr;
        device.colors = colorBytes ? static_cast<const unsigned char*>(input.residentColors) : nullptr;
        findIntegrationBounds<<<gridSize, blockSize>>>(device);
        if (cudaGetLastError() != cudaSuccess) {
            return TrackingStatusCode::DeviceUnavailable;
        }
        integrateProjectedVoxels<<<512, blockSize>>>(device);
    } else {
        integrateAcceptedFrameKernel<<<gridSize, blockSize>>>(
            static_cast<const float*>(input.residentPositions),
            input.validity != nullptr
                ? static_cast<const unsigned char*>(input.residentValidity)
                : nullptr,
            colorBytes ? static_cast<const unsigned char*>(input.residentColors) : nullptr,
            normalBytes ? static_cast<const float*>(input.residentNormals) : nullptr,
            input.pointCount,
            input.positionStrideFloats,
            input.normalStrideFloats,
            static_cast<int*>(input.tsdf),
            static_cast<float*>(input.weight),
            input.luminance,
            input.voxelCapacity,
            input.voxelSizeMm,
            fmaxf(input.truncationDistanceMm, input.voxelSizeMm),
            input.gridDimX,
            input.gridDimY,
            input.gridDimZ,
            input.origin[0],
            input.origin[1],
            input.origin[2],
            input.frameToMap[0],
            input.frameToMap[1],
            input.frameToMap[2],
            input.frameToMap[3],
            input.frameToMap[4],
            input.frameToMap[5],
            input.frameToMap[6],
            input.frameToMap[7],
            input.frameToMap[8],
            input.frameToMap[9],
            input.frameToMap[10],
            input.frameToMap[11],
            input.integrationCounters);
    }
    const cudaError_t kernelStatus = cudaGetLastError();
    const cudaError_t syncStatus = cudaDeviceSynchronize();
    stats.integrationKernelSeconds += std::chrono::duration<double>(
        std::chrono::steady_clock::now() - kernelStart).count();
    if (kernelStatus != cudaSuccess || syncStatus != cudaSuccess) {
        return TrackingStatusCode::DeviceUnavailable;
    }

    int counters[3] = {0, 0, 0};
    const auto readbackStart = std::chrono::steady_clock::now();
    if (cudaMemcpy(counters,
                   input.integrationCounters,
                   3U * sizeof(int),
                   cudaMemcpyDeviceToHost) != cudaSuccess) {
        return TrackingStatusCode::DeviceUnavailable;
    }
    stats.integrationUploadSeconds += std::chrono::duration<double>(
        std::chrono::steady_clock::now() - readbackStart).count();

    stats.integratedPointCount += static_cast<std::size_t>(std::max(counters[0], 0));
    stats.updatedVoxelCount += static_cast<std::size_t>(std::max(counters[1], 0));
    stats.droppedPointCount += useProjectedVoxels
        ? input.pointCount - static_cast<std::size_t>(counters[0])
        : static_cast<std::size_t>(std::max(counters[2], 0));
    return TrackingStatusCode::Ok;
}

TrackingStatusCode buildResidentReferenceCuda(CudaTsdfResidentReferenceDeviceInput& input,
                                              CudaTsdfSurfaceStateStats& stats) noexcept
{
    if (input.guidePositions == nullptr ||
        input.guideNormals == nullptr ||
        input.outputPositions == nullptr ||
        input.outputNormals == nullptr ||
        input.outputValidity == nullptr ||
        input.counters == nullptr ||
        input.outputCapacity < input.guidePointCount ||
        input.guidePointCount == 0U ||
        input.guidePositionStrideFloats < 3U ||
        input.guideNormalStrideFloats < 3U ||
        input.guideWidth <= 0 ||
        input.guideHeight <= 0 ||
        input.voxelCapacity == 0U ||
        input.voxelSizeMm <= 0.0F ||
        input.gridDimX <= 0 ||
        input.gridDimY <= 0 ||
        input.gridDimZ <= 0 ||
        input.guidePointCount > static_cast<std::size_t>(std::numeric_limits<int>::max())) {
        return TrackingStatusCode::InvalidInput;
    }

    const auto kernelStart = std::chrono::steady_clock::now();
    if (cudaMemset(input.counters, 0, 3U * sizeof(int)) != cudaSuccess) {
        return TrackingStatusCode::DeviceUnavailable;
    }
    const int blockSize = 256;
    const int gridSize = static_cast<int>(
        (input.guidePointCount + static_cast<std::size_t>(blockSize) - 1U) /
        static_cast<std::size_t>(blockSize));
    buildResidentReferenceKernel<<<gridSize, blockSize>>>(
        input.guidePositions,
        input.guideNormals,
        input.guideValidity,
        input.guidePointCount,
        input.guidePositionStrideFloats,
        input.guideNormalStrideFloats,
        input.guideWidth,
        input.guideHeight,
        input.useOccupancyFirstHitRaycast,
        input.cameraValid,
        input.fx,
        input.fy,
        input.cx,
        input.cy,
        input.minDepthMm,
        input.maxDepthMm,
        input.tsdf,
        input.weight,
        input.voxelCapacity,
        input.voxelSizeMm,
        input.gridDimX,
        input.gridDimY,
        input.gridDimZ,
        std::max(input.subsample, 1),
        input.origin[0],
        input.origin[1],
        input.origin[2],
        input.frameToMap[0],
        input.frameToMap[1],
        input.frameToMap[2],
        input.frameToMap[3],
        input.frameToMap[4],
        input.frameToMap[5],
        input.frameToMap[6],
        input.frameToMap[7],
        input.frameToMap[8],
        input.frameToMap[9],
        input.frameToMap[10],
        input.frameToMap[11],
        input.outputPositions,
        input.outputNormals,
        input.outputValidity,
        input.counters);
    const cudaError_t kernelStatus = cudaGetLastError();
    const cudaError_t syncStatus = cudaDeviceSynchronize();
    stats.residentReferenceKernelSeconds += std::chrono::duration<double>(
        std::chrono::steady_clock::now() - kernelStart).count();
    if (kernelStatus != cudaSuccess || syncStatus != cudaSuccess) {
        return TrackingStatusCode::DeviceUnavailable;
    }

    int counters[3] = {0, 0, 0};
    const auto counterStart = std::chrono::steady_clock::now();
    if (cudaMemcpy(counters,
                   input.counters,
                   3U * sizeof(int),
                   cudaMemcpyDeviceToHost) != cudaSuccess) {
        return TrackingStatusCode::DeviceUnavailable;
    }
    stats.residentReferenceTransferSeconds += std::chrono::duration<double>(
        std::chrono::steady_clock::now() - counterStart).count();
    stats.residentReferencePointCount =
        static_cast<std::size_t>(std::max(counters[0], 0));
    stats.residentReferenceValidCount =
        static_cast<std::size_t>(std::max(counters[1], 0));
    return TrackingStatusCode::Ok;
}

} // namespace aidite::slam::tracking_v3

#endif
