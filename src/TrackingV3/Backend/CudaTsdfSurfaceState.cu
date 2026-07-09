#include "TrackingV3/Backend/CudaTsdfSurfaceState.h"

#ifdef AIDITE_SLAM_TRACKING_V3_ENABLE_CUDA

#include <cuda_runtime.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>

namespace aidite::slam::tracking_v3 {

namespace {

struct DeviceBuffers {
    int* counters = nullptr;

    ~DeviceBuffers()
    {
        release();
    }

    DeviceBuffers() = default;
    DeviceBuffers(const DeviceBuffers&) = delete;
    DeviceBuffers& operator=(const DeviceBuffers&) = delete;

    void release() noexcept
    {
        if (counters != nullptr) cudaFree(counters);
        counters = nullptr;
    }

    bool ensure() noexcept
    {
        if (counters == nullptr &&
            cudaMalloc(reinterpret_cast<void**>(&counters), 3U * sizeof(int)) != cudaSuccess) {
            counters = nullptr;
            return false;
        }
        return true;
    }
};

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

__device__ bool averageTsdfAtVoxel(const float* tsdf,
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
    value = tsdf[index] / fmaxf(weight[index], 1.0e-6F);
    return isfinite(value);
}

__device__ bool estimateTsdfGradientMap(const float* tsdf,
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

__global__ void integrateAcceptedFrameKernel(const float* positions,
                                             const unsigned char* validity,
                                             std::size_t pointCount,
                                             std::size_t positionStrideFloats,
                                             float* tsdf,
                                              float* weight,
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
        const float signedDistance = pz - depth;
        const float normalized =
            fmaxf(-1.0F, fminf(1.0F, signedDistance / truncationDistanceMm));
        atomicAdd(&tsdf[voxelIndex], normalized);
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
                                             bool enableOccupancyFirstHitRaycast,
                                             bool cameraValid,
                                             float fx,
                                             float fy,
                                             float cx,
                                             float cy,
                                              float minDepthMm,
                                              float maxDepthMm,
                                              const float* tsdf,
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
                if (enableOccupancyFirstHitRaycast && occupied) {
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
                if (!enableOccupancyFirstHitRaycast &&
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
            if (!hit && !enableOccupancyFirstHitRaycast && hasBest && bestAbsTsdf <= 0.35F) {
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

    static thread_local DeviceBuffers buffers;
    const std::size_t positionBytes =
        input.pointCount * input.positionStrideFloats * sizeof(float);
    const std::size_t normalBytes =
        input.normals != nullptr && input.normalStrideFloats >= 3U
            ? input.pointCount * input.normalStrideFloats * sizeof(float)
            : 0U;
    const std::size_t validityBytes =
        input.validity != nullptr ? input.pointCount * sizeof(unsigned char) : 0U;
    if (!buffers.ensure()) {
        return TrackingStatusCode::DeviceMemory;
    }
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
                               validityBytes))) {
        return TrackingStatusCode::DeviceMemory;
    }

    const auto uploadStart = std::chrono::steady_clock::now();
    if (cudaMemcpy(input.residentPositions,
                   input.positions,
                   positionBytes,
                   cudaMemcpyHostToDevice) != cudaSuccess ||
        cudaMemset(buffers.counters, 0, 3U * sizeof(int)) != cudaSuccess) {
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
    integrateAcceptedFrameKernel<<<gridSize, blockSize>>>(
        static_cast<const float*>(input.residentPositions),
        input.validity != nullptr
            ? static_cast<const unsigned char*>(input.residentValidity)
            : nullptr,
        input.pointCount,
        input.positionStrideFloats,
        static_cast<float*>(input.tsdf),
        static_cast<float*>(input.weight),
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
        buffers.counters);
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
                   buffers.counters,
                   3U * sizeof(int),
                   cudaMemcpyDeviceToHost) != cudaSuccess) {
        return TrackingStatusCode::DeviceUnavailable;
    }
    stats.integrationUploadSeconds += std::chrono::duration<double>(
        std::chrono::steady_clock::now() - readbackStart).count();

    stats.integratedPointCount += static_cast<std::size_t>(std::max(counters[0], 0));
    stats.updatedVoxelCount += static_cast<std::size_t>(std::max(counters[1], 0));
    stats.droppedPointCount += static_cast<std::size_t>(std::max(counters[2], 0));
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
        input.enableOccupancyFirstHitRaycast,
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
