#include "TrackingV3/Align/CudaColoredFineKernelApi.h"

#include <cuda_runtime.h>

#include <new>

namespace aidite::slam::tracking_v3::cuda_colored_detail {
namespace {

__device__ float3 operator+(float3 a, float3 b) { return make_float3(a.x + b.x, a.y + b.y, a.z + b.z); }
__device__ float3 operator-(float3 a, float3 b) { return make_float3(a.x - b.x, a.y - b.y, a.z - b.z); }
__device__ float3 operator*(float3 a, float b) { return make_float3(a.x * b, a.y * b, a.z * b); }
__device__ float dot(float3 a, float3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
__device__ float3 cross(float3 a, float3 b)
{
    return make_float3(a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x);
}

__device__ bool finite3(float3 a) { return isfinite(a.x) && isfinite(a.y) && isfinite(a.z); }

__device__ float3 read3(const float* values, int stride, int i)
{
    const auto* p = values + static_cast<std::size_t>(stride) * i;
    return make_float3(p[0], p[1], p[2]);
}

__device__ bool readPoint(const FrameView& frame, int i, float3& p)
{
    if (frame.validity && !frame.validity[i]) {
        return false;
    }
    p = read3(frame.xyz, frame.xyzStride, i);
    return finite3(p) && p.z > 0.0F;
}

__device__ bool readLuma(const FrameView& frame, int i, float& value)
{
    if (!frame.colors) {
        return false;
    }
    const auto* c = frame.colors + 3U * i;
    if (max(max(c[0], c[1]), c[2]) >= 250) {
        return false;
    }
    const unsigned int luma = (77U * c[0] + 150U * c[1] + 29U * c[2] + 128U) >> 8U;
    value = luma * (1.0F / 255.0F);
    return luma > 4U && luma < 252U;
}

__device__ float3 rotate(const float* m, float3 p)
{
    return make_float3(m[0] * p.x + m[1] * p.y + m[2] * p.z,
                       m[4] * p.x + m[5] * p.y + m[6] * p.z,
                       m[8] * p.x + m[9] * p.y + m[10] * p.z);
}

__device__ float3 transform(const float* m, float3 p)
{
    return rotate(m, p) + make_float3(m[3], m[7], m[11]);
}

__device__ float lerp(float a, float b, float x) { return fmaf(x, b - a, a); }

__device__ float trilinear(const float* v, float3 f, float invVoxel, float3& gradient)
{
    const float lo = lerp(lerp(v[0], v[1], f.x), lerp(v[2], v[3], f.x), f.y);
    const float hi = lerp(lerp(v[4], v[5], f.x), lerp(v[6], v[7], f.x), f.y);
    gradient = make_float3(
        invVoxel * lerp(lerp(v[1] - v[0], v[3] - v[2], f.y),
                        lerp(v[5] - v[4], v[7] - v[6], f.y), f.z),
        invVoxel * lerp(lerp(v[2] - v[0], v[3] - v[1], f.x),
                        lerp(v[6] - v[4], v[7] - v[5], f.x), f.z),
        invVoxel * (hi - lo));
    return lerp(lo, hi, f.z);
}

struct Match {
    float distance = 0.0F;
    float3 gradient{};
    float3 lumaGradient{};
    float luma = 0.0F;
    bool photo = false;
};

struct VolumeCell {
    std::size_t base, row, slice;
    float3 fraction;
    float inverse;
};

__device__ bool volumeCell(const CudaTsdfVolumeView& v, float3 p, VolumeCell& cell)
{
    const float inverse = 1.0F / v.voxelSizeMm;
    const float3 st = make_float3((p.x - v.origin[0]) * inverse - 0.5F,
                                 (p.y - v.origin[1]) * inverse - 0.5F,
                                 (p.z - v.origin[2]) * inverse - 0.5F);
    if (!(st.x >= 0.0F && st.y >= 0.0F && st.z >= 0.0F &&
          st.x < v.gridDimX - 1 && st.y < v.gridDimY - 1 && st.z < v.gridDimZ - 1)) {
        return false;
    }
    const int x = __float2int_rd(st.x);
    const int y = __float2int_rd(st.y);
    const int z = __float2int_rd(st.z);
    cell.fraction = make_float3(st.x - x, st.y - y, st.z - z);
    cell.row = static_cast<std::size_t>(v.gridDimX);
    cell.slice = cell.row * v.gridDimY;
    cell.base = cell.slice * z + cell.row * y + x;
    cell.inverse = inverse;
    return true;
}

__device__ std::size_t cornerIndex(const VolumeCell& c, int i)
{
    return c.base + ((i & 4) ? c.slice : 0U) + ((i & 2) ? c.row : 0U) + (i & 1);
}

__device__ bool volumeMatch(const CudaTsdfVolumeView& v, float3 p, bool photo, Match& out)
{
    VolumeCell coords;
    if (!volumeCell(v, p, coords)) {
        return false;
    }
    float sdf[8];
    for (int i = 0; i < 8; ++i) {
        const auto cell = cornerIndex(coords, i);
        const float w = v.weight[cell];
        if (w <= 0.0F) {
            return false;
        }
        sdf[i] = v.tsdf[cell] * (v.truncationDistanceMm / kTsdfFixedScale) / w;
    }
    out.distance = trilinear(sdf, coords.fraction, coords.inverse, out.gradient);
    const float norm2 = dot(out.gradient, out.gradient);
    if (!isfinite(out.distance) || !(norm2 > 0.06F && norm2 < 6.25F)) {
        return false;
    }
    if (photo && fabsf(out.distance) < 0.35F) {
        float luma[8];
        for (int i = 0; i < 8; ++i) {
            const unsigned int packed = v.luminance[cornerIndex(coords, i)];
            const unsigned int count = packed >> kLumaCountShift;
            if (count == 0U || packed == kLumaOverflow) {
                return true;
            }
            luma[i] = (packed & kLumaSumMask) / (255.0F * count);
        }
        out.luma = trilinear(luma, coords.fraction, coords.inverse, out.lumaGradient);
        // Keep the photometric term tangent to the reconstructed surface.
        out.lumaGradient = out.lumaGradient -
            out.gradient * (dot(out.gradient, out.lumaGradient) / norm2);
        out.photo = true;
    }
    return true;
}

__device__ bool project(const FrameView& target, float3 p, float& u, float& v)
{
    u = target.fx * p.x / p.z + target.cx;
    v = target.fy * p.y / p.z + target.cy;
    return p.z > 0.0F && u >= 0.0F && u < target.width - 1 &&
           v >= 0.0F && v < target.height - 1;
}

__device__ bool samplePhoto(const FrameView& target, float3 p, float3 fixed, Match& out)
{
    const float3 projected = p - out.gradient * out.distance;
    float u, v;
    if (!project(target, projected, u, v)) {
        return false;
    }
    const int ix = __float2int_rd(u), iy = __float2int_rd(v);
    float l[4];
    for (int i = 0; i < 4; ++i) {
        const int index = (iy + (i >> 1)) * target.width + ix + (i & 1);
        float3 xyz;
        if (!readPoint(target, index, xyz) ||
            !readLuma(target, index, l[i]) ||
            fabsf(dot(out.gradient, xyz - fixed)) > 0.30F) {
            return false;
        }
    }
    const float fu = u - ix, fv = v - iy;
    out.luma = lerp(lerp(l[0], l[1], fu), lerp(l[2], l[3], fu), fv);
    const float lx = lerp(l[1] - l[0], l[3] - l[2], fv) * target.fx / projected.z;
    const float ly = lerp(l[2] - l[0], l[3] - l[1], fu) * target.fy / projected.z;
    const float3 image = make_float3(lx, ly, -(lx * projected.x + ly * projected.y) / projected.z);
    out.lumaGradient = image - out.gradient * dot(out.gradient, image);
    return true;
}

__device__ bool projectiveMatch(const FrameView& target, float3 p,
                                float3 movingNormal, float maxDistance, bool photo, Match& out)
{
    float u, v;
    if (!target.normals || !project(target, p, u, v)) {
        return false;
    }
    const int x = __float2int_rn(u);
    const int y = __float2int_rn(v);
    const float movingNorm2 = dot(movingNormal, movingNormal);
    float best = maxDistance * maxDistance;
    float3 fixed{};
    bool matched = false;
    for (int dy = -2; dy <= 2; ++dy) {
        const int py = y + dy;
        if (py < 0 || py >= target.height) {
            continue;
        }
        for (int dx = -2; dx <= 2; ++dx) {
            const int px = x + dx;
            if (px < 0 || px >= target.width) {
                continue;
            }
            const int index = py * target.width + px;
            float3 xyz;
            if (!readPoint(target, index, xyz)) {
                continue;
            }
            const float3 difference = p - xyz;
            const float distanceSquared = dot(difference, difference);
            if (distanceSquared >= best) {
                continue;
            }
            const float3 n = read3(target.normals, target.normalStride, index);
            const float n2 = dot(n, n);
            const float agreement = dot(movingNormal, n);
            if (!(n2 > 0.001F) ||
                (movingNorm2 > 0.001F && agreement * agreement < 0.36F * n2 * movingNorm2)) {
                continue;
            }
            best = distanceSquared;
            fixed = xyz;
            out.gradient = n * rsqrtf(n2);
            out.distance = dot(out.gradient, difference);
            matched = true;
        }
    }
    out.photo = matched && photo && samplePhoto(target, p, fixed, out);
    return matched;
}

__device__ bool gridMatch(const FrameView& target, const NearestGrid& grid, float3 p,
                          float3 n, float radius, Match& out)
{
    const float coordinates[]{p.x, p.y, p.z};
    int lo[3], hi[3];
    for (int i = 0; i < 3; ++i) {
        const float coord = coordinates[i] - grid.origin[i];
        lo[i] = max(0, __float2int_rd((coord - radius) * grid.inverseCellMm));
        hi[i] = min(grid.dims[i] - 1, __float2int_rd((coord + radius) * grid.inverseCellMm));
    }
    const float n2 = dot(n, n);
    float best = radius * radius;
    bool found = false;
    for (int z = lo[2]; z <= hi[2]; ++z) {
        for (int y = lo[1]; y <= hi[1]; ++y) {
            for (int x = lo[0]; x <= hi[0]; ++x) {
                const int cell = (z * grid.dims[1] + y) * grid.dims[0] + x;
                for (int i = grid.offsets[cell]; i < grid.offsets[cell + 1]; ++i) {
                    const auto q = read3(target.xyz, target.xyzStride, i);
                    const auto diff = p - q;
                    const float d2 = dot(diff, diff);
                    if (d2 >= best) continue;
                    const auto normal = read3(target.normals, target.normalStride, i);
                    const float nn = dot(normal, normal);
                    const float agreement = dot(n, normal);
                    if (nn < 0.1F || (n2 > 0.001F && agreement * agreement < 0.42F * n2 * nn)) continue;
                    out.gradient = normal * rsqrtf(nn);
                    out.distance = dot(out.gradient, diff);
                    best = d2;
                    found = true;
                }
            }
        }
    }
    return found;
}

template<int N>
__device__ void reduceBlock(const double (&local)[N], double* output)
{
    __shared__ double warp[kThreads / 32][N];
    const int lane = threadIdx.x & 31;
    const int warpIndex = threadIdx.x >> 5;
    for (int i = 0; i < N; ++i) {
        double v = local[i];
        for (int offset = 16; offset > 0; offset >>= 1) {
            v += __shfl_down_sync(0xffffffffU, v, offset);
        }
        if (lane == 0) {
            warp[warpIndex][i] = v;
        }
    }
    __syncthreads();
    if (threadIdx.x < N) {
        const int i = threadIdx.x;
        double v = 0.0;
        for (int j = 0; j < kThreads / 32; ++j) {
            v += warp[j][i];
        }
        output[blockIdx.x * N + i] = v;
    }
}

__device__ int sampleIndex(int slot, int slots, int count)
{
    return static_cast<int>((static_cast<long long>(slot) * count + count / 2) / slots);
}

__global__ void centroidKernel(FrameView source, double* output)
{
    double local[4]{};
    const int slots = min(source.count, kMaxSampleSlots);
    for (int i = blockIdx.x * kThreads + threadIdx.x; i < slots; i += kBlocks * kThreads) {
        float3 p;
        if (readPoint(source, sampleIndex(i, slots, source.count), p)) {
            local[0] += p.x;
            local[1] += p.y;
            local[2] += p.z;
            local[3] += 1.0;
        }
    }
    reduceBlock(local, output);
}

enum class Residual { Geometry, Luminance };

__device__ float photoReliability(const Evaluation& input, float3 p, const Match& match,
                                  float sourceLuma)
{
    const auto sourceOrigin = make_float3(input.pose[3], input.pose[7], input.pose[11]);
    const auto targetOrigin = make_float3(input.photoReferenceOrigin[0],
                                         input.photoReferenceOrigin[1],
                                         input.photoReferenceOrigin[2]);
    const auto sourceRay = sourceOrigin - p;
    const auto targetRay = targetOrigin - p;
    const float sourceInv = rsqrtf(fmaxf(dot(sourceRay, sourceRay), 1.0e-6F));
    const float targetInv = rsqrtf(fmaxf(dot(targetRay, targetRay), 1.0e-6F));
    const float normalInv = rsqrtf(fmaxf(dot(match.gradient, match.gradient), 1.0e-6F));
    const float incidence = fabsf(dot(match.gradient, sourceRay)) * sourceInv * normalInv;
    const float viewCos = input.photoReferenceValid
        ? dot(sourceRay, targetRay) * sourceInv * targetInv : 0.90F;
    const float brightness = fmaxf(match.luma, sourceLuma);
    const float highlight = __saturatef((0.98F - brightness) / 0.18F);
    const float angle = __saturatef((viewCos - 0.65F) / 0.30F);
    return (input.useVolume ? 0.85F : 1.0F) * (0.40F + 0.60F * incidence) *
        angle * angle * highlight;
}

__device__ void accumulate(double* terms, float3 q, float3 gradient, float r, float threshold,
                            Residual residual, float gainJacobian = 0.0F,
                            float reliability = 1.0F)
{
    const float3 rotation = cross(q, gradient);
    const float j[6] = {gradient.x, gradient.y, gradient.z, rotation.x, rotation.y, rotation.z};
    float weight;
    if (residual != Residual::Geometry) {
        const float scaled = r / threshold;
        const float inverse = 1.0F / (1.0F + scaled * scaled);
        weight = reliability * inverse * inverse;
        terms[Cost] += 0.5F * r * r * inverse * reliability;
    } else {
        const float absR = fabsf(r);
        weight = absR > threshold ? threshold / absR : 1.0F;
        terms[Cost] += weight == 1.0F ? 0.5F * r * r : threshold * (absR - 0.5F * threshold);
    }
    int k = 0;
    for (int a = 0; a < 6; ++a) {
        const float wa = weight * j[a];
        for (int b = a; b < 6; ++b) {
            terms[k++] += wa * j[b];
        }
        terms[Gradient + a] += wa * r;
        if (residual == Residual::Luminance) {
            terms[ExposureCross + a] -= wa;
            terms[GainCross + a] += wa * gainJacobian;
        }
    }
    if (residual == Residual::Luminance) {
        terms[ExposureGradient] -= weight * r;
        terms[ExposureHessian] += weight;
        terms[GainGradient] += weight * r * gainJacobian;
        terms[GainHessian] += weight * gainJacobian * gainJacobian;
        terms[ExposureGain] -= weight * gainJacobian;
        terms[PhotoCount] += 1.0;
    }
}

__global__ void evaluateKernel(FrameView source, FrameView target, NearestGrid grid,
                               Evaluation input, double* output)
{
    double terms[MetricCount]{};
    const int slots = min(source.count, kMaxSampleSlots);
    const auto center = make_float3(input.center[0], input.center[1], input.center[2]);
    for (int i = blockIdx.x * kThreads + threadIdx.x; i < slots; i += kBlocks * kThreads) {
        const int index = sampleIndex(i, slots, source.count);
        float3 point;
        if (!readPoint(source, index, point)) {
            continue;
        }
        terms[SourceCount] += 1.0;
        const auto p = transform(input.pose, point);
        float luma = 0.0F;
        const bool photo = input.photoScale > 0.0F && readLuma(source, index, luma);
        const auto centered = p - center;
        const auto n = source.normals
            ? rotate(input.pose, read3(source.normals, source.normalStride, index)) : float3{};
        Match m;
        bool matched = false;
        if (input.useVolume) {
            if (volumeMatch(input.volume, p, photo, m) && fabsf(m.distance) <= input.maxDistance) {
                const float n2 = dot(n, n);
                const float agreement = dot(n, m.gradient);
                matched = n2 <= 0.001F || agreement * agreement >= 0.30F * n2 * dot(m.gradient, m.gradient);
            }
        } else if (input.useNearestGrid) {
            matched = gridMatch(target, grid, p, n, input.maxDistance, m);
        } else {
            matched = projectiveMatch(target, p, n, input.maxDistance, photo, m);
        }
        if (matched) {
            accumulate(terms, centered, m.gradient, m.distance, 0.15F, Residual::Geometry);
            terms[GeometrySquared] += m.distance * m.distance;
            terms[GeometryCount] += 1.0;
            if (m.photo && fabsf(m.distance) < 0.35F) {
                const float reliability = photoReliability(input, p, m, luma);
                if (reliability < 0.01F) {
                    continue;
                }
                const float gainJacobian = (m.luma - 0.5F) * input.photoScale;
                const float r = (m.luma - luma) * input.photoScale - input.exposure +
                    input.gain * gainJacobian;
                accumulate(terms, centered, m.lumaGradient * ((1.0F + input.gain) * input.photoScale),
                           r, 0.035F * input.photoScale, Residual::Luminance, gainJacobian,
                           reliability);
            }
        }
    }
    reduceBlock(terms, output);
}

struct DeviceFrame {
    FrameView view{};
    void* xyz = nullptr;
    void* normals = nullptr;
    void* validity = nullptr;
    void* colors = nullptr;
    std::size_t xyzBytes = 0, normalBytes = 0, validityBytes = 0, colorBytes = 0;

    ~DeviceFrame()
    {
        if (xyz) cudaFree(xyz);
        if (normals) cudaFree(normals);
        if (validity) cudaFree(validity);
        if (colors) cudaFree(colors);
    }
};

bool ensureBuffer(void*& to, std::size_t& capacity, std::size_t bytes) noexcept
{
    if (capacity < bytes) {
        if (to) cudaFree(to);
        to = nullptr;
        capacity = 0;
        if (cudaMalloc(&to, bytes) != cudaSuccess) {
            return false;
        }
        capacity = bytes;
    }
    return true;
}

bool uploadBuffer(void*& to, std::size_t& capacity, const void* from, std::size_t bytes,
                  cudaStream_t stream) noexcept
{
    return !from || (ensureBuffer(to, capacity, bytes) &&
        cudaMemcpyAsync(to, from, bytes, cudaMemcpyHostToDevice, stream) == cudaSuccess);
}

} // namespace

struct Workspace {
    int device = -1;
    cudaStream_t stream = nullptr;
    double* result = nullptr;
    double* host = nullptr;
    DeviceFrame source;
    DeviceFrame target;
    NearestGrid grid{};
    void* offsets = nullptr;
    std::size_t offsetBytes = 0;
};

Workspace* createWorkspace(int device) noexcept
{
    if (cudaSetDevice(device) != cudaSuccess) {
        return nullptr;
    }
    auto* w = new (std::nothrow) Workspace;
    if (!w) {
        return nullptr;
    }
    w->device = device;
    constexpr auto bytes = kBlocks * MetricCount * sizeof(double);
    if (cudaStreamCreateWithFlags(&w->stream, cudaStreamNonBlocking) != cudaSuccess ||
        cudaMalloc(&w->result, bytes) != cudaSuccess ||
        cudaMallocHost(&w->host, bytes) != cudaSuccess) {
        destroyWorkspace(w);
        return nullptr;
    }
    return w;
}

void destroyWorkspace(Workspace* w) noexcept
{
    if (w) {
        cudaSetDevice(w->device);
        if (w->stream) cudaStreamDestroy(w->stream);
        if (w->host) cudaFreeHost(w->host);
        if (w->result) cudaFree(w->result);
        if (w->offsets) cudaFree(w->offsets);
        delete w;
    }
}

bool uploadGrid(Workspace* w, const NearestGrid& grid, int offsetCount) noexcept
{
    if (cudaSetDevice(w->device) != cudaSuccess) return false;
    const bool copied = uploadBuffer(w->offsets, w->offsetBytes, grid.offsets,
        static_cast<std::size_t>(offsetCount) * sizeof(int), w->stream);
    // Host grid and sorted samples may be released immediately after this call.
    if (cudaStreamSynchronize(w->stream) != cudaSuccess || !copied) return false;
    w->grid = grid;
    w->grid.offsets = static_cast<const int*>(w->offsets);
    return true;
}

bool upload(Workspace* w, const FrameView& frame, bool target) noexcept
{
    if (cudaSetDevice(w->device) != cudaSuccess) {
        return false;
    }
    auto& d = target ? w->target : w->source;
    const auto count = static_cast<std::size_t>(frame.count);
    const bool ok =
        uploadBuffer(d.xyz, d.xyzBytes, frame.xyz, count * frame.xyzStride * sizeof(float), w->stream) &&
        uploadBuffer(d.normals, d.normalBytes, frame.normals, count * frame.normalStride * sizeof(float), w->stream) &&
        uploadBuffer(d.validity, d.validityBytes, frame.validity, count, w->stream) &&
        uploadBuffer(d.colors, d.colorBytes, frame.colors, count * 3U, w->stream);
    if (!ok) {
        cudaStreamSynchronize(w->stream);
        return false;
    }
    d.view = frame;
    d.view.xyz = static_cast<const float*>(d.xyz);
    d.view.normals = frame.normals ? static_cast<const float*>(d.normals) : nullptr;
    d.view.validity = frame.validity ? static_cast<const unsigned char*>(d.validity) : nullptr;
    d.view.colors = frame.colors ? static_cast<const unsigned char*>(d.colors) : nullptr;
    return true;
}

bool copyBlocks(Workspace* w, double* result, std::size_t length) noexcept
{
    const auto bytes = length * sizeof(double);
    if (cudaMemcpyAsync(w->host, w->result, bytes, cudaMemcpyDeviceToHost, w->stream) != cudaSuccess ||
        cudaStreamSynchronize(w->stream) != cudaSuccess) {
        return false;
    }
    for (std::size_t i = 0; i < length; ++i) {
        result[i] = w->host[i];
    }
    return true;
}

bool centroid(Workspace* w, double* blockResults) noexcept
{
    centroidKernel<<<kBlocks, kThreads, 0, w->stream>>>(w->source.view, w->result);
    return cudaGetLastError() == cudaSuccess && copyBlocks(w, blockResults, kBlocks * 4U);
}

bool evaluate(Workspace* w, const Evaluation& input, double* blockResults) noexcept
{
    evaluateKernel<<<kBlocks, kThreads, 0, w->stream>>>(w->source.view, w->target.view, w->grid,
                                                        input, w->result);
    return cudaGetLastError() == cudaSuccess && copyBlocks(w, blockResults, kBlocks * MetricCount);
}

} // namespace aidite::slam::tracking_v3::cuda_colored_detail
