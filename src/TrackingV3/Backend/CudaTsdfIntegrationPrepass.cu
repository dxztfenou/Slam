#include "TrackingV3/Backend/CudaTsdfIntegrationPrepass.h"

#ifdef AIDITE_SLAM_TRACKING_V3_ENABLE_CUDA

#include <cuda_runtime.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>

namespace aidite::slam::tracking_v3 {

namespace {

struct TsdfIntegrationPrepassBuffers {
    float* positions = nullptr;
    float* normals = nullptr;
    float* weights = nullptr;
    float* colors = nullptr;
    unsigned char* boundaryFlags = nullptr;
    float* frameToMap = nullptr;
    float* treeShift = nullptr;
    CudaTsdfIntegrationCandidate* candidates = nullptr;
    CudaTsdfIntegrationContribution* contributions = nullptr;
    int* candidateCount = nullptr;
    std::size_t positionsBytes = 0U;
    std::size_t normalsBytes = 0U;
    std::size_t weightsBytes = 0U;
    std::size_t colorsBytes = 0U;
    std::size_t boundaryFlagsBytes = 0U;
    std::size_t frameToMapBytes = 0U;
    std::size_t treeShiftBytes = 0U;
    std::size_t candidatesBytes = 0U;
    std::size_t contributionsBytes = 0U;

    ~TsdfIntegrationPrepassBuffers()
    {
        release();
    }

    TsdfIntegrationPrepassBuffers() = default;
    TsdfIntegrationPrepassBuffers(const TsdfIntegrationPrepassBuffers&) = delete;
    TsdfIntegrationPrepassBuffers& operator=(const TsdfIntegrationPrepassBuffers&) = delete;

    void release() noexcept
    {
        if (positions != nullptr) cudaFree(positions);
        if (normals != nullptr) cudaFree(normals);
        if (weights != nullptr) cudaFree(weights);
        if (colors != nullptr) cudaFree(colors);
        if (boundaryFlags != nullptr) cudaFree(boundaryFlags);
        if (frameToMap != nullptr) cudaFree(frameToMap);
        if (treeShift != nullptr) cudaFree(treeShift);
        if (candidates != nullptr) cudaFree(candidates);
        if (contributions != nullptr) cudaFree(contributions);
        if (candidateCount != nullptr) cudaFree(candidateCount);
        positions = nullptr;
        normals = nullptr;
        weights = nullptr;
        colors = nullptr;
        boundaryFlags = nullptr;
        frameToMap = nullptr;
        treeShift = nullptr;
        candidates = nullptr;
        contributions = nullptr;
        candidateCount = nullptr;
        positionsBytes = 0U;
        normalsBytes = 0U;
        weightsBytes = 0U;
        colorsBytes = 0U;
        boundaryFlagsBytes = 0U;
        frameToMapBytes = 0U;
        treeShiftBytes = 0U;
        candidatesBytes = 0U;
        contributionsBytes = 0U;
    }

    bool ensureBuffer(void** ptr,
                      std::size_t& capacityBytes,
                      std::size_t requiredBytes) noexcept
    {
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
    }

    bool ensure(std::size_t pointFloat3Bytes,
                std::size_t pointFloatBytes,
                std::size_t candidateBytes,
                std::size_t colorBytes = 0U,
                std::size_t boundaryBytes = 0U,
                std::size_t contributionBytes = 0U) noexcept
    {
        if (!ensureBuffer(reinterpret_cast<void**>(&positions),
                          positionsBytes,
                          pointFloat3Bytes) ||
            !ensureBuffer(reinterpret_cast<void**>(&normals),
                          normalsBytes,
                          pointFloat3Bytes) ||
            !ensureBuffer(reinterpret_cast<void**>(&weights),
                          weightsBytes,
                          pointFloatBytes) ||
            !ensureBuffer(reinterpret_cast<void**>(&colors),
                          colorsBytes,
                          colorBytes) ||
            !ensureBuffer(reinterpret_cast<void**>(&boundaryFlags),
                          boundaryFlagsBytes,
                          boundaryBytes) ||
            !ensureBuffer(reinterpret_cast<void**>(&frameToMap),
                          frameToMapBytes,
                          16U * sizeof(float)) ||
            !ensureBuffer(reinterpret_cast<void**>(&treeShift),
                          treeShiftBytes,
                          3U * sizeof(float)) ||
            !ensureBuffer(reinterpret_cast<void**>(&candidates),
                          candidatesBytes,
                          candidateBytes) ||
            !ensureBuffer(reinterpret_cast<void**>(&contributions),
                          contributionsBytes,
                          contributionBytes)) {
            release();
            return false;
        }
        if (candidateCount == nullptr &&
            cudaMalloc(&candidateCount, sizeof(int)) != cudaSuccess) {
            release();
            return false;
        }
        return true;
    }
};

__device__ bool finite3(float x, float y, float z) noexcept
{
    return isfinite(x) && isfinite(y) && isfinite(z);
}

__device__ float clampUnit(float value) noexcept
{
    return fminf(fmaxf(value, 0.0F), 1.0F);
}

__device__ void rgbToHsv(float r, float g, float b, float& h, float& s, float& v) noexcept
{
    const float maxv = fmaxf(r, fmaxf(g, b));
    const float minv = fminf(r, fminf(g, b));
    const float delta = maxv - minv;
    v = maxv;
    s = maxv <= 1.0e-6F ? 0.0F : delta / maxv;
    if (delta <= 1.0e-6F) {
        h = 0.0F;
    } else if (maxv == r) {
        h = 60.0F * fmodf((g - b) / delta, 6.0F);
    } else if (maxv == g) {
        h = 60.0F * (((b - r) / delta) + 2.0F);
    } else {
        h = 60.0F * (((r - g) / delta) + 4.0F);
    }
    if (h < 0.0F) {
        h += 360.0F;
    }
}

__device__ void hsvToRgb(float h, float s, float v, float& r, float& g, float& b) noexcept
{
    const float c = v * s;
    const float hPrime = h / 60.0F;
    const float x = c * (1.0F - fabsf(fmodf(hPrime, 2.0F) - 1.0F));
    float rp = 0.0F;
    float gp = 0.0F;
    float bp = 0.0F;
    if (0.0F <= hPrime && hPrime < 1.0F) {
        rp = c; gp = x;
    } else if (1.0F <= hPrime && hPrime < 2.0F) {
        rp = x; gp = c;
    } else if (2.0F <= hPrime && hPrime < 3.0F) {
        gp = c; bp = x;
    } else if (3.0F <= hPrime && hPrime < 4.0F) {
        gp = x; bp = c;
    } else if (4.0F <= hPrime && hPrime < 5.0F) {
        rp = x; bp = c;
    } else {
        rp = c; bp = x;
    }
    const float m = v - c;
    r = clampUnit(rp + m);
    g = clampUnit(gp + m);
    b = clampUnit(bp + m);
}

__device__ void prepareColorSampleDevice(float r,
                                         float g,
                                         float b,
                                         float normalZ,
                                         float& outR,
                                         float& outG,
                                         float& outB) noexcept
{
    float h = 0.0F;
    float s = 0.0F;
    float v = 0.0F;
    rgbToHsv(r, g, b, h, s, v);

    const float cosine = clampUnit(-normalZ);
    constexpr float amplitude = 0.45F;
    const float gcor1 = (1.0F - amplitude) + amplitude * cosine;
    constexpr float gcor2 = 0.65F;
    v = powf(fmaxf(v, 0.0F), gcor1 * gcor2);
    if (v > 0.85F) {
        const float tone =
            (v * (2.51F * v + 0.03F)) /
            (v * (2.43F * v + 0.59F) + 0.14F);
        v = v + (tone - v) * 0.6F;
    }
    v = clampUnit(v);
    hsvToRgb(h, s, v, outR, outG, outB);
}

__global__ void tsdfIntegrationPrepassKernel(
    const float* positions,
    const float* normals,
    const float* weights,
    std::size_t pointCount,
    std::size_t positionStrideFloats,
    std::size_t normalStrideFloats,
    const float* frameToMap,
    const float* treeShift,
    float pointDisMm,
    int volumeLimit,
    CudaTsdfIntegrationCandidate* candidates,
    int* candidateCount)
{
    const std::size_t pointId =
        static_cast<std::size_t>(blockIdx.x) * blockDim.x + threadIdx.x;
    if (pointId >= pointCount) {
        return;
    }

    const std::size_t positionBase = pointId * positionStrideFloats;
    const std::size_t normalBase = pointId * normalStrideFloats;
    const float px = positions[positionBase];
    const float py = positions[positionBase + 1U];
    const float pz = positions[positionBase + 2U];
    const float nx = normals[normalBase];
    const float ny = normals[normalBase + 1U];
    const float nz = normals[normalBase + 2U];
    if (!finite3(px, py, pz) ||
        !finite3(nx, ny, nz) ||
        fabsf(pz) < 1.0e-6F ||
        fabsf(nz) < 1.0e-6F ||
        weights[pointId] < 1.0e-6F) {
        return;
    }

    const float mx = frameToMap[0] * px +
                     frameToMap[1] * py +
                     frameToMap[2] * pz +
                     frameToMap[3] -
                     treeShift[0];
    const float my = frameToMap[4] * px +
                     frameToMap[5] * py +
                     frameToMap[6] * pz +
                     frameToMap[7] -
                     treeShift[1];
    const float mz = frameToMap[8] * px +
                     frameToMap[9] * py +
                     frameToMap[10] * pz +
                     frameToMap[11] -
                     treeShift[2];
    if (!finite3(mx, my, mz)) {
        return;
    }

    const int vx = static_cast<int>(mx / pointDisMm);
    const int vy = static_cast<int>(my / pointDisMm);
    const int vz = static_cast<int>(mz / pointDisMm);
    if (vx <= 2 || vx >= volumeLimit ||
        vy <= 2 || vy >= volumeLimit ||
        vz <= 2 || vz >= volumeLimit) {
        return;
    }

    const int ordinal = atomicAdd(candidateCount, 1);
    candidates[ordinal].pointId = static_cast<int>(pointId);
    candidates[ordinal].volumeId[0] = vx;
    candidates[ordinal].volumeId[1] = vy;
    candidates[ordinal].volumeId[2] = vz;
}

__global__ void tsdfIntegrationContributionKernel(
    const float* positions,
    const float* normals,
    const float* weights,
    const float* colors,
    const unsigned char* boundaryFlags,
    std::size_t pointCount,
    std::size_t positionStrideFloats,
    std::size_t normalStrideFloats,
    std::size_t colorStrideFloats,
    const float* frameToMap,
    const float* treeShift,
    float pointDisMm,
    int volumeLimit,
    CudaTsdfIntegrationContribution* contributions,
    int* contributionCount)
{
    const std::size_t pointId =
        static_cast<std::size_t>(blockIdx.x) * blockDim.x + threadIdx.x;
    if (pointId >= pointCount) {
        return;
    }

    const std::size_t positionBase = pointId * positionStrideFloats;
    const std::size_t normalBase = pointId * normalStrideFloats;
    const std::size_t colorBase = pointId * colorStrideFloats;
    const float px = positions[positionBase];
    const float py = positions[positionBase + 1U];
    const float pz = positions[positionBase + 2U];
    const float nx = normals[normalBase];
    const float ny = normals[normalBase + 1U];
    const float nz = normals[normalBase + 2U];
    const float reliability = weights[pointId];
    if (!finite3(px, py, pz) ||
        !finite3(nx, ny, nz) ||
        fabsf(pz) < 1.0e-6F ||
        fabsf(nz) < 1.0e-6F ||
        reliability < 1.0e-6F) {
        return;
    }

    const float mx = frameToMap[0] * px +
                     frameToMap[1] * py +
                     frameToMap[2] * pz +
                     frameToMap[3] -
                     treeShift[0];
    const float my = frameToMap[4] * px +
                     frameToMap[5] * py +
                     frameToMap[6] * pz +
                     frameToMap[7] -
                     treeShift[1];
    const float mz = frameToMap[8] * px +
                     frameToMap[9] * py +
                     frameToMap[10] * pz +
                     frameToMap[11] -
                     treeShift[2];
    if (!finite3(mx, my, mz)) {
        return;
    }

    const int vx = static_cast<int>(mx / pointDisMm);
    const int vy = static_cast<int>(my / pointDisMm);
    const int vz = static_cast<int>(mz / pointDisMm);
    if (vx <= 2 || vx >= volumeLimit ||
        vy <= 2 || vy >= volumeLimit ||
        vz <= 2 || vz >= volumeLimit) {
        return;
    }

    const float gnx = frameToMap[0] * nx +
                      frameToMap[1] * ny +
                      frameToMap[2] * nz;
    const float gny = frameToMap[4] * nx +
                      frameToMap[5] * ny +
                      frameToMap[6] * nz;
    const float gnz = frameToMap[8] * nx +
                      frameToMap[9] * ny +
                      frameToMap[10] * nz;
    if (!finite3(gnx, gny, gnz)) {
        return;
    }

    const float cx = (static_cast<float>(vx) + 0.5F) * pointDisMm;
    const float cy = (static_cast<float>(vy) + 0.5F) * pointDisMm;
    const float cz = (static_cast<float>(vz) + 0.5F) * pointDisMm;
    const float baseTsdf =
        (cx - mx) * gnx +
        (cy - my) * gny +
        (cz - mz) * gnz;

    const float normalNorm = sqrtf(nx * nx + ny * ny + nz * nz);
    const float normalizedNz =
        normalNorm > 1.0e-6F ? nz / normalNorm : nz;
    float preparedR = 0.0F;
    float preparedG = 0.0F;
    float preparedB = 0.0F;
    prepareColorSampleDevice(colors[colorBase],
                             colors[colorBase + 1U],
                             colors[colorBase + 2U],
                             normalizedNz,
                             preparedR,
                             preparedG,
                             preparedB);
    const float boundaryWeight =
        (boundaryFlags != nullptr && boundaryFlags[pointId] != 0U) ? 0.1F : 1.0F;
    const float colorWeight = boundaryWeight * fabsf(nz);

    const int ordinal = atomicAdd(contributionCount, 1);
    CudaTsdfIntegrationContribution& output = contributions[ordinal];
    output.volumeId[0] = vx;
    output.volumeId[1] = vy;
    output.volumeId[2] = vz;
    output.baseTsdfWeighted = baseTsdf * reliability;
    output.normalWeighted[0] = gnx * reliability;
    output.normalWeighted[1] = gny * reliability;
    output.normalWeighted[2] = gnz * reliability;
    output.weight = reliability;
    output.colorWeighted[0] = preparedR * colorWeight;
    output.colorWeighted[1] = preparedG * colorWeight;
    output.colorWeighted[2] = preparedB * colorWeight;
    output.colorWeight = colorWeight;
    output.sampleCount = 1;
}

} // namespace

CudaTsdfIntegrationPrepassResult computeTsdfIntegrationPrepassCuda(
    const CudaTsdfIntegrationPrepassInput& input,
    std::vector<CudaTsdfIntegrationCandidate>& candidates) noexcept
{
    candidates.clear();
    CudaTsdfIntegrationPrepassResult result;
    result.sourcePointCount = static_cast<int>(
        std::min<std::size_t>(input.pointCount,
                              static_cast<std::size_t>(
                                  std::numeric_limits<int>::max())));

    if (input.positions == nullptr ||
        input.normals == nullptr ||
        input.weights == nullptr ||
        input.pointCount == 0U ||
        input.pointCount > static_cast<std::size_t>(
                               std::numeric_limits<int>::max()) ||
        input.positionStrideFloats < 3U ||
        input.normalStrideFloats < 3U ||
        input.pointDisMm <= 0.0F ||
        input.volumeLimit <= 0) {
        result.status = TrackingStatusCode::InvalidInput;
        return result;
    }

    static thread_local TsdfIntegrationPrepassBuffers buffers;
    const std::size_t positionBytes =
        input.pointCount * input.positionStrideFloats * sizeof(float);
    const std::size_t normalBytes =
        input.pointCount * input.normalStrideFloats * sizeof(float);
    const std::size_t pointFloatBytes = input.pointCount * sizeof(float);
    const std::size_t candidateBytes =
        input.pointCount * sizeof(CudaTsdfIntegrationCandidate);
    if (!buffers.ensure(std::max(positionBytes, normalBytes),
                        pointFloatBytes,
                        candidateBytes)) {
        result.status = TrackingStatusCode::HostMemory;
        return result;
    }

    const auto transferStart = std::chrono::steady_clock::now();
    if (cudaMemcpy(buffers.positions,
                   input.positions,
                   positionBytes,
                   cudaMemcpyHostToDevice) != cudaSuccess ||
        cudaMemcpy(buffers.normals,
                   input.normals,
                   normalBytes,
                   cudaMemcpyHostToDevice) != cudaSuccess ||
        cudaMemcpy(buffers.weights,
                   input.weights,
                   pointFloatBytes,
                   cudaMemcpyHostToDevice) != cudaSuccess ||
        cudaMemcpy(buffers.frameToMap,
                   input.frameToMap,
                   16U * sizeof(float),
                   cudaMemcpyHostToDevice) != cudaSuccess ||
        cudaMemcpy(buffers.treeShift,
                   input.treeShift,
                   3U * sizeof(float),
                   cudaMemcpyHostToDevice) != cudaSuccess ||
        cudaMemset(buffers.candidateCount, 0, sizeof(int)) != cudaSuccess) {
        result.status = TrackingStatusCode::DeviceUnavailable;
        return result;
    }
    result.transferSeconds += std::chrono::duration<double>(
        std::chrono::steady_clock::now() - transferStart).count();

    const int blockSize = 256;
    const int gridSize = static_cast<int>(
        (input.pointCount + static_cast<std::size_t>(blockSize) - 1U) /
        static_cast<std::size_t>(blockSize));
    const auto kernelStart = std::chrono::steady_clock::now();
    tsdfIntegrationPrepassKernel<<<gridSize, blockSize>>>(
        buffers.positions,
        buffers.normals,
        buffers.weights,
        input.pointCount,
        input.positionStrideFloats,
        input.normalStrideFloats,
        buffers.frameToMap,
        buffers.treeShift,
        input.pointDisMm,
        input.volumeLimit,
        buffers.candidates,
        buffers.candidateCount);
    const cudaError_t kernelStatus = cudaGetLastError();
    const cudaError_t syncStatus = cudaDeviceSynchronize();
    result.kernelSeconds += std::chrono::duration<double>(
        std::chrono::steady_clock::now() - kernelStart).count();
    if (kernelStatus != cudaSuccess || syncStatus != cudaSuccess) {
        result.status = TrackingStatusCode::DeviceUnavailable;
        return result;
    }

    int candidateCount = 0;
    const auto readbackStart = std::chrono::steady_clock::now();
    if (cudaMemcpy(&candidateCount,
                   buffers.candidateCount,
                   sizeof(int),
                   cudaMemcpyDeviceToHost) != cudaSuccess) {
        result.status = TrackingStatusCode::DeviceUnavailable;
        return result;
    }
    if (candidateCount < 0 ||
        candidateCount > static_cast<int>(input.pointCount)) {
        result.status = TrackingStatusCode::ComputeFailed;
        return result;
    }
    candidates.resize(static_cast<std::size_t>(candidateCount));
    const std::size_t compactBytes =
        static_cast<std::size_t>(candidateCount) *
        sizeof(CudaTsdfIntegrationCandidate);
    if (compactBytes > 0U &&
        cudaMemcpy(candidates.data(),
                   buffers.candidates,
                   compactBytes,
                   cudaMemcpyDeviceToHost) != cudaSuccess) {
        candidates.clear();
        result.status = TrackingStatusCode::DeviceUnavailable;
        return result;
    }
    result.transferSeconds += std::chrono::duration<double>(
        std::chrono::steady_clock::now() - readbackStart).count();

    result.candidateCount = candidateCount;
    result.status = TrackingStatusCode::Ok;
    return result;
}

CudaTsdfIntegrationPrepassResult computeTsdfIntegrationContributionsCuda(
    const CudaTsdfIntegrationContributionInput& input,
    std::vector<CudaTsdfIntegrationContribution>& contributions) noexcept
{
    contributions.clear();
    CudaTsdfIntegrationPrepassResult result;
    result.sourcePointCount = static_cast<int>(
        std::min<std::size_t>(input.pointCount,
                              static_cast<std::size_t>(
                                  std::numeric_limits<int>::max())));

    if (input.positions == nullptr ||
        input.normals == nullptr ||
        input.weights == nullptr ||
        input.colors == nullptr ||
        input.pointCount == 0U ||
        input.pointCount > static_cast<std::size_t>(
                               std::numeric_limits<int>::max()) ||
        input.positionStrideFloats < 3U ||
        input.normalStrideFloats < 3U ||
        input.colorStrideFloats < 3U ||
        input.pointDisMm <= 0.0F ||
        input.volumeLimit <= 0) {
        result.status = TrackingStatusCode::InvalidInput;
        return result;
    }

    static thread_local TsdfIntegrationPrepassBuffers buffers;
    const std::size_t positionBytes =
        input.pointCount * input.positionStrideFloats * sizeof(float);
    const std::size_t normalBytes =
        input.pointCount * input.normalStrideFloats * sizeof(float);
    const std::size_t colorBytes =
        input.pointCount * input.colorStrideFloats * sizeof(float);
    const std::size_t pointFloatBytes = input.pointCount * sizeof(float);
    const std::size_t boundaryBytes =
        input.boundaryFlags != nullptr ? input.pointCount * sizeof(unsigned char) : 0U;
    const std::size_t contributionBytes =
        input.pointCount * sizeof(CudaTsdfIntegrationContribution);
    if (!buffers.ensure(std::max(positionBytes, normalBytes),
                        pointFloatBytes,
                        0U,
                        colorBytes,
                        boundaryBytes,
                        contributionBytes)) {
        result.status = TrackingStatusCode::HostMemory;
        return result;
    }

    const auto transferStart = std::chrono::steady_clock::now();
    if (cudaMemcpy(buffers.positions,
                   input.positions,
                   positionBytes,
                   cudaMemcpyHostToDevice) != cudaSuccess ||
        cudaMemcpy(buffers.normals,
                   input.normals,
                   normalBytes,
                   cudaMemcpyHostToDevice) != cudaSuccess ||
        cudaMemcpy(buffers.weights,
                   input.weights,
                   pointFloatBytes,
                   cudaMemcpyHostToDevice) != cudaSuccess ||
        cudaMemcpy(buffers.colors,
                   input.colors,
                   colorBytes,
                   cudaMemcpyHostToDevice) != cudaSuccess ||
        cudaMemcpy(buffers.frameToMap,
                   input.frameToMap,
                   16U * sizeof(float),
                   cudaMemcpyHostToDevice) != cudaSuccess ||
        cudaMemcpy(buffers.treeShift,
                   input.treeShift,
                   3U * sizeof(float),
                   cudaMemcpyHostToDevice) != cudaSuccess ||
        cudaMemset(buffers.candidateCount, 0, sizeof(int)) != cudaSuccess) {
        result.status = TrackingStatusCode::DeviceUnavailable;
        return result;
    }
    if (input.boundaryFlags != nullptr &&
        cudaMemcpy(buffers.boundaryFlags,
                   input.boundaryFlags,
                   boundaryBytes,
                   cudaMemcpyHostToDevice) != cudaSuccess) {
        result.status = TrackingStatusCode::DeviceUnavailable;
        return result;
    }
    result.transferSeconds += std::chrono::duration<double>(
        std::chrono::steady_clock::now() - transferStart).count();

    const int blockSize = 256;
    const int gridSize = static_cast<int>(
        (input.pointCount + static_cast<std::size_t>(blockSize) - 1U) /
        static_cast<std::size_t>(blockSize));
    const auto kernelStart = std::chrono::steady_clock::now();
    tsdfIntegrationContributionKernel<<<gridSize, blockSize>>>(
        buffers.positions,
        buffers.normals,
        buffers.weights,
        buffers.colors,
        input.boundaryFlags != nullptr ? buffers.boundaryFlags : nullptr,
        input.pointCount,
        input.positionStrideFloats,
        input.normalStrideFloats,
        input.colorStrideFloats,
        buffers.frameToMap,
        buffers.treeShift,
        input.pointDisMm,
        input.volumeLimit,
        buffers.contributions,
        buffers.candidateCount);
    const cudaError_t kernelStatus = cudaGetLastError();
    const cudaError_t syncStatus = cudaDeviceSynchronize();
    result.kernelSeconds += std::chrono::duration<double>(
        std::chrono::steady_clock::now() - kernelStart).count();
    if (kernelStatus != cudaSuccess || syncStatus != cudaSuccess) {
        result.status = TrackingStatusCode::DeviceUnavailable;
        return result;
    }

    int contributionCount = 0;
    const auto readbackStart = std::chrono::steady_clock::now();
    if (cudaMemcpy(&contributionCount,
                   buffers.candidateCount,
                   sizeof(int),
                   cudaMemcpyDeviceToHost) != cudaSuccess) {
        result.status = TrackingStatusCode::DeviceUnavailable;
        return result;
    }
    if (contributionCount < 0 ||
        contributionCount > static_cast<int>(input.pointCount)) {
        result.status = TrackingStatusCode::ComputeFailed;
        return result;
    }
    contributions.resize(static_cast<std::size_t>(contributionCount));
    const std::size_t compactBytes =
        static_cast<std::size_t>(contributionCount) *
        sizeof(CudaTsdfIntegrationContribution);
    if (compactBytes > 0U &&
        cudaMemcpy(contributions.data(),
                   buffers.contributions,
                   compactBytes,
                   cudaMemcpyDeviceToHost) != cudaSuccess) {
        contributions.clear();
        result.status = TrackingStatusCode::DeviceUnavailable;
        return result;
    }
    result.transferSeconds += std::chrono::duration<double>(
        std::chrono::steady_clock::now() - readbackStart).count();

    result.candidateCount = contributionCount;
    result.contributionCount = contributionCount;
    result.status = TrackingStatusCode::Ok;
    return result;
}

} // namespace aidite::slam::tracking_v3

#endif
