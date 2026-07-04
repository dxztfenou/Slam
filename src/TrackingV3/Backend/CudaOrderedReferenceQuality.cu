#include "TrackingV3/Backend/CudaOrderedReferenceQuality.h"

#ifdef AIDITE_SLAM_TRACKING_V3_ENABLE_CUDA

#include <cuda_runtime.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>

namespace aidite::slam::tracking_v3 {

namespace {

__device__ bool finite3(float x, float y, float z)
{
    return isfinite(x) && isfinite(y) && isfinite(z);
}

struct QualityDeviceBuffers {
    float* source = nullptr;
    unsigned char* validity = nullptr;
    float* raycast = nullptr;
    float* pose = nullptr;
    int* sampled = nullptr;
    int* matched = nullptr;
    std::size_t sourceBytes = 0U;
    std::size_t validityBytes = 0U;
    std::size_t raycastBytes = 0U;
    bool countersReady = false;

    ~QualityDeviceBuffers()
    {
        release();
    }

    QualityDeviceBuffers(const QualityDeviceBuffers&) = delete;
    QualityDeviceBuffers& operator=(const QualityDeviceBuffers&) = delete;

    QualityDeviceBuffers() = default;

    void release() noexcept
    {
        if (source != nullptr) cudaFree(source);
        if (validity != nullptr) cudaFree(validity);
        if (raycast != nullptr) cudaFree(raycast);
        if (pose != nullptr) cudaFree(pose);
        if (sampled != nullptr) cudaFree(sampled);
        if (matched != nullptr) cudaFree(matched);
        source = nullptr;
        validity = nullptr;
        raycast = nullptr;
        pose = nullptr;
        sampled = nullptr;
        matched = nullptr;
        sourceBytes = 0U;
        validityBytes = 0U;
        raycastBytes = 0U;
        countersReady = false;
    }

    bool ensureFloatBuffer(float*& buffer,
                           std::size_t& capacityBytes,
                           std::size_t requiredBytes) noexcept
    {
        if (requiredBytes == 0U) {
            return true;
        }
        if (buffer != nullptr && capacityBytes >= requiredBytes) {
            return true;
        }
        if (buffer != nullptr) {
            cudaFree(buffer);
            buffer = nullptr;
            capacityBytes = 0U;
        }
        if (cudaMalloc(&buffer, requiredBytes) != cudaSuccess) {
            return false;
        }
        capacityBytes = requiredBytes;
        return true;
    }

    bool ensureValidityBuffer(std::size_t requiredBytes) noexcept
    {
        if (requiredBytes == 0U) {
            return true;
        }
        if (validity != nullptr && validityBytes >= requiredBytes) {
            return true;
        }
        if (validity != nullptr) {
            cudaFree(validity);
            validity = nullptr;
            validityBytes = 0U;
        }
        if (cudaMalloc(&validity, requiredBytes) != cudaSuccess) {
            return false;
        }
        validityBytes = requiredBytes;
        return true;
    }

    bool ensure(std::size_t requiredSourceBytes,
                std::size_t requiredRaycastBytes,
                std::size_t requiredValidityBytes) noexcept
    {
        if (!ensureFloatBuffer(source, sourceBytes, requiredSourceBytes) ||
            !ensureFloatBuffer(raycast, raycastBytes, requiredRaycastBytes) ||
            !ensureValidityBuffer(requiredValidityBytes)) {
            release();
            return false;
        }
        if (pose == nullptr && cudaMalloc(&pose, 16U * sizeof(float)) != cudaSuccess) {
            release();
            return false;
        }
        if (sampled == nullptr && cudaMalloc(&sampled, sizeof(int)) != cudaSuccess) {
            release();
            return false;
        }
        if (matched == nullptr && cudaMalloc(&matched, sizeof(int)) != cudaSuccess) {
            release();
            return false;
        }
        countersReady = true;
        return true;
    }
};

__global__ void orderedReferenceQualityKernel(
    const float* sourcePositions,
    const unsigned char* sourceValidity,
    int sourceChannels,
    int validityChannels,
    const float* raycastPositions,
    int raycastChannels,
    std::size_t comparablePointCount,
    std::size_t stride,
    bool packedSamples,
    float maxDistanceSquared,
    const float* predictedPose,
    int* sampledCount,
    int* matchedCount)
{
    const std::size_t sampleOrdinal =
        static_cast<std::size_t>(blockIdx.x) * blockDim.x + threadIdx.x;
    const std::size_t pointIndex = packedSamples ? sampleOrdinal : sampleOrdinal * stride;
    const std::size_t sampleIndex = packedSamples ? sampleOrdinal : pointIndex;
    if (sampleIndex >= comparablePointCount || pointIndex >= comparablePointCount) {
        return;
    }

    if (sourceValidity != nullptr && validityChannels > 0 &&
        sourceValidity[sampleIndex * static_cast<std::size_t>(validityChannels)] == 0U) {
        return;
    }

    const std::size_t sourceBase = sampleIndex * static_cast<std::size_t>(sourceChannels);
    const float sx = sourcePositions[sourceBase];
    const float sy = sourcePositions[sourceBase + 1U];
    const float sz = sourcePositions[sourceBase + 2U];
    if (!finite3(sx, sy, sz)) {
        return;
    }

    const std::size_t raycastBase = sampleIndex * static_cast<std::size_t>(raycastChannels);
    const float rx = raycastPositions[raycastBase];
    const float ry = raycastPositions[raycastBase + 1U];
    const float rz = raycastPositions[raycastBase + 2U];
    if (!finite3(rx, ry, rz)) {
        return;
    }
    const float raycastNorm = sqrtf(rx * rx + ry * ry + rz * rz);
    if (raycastNorm <= 1.0e-5F) {
        return;
    }

    const float mx = predictedPose[0] * sx + predictedPose[1] * sy +
                     predictedPose[2] * sz + predictedPose[3];
    const float my = predictedPose[4] * sx + predictedPose[5] * sy +
                     predictedPose[6] * sz + predictedPose[7];
    const float mz = predictedPose[8] * sx + predictedPose[9] * sy +
                     predictedPose[10] * sz + predictedPose[11];
    if (!finite3(mx, my, mz)) {
        return;
    }

    atomicAdd(sampledCount, 1);

    const float dx = mx - rx;
    const float dy = my - ry;
    const float dz = mz - rz;
    if (dx * dx + dy * dy + dz * dz <= maxDistanceSquared) {
        atomicAdd(matchedCount, 1);
    }
}

} // namespace

CudaOrderedReferenceQualityResult estimateOrderedReferenceQualityCuda(
    const CudaOrderedReferenceQualityInput& input) noexcept
{
    CudaOrderedReferenceQualityResult result;
    if (input.sourcePositions == nullptr || input.raycastPositions == nullptr ||
        input.sourceChannels < 3 || input.raycastChannels < 3 ||
        input.comparablePointCount == 0U || input.stride == 0U) {
        result.status = TrackingStatusCode::InvalidInput;
        return result;
    }

    const std::size_t sampleCount =
        input.packedSamples
            ? input.comparablePointCount
            : (input.comparablePointCount + input.stride - 1U) / input.stride;
    if (sampleCount == 0U) {
        result.status = TrackingStatusCode::InvalidInput;
        return result;
    }

    const auto transferStart = std::chrono::steady_clock::now();

    const std::size_t uploadedPointCount = input.packedSamples ? sampleCount : input.comparablePointCount;
    const std::size_t sourceBytes =
        uploadedPointCount * static_cast<std::size_t>(input.sourceChannels) * sizeof(float);
    const std::size_t raycastBytes =
        uploadedPointCount * static_cast<std::size_t>(input.raycastChannels) * sizeof(float);
    const std::size_t validityBytes =
        input.sourceValidity != nullptr && input.validityChannels > 0
            ? uploadedPointCount * static_cast<std::size_t>(input.validityChannels) * sizeof(unsigned char)
            : 0U;

    thread_local QualityDeviceBuffers deviceBuffers;

    auto fail = [&](TrackingStatusCode code, bool releaseBuffers) {
        if (releaseBuffers) {
            deviceBuffers.release();
        }
        result.status = code;
        return result;
    };

    if (!deviceBuffers.ensure(sourceBytes, raycastBytes, validityBytes)) {
        return fail(TrackingStatusCode::DeviceMemory, true);
    }

    if (cudaMemcpy(deviceBuffers.source, input.sourcePositions, sourceBytes, cudaMemcpyHostToDevice) != cudaSuccess ||
        cudaMemcpy(deviceBuffers.raycast, input.raycastPositions, raycastBytes, cudaMemcpyHostToDevice) != cudaSuccess ||
        cudaMemcpy(deviceBuffers.pose, input.predictedPose, 16U * sizeof(float), cudaMemcpyHostToDevice) != cudaSuccess ||
        cudaMemset(deviceBuffers.sampled, 0, sizeof(int)) != cudaSuccess ||
        cudaMemset(deviceBuffers.matched, 0, sizeof(int)) != cudaSuccess) {
        return fail(TrackingStatusCode::DeviceUnavailable, true);
    }
    if (validityBytes > 0U &&
        cudaMemcpy(deviceBuffers.validity, input.sourceValidity, validityBytes, cudaMemcpyHostToDevice) != cudaSuccess) {
        return fail(TrackingStatusCode::DeviceUnavailable, true);
    }

    result.transferSeconds += std::chrono::duration<double>(
                                  std::chrono::steady_clock::now() - transferStart)
                                  .count();

    const int threadsPerBlock = 256;
    const int blockCount =
        static_cast<int>((sampleCount + static_cast<std::size_t>(threadsPerBlock) - 1U) /
                         static_cast<std::size_t>(threadsPerBlock));

    const auto kernelStart = std::chrono::steady_clock::now();
    orderedReferenceQualityKernel<<<blockCount, threadsPerBlock>>>(
        deviceBuffers.source,
        validityBytes > 0U ? deviceBuffers.validity : nullptr,
        input.sourceChannels,
        input.validityChannels,
        deviceBuffers.raycast,
        input.raycastChannels,
        input.comparablePointCount,
        input.stride,
        input.packedSamples,
        input.maxDistanceSquared,
        deviceBuffers.pose,
        deviceBuffers.sampled,
        deviceBuffers.matched);
    if (cudaGetLastError() != cudaSuccess || cudaDeviceSynchronize() != cudaSuccess) {
        return fail(TrackingStatusCode::ComputeFailed, true);
    }
    result.kernelSeconds += std::chrono::duration<double>(
                                std::chrono::steady_clock::now() - kernelStart)
                                .count();

    const auto downloadStart = std::chrono::steady_clock::now();
    if (cudaMemcpy(&result.sampledCount, deviceBuffers.sampled, sizeof(int), cudaMemcpyDeviceToHost) != cudaSuccess ||
        cudaMemcpy(&result.matchedCount, deviceBuffers.matched, sizeof(int), cudaMemcpyDeviceToHost) != cudaSuccess) {
        return fail(TrackingStatusCode::DeviceUnavailable, true);
    }
    result.transferSeconds += std::chrono::duration<double>(
                                  std::chrono::steady_clock::now() - downloadStart)
                                  .count();

    result.status = TrackingStatusCode::Ok;
    return result;
}

} // namespace aidite::slam::tracking_v3

#endif
