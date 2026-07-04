#include "TrackingV3/Backend/CudaDeviceFrameCache.h"

#include "TrackingV3/Surface/SurfaceTensor.h"

#ifdef AIDITE_SLAM_TRACKING_V3_ENABLE_CUDA
#include <cuda_runtime.h>
#endif

#include <chrono>

namespace aidite::slam::tracking_v3 {

namespace {

std::size_t tensorBytesOrZero(const SurfaceTensor* tensor) noexcept
{
    return tensor != nullptr ? tensor->byteSize() : 0U;
}

#ifdef AIDITE_SLAM_TRACKING_V3_ENABLE_CUDA
TrackingStatusCode uploadTensor(const SurfaceTensor* tensor, void** devicePtr, std::size_t& byteCount) noexcept
{
    if (tensor == nullptr || tensor->data() == nullptr || tensor->byteSize() == 0U) {
        return TrackingStatusCode::Ok;
    }
    byteCount = tensor->byteSize();
    if (cudaMalloc(devicePtr, byteCount) != cudaSuccess) {
        *devicePtr = nullptr;
        byteCount = 0U;
        return TrackingStatusCode::DeviceMemory;
    }
    if (cudaMemcpy(*devicePtr, tensor->data(), byteCount, cudaMemcpyHostToDevice) != cudaSuccess) {
        cudaFree(*devicePtr);
        *devicePtr = nullptr;
        byteCount = 0U;
        return TrackingStatusCode::DeviceUnavailable;
    }
    return TrackingStatusCode::Ok;
}
#endif

} // namespace

CudaDeviceFrameCache::CudaDeviceFrameCache() = default;

CudaDeviceFrameCache::~CudaDeviceFrameCache()
{
    for (auto& item : frames_) {
        (void)releaseCachedFrame(item.second);
    }
}

TrackingResult<DeviceFrameCacheResult> CudaDeviceFrameCache::ensureDeviceFrame(
    const DeviceFrameCacheRequest& request)
{
    ++stats_.ensureCalls;

    DeviceFrameCacheResult result;
    if (request.frame != nullptr) {
        result.frameId = request.frame->frameId();
    }

#ifndef AIDITE_SLAM_TRACKING_V3_ENABLE_CUDA
    ++stats_.failureCount;
    auto failure = TrackingResult<DeviceFrameCacheResult>::failure(
        TrackingStatusCode::DeviceUnavailable,
        "CudaDeviceFrameCache",
        "Tracking V3 was built without CUDA support");
    failure.value = result;
    return failure;
#else
    if (request.frame == nullptr) {
        ++stats_.failureCount;
        auto failure = TrackingResult<DeviceFrameCacheResult>::failure(
            TrackingStatusCode::InvalidInput,
            "CudaDeviceFrameCache",
            "missing frame");
        failure.value = result;
        return failure;
    }

    if (request.context.preferredBackend != ComputeBackendKind::Cuda &&
        request.context.requestedResidency != FrameResidency::DevicePreferred &&
        request.context.requestedResidency != FrameResidency::DeviceRequired) {
        ++stats_.failureCount;
        auto failure = TrackingResult<DeviceFrameCacheResult>::failure(
            TrackingStatusCode::InvalidInput,
            "CudaDeviceFrameCache",
            "request did not ask for CUDA/device residency");
        failure.value = result;
        return failure;
    }

    auto cached = frames_.find(request.frame->frameId());
    if (cached != frames_.end()) {
        ++stats_.cacheHitCount;
        result.status = TrackingStatusCode::Ok;
        result.frame = request.frame;
        result.cacheHit = true;
        return TrackingResult<DeviceFrameCacheResult>::success(result);
    }

    const auto positions = request.frame->storage().tensor(SurfaceAttributeKey::Positions);
    if (!positions || positions.value == nullptr || positions.value->data() == nullptr) {
        ++stats_.failureCount;
        auto failure = TrackingResult<DeviceFrameCacheResult>::failure(
            TrackingStatusCode::InvalidInput,
            "CudaDeviceFrameCache",
            "frame has no host positions tensor");
        failure.value = result;
        return failure;
    }

    const SurfaceTensor* normals = nullptr;
    const auto normalsResult = request.frame->storage().tensor(SurfaceAttributeKey::Normals);
    if (normalsResult) {
        normals = normalsResult.value;
    }
    const SurfaceTensor* validity = nullptr;
    const auto validityResult = request.frame->storage().tensor(SurfaceAttributeKey::Validity);
    if (validityResult) {
        validity = validityResult.value;
    }

    CachedFrame frame;
    frame.frameId = request.frame->frameId();

    const auto uploadStart = std::chrono::steady_clock::now();
    TrackingStatusCode status = uploadTensor(positions.value, &frame.positions, frame.positionBytes);
    if (isOk(status)) {
        status = uploadTensor(normals, &frame.normals, frame.normalBytes);
    }
    if (isOk(status)) {
        status = uploadTensor(validity, &frame.validity, frame.validityBytes);
    }
    stats_.uploadSeconds += std::chrono::duration<double>(
                                std::chrono::steady_clock::now() - uploadStart)
                                .count();

    if (!isOk(status)) {
        (void)releaseCachedFrame(frame);
        ++stats_.failureCount;
        auto failure = TrackingResult<DeviceFrameCacheResult>::failure(
            status,
            "CudaDeviceFrameCache",
            "failed to upload frame tensors");
        failure.value = result;
        return failure;
    }

    stats_.uploadedBytes += frame.positionBytes + frame.normalBytes + frame.validityBytes;
    ++stats_.uploadCount;
    frames_.emplace(frame.frameId, frame);

    result.status = TrackingStatusCode::Ok;
    result.frame = request.frame;
    result.cacheHit = false;
    return TrackingResult<DeviceFrameCacheResult>::success(result);
#endif
}

TrackingStatusCode CudaDeviceFrameCache::releaseFrame(int frameId)
{
    auto item = frames_.find(frameId);
    if (item == frames_.end()) {
        return TrackingStatusCode::Ok;
    }
    const TrackingStatusCode status = releaseCachedFrame(item->second);
    frames_.erase(item);
    return status;
}

TrackingStatusCode CudaDeviceFrameCache::releaseCachedFrame(CachedFrame& frame) noexcept
{
#ifdef AIDITE_SLAM_TRACKING_V3_ENABLE_CUDA
    if (frame.positions != nullptr) {
        cudaFree(frame.positions);
    }
    if (frame.normals != nullptr) {
        cudaFree(frame.normals);
    }
    if (frame.validity != nullptr) {
        cudaFree(frame.validity);
    }
#endif
    frame.positions = nullptr;
    frame.normals = nullptr;
    frame.validity = nullptr;
    frame.positionBytes = 0U;
    frame.normalBytes = 0U;
    frame.validityBytes = 0U;
    return TrackingStatusCode::Ok;
}

} // namespace aidite::slam::tracking_v3
