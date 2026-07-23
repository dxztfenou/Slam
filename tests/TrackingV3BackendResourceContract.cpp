#include "TrackingV3BackendResourceContract.h"

#include "TrackingV3/Backend/CudaDeviceFrameCache.h"
#include "TrackingV3/Backend/CudaOrderedReferenceQuality.h"
#include "TrackingV3/Backend/CudaRuntimeAvailability.h"
#include "TrackingV3/Backend/DeviceFrameCache.h"
#include "TrackingV3/Backend/GpuResourceManager.h"
#include "TrackingV3/FrameIngressStage.h"
#include "TrackingV3/Surface/SurfaceFrame.h"
#include "TrackingV3/Surface/SurfaceTensor.h"

#ifdef NDEBUG
#undef NDEBUG
#endif
#include <cassert>
#include <cstdint>
#include <memory>
#include <vector>

namespace aidite::slam::tracking_v3::tests {
namespace {

SurfaceFrame makeBackendContractSurfaceFrame(int frameId)
{
    auto positions = std::make_shared<std::vector<float>>(
        std::initializer_list<float>{0.0F, 0.0F, 1.0F,
                                     1.0F, 0.0F, 1.0F,
                                     0.0F, 1.0F, 1.0F,
                                     1.0F, 1.0F, 1.0F});

    SurfaceFrameDescriptor descriptor;
    descriptor.frameId = frameId;
    descriptor.timestampNs = static_cast<int64_t>(frameId) * 1000000;
    descriptor.extent.width = 2;
    descriptor.extent.height = 2;
    descriptor.residency = FrameResidency::HostOnly;

    SurfaceFrame frame(descriptor, positions);
    assert(frame.storage().setTensor(SurfaceTensor::external(
               SurfaceAttributeKey::Positions,
               SurfaceScalarType::Float32,
               SurfaceTensorShape::image(2, 2, 3),
               positions->data(),
               FrameResidency::HostOnly)) == TrackingStatusCode::Ok);
    return frame;
}

class ContractRejectingGpuResourceManager final : public GpuResourceManager {
public:
    TrackingResult<GpuResourceHandle> allocate(const GpuResourceRequest& request) override
    {
        GpuResourceHandle handle;
        handle.frameId = request.frameId;
        handle.status = TrackingStatusCode::DeviceUnavailable;
        handle.devicePtr = nullptr;
        handle.bytes = 0;

        auto failure = TrackingResult<GpuResourceHandle>::failure(
            TrackingStatusCode::DeviceUnavailable,
            "ContractRejectingGpuResourceManager",
            "backend-resource contract intentionally has no GPU allocator");
        failure.value = handle;
        return failure;
    }

    TrackingStatusCode release(const GpuResourceHandle& handle) override
    {
        (void)handle;
        return TrackingStatusCode::Ok;
    }
};

class ContractRejectingDeviceFrameCache final : public DeviceFrameCache {
public:
    TrackingResult<DeviceFrameCacheResult> ensureDeviceFrame(
        const DeviceFrameCacheRequest& request) override
    {
        DeviceFrameCacheResult result;
        if (request.frame != nullptr) {
            result.frameId = request.frame->frameId();
        }
        result.status = TrackingStatusCode::DeviceUnavailable;
        result.frame = nullptr;
        result.cacheHit = false;

        auto failure = TrackingResult<DeviceFrameCacheResult>::failure(
            TrackingStatusCode::DeviceUnavailable,
            "ContractRejectingDeviceFrameCache",
            "backend-resource contract intentionally has no device-frame cache");
        failure.value = result;
        return failure;
    }

    TrackingStatusCode releaseFrame(int frameId) override
    {
        (void)frameId;
        return TrackingStatusCode::Ok;
    }
};

} // namespace

void runTrackingV3BackendResourceContract()
{
    GpuResourceRequest gpuResourceRequest;
    gpuResourceRequest.frameId = 31;
    gpuResourceRequest.requestedBytes = 4096;
    gpuResourceRequest.requestedResidency = FrameResidency::DevicePreferred;

    ContractRejectingGpuResourceManager rejectingGpuResourceManager;
    auto gpuResourceResult = rejectingGpuResourceManager.allocate(gpuResourceRequest);
    assert(!gpuResourceResult);
    assert(gpuResourceResult.code == TrackingStatusCode::DeviceUnavailable);
    assert(gpuResourceResult.error.module == "ContractRejectingGpuResourceManager");
    assert(gpuResourceResult.value.frameId == 31);
    assert(gpuResourceResult.value.status == TrackingStatusCode::DeviceUnavailable);
    assert(gpuResourceResult.value.devicePtr == nullptr);

    int cpuToken = 0;
    int sourceToken = 0;
    FrameIngressInput ingressInput;
    ingressInput.frameId = 31;
    ingressInput.timestampNs = 1234567;
    ingressInput.surfaceSource = &cpuToken;
    ingressInput.sourceKind = SurfaceSourceKind::Synthetic;
    ingressInput.width = 320;
    ingressInput.height = 240;
    ingressInput.sourceOwnerToken = &sourceToken;

    FrameIngressStage ingress;
    auto ingressResult = ingress.buildSurfaceFrame(ingressInput);
    assert(ingressResult);

    ComputeContext context;
    DeviceFrameCacheRequest deviceCacheRequest;
    deviceCacheRequest.frame = &ingressResult.value;
    deviceCacheRequest.context = context;

    ContractRejectingDeviceFrameCache rejectingDeviceFrameCache;
    auto deviceCacheResult =
        rejectingDeviceFrameCache.ensureDeviceFrame(deviceCacheRequest);
    assert(!deviceCacheResult);
    assert(deviceCacheResult.code == TrackingStatusCode::DeviceUnavailable);
    assert(deviceCacheResult.error.module == "ContractRejectingDeviceFrameCache");
    assert(deviceCacheResult.value.frameId == 31);
    assert(deviceCacheResult.value.status == TrackingStatusCode::DeviceUnavailable);
    assert(deviceCacheResult.value.frame == nullptr);

    auto cudaRuntimeAvailability = queryCudaRuntimeAvailability();
#ifdef AIDITE_SLAM_TRACKING_V3_WITH_CUDA
    assert(cudaRuntimeAvailability.compiledWithCuda);
    assert(cudaRuntimeAvailability.status == TrackingStatusCode::Ok ||
           cudaRuntimeAvailability.status == TrackingStatusCode::DeviceUnavailable);
#else
    assert(!cudaRuntimeAvailability.compiledWithCuda);
    assert(!cudaRuntimeAvailability.available);
    assert(cudaRuntimeAvailability.status == TrackingStatusCode::DeviceUnavailable);
#endif

    SurfaceFrame cudaCacheFrame = makeBackendContractSurfaceFrame(703);
    CudaDeviceFrameCache cudaDeviceFrameCache;
    DeviceFrameCacheRequest cudaCacheRequest;
    cudaCacheRequest.frame = &cudaCacheFrame;
    cudaCacheRequest.context = {FrameResidency::DevicePreferred, ComputeBackendKind::Cuda, true};
    auto cudaCacheResult = cudaDeviceFrameCache.ensureDeviceFrame(cudaCacheRequest);
#ifdef AIDITE_SLAM_TRACKING_V3_WITH_CUDA
    if (cudaRuntimeAvailability.available) {
        assert(cudaCacheResult);
        assert(cudaCacheResult.value.frameId == cudaCacheFrame.frameId());
        assert(cudaCacheResult.value.status == TrackingStatusCode::Ok);
        assert(cudaCacheResult.value.frame == &cudaCacheFrame);
        assert(!cudaCacheResult.value.cacheHit);
        auto cudaCacheHit = cudaDeviceFrameCache.ensureDeviceFrame(cudaCacheRequest);
        assert(cudaCacheHit);
        assert(cudaCacheHit.value.cacheHit);
        assert(cudaDeviceFrameCache.stats().ensureCalls >= 2);
        assert(cudaDeviceFrameCache.stats().uploadCount == 1);
        assert(cudaDeviceFrameCache.stats().cacheHitCount == 1);
        assert(cudaDeviceFrameCache.releaseFrame(cudaCacheFrame.frameId()) ==
               TrackingStatusCode::Ok);
    } else {
        assert(!cudaCacheResult);
        assert(cudaCacheResult.code == TrackingStatusCode::DeviceUnavailable ||
               cudaCacheResult.code == TrackingStatusCode::DeviceMemory);
    }
#else
    assert(!cudaCacheResult);
    assert(cudaCacheResult.code == TrackingStatusCode::DeviceUnavailable);
    assert(cudaCacheResult.error.module == "CudaDeviceFrameCache");
    assert(cudaCacheResult.value.frameId == -1);
    assert(cudaCacheResult.value.status == TrackingStatusCode::DeviceUnavailable);
    assert(cudaCacheResult.value.frame == nullptr);
#endif

    std::vector<float> cudaQualitySource = {
        0.0F, 0.0F, 1.0F,
        1.0F, 0.0F, 1.0F,
        2.0F, 0.0F, 1.0F,
        3.0F, 0.0F, 1.0F,
    };
    std::vector<float> cudaQualityRaycast = {
        0.1F, 0.0F, 1.0F,
        1.1F, 0.0F, 1.0F,
        9.0F, 0.0F, 1.0F,
        3.1F, 0.0F, 1.0F,
    };
    std::vector<unsigned char> cudaQualityValidity = {1U, 1U, 0U, 1U};
    CudaOrderedReferenceQualityInput cudaQualityInput;
    cudaQualityInput.sourcePositions = cudaQualitySource.data();
    cudaQualityInput.sourceValidity = cudaQualityValidity.data();
    cudaQualityInput.sourceChannels = 3;
    cudaQualityInput.validityChannels = 1;
    cudaQualityInput.raycastPositions = cudaQualityRaycast.data();
    cudaQualityInput.raycastChannels = 3;
    cudaQualityInput.comparablePointCount = 4;
    cudaQualityInput.stride = 1;
    cudaQualityInput.maxDistanceSquared = 0.25F;
    auto cudaQuality = estimateOrderedReferenceQualityCuda(cudaQualityInput);
#ifdef AIDITE_SLAM_TRACKING_V3_WITH_CUDA
    if (cudaRuntimeAvailability.available) {
        assert(cudaQuality.status == TrackingStatusCode::Ok);
        assert(cudaQuality.sampledCount == 3);
        assert(cudaQuality.matchedCount == 3);
    } else {
        assert(cudaQuality.status == TrackingStatusCode::DeviceUnavailable ||
               cudaQuality.status == TrackingStatusCode::DeviceMemory ||
               cudaQuality.status == TrackingStatusCode::ComputeFailed);
    }
#else
    assert(cudaQuality.status == TrackingStatusCode::DeviceUnavailable);
#endif
}

} // namespace aidite::slam::tracking_v3::tests
