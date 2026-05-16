#include "TrackingV3/Backend/CudaBackend.h"

namespace aidite::slam::tracking_v3 {

CudaBackend::CudaBackend(bool deviceAvailable) noexcept
    : deviceAvailable_(deviceAvailable)
{
}

TrackingResult<BackendPrepareResult> CudaBackend::prepareFrame(BackendFrameView& frame,
                                                               const ComputeContext& context)
{
    if (!deviceAvailable_) {
        BackendPrepareResult result;
        result.attemptedBackend = ComputeBackendKind::Cuda;
        result.activeBackend = ComputeBackendKind::Cuda;
        result.activeResidency = frame.residency;
        result.log.level = BackendLogLevel::Warn;
        result.log.event = BackendLogEvent::DeviceUnavailable;
        result.log.requestedBackend = ComputeBackendKind::Cuda;
        result.log.activeBackend = ComputeBackendKind::Cuda;
        result.log.requestedResidency = context.requestedResidency;
        result.log.activeResidency = frame.residency;
        result.log.status = TrackingStatusCode::DeviceUnavailable;
        auto failure = TrackingResult<BackendPrepareResult>::failure(TrackingStatusCode::DeviceUnavailable,
                                                                     name(),
                                                                     "CUDA backend is not available");
        failure.value = result;
        return failure;
    }

    frame.hasDeviceView = true;
    frame.residency = FrameResidency::DeviceAvailable;

    BackendPrepareResult result;
    result.attemptedBackend = ComputeBackendKind::Cuda;
    result.activeBackend = ComputeBackendKind::Cuda;
    result.activeResidency = FrameResidency::DeviceAvailable;
    result.log.level = BackendLogLevel::Info;
    result.log.event = BackendLogEvent::BackendSelected;
    result.log.requestedBackend = ComputeBackendKind::Cuda;
    result.log.activeBackend = ComputeBackendKind::Cuda;
    result.log.requestedResidency = context.requestedResidency;
    result.log.activeResidency = FrameResidency::DeviceAvailable;
    result.log.status = TrackingStatusCode::Ok;
    return TrackingResult<BackendPrepareResult>::success(result);
}

TrackingStatusCode CudaBackend::releaseFrame(BackendFrameView& frame)
{
    frame.hasDeviceView = false;
    frame.residency = frame.hasCpuView ? FrameResidency::HostOnly : FrameResidency::DeviceAvailable;
    return TrackingStatusCode::Ok;
}

} // namespace aidite::slam::tracking_v3
