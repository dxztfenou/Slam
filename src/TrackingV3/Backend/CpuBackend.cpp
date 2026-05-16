#include "TrackingV3/Backend/CpuBackend.h"

namespace aidite::slam::tracking_v3 {

TrackingResult<BackendPrepareResult> CpuBackend::prepareFrame(BackendFrameView& frame,
                                                              const ComputeContext& context)
{
    if (!frame.hasCpuView) {
        return TrackingResult<BackendPrepareResult>::failure(TrackingStatusCode::InvalidInput,
                                                             name(),
                                                             "missing CPU frame view");
    }

    frame.residency = FrameResidency::HostOnly;

    BackendPrepareResult result;
    result.attemptedBackend = ComputeBackendKind::Cpu;
    result.activeBackend = ComputeBackendKind::Cpu;
    result.activeResidency = FrameResidency::HostOnly;
    result.log.level = BackendLogLevel::Info;
    result.log.event = BackendLogEvent::BackendSelected;
    result.log.requestedBackend = context.preferredBackend;
    result.log.activeBackend = ComputeBackendKind::Cpu;
    result.log.requestedResidency = context.requestedResidency;
    result.log.activeResidency = FrameResidency::HostOnly;
    result.log.status = TrackingStatusCode::Ok;
    return TrackingResult<BackendPrepareResult>::success(result);
}

TrackingStatusCode CpuBackend::releaseFrame(BackendFrameView& frame)
{
    frame.residency = FrameResidency::HostOnly;
    return TrackingStatusCode::Ok;
}

} // namespace aidite::slam::tracking_v3
