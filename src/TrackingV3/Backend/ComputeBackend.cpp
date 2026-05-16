#include "TrackingV3/Backend/ComputeBackend.h"

#include "TrackingV3/Backend/CpuBackend.h"

namespace aidite::slam::tracking_v3 {

TrackingResult<BackendPrepareResult> prepareFrameWithCpuFallback(ComputeBackend& preferredBackend,
                                                                 CpuBackend& cpuBackend,
                                                                 BackendFrameView& frame,
                                                                 const ComputeContext& context)
{
    auto preferredResult = preferredBackend.prepareFrame(frame, context);
    if (preferredResult) {
        return preferredResult;
    }

    if (!context.allowCpuFallback || preferredBackend.kind() == ComputeBackendKind::Cpu) {
        return preferredResult;
    }

    const TrackingStatusCode fallbackReason = preferredResult.code;
    if (fallbackReason != TrackingStatusCode::DeviceUnavailable &&
        fallbackReason != TrackingStatusCode::DeviceMemory) {
        return preferredResult;
    }

    ComputeContext cpuContext;
    cpuContext.requestedResidency = FrameResidency::HostOnly;
    cpuContext.preferredBackend = ComputeBackendKind::Cpu;
    cpuContext.allowCpuFallback = false;

    auto cpuResult = cpuBackend.prepareFrame(frame, cpuContext);
    if (!cpuResult) {
        return cpuResult;
    }

    cpuResult.value.attemptedBackend = preferredBackend.kind();
    cpuResult.value.activeBackend = ComputeBackendKind::Cpu;
    cpuResult.value.activeResidency = FrameResidency::HostOnly;
    cpuResult.value.cpuFallbackUsed = true;
    cpuResult.value.fallbackStatus = fallbackReason;
    cpuResult.value.log.level = BackendLogLevel::Warn;
    cpuResult.value.log.event = BackendLogEvent::CpuFallback;
    cpuResult.value.log.requestedBackend = preferredBackend.kind();
    cpuResult.value.log.activeBackend = ComputeBackendKind::Cpu;
    cpuResult.value.log.requestedResidency = context.requestedResidency;
    cpuResult.value.log.activeResidency = FrameResidency::HostOnly;
    cpuResult.value.log.status = TrackingStatusCode::Ok;
    return cpuResult;
}

} // namespace aidite::slam::tracking_v3
