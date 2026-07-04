#include "TrackingV3/Recovery/NullReLOCAdapter.h"

namespace aidite::slam::tracking_v3 {

bool NullReLOCAdapter::available() const noexcept
{
    return false;
}

TrackingResult<ReLOCResult> NullReLOCAdapter::tryRecover(const ReLOCRequest& request)
{
    ReLOCResult result;
    result.frameId = request.frameId;
    result.status = TrackingStatusCode::NotImplemented;
    result.accepted = false;
    result.candidateCount = 0;
    result.selectedDelta = 0.0;
    result.log.frameId = request.frameId;
    result.log.triggerReason = request.triggerReason;
    result.log.candidateCount = 0;
    result.log.selectedDelta = 0.0;
    result.log.status = TrackingStatusCode::NotImplemented;
    result.log.event = ReLOCLogEvent::RecoveryRejected;
    result.log.level = ReLOCLogLevel::Info;

    auto failure = TrackingResult<ReLOCResult>::failure(TrackingStatusCode::NotImplemented,
                                                        "NullReLOCAdapter",
                                                        "ReLOC adapter is not connected");
    failure.value = result;
    return failure;
}

} // namespace aidite::slam::tracking_v3
