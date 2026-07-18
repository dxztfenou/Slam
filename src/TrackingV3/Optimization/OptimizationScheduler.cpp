#include "TrackingV3/Optimization/OptimizationScheduler.h"

namespace aidite::slam::tracking_v3 {

OptimizationMode OptimizationScheduler::mode() const noexcept
{
    return mode_;
}

TrackingStatusCode OptimizationScheduler::setOptimizationMode(OptimizationMode mode) noexcept
{
    mode_ = mode;
    return TrackingStatusCode::Ok;
}

TrackingStatusCode OptimizationScheduler::notifyFrameAccepted(const TrackingFrameRecord& frame,
                                                              const TrackingDecision&,
                                                              const TrackingMetrics&)
{
    recordEvent(OptimizationEventType::FrameAccepted, frame.frameId, TrackingRiskReason::None);
    return TrackingStatusCode::Ok;
}

TrackingStatusCode OptimizationScheduler::notifyTrackingRisk(const TrackingRiskEvent& event)
{
    recordEvent(OptimizationEventType::TrackingRisk, event.frameId, event.reason);
    return TrackingStatusCode::Ok;
}

TrackingStatusCode OptimizationScheduler::notifyFinishRequested()
{
    recordEvent(OptimizationEventType::FinishRequested, -1, TrackingRiskReason::None);
    return TrackingStatusCode::Ok;
}

TrackingStatusCode OptimizationScheduler::notifyStopRequested()
{
    recordEvent(OptimizationEventType::StopRequested, -1, TrackingRiskReason::None);
    return TrackingStatusCode::Ok;
}

TrackingResult<OptionalOptimizationRequest> OptimizationScheduler::pollRequest() const
{
    return TrackingResult<OptionalOptimizationRequest>::failure(
        TrackingStatusCode::NotImplemented,
        "OptimizationScheduler",
        "optimization request scheduling backend is not installed");
}

TrackingStatusCode OptimizationScheduler::markOptimizationStarted(const OptimizationRequest& request)
{
    recordEvent(OptimizationEventType::OptimizationStarted, request.frameId, TrackingRiskReason::None);
    return TrackingStatusCode::Ok;
}

TrackingStatusCode OptimizationScheduler::markOptimizationFinished(const OptimizationResult& result)
{
    recordEvent(OptimizationEventType::OptimizationFinished, result.frameId, TrackingRiskReason::None);
    return TrackingStatusCode::Ok;
}

const std::vector<OptimizationEvent>& OptimizationScheduler::events() const noexcept
{
    return events_;
}

std::size_t OptimizationScheduler::eventCount() const noexcept
{
    return events_.size();
}

void OptimizationScheduler::recordEvent(OptimizationEventType type,
                                        int frameId,
                                        TrackingRiskReason riskReason)
{
    OptimizationEvent event;
    event.type = type;
    event.mode = mode_;
    event.frameId = frameId;
    event.riskReason = riskReason;
    events_.push_back(event);
}

} // namespace aidite::slam::tracking_v3
