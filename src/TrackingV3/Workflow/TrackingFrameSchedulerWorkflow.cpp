#include "TrackingV3/Workflow/TrackingFrameSchedulerWorkflow.h"

#include <chrono>

namespace aidite::slam::tracking_v3 {

TrackingFrameSchedulerWorkflow::TrackingFrameSchedulerWorkflow(
    OptimizationScheduler& optimizationScheduler)
    : optimizationScheduler_(optimizationScheduler)
{
}

TrackingFrameSchedulerResult
TrackingFrameSchedulerWorkflow::notifyAcceptedFrameOutcome(
    int frameId,
    const StateCommitResult& commitResult,
    const TrackingDecision& decision,
    const TrackingMetrics& metrics,
    bool committed)
{
    if (committed) {
        return notifyFrameAccepted(commitResult.frameRecord, decision, metrics);
    }

    TrackingRiskEvent event;
    event.frameId = frameId;
    event.reason = TrackingRiskReason::LegacyFailure;
    event.correspondenceCount = metrics.correspondenceCount;
    event.overlap = metrics.overlap;
    return notifyTrackingRisk(event);
}

TrackingFrameSchedulerResult
TrackingFrameSchedulerWorkflow::notifyFrameAccepted(
    const AcceptedFrameRecord& record,
    const TrackingDecision& decision,
    const TrackingMetrics& metrics)
{
    TrackingFrameSchedulerResult result;
    const auto start = std::chrono::steady_clock::now();
    result.status =
        optimizationScheduler_.notifyFrameAccepted(record, decision, metrics);
    result.seconds =
        std::chrono::duration<double>(std::chrono::steady_clock::now() - start)
            .count();
    return result;
}

TrackingFrameSchedulerResult
TrackingFrameSchedulerWorkflow::notifyFrameAccepted(
    const TrackingFrameRecord& record,
    const TrackingDecision& decision,
    const TrackingMetrics& metrics)
{
    TrackingFrameSchedulerResult result;
    const auto start = std::chrono::steady_clock::now();
    result.status =
        optimizationScheduler_.notifyFrameAccepted(record, decision, metrics);
    result.seconds =
        std::chrono::duration<double>(std::chrono::steady_clock::now() - start)
            .count();
    return result;
}

TrackingFrameSchedulerResult
TrackingFrameSchedulerWorkflow::notifyFrameRejected(
    int frameId,
    TrackingRiskReason reason,
    const TrackingMetrics& metrics)
{
    TrackingRiskEvent event;
    event.frameId = frameId;
    event.reason = reason;
    event.correspondenceCount = metrics.correspondenceCount;
    event.overlap = metrics.overlap;
    return notifyTrackingRisk(event);
}

TrackingFrameSchedulerResult
TrackingFrameSchedulerWorkflow::notifyTrackingRisk(const TrackingRiskEvent& event)
{
    TrackingFrameSchedulerResult result;
    const auto start = std::chrono::steady_clock::now();
    result.status = optimizationScheduler_.notifyTrackingRisk(event);
    result.seconds =
        std::chrono::duration<double>(std::chrono::steady_clock::now() - start)
            .count();
    return result;
}

} // namespace aidite::slam::tracking_v3
