#include "TrackingV3/Workflow/TrackingFrameSchedulerWorkflow.h"

#include <chrono>

namespace aidite::slam::tracking_v3 {

TrackingFrameSchedulerWorkflow::TrackingFrameSchedulerWorkflow(
    OptimizationScheduler& optimizationScheduler)
    : optimizationScheduler_(optimizationScheduler)
{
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
TrackingFrameSchedulerWorkflow::notifyTrackingRisk(
    const TrackingRiskEvent& event)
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
