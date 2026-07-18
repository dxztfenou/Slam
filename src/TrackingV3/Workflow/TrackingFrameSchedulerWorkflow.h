#pragma once

#include "TrackingV3/Commit/AcceptedFrameStore.h"
#include "TrackingV3/Commit/StateCommitTypes.h"
#include "TrackingV3/Optimization/OptimizationScheduler.h"

namespace aidite::slam::tracking_v3 {

struct TrackingFrameSchedulerResult {
    TrackingStatusCode status = TrackingStatusCode::Ok;
    double seconds = 0.0;
};

// Owns frame-outcome notifications sent to the optimization scheduler. The
// pipeline still decides accepted/rejected outcomes, but scheduler event
// construction and scheduler timing stay inside this workflow.
class TrackingFrameSchedulerWorkflow final {
public:
    explicit TrackingFrameSchedulerWorkflow(
        OptimizationScheduler& optimizationScheduler);

    TrackingFrameSchedulerResult notifyAcceptedFrameOutcome(
        int frameId,
        const StateCommitResult& commitResult,
        const TrackingDecision& decision,
        const TrackingMetrics& metrics,
        bool committed);

    TrackingFrameSchedulerResult notifyFrameAccepted(
        const AcceptedFrameRecord& record,
        const TrackingDecision& decision,
        const TrackingMetrics& metrics);

    TrackingFrameSchedulerResult notifyFrameAccepted(
        const TrackingFrameRecord& record,
        const TrackingDecision& decision,
        const TrackingMetrics& metrics);

    TrackingFrameSchedulerResult notifyFrameRejected(
        int frameId,
        TrackingRiskReason reason,
        const TrackingMetrics& metrics);

private:
    TrackingFrameSchedulerResult notifyTrackingRisk(
        const TrackingRiskEvent& event);

    OptimizationScheduler& optimizationScheduler_;
};

} // namespace aidite::slam::tracking_v3
