#pragma once

#include "TrackingV3/Optimization/OptimizationScheduler.h"

namespace aidite::slam::tracking_v3 {

struct TrackingFrameSchedulerResult {
    TrackingStatusCode status = TrackingStatusCode::Ok;
    double seconds = 0.0;
};

// Owns frame-outcome notifications sent to the optimization scheduler. The
// pipeline still decides the accepted/risk event contents, but it no longer
// calls the scheduler directly or owns scheduler timing.
class TrackingFrameSchedulerWorkflow final {
public:
    explicit TrackingFrameSchedulerWorkflow(
        OptimizationScheduler& optimizationScheduler);

    TrackingFrameSchedulerResult notifyFrameAccepted(
        const TrackingFrameRecord& record,
        const TrackingDecision& decision,
        const TrackingMetrics& metrics);

    TrackingFrameSchedulerResult notifyTrackingRisk(
        const TrackingRiskEvent& event);

private:
    OptimizationScheduler& optimizationScheduler_;
};

} // namespace aidite::slam::tracking_v3
