#pragma once

#include "TrackingV3/Optimization/OptimizationTypes.h"
#include "TrackingV3/TrackingResult.h"

#include <cstddef>
#include <vector>

namespace aidite::slam::tracking_v3 {

class OptimizationScheduler {
public:
    OptimizationMode mode() const noexcept;
    TrackingStatusCode setOptimizationMode(OptimizationMode mode) noexcept;

    TrackingStatusCode notifyFrameAccepted(const TrackingFrameRecord& frame,
                                           const TrackingDecision& decision,
                                           const TrackingMetrics& metrics);
    TrackingStatusCode notifyTrackingRisk(const TrackingRiskEvent& event);
    TrackingStatusCode notifyFinishRequested();
    TrackingStatusCode notifyStopRequested();

    TrackingResult<OptionalOptimizationRequest> pollRequest() const;
    TrackingStatusCode markOptimizationStarted(const OptimizationRequest& request);
    TrackingStatusCode markOptimizationFinished(const OptimizationResult& result);

    const std::vector<OptimizationEvent>& events() const noexcept;
    std::size_t eventCount() const noexcept;

private:
    void recordEvent(OptimizationEventType type, int frameId, TrackingRiskReason riskReason);

    OptimizationMode mode_ = OptimizationMode::Mode00;
    std::vector<OptimizationEvent> events_;
};

} // namespace aidite::slam::tracking_v3
