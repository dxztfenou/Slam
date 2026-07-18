#pragma once

#include "TrackingV3/Prior/MotionPriorEstimator.h"
#include "TrackingV3/Reference/ReferenceProvider.h"
#include "TrackingV3/Workflow/TrackingModeStateMachine.h"

namespace aidite::slam::tracking_v3 {

// Builds immutable workflow-to-reference handoffs without owning a map or
// invoking an algorithm adapter.
struct TrackingReferenceRequestContext {
    int frameId = -1;
    const SurfaceFrame* frame = nullptr;
    bool projectiveReferenceUsesAnchor = false;
    bool sustainedLostRecoveryNeedsDenseLegacyIcp = false;
};

class TrackingReferenceRequestFactory final {
public:
    ReferenceRequest make(const TrackingReferenceRequestContext& context,
                          const TrackingWorkflowState& workflow,
                          ReferenceSource source,
                          const MotionPriorCandidateSet& priorCandidates,
                          bool allowReferenceRescue,
                          bool requireNativeLegacyReference) const;
};

} // namespace aidite::slam::tracking_v3
