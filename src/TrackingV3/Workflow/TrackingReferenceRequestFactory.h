#pragma once

#include "TrackingV3/Commit/AcceptedFrameStore.h"
#include "TrackingV3/Prior/MotionPriorEstimator.h"
#include "TrackingV3/Reference/ReferenceProvider.h"
#include "TrackingV3/Workflow/TrackingModeStateMachine.h"

namespace aidite::slam::tracking_v3 {

// Builds immutable workflow-to-reference handoffs without owning a map or
// invoking an algorithm adapter.
struct TrackingReferenceRequestContext {
    int frameId = -1;
    const SurfaceFrame* frame = nullptr;
    TrackingAcceptedState accepted{};
    const TrackingReferenceAnchorState* referenceAnchor = nullptr;
    bool projectiveReferenceUsesAnchor = false;
    bool sustainedLostRecoveryNeedsDenseLegacyIcp = false;
    const AcceptedFrameRecord* lastCommittedAcceptedRecord = nullptr;
};

class TrackingReferenceRequestFactory final {
public:
    ReferenceRequest make(const TrackingReferenceRequestContext& context,
                          ReferenceSource source,
                          const MotionPriorCandidateSet& priorCandidates,
                          bool allowReferenceRescue,
                          bool requireNativeLegacyReference) const;
};

} // namespace aidite::slam::tracking_v3
