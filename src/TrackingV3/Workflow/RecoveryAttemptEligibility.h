#pragma once

#include "TrackingV3/Workflow/AttemptTypes.h"
#include "TrackingV3/Workflow/TrackingModeStateMachine.h"

namespace aidite::slam::tracking_v3 {

struct RecoveryAttemptEligibilityInput {
    const TrackingPoseAttempt& attempt;
    const TrackingAcceptedState& accepted;
    bool arbitrateAcceptedUngroundedReference = false;
    bool retryRecoverableWithLegacyIcpReference = false;
    bool retryRecoverableWithTsdfRaycastReference = false;
};

struct RecoveryAttemptEligibility {
    bool needsAlternativeHypothesis = false;
    bool legacyIcpReferenceRescueAllowed = false;
    bool tsdfRetryAllowed = false;
    bool nativeTsdfRetryRequired = false;
};

class RecoveryAttemptEligibilityEvaluator final {
public:
    RecoveryAttemptEligibility evaluate(
        const RecoveryAttemptEligibilityInput& input) const noexcept;
};

} // namespace aidite::slam::tracking_v3
