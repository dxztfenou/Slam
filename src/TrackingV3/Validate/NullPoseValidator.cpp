#include "TrackingV3/Validate/NullPoseValidator.h"

namespace aidite::slam::tracking_v3 {

TrackingResult<TrackingDecision> NullPoseValidator::decide(const ValidationInput& input)
{
    TrackingDecision decision;
    decision.frameId = input.frameId;
    decision.type = TrackingDecisionType::Dropped;
    decision.reason = TrackingRiskReason::LegacyFailure;

    auto failure = TrackingResult<TrackingDecision>::failure(TrackingStatusCode::NotImplemented,
                                                             "NullPoseValidator",
                                                             "pose validator is not connected");
    failure.value = decision;
    return failure;
}

} // namespace aidite::slam::tracking_v3
