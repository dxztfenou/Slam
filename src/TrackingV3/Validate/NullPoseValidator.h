#pragma once

#include "TrackingV3/Validate/PoseValidator.h"

namespace aidite::slam::tracking_v3 {

class NullPoseValidator final : public PoseValidator {
public:
    TrackingResult<TrackingDecision> decide(const ValidationInput& input) override;
};

} // namespace aidite::slam::tracking_v3
