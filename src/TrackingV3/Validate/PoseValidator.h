#pragma once

#include "TrackingV3/TrackingResult.h"
#include "TrackingV3/TrackingTypes.h"
#include "TrackingV3/Validate/ValidationTypes.h"

namespace aidite::slam::tracking_v3 {

class PoseValidator {
public:
    virtual ~PoseValidator() = default;

    virtual TrackingResult<TrackingDecision> decide(const ValidationInput& input) = 0;
};

} // namespace aidite::slam::tracking_v3
