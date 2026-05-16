#pragma once

#include "TrackingV3/Prior/MotionPriorTypes.h"
#include "TrackingV3/TrackingResult.h"

namespace aidite::slam::tracking_v3 {

class MotionPriorEstimator {
public:
    virtual ~MotionPriorEstimator() = default;
    virtual TrackingResult<MotionPriorCandidateSet> estimate(const MotionPriorRequest& request) = 0;
};

} // namespace aidite::slam::tracking_v3
