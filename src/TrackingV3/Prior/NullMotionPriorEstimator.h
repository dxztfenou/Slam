#pragma once

#include "TrackingV3/Prior/MotionPriorEstimator.h"

namespace aidite::slam::tracking_v3 {

class NullMotionPriorEstimator final : public MotionPriorEstimator {
public:
    TrackingResult<MotionPriorCandidateSet> estimate(const MotionPriorRequest& request) override;
};

} // namespace aidite::slam::tracking_v3
