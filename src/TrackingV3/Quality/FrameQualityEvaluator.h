#pragma once

#include "TrackingV3/Quality/FrameQualityTypes.h"
#include "TrackingV3/TrackingResult.h"

namespace aidite::slam::tracking_v3 {

class FrameQualityEvaluator {
public:
    virtual ~FrameQualityEvaluator() = default;

    virtual TrackingResult<FrameQuality> evaluate(const FrameQualityRequest& request) = 0;
};

} // namespace aidite::slam::tracking_v3
