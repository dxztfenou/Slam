#pragma once

#include "TrackingV3/Quality/FrameQualityEvaluator.h"

namespace aidite::slam::tracking_v3 {

class NullFrameQualityEvaluator final : public FrameQualityEvaluator {
public:
    TrackingResult<FrameQuality> evaluate(const FrameQualityRequest& request) override;
};

} // namespace aidite::slam::tracking_v3
