#pragma once

#include "TrackingV3/Init/PoseInitializer.h"

namespace aidite::slam::tracking_v3 {

class HighestConfidencePoseInitializer final : public PoseInitializer {
public:
    TrackingResult<PoseInitializerResult> select(const PoseInitializerInput& input) override;
};

} // namespace aidite::slam::tracking_v3
