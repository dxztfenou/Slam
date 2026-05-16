#pragma once

#include "TrackingV3/Preprocess/PreprocessStage.h"

namespace aidite::slam::tracking_v3 {

class PassThroughPreprocessStage final : public PreprocessStage {
public:
    TrackingResult<PreprocessResult> run(const PreprocessInput& input) override;
};

} // namespace aidite::slam::tracking_v3
