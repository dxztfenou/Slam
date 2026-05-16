#pragma once

#include "TrackingV3/Preprocess/PreprocessTypes.h"
#include "TrackingV3/TrackingResult.h"

namespace aidite::slam::tracking_v3 {

class PreprocessStage {
public:
    virtual ~PreprocessStage() = default;

    virtual TrackingResult<PreprocessResult> run(const PreprocessInput& input) = 0;
};

} // namespace aidite::slam::tracking_v3
