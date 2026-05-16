#pragma once

#include "TrackingV3/Pipeline/TrackingPipelineTypes.h"
#include "TrackingV3/TrackingResult.h"

namespace aidite::slam::tracking_v3 {

class TrackingPipeline {
public:
    virtual ~TrackingPipeline() = default;

    virtual TrackingResult<TrackingPipelineResult> process(const TrackingPipelineInput& input) = 0;
};

} // namespace aidite::slam::tracking_v3
