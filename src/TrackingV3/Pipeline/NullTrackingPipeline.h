#pragma once

#include "TrackingV3/Pipeline/TrackingPipeline.h"

namespace aidite::slam::tracking_v3 {

class NullTrackingPipeline final : public TrackingPipeline {
public:
    TrackingResult<TrackingPipelineResult> process(const TrackingPipelineInput& input) override;
};

} // namespace aidite::slam::tracking_v3
