#pragma once

#include "TrackingV3/FrameIngressStage.h"
#include "TrackingV3/Pipeline/TrackingPipeline.h"

#include <cstddef>

namespace aidite::slam::tracking_v3 {

class TrackingSession {
public:
    TrackingResult<SurfaceFrame> processIngress(const FrameIngressInput& input);
    TrackingResult<TrackingPipelineResult> processFrame(const FrameIngressInput& input,
                                                        TrackingPipeline& pipeline,
                                                        const ComputeContext& context);
    TrackingResult<TrackingPipelineResult> processFrame(const SurfaceFrame& frame,
                                                        TrackingPipeline& pipeline,
                                                        const ComputeContext& context);

    std::size_t processedFrameCount() const noexcept;
    int lastFrameId() const noexcept;

private:
    FrameIngressStage ingress_;
    std::size_t processedFrameCount_ = 0;
    int lastFrameId_ = -1;
};

} // namespace aidite::slam::tracking_v3
