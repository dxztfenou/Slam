#include "TrackingV3/TrackingSession.h"

namespace aidite::slam::tracking_v3 {

TrackingResult<SurfaceFrame> TrackingSession::processIngress(const FrameIngressInput& input)
{
    auto frame = ingress_.buildSurfaceFrame(input);
    if (!frame) {
        return frame;
    }

    ++processedFrameCount_;
    lastFrameId_ = frame.value.frameId();
    return frame;
}

TrackingResult<TrackingPipelineResult> TrackingSession::processFrame(const FrameIngressInput& input,
                                                                     TrackingPipeline& pipeline,
                                                                     const ComputeContext& context)
{
    auto frame = processIngress(input);
    if (!frame) {
        TrackingPipelineResult result;
        result.frameId = input.frameId;
        result.status = frame.code;
        result.completed = false;
        result.decision.frameId = input.frameId;
        result.decision.type = TrackingDecisionType::Dropped;
        result.decision.reason = TrackingRiskReason::LegacyFailure;

        auto failure = TrackingResult<TrackingPipelineResult>::failure(frame.code,
                                                                       "TrackingSession",
                                                                       frame.error.reason,
                                                                       frame.error.legacyCode);
        failure.value = result;
        return failure;
    }

    TrackingPipelineInput pipelineInput;
    pipelineInput.frame = &frame.value;
    pipelineInput.context = context;
    return pipeline.process(pipelineInput);
}

TrackingResult<TrackingPipelineResult> TrackingSession::processFrame(const SurfaceFrame& frame,
                                                                     TrackingPipeline& pipeline,
                                                                     const ComputeContext& context)
{
    ++processedFrameCount_;
    lastFrameId_ = frame.frameId();

    TrackingPipelineInput pipelineInput;
    pipelineInput.frame = &frame;
    pipelineInput.context = context;
    return pipeline.process(pipelineInput);
}

std::size_t TrackingSession::processedFrameCount() const noexcept
{
    return processedFrameCount_;
}

int TrackingSession::lastFrameId() const noexcept
{
    return lastFrameId_;
}

} // namespace aidite::slam::tracking_v3
