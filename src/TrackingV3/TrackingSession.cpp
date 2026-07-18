#include "TrackingV3/TrackingSession.h"

namespace aidite::slam::tracking_v3 {

TrackingStatusCode TrackingSession::installPipeline(std::unique_ptr<TrackingPipeline> pipeline)
{
    if (!pipeline) {
        return TrackingStatusCode::InvalidInput;
    }
    pipeline_ = std::move(pipeline);
    return TrackingStatusCode::Ok;
}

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
                                                                     const ComputeContext& context)
{
    if (!pipeline_) {
        return TrackingResult<TrackingPipelineResult>::failure(
            TrackingStatusCode::InvalidInput,
            "TrackingSession",
            "tracking pipeline is not installed");
    }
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
    return pipeline_->process(pipelineInput);
}

TrackingResult<TrackingPipelineResult> TrackingSession::processFrame(const SurfaceFrame& frame,
                                                                     const ComputeContext& context)
{
    if (!pipeline_) {
        return TrackingResult<TrackingPipelineResult>::failure(
            TrackingStatusCode::InvalidInput,
            "TrackingSession",
            "tracking pipeline is not installed");
    }
    ++processedFrameCount_;
    lastFrameId_ = frame.frameId();

    TrackingPipelineInput pipelineInput;
    pipelineInput.frame = &frame;
    pipelineInput.context = context;
    return pipeline_->process(pipelineInput);
}

TrackingResult<AcceptedFrameRecord> TrackingSession::replayDegradedAcceptedFrame()
{
    return acceptedFrameCommitCoordinator_.replayPending();
}

std::size_t TrackingSession::processedFrameCount() const noexcept
{
    return processedFrameCount_;
}

int TrackingSession::lastFrameId() const noexcept
{
    return lastFrameId_;
}

bool TrackingSession::hasPipeline() const noexcept
{
    return pipeline_ != nullptr;
}

AcceptedFrameStore& TrackingSession::acceptedFrames() noexcept
{
    return acceptedFrames_;
}

const AcceptedFrameStore& TrackingSession::acceptedFrames() const noexcept
{
    return acceptedFrames_;
}

AcceptedFrameCommitCoordinator& TrackingSession::acceptedFrameCommitCoordinator() noexcept
{
    return acceptedFrameCommitCoordinator_;
}

} // namespace aidite::slam::tracking_v3
