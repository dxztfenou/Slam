#include "TrackingV3/Pipeline/NullTrackingPipeline.h"

namespace aidite::slam::tracking_v3 {
namespace {

TrackingPipelineResult makePipelineResult(const TrackingPipelineInput& input, TrackingStatusCode status)
{
    TrackingPipelineResult result;
    result.status = status;
    result.completed = false;
    result.decision.type = TrackingDecisionType::Dropped;
    result.decision.reason = TrackingRiskReason::LegacyFailure;
    if (input.frame != nullptr) {
        result.frameId = input.frame->frameId();
        result.decision.frameId = input.frame->frameId();
    }
    result.stageStatuses.push_back({TrackingPipelineStage::Pipeline, status});
    return result;
}

} // namespace

TrackingResult<TrackingPipelineResult> NullTrackingPipeline::process(const TrackingPipelineInput& input)
{
    if (input.frame == nullptr) {
        auto failure = TrackingResult<TrackingPipelineResult>::failure(TrackingStatusCode::InvalidInput,
                                                                       "NullTrackingPipeline",
                                                                       "pipeline input frame is missing");
        failure.value = makePipelineResult(input, TrackingStatusCode::InvalidInput);
        return failure;
    }

    auto failure = TrackingResult<TrackingPipelineResult>::failure(TrackingStatusCode::NotImplemented,
                                                                   "NullTrackingPipeline",
                                                                   "tracking pipeline is not connected");
    failure.value = makePipelineResult(input, TrackingStatusCode::NotImplemented);
    return failure;
}

} // namespace aidite::slam::tracking_v3
