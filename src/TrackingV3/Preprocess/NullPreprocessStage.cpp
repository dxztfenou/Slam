#include "TrackingV3/Preprocess/NullPreprocessStage.h"

namespace aidite::slam::tracking_v3 {
namespace {

PreprocessResult makePreprocessBoundaryResult(const PreprocessInput& input, TrackingStatusCode status)
{
    PreprocessResult result;
    result.status = status;
    if (input.frame != nullptr) {
        result.frameId = input.frame->frameId();
        result.residency = input.frame->residency();
    }
    result.qualityRequest.frameId = result.frameId;
    result.qualityRequest.frame = input.frame;
    result.qualityRequest.requireCpuView = input.context.requestedResidency != FrameResidency::DeviceRequired;
    result.qualityRequest.requireDepth = input.requestFrameQuality;
    return result;
}

} // namespace

TrackingResult<PreprocessResult> NullPreprocessStage::run(const PreprocessInput& input)
{
    if (input.frame == nullptr) {
        auto failure = TrackingResult<PreprocessResult>::failure(TrackingStatusCode::InvalidInput,
                                                                 "NullPreprocessStage",
                                                                 "preprocess input frame is missing");
        failure.value = makePreprocessBoundaryResult(input, TrackingStatusCode::InvalidInput);
        return failure;
    }

    auto failure = TrackingResult<PreprocessResult>::failure(TrackingStatusCode::NotImplemented,
                                                             "NullPreprocessStage",
                                                             "preprocess stage is not connected");
    failure.value = makePreprocessBoundaryResult(input, TrackingStatusCode::NotImplemented);
    return failure;
}

} // namespace aidite::slam::tracking_v3
