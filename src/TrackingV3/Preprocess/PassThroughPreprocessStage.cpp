#include "TrackingV3/Preprocess/PassThroughPreprocessStage.h"

namespace aidite::slam::tracking_v3 {

TrackingResult<PreprocessResult> PassThroughPreprocessStage::run(const PreprocessInput& input)
{
    PreprocessResult result;
    if (input.frame == nullptr) {
        result.status = TrackingStatusCode::InvalidInput;
        auto failure = TrackingResult<PreprocessResult>::failure(TrackingStatusCode::InvalidInput,
                                                                 "PassThroughPreprocessStage",
                                                                 "preprocess input frame is missing");
        failure.value = result;
        return failure;
    }

    result.frameId = input.frame->frameId();
    result.status = TrackingStatusCode::Ok;
    result.residency = input.frame->residency();
    result.hasDepthView = input.frame->storage().hasTensor(SurfaceAttributeKey::Positions);
    result.hasNormalView = input.frame->storage().hasTensor(SurfaceAttributeKey::Normals);
    result.hasMaskView = input.frame->storage().hasTensor(SurfaceAttributeKey::Validity) ||
                         input.frame->storage().hasTensor(SurfaceAttributeKey::Labels);
    result.qualityRequest.frameId = result.frameId;
    result.qualityRequest.frame = input.frame;
    result.qualityRequest.requireCpuView = input.context.requestedResidency != FrameResidency::DeviceRequired;
    result.qualityRequest.requireDepth = input.requestFrameQuality;
    result.qualityRequest.requireNormals = result.hasNormalView;

    return TrackingResult<PreprocessResult>::success(result);
}

} // namespace aidite::slam::tracking_v3
