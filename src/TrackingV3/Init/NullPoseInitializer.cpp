#include "TrackingV3/Init/NullPoseInitializer.h"

namespace aidite::slam::tracking_v3 {

TrackingResult<PoseInitializerResult> NullPoseInitializer::select(const PoseInitializerInput& input)
{
    PoseInitializerResult result;
    result.frameId = input.frameId;
    result.status = TrackingStatusCode::NotImplemented;
    result.poseValid = false;
    result.selectedPriorSource = MotionPriorSource::None;
    result.referenceSource = input.reference.source;

    auto failure = TrackingResult<PoseInitializerResult>::failure(TrackingStatusCode::NotImplemented,
                                                                  "NullPoseInitializer",
                                                                  "pose initializer is not connected");
    failure.value = result;
    return failure;
}

} // namespace aidite::slam::tracking_v3
