#include "TrackingV3/Quality/NullFrameQualityEvaluator.h"

namespace aidite::slam::tracking_v3 {

TrackingResult<FrameQuality> NullFrameQualityEvaluator::evaluate(const FrameQualityRequest& request)
{
    FrameQuality quality;
    quality.frameId = request.frameId;
    quality.status = TrackingStatusCode::NotImplemented;
    quality.reason = FrameQualityReason::NotEvaluated;

    auto failure = TrackingResult<FrameQuality>::failure(TrackingStatusCode::NotImplemented,
                                                         "NullFrameQualityEvaluator",
                                                         "frame quality evaluator is not connected");
    failure.value = quality;
    return failure;
}

} // namespace aidite::slam::tracking_v3
