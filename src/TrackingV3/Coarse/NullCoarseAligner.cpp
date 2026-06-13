#include "TrackingV3/Coarse/NullCoarseAligner.h"

namespace aidite::slam::tracking_v3 {

TrackingResult<CoarseAlignmentResult> NullCoarseAligner::align(
    const CoarseAlignmentRequest& request)
{
    CoarseAlignmentResult result;
    result.frameId = request.frameId;
    result.status = TrackingStatusCode::NotImplemented;

    auto failure = TrackingResult<CoarseAlignmentResult>::failure(
        TrackingStatusCode::NotImplemented,
        "NullCoarseAligner",
        "coarse alignment is not implemented");
    failure.value = result;
    return failure;
}

} // namespace aidite::slam::tracking_v3
