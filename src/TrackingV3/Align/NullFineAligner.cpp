#include "TrackingV3/Align/NullFineAligner.h"

namespace aidite::slam::tracking_v3 {

TrackingResult<AlignmentResult> NullFineAligner::align(const AlignmentRequest& request)
{
    AlignmentResult result;
    result.frameId = request.frameId;
    result.status = TrackingStatusCode::NotImplemented;

    auto failure = TrackingResult<AlignmentResult>::failure(TrackingStatusCode::NotImplemented,
                                                            "NullFineAligner",
                                                            "fine aligner is not connected");
    failure.value = result;
    return failure;
}

} // namespace aidite::slam::tracking_v3
