#include "TrackingV3/Reference/NullReferenceProvider.h"

namespace aidite::slam::tracking_v3 {

TrackingResult<ReferenceResult> NullReferenceProvider::buildReference(const ReferenceRequest& request)
{
    ReferenceResult result;
    result.frameId = request.frameId;
    result.source = ReferenceSource::None;

    auto failure = TrackingResult<ReferenceResult>::failure(TrackingStatusCode::NotImplemented,
                                                            "NullReferenceProvider",
                                                            "reference provider is not connected");
    failure.value = result;
    return failure;
}

} // namespace aidite::slam::tracking_v3
