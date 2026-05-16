#include "TrackingV3/Prior/NullMotionPriorEstimator.h"

namespace aidite::slam::tracking_v3 {

TrackingResult<MotionPriorCandidateSet> NullMotionPriorEstimator::estimate(const MotionPriorRequest&)
{
    auto failure = TrackingResult<MotionPriorCandidateSet>::failure(TrackingStatusCode::NotImplemented,
                                                                    "NullMotionPriorEstimator",
                                                                    "motion prior estimator is not connected");
    failure.value = {};
    return failure;
}

} // namespace aidite::slam::tracking_v3
