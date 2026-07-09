#pragma once

#include "TrackingV3/Prior/MotionPriorEstimator.h"

namespace aidite::slam::tracking_v3 {

class DiagnosticMotionPriorEstimator final : public MotionPriorEstimator {
public:
    DiagnosticMotionPriorEstimator(MotionPriorEstimator& primary,
                                   MotionPriorEstimator& diagnostic);

    TrackingResult<MotionPriorCandidateSet> estimate(const MotionPriorRequest& request) override;
    TrackingStatusCode notifyFrameAccepted(const SurfaceFrame& frame,
                                           const Eigen::Matrix4f& frameToMapPose) override;
    TrackingStatusCode notifyFrameAccepted(const RetainedSurfaceFrame& frame,
                                           const Eigen::Matrix4f& frameToMapPose) override;

private:
    MotionPriorEstimator& primary_;
    MotionPriorEstimator& diagnostic_;
};

} // namespace aidite::slam::tracking_v3
