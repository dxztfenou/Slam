#pragma once

#include "TrackingV3/Pose/SurfacePoseProvider.h"
#include "TrackingV3/Prior/MotionPriorEstimator.h"

namespace aidite::slam::tracking_v3 {

class SequentialMotionPriorEstimator final : public MotionPriorEstimator {
public:
    explicit SequentialMotionPriorEstimator(SurfacePoseProvider& poseProvider);

    TrackingResult<MotionPriorCandidateSet> estimate(const MotionPriorRequest& request) override;
    TrackingStatusCode notifyFrameAccepted(const SurfaceFrame& frame,
                                           const Eigen::Matrix4f& frameToMapPose) override;
    TrackingStatusCode notifyFrameAccepted(const RetainedSurfaceFrame& frame,
                                           const Eigen::Matrix4f& frameToMapPose) override;

private:
    SurfacePoseProvider& poseProvider_;
};

} // namespace aidite::slam::tracking_v3
