#pragma once

#include "TrackingV3/Prior/MotionPriorTypes.h"
#include "TrackingV3/Surface/RetainedSurfaceFrame.h"
#include "TrackingV3/TrackingResult.h"

namespace aidite::slam::tracking_v3 {

class MotionPriorEstimator {
public:
    virtual ~MotionPriorEstimator() = default;
    virtual TrackingResult<MotionPriorCandidateSet> estimate(const MotionPriorRequest& request) = 0;
    virtual TrackingStatusCode notifyFrameAccepted(const SurfaceFrame& frame,
                                                   const Eigen::Matrix4f& frameToMapPose)
    {
        (void)frame;
        (void)frameToMapPose;
        return TrackingStatusCode::Ok;
    }
    virtual TrackingStatusCode notifyFrameAccepted(const RetainedSurfaceFrame& frame,
                                                   const Eigen::Matrix4f& frameToMapPose)
    {
        return notifyFrameAccepted(frame.frame, frameToMapPose);
    }
};

} // namespace aidite::slam::tracking_v3
