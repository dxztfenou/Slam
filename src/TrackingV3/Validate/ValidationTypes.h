#pragma once

#include "TrackingV3/Align/AlignmentTypes.h"
#include "TrackingV3/Prior/MotionPriorTypes.h"
#include "TrackingV3/Quality/FrameQualityTypes.h"
#include "TrackingV3/Reference/ReferenceTypes.h"

namespace aidite::slam::tracking_v3 {

struct ValidationInput {
    int frameId = -1;
    AlignmentResult alignment{};
    ReferenceResult reference{};
    ReferenceQuality referenceQuality{};
    MotionPriorCandidateSet priorCandidates{};
    FrameQuality frameQuality{};
    Eigen::Matrix4f lastAcceptedPose = Eigen::Matrix4f::Identity();
    bool lastAcceptedPoseValid = false;
    int lastAcceptedFrameId = -1;
};

} // namespace aidite::slam::tracking_v3
