#pragma once

#include "TrackingV3/Prior/MotionPriorTypes.h"
#include "TrackingV3/Quality/FrameQualityTypes.h"
#include "TrackingV3/Reference/ReferenceTypes.h"
#include "TrackingV3/TrackingStatusCode.h"

#include <Eigen/Core>

namespace aidite::slam::tracking_v3 {

struct PoseInitializerInput {
    int frameId = -1;
    ReferenceResult reference{};
    MotionPriorCandidateSet priorCandidates{};
    FrameQuality frameQuality{};
};

struct PoseInitializerResult {
    int frameId = -1;
    TrackingStatusCode status = TrackingStatusCode::NotImplemented;
    Eigen::Matrix4f pose = Eigen::Matrix4f::Identity();
    bool poseValid = false;
    MotionPriorSource selectedPriorSource = MotionPriorSource::None;
    ReferenceSource referenceSource = ReferenceSource::None;
    double confidence = 0.0;
    double residual = 0.0;
    double overlap = 0.0;
    int correspondenceCount = 0;
};

} // namespace aidite::slam::tracking_v3
