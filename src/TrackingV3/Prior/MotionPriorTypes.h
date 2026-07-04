#pragma once

#include "TrackingV3/Surface/SurfaceFrame.h"
#include "TrackingV3/TrackingTypes.h"

#include <Eigen/Core>

#include <vector>

namespace aidite::slam::tracking_v3 {

struct MotionPriorRequest {
    int frameId = -1;
    const SurfaceFrame* frame = nullptr;
    bool enableLkCandidate = true;
    bool allowParticleFallback = true;
    bool allowLargeStepParticleFallback = true;
    bool allowLowConfidenceParticleFallback = true;
    bool forceParticleFallback = false;
};

struct MotionPriorCandidate {
    MotionPriorSource source = MotionPriorSource::None;
    Eigen::Matrix4f pose = Eigen::Matrix4f::Identity();
    bool poseValid = false;
    double confidence = 0.0;
    double inlierRatio = 0.0;
    double reprojectionError = 0.0;
    double forwardBackwardError = 0.0;
    double roughResidual = 0.0;
    double overlap = 0.0;
    int correspondenceCount = 0;
    bool trackingOnlyChain = false;

    bool usable() const noexcept
    {
        return source != MotionPriorSource::None && poseValid && confidence > 0.0;
    }
};

using MotionPriorCandidateSet = std::vector<MotionPriorCandidate>;

} // namespace aidite::slam::tracking_v3
