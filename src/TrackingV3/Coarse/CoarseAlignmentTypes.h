#pragma once

#include "TrackingV3/Reference/ReferenceTypes.h"
#include "TrackingV3/TrackingStatusCode.h"
#include "TrackingV3/TrackingTypes.h"

#include <Eigen/Core>

#include <cstdint>

namespace aidite::slam::tracking_v3 {

class SurfaceFrame;

struct CoarseAlignmentRequest {
    int frameId = -1;
    const SurfaceFrame* frame = nullptr;
    ReferenceResult reference{};
    Eigen::Matrix4f predictedPose = Eigen::Matrix4f::Identity();
    bool predictedPoseValid = false;
    MotionPriorSource predictedPoseSource = MotionPriorSource::None;
    Eigen::Matrix4f lastAcceptedPose = Eigen::Matrix4f::Identity();
    bool lastAcceptedPoseValid = false;
    int lastAcceptedFrameId = -1;
};

enum class CoarseAlignmentSource : uint8_t {
    None,
    ReferenceParticle,
};

struct CoarseAlignmentResult {
    int frameId = -1;
    TrackingStatusCode status = TrackingStatusCode::NotImplemented;
    CoarseAlignmentSource source = CoarseAlignmentSource::None;
    bool attempted = false;
    Eigen::Matrix4f pose = Eigen::Matrix4f::Identity();
    bool poseValid = false;
    double confidence = 0.0;
    double roughResidual = 0.0;
    int correspondenceCount = 0;
    ReferenceSource referenceSource = ReferenceSource::None;
    int referenceFrameId = -1;
};

} // namespace aidite::slam::tracking_v3
