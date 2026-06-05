#pragma once

#include "TrackingV3/TrackingTypes.h"

#include <Eigen/Core>

namespace aidite::slam::tracking_v3 {

class SurfaceMap;
class SurfaceFrame;

struct ReferenceRequest {
    int frameId = -1;
    const SurfaceFrame* frame = nullptr;
    Eigen::Matrix4f predictedPose = Eigen::Matrix4f::Identity();
    bool predictedPoseValid = false;
    MotionPriorSource predictedPoseSource = MotionPriorSource::None;
    double predictedPoseConfidence = 0.0;
    Eigen::Matrix4f lastAcceptedPose = Eigen::Matrix4f::Identity();
    bool lastAcceptedPoseValid = false;
    int lastAcceptedFrameId = -1;
    const SurfaceFrame* lastAcceptedFrame = nullptr;
    bool guideFrameAvailable = false;
    bool allowReferenceRescue = true;
    ReferenceSource source = ReferenceSource::None;
};

struct ReferenceQuality {
    int validCount = 0;
    int sourceValidCount = 0;
    double overlap = 0.0;
    double holeRatio = 0.0;
    double normalConsistency = 0.0;

    bool usable() const noexcept
    {
        return validCount > 0 && overlap > 0.0;
    }
};

struct ReferenceResult {
    int frameId = -1;
    ReferenceSource source = ReferenceSource::None;
    ReferenceQuality quality{};
    const void* referenceView = nullptr;
    const SurfaceMap* surfaceMap = nullptr;
    const SurfaceFrame* orderedReferenceFrame = nullptr;
    Eigen::Matrix4f orderedReferencePose = Eigen::Matrix4f::Identity();
    bool orderedReferencePoseValid = false;
    bool supportsLargeUpdateRecovery = false;
    bool selectedFromGuideFrame = false;
};

} // namespace aidite::slam::tracking_v3
