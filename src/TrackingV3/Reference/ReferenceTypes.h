#pragma once

#include "TrackingV3/TrackingTypes.h"

#include <Eigen/Core>

#include <cstddef>
#include <cstdint>

namespace aidite::slam::tracking_v3 {

class SurfaceMap;
class SurfaceFrame;

enum class ReferenceRequestAnchorSource : uint8_t {
    Unknown = 0,
    AcceptedState = 1,
    ReferenceAnchor = 2,
    CommittedAcceptedRecord = 3,
};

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
    ReferenceRequestAnchorSource lastAcceptedAnchorSource =
        ReferenceRequestAnchorSource::Unknown;
    int acceptedStateFrameId = -1;
    int referenceAnchorFrameId = -1;
    int committedAcceptedFrameId = -1;
    bool guideFrameAvailable = false;
    bool forceUnguidedRaycast = false;
    bool allowReferenceRescue = true;
    bool requireNativeLegacyReference = false;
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

enum class ReferenceSelectionKind : uint8_t {
    Unknown,
    Requested,
    Rescue,
    Fallback,
};

enum class ReferenceNativeViewKind : uint8_t {
    None,
    LegacyPointImage,
};

struct ReferenceProvenance {
    ReferenceSource requestedSource = ReferenceSource::None;
    ReferenceSelectionKind selectionKind = ReferenceSelectionKind::Unknown;
    bool diagnosticOnly = false;
    bool riskRejected = false;
    bool qualityRejected = false;
    int contributingFrameCount = 0;
    int groundedFrameCount = 0;
    int provisionalFrameCount = 0;
    std::size_t pointCount = 0;
};

struct ReferenceResult {
    int frameId = -1;
    ReferenceSource source = ReferenceSource::None;
    ReferenceQuality quality{};
    ReferenceProvenance provenance{};
    const void* referenceView = nullptr;
    const void* nativeReferenceView = nullptr;
    ReferenceNativeViewKind nativeReferenceViewKind =
        ReferenceNativeViewKind::None;
    const SurfaceMap* surfaceMap = nullptr;
    const SurfaceFrame* orderedReferenceFrame = nullptr;
    Eigen::Matrix4f orderedReferencePose = Eigen::Matrix4f::Identity();
    bool orderedReferencePoseValid = false;
    bool supportsLargeUpdateRecovery = false;
    bool selectedFromGuideFrame = false;
};

} // namespace aidite::slam::tracking_v3
