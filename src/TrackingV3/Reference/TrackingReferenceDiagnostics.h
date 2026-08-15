#pragma once

#include "TrackingV3/Reference/ReferenceTypes.h"
#include "TrackingV3/TrackingStatusCode.h"
#include "TrackingV3/TrackingTypes.h"

#include <cstddef>
#include <cstdint>

namespace aidite::slam::tracking_v3 {

enum class TrackingFusionReferenceCandidate : uint8_t {
    None = 0,
    PointMap = 1,
    MeshPatch = 2,
    TsdfRaycast = 3,
    GuideFrame = 4,
    MapProjective = 5,
};

enum class TrackingFusionReferenceDecision : uint8_t {
    None = 0,
    NotEvaluated = 1,
    MissingContext = 2,
    CandidateFailed = 3,
    QualityRejected = 4,
    LowSourceSupport = 5,
    PointMapBetter = 6,
    RiskRejected = 7,
    DiagnosticOnly = 8,
    Adopted = 9,
    Fallback = 10,
};

struct TrackingFusionReferenceFrameDiagnostic {
    int frameId = -1;
    ReferenceSource requestedSource = ReferenceSource::None;
    bool predictedPoseValid = false;
    MotionPriorSource predictedPoseSource = MotionPriorSource::None;
    double predictedPoseConfidence = 0.0;
    bool lastAcceptedPoseValid = false;
    int lastAcceptedFrameId = -1;
    ReferenceRequestAnchorSource lastAcceptedAnchorSource =
        ReferenceRequestAnchorSource::Unknown;
    int acceptedStateFrameId = -1;
    int referenceAnchorFrameId = -1;
    int committedAcceptedFrameId = -1;
    bool allowReferenceRescue = true;
    bool requireNativeLegacyReference = false;
    int raycastViewPoseSource = 0;
    bool dedicatedNativeReferenceMapRequested = false;
    bool dedicatedNativeReferenceMapFallbackUsed = false;
    TrackingFusionReferenceCandidate selectedCandidate =
        TrackingFusionReferenceCandidate::None;
    ReferenceSource selectedSource = ReferenceSource::None;
    TrackingStatusCode selectedStatus = TrackingStatusCode::NotImplemented;
    bool selectedNativeReferenceAvailable = false;
    ReferenceNativeViewKind selectedNativeReferenceKind =
        ReferenceNativeViewKind::None;
    bool selectedOrderedReferenceFrameAvailable = false;
    bool selectedOrderedReferencePoseValid = false;

    bool pointMapEvaluated = false;
    TrackingStatusCode pointMapStatus = TrackingStatusCode::NotImplemented;
    int pointMapValidCount = 0;
    double pointMapOverlap = 0.0;
    TrackingFusionReferenceDecision pointMapDecision =
        TrackingFusionReferenceDecision::NotEvaluated;

    bool meshEvaluated = false;
    TrackingStatusCode meshStatus = TrackingStatusCode::NotImplemented;
    int meshValidCount = 0;
    double meshOverlap = 0.0;
    TrackingFusionReferenceDecision meshDecision =
        TrackingFusionReferenceDecision::NotEvaluated;

    bool tsdfRaycastEvaluated = false;
    TrackingStatusCode tsdfRaycastStatus = TrackingStatusCode::NotImplemented;
    int tsdfRaycastValidCount = 0;
    int tsdfRaycastSourceValidCount = 0;
    int tsdfRaycastTemplateValidCount = 0;
    int tsdfRaycastNativeValidCount = 0;
    int tsdfRaycastGuidePointCount = 0;
    int tsdfRaycastGuideSource = 0;
    double tsdfRaycastOverlap = 0.0;
    TrackingFusionReferenceDecision tsdfRaycastDecision =
        TrackingFusionReferenceDecision::NotEvaluated;

    bool guideEvaluated = false;
    TrackingStatusCode guideStatus = TrackingStatusCode::NotImplemented;
    int guideValidCount = 0;
    double guideOverlap = 0.0;
    double guideStepMm = 0.0;
    double guideStepRad = 0.0;
    int guideConsecutive = 0;
    bool guideStaleRestartRecovery = false;
    TrackingFusionReferenceDecision guideDecision =
        TrackingFusionReferenceDecision::NotEvaluated;

    bool mapProjectiveEvaluated = false;
    TrackingStatusCode mapProjectiveStatus = TrackingStatusCode::NotImplemented;
    int mapProjectiveValidCount = 0;
    double mapProjectiveOverlap = 0.0;
    int mapProjectiveFrameCount = 0;
    int mapProjectiveFusionEligibleFrameCount = 0;
    int mapProjectiveGroundedFrameCount = 0;
    int mapProjectiveProvisionalFrameCount = 0;
    std::size_t mapProjectivePointCount = 0;
    double mapProjectiveStepMm = 0.0;
    double mapProjectiveStepRad = 0.0;
    TrackingFusionReferenceDecision mapProjectiveDecision =
        TrackingFusionReferenceDecision::NotEvaluated;
};

} // namespace aidite::slam::tracking_v3
