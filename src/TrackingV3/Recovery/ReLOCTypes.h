#pragma once

#include "TrackingV3/TrackingStatusCode.h"
#include "TrackingV3/TrackingTypes.h"

#include <cstdint>
#include <vector>

namespace aidite::slam::tracking_v3 {

class SurfaceFrame;
class SurfaceMap;

enum class ReLOCLogLevel : uint8_t {
    Info,
    Warn,
    Error,
    Debug,
    Trace,
};

enum class ReLOCLogEvent : uint8_t {
    RecoveryRequested,
    RecoveryAccepted,
    RecoveryRejected,
};

enum class ReLOCFailureStage : uint8_t {
    None,
    Input,
    MapMesh,
    FrameMesh,
    FeatureReLOC,
    RaycastReference,
    CoarseAlignment,
    FineAlignment,
    Accepted,
};

enum class ReLOCCandidateSource : uint8_t {
    None,
    FeaturePose,
    CoarseAlignment,
    FineAlignment,
};

struct ReLOCRequest {
    int frameId = -1;
    TrackingRiskReason triggerReason = TrackingRiskReason::None;
    int candidateLimit = 1;
    ReferenceSource referenceSource = ReferenceSource::None;
    MotionPriorSource priorSource = MotionPriorSource::None;
    const SurfaceFrame* frame = nullptr;
    SurfaceMap* surfaceMap = nullptr;
    Eigen::Matrix4f lastAcceptedPose = Eigen::Matrix4f::Identity();
    bool lastAcceptedPoseValid = false;
    Eigen::Matrix4f rejectedPose = Eigen::Matrix4f::Identity();
    bool rejectedPoseValid = false;
    bool triggeredBySustainedLegacyIcpFailure = false;
    int legacyIcpFailureCount = 0;
    int legacyIcpRetVal = 0;
    double legacyIcpCandidateResidual = 0.0;
    double legacyIcpCandidateOverlap = 0.0;
    int legacyIcpCandidateCorrespondenceCount = 0;
    int legacyIcpFixedValidCount = 0;
    int legacyIcpMovingValidCount = 0;
};

struct ReLOCCandidate {
    int frameId = -1;
    ReLOCCandidateSource source = ReLOCCandidateSource::None;
    ReLOCFailureStage stage = ReLOCFailureStage::None;
    TrackingStatusCode status = TrackingStatusCode::NotImplemented;
    Eigen::Matrix4f pose = Eigen::Matrix4f::Identity();
    bool poseValid = false;
    double residual = 0.0;
    double overlap = 0.0;
    int correspondenceCount = 0;
    bool candidateValid = false;
    int retVal = 0;
    double selectedDelta = 0.0;
    bool selectable = false;
};

struct ReLOCLogRecord {
    ReLOCLogEvent event = ReLOCLogEvent::RecoveryRejected;
    ReLOCLogLevel level = ReLOCLogLevel::Info;
    int frameId = -1;
    TrackingRiskReason triggerReason = TrackingRiskReason::None;
    int candidateCount = 0;
    ReLOCCandidateSource selectedCandidateSource = ReLOCCandidateSource::None;
    double selectedDelta = 0.0;
    TrackingStatusCode status = TrackingStatusCode::NotImplemented;
};

struct ReLOCResult {
    int frameId = -1;
    TrackingStatusCode status = TrackingStatusCode::NotImplemented;
    bool accepted = false;
    Eigen::Matrix4f pose = Eigen::Matrix4f::Identity();
    bool poseValid = false;
    double residual = 0.0;
    double overlap = 0.0;
    int correspondenceCount = 0;
    int candidateCount = 0;
    ReLOCCandidateSource selectedCandidateSource = ReLOCCandidateSource::None;
    double selectedDelta = 0.0;
    ReLOCFailureStage failureStage = ReLOCFailureStage::None;
    int mapMeshVertexCount = 0;
    int mapMeshFaceCount = 0;
    uint64_t recoveryProjectionConsumedOrdinal = 0;
    int recoveryProjectionIntegrationAttemptCount = 0;
    int recoveryProjectionIntegrationSuccessCount = 0;
    int recoveryProjectionLastConsumedFrameId = -1;
    int frameMeshVertexCount = 0;
    int frameMeshFaceCount = 0;
    int referenceValidCount = 0;
    int referenceSourceValidCount = 0;
    int referenceNativeValidCount = 0;
    double referenceOverlap = 0.0;
    double coarseResidual = 0.0;
    int coarseCorrespondenceCount = 0;
    bool coarsePoseValid = false;
    double fineResidual = 0.0;
    double fineOverlap = 0.0;
    int fineCorrespondenceCount = 0;
    int fineFixedValidCount = 0;
    int fineMovingValidCount = 0;
    bool fineCandidateValid = false;
    int fineRetVal = 0;
    std::vector<ReLOCCandidate> candidates;
    ReLOCLogRecord log{};
};

} // namespace aidite::slam::tracking_v3
