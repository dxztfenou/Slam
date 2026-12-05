#pragma once

#include "TrackingV3/TrackingStatusCode.h"
#include "TrackingV3/TrackingTypes.h"
#include "TrackingV3/Quality/FrameQualityTypes.h"
#include "TrackingV3/Align/AlignmentTypes.h"

#include <Eigen/LU>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <optional>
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

enum class ReLOCFineIcpExitCause : uint8_t {
    NotRun,
    InputInvalid,
    LegacyCoreRejected,
    LegacyQualityCheckRejected,
    LegacyUnstable,
    AdapterResidualGate,
    CandidateFacts,
};

enum class ReLOCRawFeatureStage : uint8_t {
    NotRun,
    Preparation,
    Descriptor,
    Matching,
    Hough,
    Ransac,
    Transform,
};

struct ReLOCRawFeatureDiagnostics {
    bool preparationSucceeded = false;
    ReLOCRawFeatureStage stage = ReLOCRawFeatureStage::NotRun;
    int mapMeshVertexCount = 0;
    int mapMeshFaceCount = 0;
    uint64_t mapMeshVertexOrderFingerprint = 0;
    uint64_t mapMeshVertexSetFingerprint = 0;
    uint64_t mapMeshTriangleOrderFingerprint = 0;
    uint64_t mapMeshTriangleSetFingerprint = 0;
    int mapFeatureCount = 0;
    int frameFeatureCount = 0;
    int mapDescriptorCount = 0;
    int frameDescriptorCount = 0;
    int mapDescriptorLength = 0;
    int frameDescriptorLength = 0;
    uint64_t mapFeatureOrderHash = 0;
    uint64_t frameFeatureOrderHash = 0;
    uint64_t mapFeatureSetHash = 0;
    uint64_t frameFeatureSetHash = 0;
    uint64_t mapFeaturePositionOrderHash = 0;
    uint64_t frameFeaturePositionOrderHash = 0;
    uint64_t mapFeatureReferenceFrameOrderHash = 0;
    uint64_t frameFeatureReferenceFrameOrderHash = 0;
    uint64_t mapFeatureScalarOrderHash = 0;
    uint64_t frameFeatureScalarOrderHash = 0;
    uint64_t mapDescriptorValueOrderHash = 0;
    uint64_t frameDescriptorValueOrderHash = 0;
    int rawMatchCount = 0;
    int houghMaximaCount = 0;
    int houghSupportCount = 0;
    int ransacConsensusCount = 0;
    double ransacConsensusRatio = 0.0;
    uint64_t ransacConsensusIndexOrderHash = 0;
    uint64_t ransacConsensusIndexSetHash = 0;
    uint64_t ransacConsensusMatchOrderHash = 0;
    uint64_t ransacConsensusMatchSetHash = 0;
    uint64_t ransacConsensusMatchIdentityOrderHash = 0;
    uint64_t ransacConsensusMatchIdentitySetHash = 0;
    uint64_t ransacConsensusMatchScoreOrderHash = 0;
    uint64_t ransacConsensusTargetPointOrderHash = 0;
    uint64_t ransacConsensusReferencePointOrderHash = 0;
    int transformSlotCount = 0;
    int validTransformCount = 0;
    bool rawTransformValid = false;
    Eigen::Matrix4f rawTransform = Eigen::Matrix4f::Identity();
};

struct ReLOCRefinementInputDiagnostics {
    int raycastOrderedPointSlotCount = 0;
    uint64_t raycastOrderedPositionFingerprint = 0;
    uint64_t raycastOrderedNormalFingerprint = 0;
    uint64_t raycastOrderedValidityFingerprint = 0;
    bool nativeFixedPointImageUsed = false;
    int fixedPointImageSlotCount = 0;
    int fixedParticleValidCount = 0;
    uint64_t fixedPointImageMetadataFingerprint = 0;
    uint64_t fixedPointImagePositionFingerprint = 0;
    uint64_t fixedPointImageNormalFingerprint = 0;
    uint64_t fixedPointImageWeightFingerprint = 0;
    uint64_t fixedPointImageFingerprint = 0;
    int movingPointImageSlotCount = 0;
    int movingParticleValidCount = 0;
    uint64_t movingPointImageMetadataFingerprint = 0;
    uint64_t movingPointImagePositionFingerprint = 0;
    uint64_t movingPointImageNormalFingerprint = 0;
    uint64_t movingPointImageWeightFingerprint = 0;
    uint64_t movingPointImageFingerprint = 0;
};

struct ReLOCFrameMeshDiagnostics {
    int inputPointSlotCount = 0;
    int inputValidPointCount = 0;
    uint64_t inputPositionFingerprint = 0;
    uint64_t inputNormalFingerprint = 0;
    uint64_t inputWeightFingerprint = 0;
    uint64_t treeShiftFingerprint = 0;
    int tsdfLeafCount = 0;
    uint64_t tsdfLeafCoordinateOrderFingerprint = 0;
    uint64_t tsdfLeafCoordinateSetFingerprint = 0;
    uint64_t tsdfLeafDataOrderFingerprint = 0;
    uint64_t tsdfLeafDataSetFingerprint = 0;
    int rawMeshVertexCount = 0;
    int rawMeshFaceCount = 0;
    uint64_t rawMeshVertexOrderFingerprint = 0;
    uint64_t rawMeshVertexSetFingerprint = 0;
    uint64_t rawMeshTriangleOrderFingerprint = 0;
    uint64_t rawMeshTriangleSetFingerprint = 0;
    int canonicalMeshVertexCount = 0;
    int canonicalMeshFaceCount = 0;
    uint64_t canonicalMeshVertexOrderFingerprint = 0;
    uint64_t canonicalMeshVertexSetFingerprint = 0;
    uint64_t canonicalMeshTriangleOrderFingerprint = 0;
    uint64_t canonicalMeshTriangleSetFingerprint = 0;
};

struct ReLOCFineHypothesisDiagnostics {
    bool attempted = false;
    bool initialCurrentToReferencePoseValid = false;
    Eigen::Matrix4f initialCurrentToReferencePose = Eigen::Matrix4f::Identity();
    bool refinedCurrentToReferencePoseValid = false;
    Eigen::Matrix4f refinedCurrentToReferencePose = Eigen::Matrix4f::Identity();
    bool worldPoseValid = false;
    Eigen::Matrix4f worldPose = Eigen::Matrix4f::Identity();
    double residual = 0.0;
    double overlap = 0.0;
    int firstCorrespondenceCount = -1;
    int finalCorrespondenceCount = 0;
    int retVal = 0;
    int coreRetVal = -1;
    int postCheckRetVal = -1;
    bool candidateValid = false;
    ReLOCFineIcpExitCause exitCause = ReLOCFineIcpExitCause::NotRun;
};

struct ReLOCPoseDelta {
    double translationMm = 0.0;
    double rotationRad = 0.0;
};

inline ReLOCPoseDelta reLOCPoseDelta(const Eigen::Matrix4f& from,
                                     const Eigen::Matrix4f& to) noexcept
{
    const Eigen::Matrix4f relative = to * from.inverse();
    ReLOCPoseDelta delta;
    delta.translationMm = static_cast<double>(
        relative.block<3, 1>(0, 3).norm());
    const float cosine = std::clamp(
        (relative.block<3, 3>(0, 0).trace() - 1.0F) * 0.5F,
        -1.0F,
        1.0F);
    delta.rotationRad = std::acos(static_cast<double>(cosine));
    return delta;
}

struct ReLOCPoseChainDiagnostics {
    bool featureWorldPoseValid = false;
    Eigen::Matrix4f featureWorldPose = Eigen::Matrix4f::Identity();
    bool raycastReferenceWorldPoseValid = false;
    Eigen::Matrix4f raycastReferenceWorldPose = Eigen::Matrix4f::Identity();
    bool particleCurrentToReferencePoseValid = false;
    Eigen::Matrix4f particleCurrentToReferencePose = Eigen::Matrix4f::Identity();
    bool fineInitialCurrentToReferencePoseValid = false;
    Eigen::Matrix4f fineInitialCurrentToReferencePose = Eigen::Matrix4f::Identity();
    bool fineResultCurrentToReferencePoseValid = false;
    Eigen::Matrix4f fineResultCurrentToReferencePose = Eigen::Matrix4f::Identity();
    bool finalWorldPoseValid = false;
    Eigen::Matrix4f finalWorldPose = Eigen::Matrix4f::Identity();
    ReLOCPoseDelta featureDeltaFromLastAccepted{};
    ReLOCPoseDelta raycastPoseDeltaFromFeature{};
    ReLOCPoseDelta particleDeltaFromFeature{};
    ReLOCPoseDelta fineDeltaFromParticle{};
    ReLOCPoseDelta fineInitialRelativeCompositionError{};
    ReLOCPoseDelta fineResultRelativeCompositionError{};
    ReLOCPoseDelta finalWorldRecompositionError{};
};

struct ReLOCRequest {
    int frameId = -1;
    TrackingRiskReason triggerReason = TrackingRiskReason::None;
    int candidateLimit = 1;
    ReferenceSource referenceSource = ReferenceSource::None;
    MotionPriorSource priorSource = MotionPriorSource::None;
    const SurfaceFrame* frame = nullptr;
    SurfaceMap* surfaceMap = nullptr;
    FrameQuality frameQuality{};
    int lastAcceptedFrameId = -1;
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
    int frameMeshBuildMode = 0;
    int frameMeshFallbackUsed = 0;
    ReLOCFrameMeshDiagnostics frameMeshDiagnostics{};
    int referenceValidCount = 0;
    int referenceSourceValidCount = 0;
    int referenceNativeValidCount = 0;
    double referenceOverlap = 0.0;
    double coarseResidual = 0.0;
    int coarseCorrespondenceCount = 0;
    bool coarseCorrespondenceIsSupportProxy = false;
    bool coarsePoseValid = false;
    double fineResidual = 0.0;
    double fineOverlap = 0.0;
    int fineCorrespondenceCount = 0;
    int fineInitialCorrespondenceCount = -1;
    int fineFinalCorrespondenceCount = 0;
    int fineFixedValidCount = 0;
    int fineMovingValidCount = 0;
    int fineMovingBoxDepthValidCount = 0;
    bool fineCandidateValid = false;
    int fineRetVal = 0;
    int fineCoreRetVal = -1;
    int finePostCheckRetVal = -1;
    ReLOCFineIcpExitCause fineExitCause = ReLOCFineIcpExitCause::NotRun;
    ReLOCRawFeatureDiagnostics rawFeature{};
    ReLOCRefinementInputDiagnostics refinementInput{};
    ReLOCFineHypothesisDiagnostics featurePoseFine{};
    ReLOCPoseChainDiagnostics poseChain{};
    // Native refined geometry for the confirmed pipeline transaction.
    std::optional<AlignmentResult> nativeAlignment;
    std::vector<ReLOCCandidate> candidates;
    ReLOCLogRecord log{};
};

} // namespace aidite::slam::tracking_v3
