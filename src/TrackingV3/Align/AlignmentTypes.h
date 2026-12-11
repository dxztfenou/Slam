#pragma once

#include "TrackingV3/Coarse/CoarseAlignmentTypes.h"
#include "TrackingV3/Reference/ReferenceTypes.h"
#include "TrackingV3/TrackingTypes.h"
#include "TrackingV3/TrackingStatusCode.h"

#include <Eigen/Core>

namespace aidite::slam::tracking_v3 {

class SurfaceFrame;
struct KinematicPrediction;
struct MatureSurfaceQuery;

enum class AlignmentCandidateDecision : int {
    None = 0,
    Disabled = 1,
    Adopted = 2,
    CandidateFailed = 3,
    ResidualNotImproved = 4,
    PoseUpdateTooLarge = 5,
    PoseUpdateRegressed = 6,
    OverlapRegressed = 7,
    CorrespondenceRegressed = 8,
    InternalUnavailable = 9,
    UngroundedReference = 10,
};

enum class AlignmentCandidateSource : int {
    None = 0,
    InitialPose = 1,
    InternalIcp = 2,
    OrderedReferenceIcp = 3,
    LegacyProjectiveGuide = 4,
    LegacyIcpReference = 5,
    PclGicp = 6,
    CudaColoredDirectTsdf = 7,
    CudaColoredPointToPlane = 8,
    CudaMatureSurfaceAnchor = 9,
};

constexpr bool isCudaColoredCandidate(AlignmentCandidateSource source) noexcept
{
    return source == AlignmentCandidateSource::CudaColoredDirectTsdf ||
           source == AlignmentCandidateSource::CudaColoredPointToPlane;
}

struct AlignmentRequest {
    int frameId = -1;
    int attemptKind = 0;
    int parentAttemptKind = 0;
    bool alternatePriorHypothesis = false;
    const SurfaceFrame* frame = nullptr;
    ReferenceResult reference{};
    Eigen::Matrix4f initialPose = Eigen::Matrix4f::Identity();
    bool initialPoseValid = false;
    const KinematicPrediction* kinematic = nullptr;
    const CoarseAlignmentResult* competingCoarseSeed = nullptr;
    const MatureSurfaceQuery* matureSurface = nullptr;
    Eigen::Matrix4f lastAcceptedPose = Eigen::Matrix4f::Identity();
    bool lastAcceptedPoseValid = false;
    int lastAcceptedFrameId = -1;
    const SurfaceFrame* lastAcceptedFrame = nullptr;
    MotionPriorSource priorSource = MotionPriorSource::None;
    ReferenceSource referenceSource = ReferenceSource::None;
    bool allowLegacyIcpReferenceRescue = false;
    bool diagnoseLegacyIcpReferenceAlignment = false;
    bool skipOrderedReferenceIcp = false;
    bool skipLegacyIcpReferenceAlignment = false;
    double initialConfidence = 0.0;
    double initialResidual = 0.0;
    double initialOverlap = 0.0;
    int initialCorrespondenceCount = 0;
    bool initialFromCoarseAlignment = false;
    CoarseAlignmentSource initialCoarseSource = CoarseAlignmentSource::None;
    ReferenceSource initialCoarseReferenceSource = ReferenceSource::None;
    int initialCoarseReferenceFrameId = -1;
};

struct AlignmentResult {
    int frameId = -1;
    TrackingStatusCode status = TrackingStatusCode::NotImplemented;
    AlignmentCandidateSource candidateSource = AlignmentCandidateSource::None;
    bool selectedCandidate = false;
    Eigen::Matrix4f pose = Eigen::Matrix4f::Identity();
    bool poseValid = false;
    double residual = 0.0;
    double overlap = 0.0;
    int correspondenceCount = 0;
    int iterationCount = 0;
    double confidence = 0.0;
    double poseUpdateTranslationMm = 0.0;
    double poseUpdateRotationRad = 0.0;
    bool stable = false;
    int cudaPhotoCount = 0;
    bool cudaKinematicVerified = false;
    double cudaInnovationSquared = 0.0;
    Eigen::Vector3f cudaWorkCenter = Eigen::Vector3f::Zero();
    int matureAnchorFrameId = -1;
    double matureAnchorRankRatio = 0.0;
    bool initialFromCoarseAlignment = false;
    CoarseAlignmentSource initialCoarseSource = CoarseAlignmentSource::None;
    ReferenceSource initialCoarseReferenceSource = ReferenceSource::None;
    int initialCoarseReferenceFrameId = -1;
    double initialCoarseResidual = 0.0;
    int initialCoarseCorrespondenceCount = 0;
    bool pointToPlaneUsed = false;
    bool pointToPointFallbackUsed = false;
    bool orderedReferenceIcpAttempted = false;
    bool orderedReferenceIcpUsed = false;
    bool orderedReferenceIcpFailed = false;
    bool orderedReferenceIcpCandidateValid = false;
    double orderedReferenceIcpCandidateResidual = 0.0;
    double orderedReferenceIcpCandidateOverlap = 0.0;
    int orderedReferenceIcpCandidateCorrespondenceCount = 0;
    int orderedReferenceIcpFixedValidCount = 0;
    int orderedReferenceIcpMovingValidCount = 0;
    double orderedReferenceIcpInitialStepTranslationMm = 0.0;
    double orderedReferenceIcpInitialStepRotationRad = 0.0;
    double orderedReferenceIcpPoseUpdateTranslationMm = 0.0;
    double orderedReferenceIcpPoseUpdateRotationRad = 0.0;
    int orderedReferenceIcpFailureCode = 0;
    bool legacyProjectiveAttempted = false;
    bool legacyProjectiveUsed = false;
    bool legacyProjectiveFallbackUsed = false;
    bool legacyProjectiveFailed = false;
    bool legacyProjectiveCandidateValid = false;
    double legacyProjectiveCandidateResidual = 0.0;
    double legacyProjectiveCandidateOverlap = 0.0;
    int legacyProjectiveCandidateCorrespondenceCount = 0;
    double legacyProjectiveCandidateStepFromLastAcceptedTranslationMm = 0.0;
    double legacyProjectiveCandidateStepFromLastAcceptedRotationRad = 0.0;
    int legacyProjectiveFailureCode = 0;
    bool legacyIcpAttempted = false;
    bool legacyIcpUsed = false;
    bool legacyIcpFailed = false;
    bool legacyIcpCandidateValid = false;
    double legacyIcpCandidateResidual = 0.0;
    double legacyIcpCandidateOverlap = 0.0;
    int legacyIcpCandidateCorrespondenceCount = 0;
    int legacyIcpFixedValidCount = 0;
    int legacyIcpMovingValidCount = 0;
    double legacyIcpInitialStepTranslationMm = 0.0;
    double legacyIcpInitialStepRotationRad = 0.0;
    int legacyIcpRetVal = 0;
    bool legacyIcpStable = false;
    double legacyIcpPoseUpdateTranslationMm = 0.0;
    double legacyIcpPoseUpdateRotationRad = 0.0;
    bool legacyParticleReferenceAttempted = false;
    bool legacyParticleReferenceUsed = false;
    bool legacyParticleReferenceFailed = false;
    double legacyParticleReferenceResidual = 0.0;
    double legacyParticleReferencePoseUpdateTranslationMm = 0.0;
    double legacyParticleReferencePoseUpdateRotationRad = 0.0;
    bool pclGicpAttempted = false;
    bool pclGicpUsed = false;
    bool pclGicpRecoveryUsed = false;
    bool pclGicpFallbackUsed = false;
    bool pclGicpFailed = false;
    AlignmentCandidateDecision pclGicpDecision = AlignmentCandidateDecision::None;
    bool largeUpdateRecoveryUsed = false;
    bool internalIcpValid = false;
    double internalIcpResidual = 0.0;
    double internalIcpOverlap = 0.0;
    int internalIcpCorrespondenceCount = 0;
    double internalIcpPoseUpdateTranslationMm = 0.0;
    double internalIcpPoseUpdateRotationRad = 0.0;
    bool pclGicpCandidateValid = false;
    double pclGicpCandidateResidual = 0.0;
    double pclGicpCandidateOverlap = 0.0;
    int pclGicpCandidateCorrespondenceCount = 0;
    double pclGicpCandidatePoseUpdateTranslationMm = 0.0;
    double pclGicpCandidatePoseUpdateRotationRad = 0.0;
    double pclGicpResidualRatio = 0.0;
    double pclGicpExtraPoseUpdateTranslationMm = 0.0;
    double pclGicpExtraPoseUpdateRotationRad = 0.0;
    double pclGicpRecoveryStepFromLastAcceptedTranslationMm = 0.0;
    double pclGicpRecoveryStepFromLastAcceptedRotationRad = 0.0;
    double competingCandidateStepFromLastAcceptedTranslationMm = 0.0;
    double competingCandidateStepFromLastAcceptedRotationRad = 0.0;
};

} // namespace aidite::slam::tracking_v3
