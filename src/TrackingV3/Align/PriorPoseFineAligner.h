#pragma once

#include "TrackingV3/Align/FineAligner.h"

#include <cstddef>
#include <memory>
#include <vector>

namespace aidite::slam::tracking_v3 {

class LegacyIcpReferenceAligner;
class CudaColoredFineAligner;
class CudaTsdfSurfaceState;
struct LegacyIcpReferenceResultCache;
struct OrderedReferencePixelCache;

struct PriorPoseFineAlignerOptions {
    bool useCudaColoredDirectTsdf = false;
    int coloredIterations = 8;
    double coloredPhotoScale = 5.0;
    int maxIterations = 4;
    int minCorrespondences = 24;
    int maxSourcePoints = 8000;
    int maxReferencePoints = 30000;
    double maxCorrespondenceDistanceMm = 3.0;
    double trimResidualPercentile = 0.85;
    double convergenceTranslationMm = 0.01;
    double convergenceRotationRad = 0.0005;
    double maxPoseUpdateTranslationMm = 8.0;
    double maxPoseUpdateRotationRad = 0.35;
    bool fallbackToInitialPoseOnLargeUpdate = false;
    bool preferPointToPlane = true;
    bool fallbackToPointToPoint = false;
    double pointToPlaneRequiredResidualRatio = 0.98;
    bool useInitialGeometryFastAccept = false;
    bool useCoarseInitialGeometryFastAccept = false;
    bool useOrderedReferenceIcp = false;
    bool selectOrderedReferenceIcp = false;
    bool evaluateNonPreferredOrderedReferenceIcp = true;
    bool useLegacyProjectiveGuideAlignment = false;
    bool selectLegacyProjectiveGuideAlignment = true;
    bool legacyProjectiveFallbackToPointToPoint = true;
    int legacyProjectiveStridePx = 2;
    int legacyProjectiveSearchRadiusPx = 2;
    int legacyProjectiveMinCorrespondences = 800;
    double legacyProjectiveMaxCorrespondenceDistanceMm = 3.0;
    double legacyProjectiveMaxResidualMm = 1.2;
    double legacyProjectiveMinOverlap = 0.08;
    double legacyProjectiveMinNormalDot = 0.0;
    double legacyProjectiveMaxPoseUpdateTranslationMm = 3.0;
    double legacyProjectiveMaxPoseUpdateRotationRad = 0.0;
    double legacyProjectiveMaxStepFromLastAcceptedTranslationMm = 1.5;
    double legacyProjectiveMaxStepFromLastAcceptedRotationRad = 0.035;
    int legacyProjectiveMaxStepFromLastAcceptedFrameGap = 1;
    bool useLegacyIcpReferenceAlignment = false;
    bool selectLegacyIcpReferenceAlignment = true;
    int legacyIcpIterations = 15;
    int legacyIcpFixedIterations = 1;
    int legacyIcpCodeNum = 1;
    Eigen::Vector2f legacyIcpDistanceMm = Eigen::Vector2f(5.0F, 5.0F);
    float legacyIcpResidualThresholdMm = 0.6F;
    float legacyIcpResidualThresholdMaxMm = 0.06F;
    Eigen::Vector2f legacyIcpRataRay = Eigen::Vector2f(0.2F, 0.4F);
    float legacyIcpRataRayMax = 0.5F;
    Eigen::Vector2f legacyIcpCorrDeleteRatio = Eigen::Vector2f(0.85F, 0.85F);
    Eigen::Vector2f legacyIcpViewBoxMm = Eigen::Vector2f(90.0F, 115.0F);
    bool legacyIcpUseBoxDepth = true;
    int legacyParticleReferencePointSampleCount = 1500;
    float legacyParticleReferenceInterDistanceMm = 200.0F;
    int legacyParticleReferenceInterNum = 4;
    int legacyParticleReferenceCodeNum = 1;
    float legacyParticleReferenceCorrRatio = 0.20F;
    float legacyParticleReferenceCorrDeleteRatio = 0.50F;
    int legacyParticleReferenceSampleX = 2;
    int legacyParticleReferenceSampleY = 2;
    Eigen::Vector2f legacyParticleReferenceLeftUpCoor =
        Eigen::Vector2f(-0.5F, -0.5F);
    double legacyParticleReferenceMaxResidualMm = 12.0;
    double legacyParticleReferenceMaxPoseUpdateTranslationMm = 35.0;
    double legacyParticleReferenceMaxPoseUpdateRotationRad = 0.75;
    bool legacyParticleReferenceUsePredictedPoseSearchCenter = false;
    bool legacyParticleReferenceAllowParticleFallbackPredictedPoseSearchCenter =
        true;
    bool legacyParticleReferenceAllowNonContiguousParticleFallbackPredictedPoseSearchCenter =
        true;
    bool usePclGicp = false;
    bool selectPclGicp = false;
    bool pclGicpRequireGroundedReference = true;
    bool selectPclGicpOnLargeInternalUpdate = false;
    bool selectPclGicpRecovery = false;
    bool selectGroundedLargeUpdateRecovery = true;
    double groundedLargeUpdateMaxResidualMm = 1.2;
    double groundedLargeUpdateMinOverlap = 0.20;
    int groundedLargeUpdateMinCorrespondences = 160;
    double pclGicpRecoveryMaxResidualMm = 1.2;
    double pclGicpRecoveryMinOverlap = 0.20;
    int pclGicpRecoveryMinCorrespondences = 160;
    double pclGicpRecoveryRequiredResidualRatio = 0.75;
    double pclGicpRecoveryMaxPoseUpdateTranslationMm = 25.0;
    double pclGicpRecoveryMaxPoseUpdateRotationRad = 0.45;
    double pclGicpRecoveryMaxStepFromLastAcceptedTranslationMm = 9.0;
    double pclGicpRecoveryMaxStepFromLastAcceptedRotationRad = 0.75;
    int pclGicpMaxReferencePoints = 30000;
    int pclGicpCorrespondenceRandomness = 12;
    double pclGicpRequiredResidualRatio = 0.98;
    double pclGicpFitnessEpsilon = 1.0e-5;
    double pclGicpMaxPoseUpdateTranslationMm = 8.0;
    double pclGicpMaxPoseUpdateRotationRad = 0.35;
    double pclGicpMaxExtraUpdateTranslationMm = 0.5;
    double pclGicpMaxExtraUpdateRotationRad = 0.03;
    double pclGicpMaxUpdateTranslationGrowthRatio = 1.05;
    double pclGicpMaxUpdateRotationGrowthRatio = 1.10;
    double pclGicpMinOverlapRatio = 0.98;
    double pclGicpMinCorrespondenceRatio = 0.95;
};

struct PriorPoseFineAlignerSummary {
    int alignmentCount = 0;
    int bootstrapCount = 0;
    int refinedCount = 0;
    int failedCount = 0;
    int cudaDirectCount = 0;
    int cudaPointToPlaneCount = 0;
    int cudaFineFailedCount = 0;
    std::size_t cudaPhotoCount = 0;
    int lastIterationCount = 0;
    int lastCorrespondenceCount = 0;
    double lastResidual = 0.0;
    double lastOverlap = 0.0;
    double lastConfidence = 0.0;
    double lastPoseUpdateTranslationMm = 0.0;
    double lastPoseUpdateRotationRad = 0.0;
    int initialPoseFallbackCount = 0;
    int rejectedLargeUpdateCount = 0;
    int groundedLargeUpdateRecoveryCount = 0;
    int pointToPlaneCandidateCount = 0;
    int pointToPlaneCount = 0;
    int pointToPointFallbackCount = 0;
    int initialGeometryFastAcceptCandidateCount = 0;
    int initialGeometryFastAcceptCount = 0;
    int initialGeometryFastAcceptRejectedCount = 0;
    int coarseInitialGeometryFastAcceptCandidateCount = 0;
    int coarseInitialGeometryFastAcceptCount = 0;
    int coarseInitialGeometryFastAcceptRejectedCount = 0;
    int orderedReferenceIcpCandidateCount = 0;
    int orderedReferenceIcpCount = 0;
    int orderedReferenceIcpFailedCount = 0;
    int orderedReferenceIcpSkippedNonPreferredCount = 0;
    int legacyProjectiveCandidateCount = 0;
    int legacyProjectiveCount = 0;
    int legacyProjectiveFallbackCount = 0;
    int legacyProjectiveFailedCount = 0;
    int legacyIcpCandidateCount = 0;
    int legacyIcpCount = 0;
    int legacyIcpFailedCount = 0;
    int legacyParticleReferenceCandidateCount = 0;
    int legacyParticleReferenceCount = 0;
    int legacyParticleReferenceFailedCount = 0;
    double lastLegacyParticleReferenceResidual = 0.0;
    int pclGicpCandidateCount = 0;
    int pclGicpCount = 0;
    int pclGicpRecoveryCount = 0;
    int pclGicpFallbackCount = 0;
    int pclGicpFailedCount = 0;
    int pclGicpRejectedDisabledCount = 0;
    int pclGicpRejectedResidualCount = 0;
    int pclGicpRejectedPoseUpdateCount = 0;
    int pclGicpRejectedUpdateGrowthCount = 0;
    int pclGicpRejectedOverlapCount = 0;
    int pclGicpRejectedCorrespondenceCount = 0;
    int pclGicpInternalUnavailableCount = 0;
    int pclGicpRejectedUngroundedCount = 0;
    double totalAlignSeconds = 0.0;
    double collectFramePointsSeconds = 0.0;
    double orderedReferenceSelectionSeconds = 0.0;
    double initialGeometrySeconds = 0.0;
    double orderedReferenceIcpSeconds = 0.0;
    double orderedReferenceIcpPrepareSeconds = 0.0;
    double orderedReferenceIcpAccessSeconds = 0.0;
    double orderedReferenceIcpSampleSeconds = 0.0;
    double orderedReferenceIcpReferencePixelSeconds = 0.0;
    double orderedReferenceIcpCollectSeconds = 0.0;
    double orderedReferenceIcpTrimSeconds = 0.0;
    double orderedReferenceIcpSolveSeconds = 0.0;
    double orderedReferenceIcpResidualSeconds = 0.0;
    double legacyProjectiveSeconds = 0.0;
    double legacyIcpSeconds = 0.0;
    double legacyIcpFixedPointImageSeconds = 0.0;
    double legacyIcpMovingPointImageSeconds = 0.0;
    double legacyIcpCoreSeconds = 0.0;
    double legacyIcpResultReadSeconds = 0.0;
    double competingRefinementSeconds = 0.0;
};

struct PriorPoseFineAlignerFrameDiagnostic {
    int frameId = -1;
    int attemptKind = 0;
    int parentAttemptKind = 0;
    bool alternatePriorHypothesis = false;
    TrackingStatusCode status = TrackingStatusCode::NotImplemented;
    MotionPriorSource priorSource = MotionPriorSource::None;
    ReferenceSource referenceSource = ReferenceSource::None;
    int referenceValidCount = 0;
    int referenceSourceValidCount = 0;
    ReferenceNativeViewKind referenceNativeViewKind =
        ReferenceNativeViewKind::None;
    bool referenceNativeViewAvailable = false;
    bool referenceOrderedFrameAvailable = false;
    bool referenceOrderedPoseValid = false;
    bool referenceSupportsLargeUpdateRecovery = false;
    std::size_t referencePointCount = 0;
    Eigen::Matrix4f initialPose = Eigen::Matrix4f::Identity();
    bool initialPoseValid = false;
    Eigen::Matrix4f refinedPose = Eigen::Matrix4f::Identity();
    bool refinedPoseValid = false;
    double residual = 0.0;
    double overlap = 0.0;
    int correspondenceCount = 0;
    int iterationCount = 0;
    double confidence = 0.0;
    double poseUpdateTranslationMm = 0.0;
    double poseUpdateRotationRad = 0.0;
    bool initialFromCoarseAlignment = false;
    CoarseAlignmentSource initialCoarseSource = CoarseAlignmentSource::None;
    ReferenceSource initialCoarseReferenceSource = ReferenceSource::None;
    int initialCoarseReferenceFrameId = -1;
    double initialCoarseResidual = 0.0;
    int initialCoarseCorrespondenceCount = 0;
    bool initialCoarseFineReferenceStepValid = false;
    double initialCoarseFineReferenceStepTranslationMm = 0.0;
    double initialCoarseFineReferenceStepRotationRad = 0.0;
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
    bool legacyIcpUsedNativeReference = false;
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

class PriorPoseFineAligner final : public FineAligner {
public:
    PriorPoseFineAligner();
    explicit PriorPoseFineAligner(PriorPoseFineAlignerOptions options);
    PriorPoseFineAligner(PriorPoseFineAlignerOptions options,
                        const CudaTsdfSurfaceState* cudaState);
    ~PriorPoseFineAligner() override;

    TrackingResult<AlignmentResult> align(const AlignmentRequest& request) override;
    TrackingResult<std::vector<AlignmentResult>> alignCandidates(
        const AlignmentRequest& request) override;

    const PriorPoseFineAlignerSummary& summary() const noexcept;
    const std::vector<PriorPoseFineAlignerFrameDiagnostic>& frameDiagnostics() const noexcept;
    void reset() noexcept;

private:
    void recordDiagnostic(const AlignmentRequest& request,
                          const AlignmentResult& result);

    PriorPoseFineAlignerOptions options_{};
    PriorPoseFineAlignerSummary summary_{};
    std::vector<PriorPoseFineAlignerFrameDiagnostic> frameDiagnostics_{};
    std::vector<AlignmentResult> lastAlignmentCandidates_{};
    std::unique_ptr<LegacyIcpReferenceAligner> legacyIcpReferenceAligner_{};
    std::unique_ptr<LegacyIcpReferenceResultCache> legacyIcpReferenceResultCache_{};
    std::unique_ptr<OrderedReferencePixelCache> orderedReferencePixelCache_{};
    std::unique_ptr<CudaColoredFineAligner> cudaColoredAligner_{};
};

} // namespace aidite::slam::tracking_v3
