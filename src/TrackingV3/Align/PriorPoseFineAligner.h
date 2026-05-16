#pragma once

#include "TrackingV3/Align/FineAligner.h"

#include <vector>

namespace aidite::slam::tracking_v3 {

struct PriorPoseFineAlignerOptions {
    int maxIterations = 4;
    int minCorrespondences = 24;
    int maxSourcePoints = 1400;
    int maxReferencePoints = 9000;
    double maxCorrespondenceDistanceMm = 3.0;
    double trimResidualPercentile = 0.85;
    double convergenceTranslationMm = 0.01;
    double convergenceRotationRad = 0.0005;
    double maxPoseUpdateTranslationMm = 8.0;
    double maxPoseUpdateRotationRad = 0.35;
    bool fallbackToInitialPoseOnLargeUpdate = true;
    bool preferPointToPlane = true;
    bool fallbackToPointToPoint = true;
    double pointToPlaneRequiredResidualRatio = 0.98;
    bool enablePclGicp = false;
    bool adoptPclGicp = false;
    int pclGicpMaxReferencePoints = 9000;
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
    int lastIterationCount = 0;
    int lastCorrespondenceCount = 0;
    double lastResidual = 0.0;
    double lastOverlap = 0.0;
    double lastConfidence = 0.0;
    double lastPoseUpdateTranslationMm = 0.0;
    double lastPoseUpdateRotationRad = 0.0;
    int initialPoseFallbackCount = 0;
    int rejectedLargeUpdateCount = 0;
    int pointToPlaneCandidateCount = 0;
    int pointToPlaneCount = 0;
    int pointToPointFallbackCount = 0;
    int pclGicpCandidateCount = 0;
    int pclGicpCount = 0;
    int pclGicpFallbackCount = 0;
    int pclGicpFailedCount = 0;
    int pclGicpRejectedDisabledCount = 0;
    int pclGicpRejectedResidualCount = 0;
    int pclGicpRejectedPoseUpdateCount = 0;
    int pclGicpRejectedUpdateGrowthCount = 0;
    int pclGicpRejectedOverlapCount = 0;
    int pclGicpRejectedCorrespondenceCount = 0;
    int pclGicpInternalUnavailableCount = 0;
};

struct PriorPoseFineAlignerFrameDiagnostic {
    int frameId = -1;
    TrackingStatusCode status = TrackingStatusCode::NotImplemented;
    MotionPriorSource priorSource = MotionPriorSource::None;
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
    bool pointToPlaneUsed = false;
    bool pointToPointFallbackUsed = false;
    bool pclGicpAttempted = false;
    bool pclGicpUsed = false;
    bool pclGicpFallbackUsed = false;
    bool pclGicpFailed = false;
    AlignmentCandidateDecision pclGicpDecision = AlignmentCandidateDecision::None;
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
};

class PriorPoseFineAligner final : public FineAligner {
public:
    PriorPoseFineAligner() = default;
    explicit PriorPoseFineAligner(PriorPoseFineAlignerOptions options);

    TrackingResult<AlignmentResult> align(const AlignmentRequest& request) override;

    const PriorPoseFineAlignerSummary& summary() const noexcept;
    const std::vector<PriorPoseFineAlignerFrameDiagnostic>& frameDiagnostics() const noexcept;
    void reset() noexcept;

private:
    void recordDiagnostic(const AlignmentRequest& request,
                          const AlignmentResult& result);

    PriorPoseFineAlignerOptions options_{};
    PriorPoseFineAlignerSummary summary_{};
    std::vector<PriorPoseFineAlignerFrameDiagnostic> frameDiagnostics_{};
};

} // namespace aidite::slam::tracking_v3
