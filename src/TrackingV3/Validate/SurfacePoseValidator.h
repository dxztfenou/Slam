#pragma once

#include "TrackingV3/Validate/PoseValidator.h"

#include <cstddef>

namespace aidite::slam::tracking_v3 {

struct SurfacePoseValidatorOptions {
    double minConfidence = 0.02;
    double minOverlap = 0.08;
    int minCorrespondenceCount = 48;
    double maxResidualMm = 2.5;
    double maxPoseUpdateTranslationMm = 30.0;
    double maxPoseUpdateRotationRad = 0.75;
    double maxUngroundedReferencePoseUpdateTranslationMm = 0.0;
    double maxUngroundedReferencePoseUpdateRotationRad = 0.0;
    double maxUngroundedReferenceStepFromLastAcceptedTranslationMm = 0.0;
    double maxUngroundedReferenceStepFromLastAcceptedRotationRad = 0.0;
    int minUngroundedReferenceStepFromLastAcceptedFrameGap = 0;
    double maxStaleAcceptedPoseStepFromLastAcceptedTranslationMm = 0.0;
    double maxStaleAcceptedPoseStepFromLastAcceptedRotationRad = 0.0;
    int minStaleAcceptedPoseStepFromLastAcceptedFrameGap = 0;
    double maxGroundedReferencePoseUpdateTranslationMm = 16.0;
    double maxGroundedReferencePoseUpdateRotationRad = 0.50;
    double maxPclGicpRecoveryPoseUpdateTranslationMm = 32.0;
    double maxPclGicpRecoveryPoseUpdateRotationRad = 0.75;
    int minLargeStepCorrespondenceCount = 0;
    double largeStepLowCorrespondenceTranslationMm = 0.0;
    double largeStepLowCorrespondenceRotationRad = 0.0;
    std::size_t minFrameValidPointCount = 0;
    double minFrameValidRatio = 0.001;
    bool allowBootstrapWithoutGeometry = true;
    bool requireStableAlignment = true;
    bool acceptStableLegacyIcpTrackingPose = true;
};

struct SurfacePoseValidatorSummary {
    int evaluatedCount = 0;
    int acceptedCount = 0;
    int rejectedCount = 0;
    int bootstrapAcceptedCount = 0;
    int lowConfidenceCount = 0;
    int lowOverlapCount = 0;
    int lowCorrespondenceCount = 0;
    int highResidualCount = 0;
    int largeJumpCount = 0;
    int staleAcceptedPoseRestartCount = 0;
    int largeStepLowCorrespondenceCount = 0;
    int ungroundedReferenceLargeUpdateCount = 0;
    int groundedReferenceLargeUpdateCount = 0;
    int pclGicpRecoveryLargeUpdateCount = 0;
    int lowFrameQualityCount = 0;
    int lowFramePointCount = 0;
    int unstableAlignmentCount = 0;
    int legacyIcpTrackingAcceptedCount = 0;
    TrackingDecisionType lastDecisionType = TrackingDecisionType::Dropped;
    TrackingRiskReason lastReason = TrackingRiskReason::None;
    double lastResidual = 0.0;
    double lastOverlap = 0.0;
    int lastCorrespondenceCount = 0;
    double lastConfidence = 0.0;
    double lastPoseUpdateTranslationMm = 0.0;
    double lastPoseUpdateRotationRad = 0.0;
    double lastUngroundedReferenceStepFromLastAcceptedTranslationMm = 0.0;
    double lastUngroundedReferenceStepFromLastAcceptedRotationRad = 0.0;
    int lastUngroundedReferenceFrameGap = 0;
    double lastStaleAcceptedPoseStepFromLastAcceptedTranslationMm = 0.0;
    double lastStaleAcceptedPoseStepFromLastAcceptedRotationRad = 0.0;
    int lastStaleAcceptedPoseFrameGap = 0;
    double lastGroundedReferencePoseUpdateTranslationMm = 0.0;
    double lastGroundedReferencePoseUpdateRotationRad = 0.0;
    double lastPclGicpRecoveryPoseUpdateTranslationMm = 0.0;
    double lastPclGicpRecoveryPoseUpdateRotationRad = 0.0;
    std::size_t lastFrameValidPointCount = 0;
    double lastFrameValidRatio = 0.0;
};

class SurfacePoseValidator final : public PoseValidator {
public:
    SurfacePoseValidator() = default;
    explicit SurfacePoseValidator(SurfacePoseValidatorOptions options);

    TrackingResult<TrackingDecision> decide(const ValidationInput& input) override;
    const SurfacePoseValidatorOptions& options() const noexcept;
    const SurfacePoseValidatorSummary& summary() const noexcept;
    void reset() noexcept;

private:
    SurfacePoseValidatorOptions options_{};
    SurfacePoseValidatorSummary summary_{};
};

} // namespace aidite::slam::tracking_v3
