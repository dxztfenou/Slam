#pragma once

#include "TrackingV3/Validate/PoseValidator.h"

namespace aidite::slam::tracking_v3 {

struct SurfacePoseValidatorOptions {
    double minConfidence = 0.02;
    double minOverlap = 0.08;
    int minCorrespondenceCount = 48;
    double maxResidualMm = 2.5;
    double maxPoseUpdateTranslationMm = 30.0;
    double maxPoseUpdateRotationRad = 0.75;
    double minFrameValidRatio = 0.001;
    bool allowBootstrapWithoutGeometry = true;
    bool requireStableAlignment = true;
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
    int lowFrameQualityCount = 0;
    int unstableAlignmentCount = 0;
    TrackingDecisionType lastDecisionType = TrackingDecisionType::Dropped;
    TrackingRiskReason lastReason = TrackingRiskReason::None;
    double lastResidual = 0.0;
    double lastOverlap = 0.0;
    int lastCorrespondenceCount = 0;
    double lastConfidence = 0.0;
    double lastPoseUpdateTranslationMm = 0.0;
    double lastPoseUpdateRotationRad = 0.0;
    double lastFrameValidRatio = 0.0;
};

class SurfacePoseValidator final : public PoseValidator {
public:
    SurfacePoseValidator() = default;
    explicit SurfacePoseValidator(SurfacePoseValidatorOptions options);

    TrackingResult<TrackingDecision> decide(const ValidationInput& input) override;
    const SurfacePoseValidatorSummary& summary() const noexcept;
    void reset() noexcept;

private:
    SurfacePoseValidatorOptions options_{};
    SurfacePoseValidatorSummary summary_{};
};

} // namespace aidite::slam::tracking_v3
