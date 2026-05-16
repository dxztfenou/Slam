#include "TrackingV3/Validate/SurfacePoseValidator.h"

#include <algorithm>

namespace aidite::slam::tracking_v3 {
namespace {

constexpr const char* kModule = "SurfacePoseValidator";

bool isBootstrapFrame(const ValidationInput& input,
                      const SurfacePoseValidatorOptions& options) noexcept
{
    return options.allowBootstrapWithoutGeometry &&
           input.referenceQuality.validCount == 0 &&
           input.alignment.iterationCount == 0 &&
           input.alignment.poseValid;
}

TrackingResult<TrackingDecision> makeRejectedResult(TrackingDecision decision,
                                                    TrackingRiskReason reason,
                                                    const char* detail)
{
    decision.type = TrackingDecisionType::RejectedRecoverable;
    decision.reason = reason;
    auto failure = TrackingResult<TrackingDecision>::failure(TrackingStatusCode::ComputeFailed,
                                                             kModule,
                                                             detail);
    failure.value = decision;
    return failure;
}

} // namespace

SurfacePoseValidator::SurfacePoseValidator(SurfacePoseValidatorOptions options)
    : options_(options)
{
}

TrackingResult<TrackingDecision> SurfacePoseValidator::decide(const ValidationInput& input)
{
    TrackingDecision decision;
    decision.frameId = input.frameId;
    decision.pose = input.alignment.pose;
    decision.poseValid = input.alignment.poseValid;

    ++summary_.evaluatedCount;
    summary_.lastDecisionType = TrackingDecisionType::Dropped;
    summary_.lastReason = TrackingRiskReason::None;
    summary_.lastResidual = input.alignment.residual;
    summary_.lastOverlap = input.alignment.overlap;
    summary_.lastCorrespondenceCount = input.alignment.correspondenceCount;
    summary_.lastConfidence = input.alignment.confidence;
    summary_.lastPoseUpdateTranslationMm = input.alignment.poseUpdateTranslationMm;
    summary_.lastPoseUpdateRotationRad = input.alignment.poseUpdateRotationRad;
    summary_.lastFrameValidRatio = input.frameQuality.validRatio;

    if (input.alignment.status != TrackingStatusCode::Ok || !input.alignment.poseValid) {
        ++summary_.rejectedCount;
        summary_.lastDecisionType = TrackingDecisionType::RejectedRecoverable;
        summary_.lastReason = TrackingRiskReason::LegacyFailure;
        return makeRejectedResult(decision,
                                  TrackingRiskReason::LegacyFailure,
                                  "alignment did not produce a valid pose");
    }

    if (input.frameQuality.status != TrackingStatusCode::Ok ||
        input.frameQuality.validRatio < options_.minFrameValidRatio) {
        ++summary_.rejectedCount;
        ++summary_.lowFrameQualityCount;
        summary_.lastDecisionType = TrackingDecisionType::RejectedRecoverable;
        summary_.lastReason = TrackingRiskReason::FrameQualityLow;
        return makeRejectedResult(decision,
                                  TrackingRiskReason::FrameQualityLow,
                                  "frame quality after preprocessing is below validator threshold");
    }

    if (input.alignment.confidence < options_.minConfidence) {
        ++summary_.rejectedCount;
        ++summary_.lowConfidenceCount;
        summary_.lastDecisionType = TrackingDecisionType::RejectedRecoverable;
        summary_.lastReason = TrackingRiskReason::PriorLowConfidence;
        return makeRejectedResult(decision,
                                  TrackingRiskReason::PriorLowConfidence,
                                  "alignment confidence is below validator threshold");
    }

    const bool bootstrap = isBootstrapFrame(input, options_);
    if (!bootstrap && options_.requireStableAlignment && !input.alignment.stable) {
        ++summary_.rejectedCount;
        ++summary_.unstableAlignmentCount;
        summary_.lastDecisionType = TrackingDecisionType::RejectedRecoverable;
        summary_.lastReason = TrackingRiskReason::AlignmentUnstable;
        return makeRejectedResult(decision,
                                  TrackingRiskReason::AlignmentUnstable,
                                  "alignment did not report a stable geometry solution");
    }

    if (!bootstrap && input.alignment.overlap < options_.minOverlap) {
        ++summary_.rejectedCount;
        ++summary_.lowOverlapCount;
        summary_.lastDecisionType = TrackingDecisionType::RejectedRecoverable;
        summary_.lastReason = TrackingRiskReason::LowOverlap;
        return makeRejectedResult(decision,
                                  TrackingRiskReason::LowOverlap,
                                  "alignment overlap is below validator threshold");
    }

    if (!bootstrap && input.alignment.correspondenceCount < options_.minCorrespondenceCount) {
        ++summary_.rejectedCount;
        ++summary_.lowCorrespondenceCount;
        summary_.lastDecisionType = TrackingDecisionType::RejectedRecoverable;
        summary_.lastReason = TrackingRiskReason::LowCorrespondence;
        return makeRejectedResult(decision,
                                  TrackingRiskReason::LowCorrespondence,
                                  "alignment correspondence count is below validator threshold");
    }

    if (!bootstrap && input.alignment.residual > options_.maxResidualMm) {
        ++summary_.rejectedCount;
        ++summary_.highResidualCount;
        summary_.lastDecisionType = TrackingDecisionType::RejectedRecoverable;
        summary_.lastReason = TrackingRiskReason::HighResidual;
        return makeRejectedResult(decision,
                                  TrackingRiskReason::HighResidual,
                                  "alignment residual is above validator threshold");
    }

    if (!bootstrap &&
        (input.alignment.poseUpdateTranslationMm > options_.maxPoseUpdateTranslationMm ||
         input.alignment.poseUpdateRotationRad > options_.maxPoseUpdateRotationRad)) {
        ++summary_.rejectedCount;
        ++summary_.largeJumpCount;
        summary_.lastDecisionType = TrackingDecisionType::RejectedRecoverable;
        summary_.lastReason = TrackingRiskReason::LargeJump;
        return makeRejectedResult(decision,
                                  TrackingRiskReason::LargeJump,
                                  "fine alignment pose update is above validator threshold");
    }

    decision.type = TrackingDecisionType::Accepted;
    decision.reason = TrackingRiskReason::None;
    ++summary_.acceptedCount;
    if (bootstrap) {
        ++summary_.bootstrapAcceptedCount;
    }
    summary_.lastDecisionType = TrackingDecisionType::Accepted;
    summary_.lastReason = TrackingRiskReason::None;
    return TrackingResult<TrackingDecision>::success(decision);
}

const SurfacePoseValidatorSummary& SurfacePoseValidator::summary() const noexcept
{
    return summary_;
}

void SurfacePoseValidator::reset() noexcept
{
    summary_ = {};
}

} // namespace aidite::slam::tracking_v3
