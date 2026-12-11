#include "TrackingV3/Validate/SurfacePoseValidator.h"

#include <algorithm>
#include <cmath>

namespace aidite::slam::tracking_v3 {
namespace {

constexpr const char* kModule = "SurfacePoseValidator";

bool isBootstrapFrame(const ValidationInput& input,
                      const SurfacePoseValidatorOptions& options) noexcept
{
    return options.allowBootstrapWithoutGeometry &&
           !input.lastAcceptedPoseValid &&
           input.referenceQuality.validCount == 0 &&
           input.alignment.iterationCount == 0 &&
           input.alignment.poseValid;
}

bool hasUsableParticleFallbackPrior(const ValidationInput& input) noexcept
{
    for (const auto& candidate : input.priorCandidates) {
        if (candidate.source == MotionPriorSource::ParticleFallback &&
            candidate.usable()) {
            return true;
        }
    }
    return false;
}

bool hasUsableRelocPrior(const ValidationInput& input) noexcept
{
    for (const auto& candidate : input.priorCandidates) {
        if (candidate.source == MotionPriorSource::Reloc &&
            candidate.usable()) {
            return true;
        }
    }
    return false;
}

bool isParticleFallbackRecovery(const ValidationInput& input) noexcept
{
    return input.alignment.poseValid && hasUsableParticleFallbackPrior(input);
}

bool hasGeometryForParticleRecovery(const ValidationInput& input,
                                    const SurfacePoseValidatorOptions& options) noexcept
{
    return isParticleFallbackRecovery(input) &&
           input.alignment.status == TrackingStatusCode::Ok &&
           input.alignment.poseValid &&
           input.alignment.confidence >= options.minConfidence &&
           input.alignment.overlap >= options.minOverlap &&
           input.alignment.correspondenceCount >= options.minCorrespondenceCount &&
           input.alignment.residual <= options.maxResidualMm;
}

bool hasStableLegacyIcpTrackingPose(const ValidationInput& input,
                                    const SurfacePoseValidatorOptions& options) noexcept
{
    return options.acceptStableLegacyIcpTrackingPose &&
           input.alignment.legacyIcpUsed &&
           input.alignment.legacyIcpCandidateValid &&
           input.alignment.legacyIcpStable &&
           input.alignment.poseValid &&
           input.alignment.status == TrackingStatusCode::Ok &&
           input.alignment.confidence >= options.minConfidence &&
           input.alignment.correspondenceCount >= options.minCorrespondenceCount &&
           input.alignment.residual <= options.maxResidualMm;
}

double poseStepTranslationMm(const Eigen::Matrix4f& from,
                             const Eigen::Matrix4f& to) noexcept
{
    return static_cast<double>(
        (to.block<3, 1>(0, 3) - from.block<3, 1>(0, 3)).norm());
}

double poseStepRotationRad(const Eigen::Matrix4f& from,
                           const Eigen::Matrix4f& to) noexcept
{
    const Eigen::Matrix3f delta =
        to.block<3, 3>(0, 0) * from.block<3, 3>(0, 0).transpose();
    const double trace = static_cast<double>(delta.trace());
    const double cosAngle = std::clamp((trace - 1.0) * 0.5, -1.0, 1.0);
    return std::acos(cosAngle);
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
    summary_.lastUngroundedReferenceStepFromLastAcceptedTranslationMm = 0.0;
    summary_.lastUngroundedReferenceStepFromLastAcceptedRotationRad = 0.0;
    summary_.lastUngroundedReferenceFrameGap = 0;
    summary_.lastStaleAcceptedPoseStepFromLastAcceptedTranslationMm = 0.0;
    summary_.lastStaleAcceptedPoseStepFromLastAcceptedRotationRad = 0.0;
    summary_.lastStaleAcceptedPoseFrameGap = 0;
    summary_.lastGroundedReferencePoseUpdateTranslationMm = 0.0;
    summary_.lastGroundedReferencePoseUpdateRotationRad = 0.0;
    summary_.lastPclGicpRecoveryPoseUpdateTranslationMm = 0.0;
    summary_.lastPclGicpRecoveryPoseUpdateRotationRad = 0.0;
    summary_.lastFrameValidPointCount = input.frameQuality.validPointCount;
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

    const bool lowFramePointRecovery =
        options_.minFrameValidPointCount > 0U &&
        input.frameQuality.validPointCount < options_.minFrameValidPointCount &&
        hasGeometryForParticleRecovery(input, options_);
    if (options_.minFrameValidPointCount > 0U &&
        input.frameQuality.validPointCount < options_.minFrameValidPointCount &&
        !lowFramePointRecovery) {
        ++summary_.rejectedCount;
        ++summary_.lowFrameQualityCount;
        ++summary_.lowFramePointCount;
        summary_.lastDecisionType = TrackingDecisionType::RejectedRecoverable;
        summary_.lastReason = TrackingRiskReason::FrameQualityLow;
        return makeRejectedResult(decision,
                                  TrackingRiskReason::FrameQualityLow,
                                  "frame valid point count is below validator threshold");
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

    const bool stableLegacyIcpTrackingPose =
        hasStableLegacyIcpTrackingPose(input, options_);

    if (!bootstrap &&
        !stableLegacyIcpTrackingPose &&
        input.alignment.overlap < options_.minOverlap) {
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

    const int frameGapFromLastAccepted =
        input.lastAcceptedFrameId >= 0 ? input.frameId - input.lastAcceptedFrameId : 0;

    const bool matureAnchor =
        input.alignment.candidateSource == AlignmentCandidateSource::CudaMatureSurfaceAnchor &&
        input.alignment.matureAnchorFrameId >= 0 &&
        input.frameId - input.alignment.matureAnchorFrameId >= 60 &&
        input.alignment.matureAnchorRankRatio >= 0.004 &&
        input.alignment.overlap >= 0.45 && input.alignment.residual <= 0.15;
    if (input.alignment.candidateSource == AlignmentCandidateSource::CudaMatureSurfaceAnchor &&
        !matureAnchor) {
        ++summary_.rejectedCount;
        summary_.lastDecisionType = TrackingDecisionType::RejectedRecoverable;
        summary_.lastReason = TrackingRiskReason::ReferenceInsufficient;
        return makeRejectedResult(decision, TrackingRiskReason::ReferenceInsufficient,
                                  "mature surface candidate lacks independent geometric support");
    }
    const auto acceptedStepMm = [&]() {
        if (!isCudaColoredCandidate(input.alignment.candidateSource)) {
            return poseStepTranslationMm(input.lastAcceptedPose, input.alignment.pose);
        }
        const Eigen::Vector3f displacement =
            (input.alignment.pose.topLeftCorner<3, 3>() - input.lastAcceptedPose.topLeftCorner<3, 3>()) *
                input.alignment.cudaWorkCenter +
            input.alignment.pose.topRightCorner<3, 1>() - input.lastAcceptedPose.topRightCorner<3, 1>();
        return static_cast<double>(displacement.norm());
    };
    const bool largeStepLowCorrespondenceGateEnabled =
        !matureAnchor && !hasUsableRelocPrior(input) &&
        options_.minLargeStepCorrespondenceCount > 0 &&
        input.alignment.correspondenceCount <
            options_.minLargeStepCorrespondenceCount &&
        input.lastAcceptedPoseValid &&
        input.alignment.poseValid &&
        (options_.largeStepLowCorrespondenceTranslationMm > 0.0 ||
         options_.largeStepLowCorrespondenceRotationRad > 0.0);
    if (!bootstrap && largeStepLowCorrespondenceGateEnabled) {
        const double stepTranslationMm = acceptedStepMm();
        const double stepRotationRad =
            poseStepRotationRad(input.lastAcceptedPose, input.alignment.pose);
        const bool translationTooLarge =
            options_.largeStepLowCorrespondenceTranslationMm > 0.0 &&
            stepTranslationMm > options_.largeStepLowCorrespondenceTranslationMm;
        const bool rotationTooLarge =
            options_.largeStepLowCorrespondenceRotationRad > 0.0 &&
            stepRotationRad > options_.largeStepLowCorrespondenceRotationRad;
        const bool particleRecoveryWithUsableGeometry =
            hasGeometryForParticleRecovery(input, options_);
        if (translationTooLarge ||
            (rotationTooLarge && !particleRecoveryWithUsableGeometry)) {
            ++summary_.rejectedCount;
            ++summary_.lowCorrespondenceCount;
            ++summary_.largeStepLowCorrespondenceCount;
            summary_.lastDecisionType = TrackingDecisionType::RejectedRecoverable;
            summary_.lastReason = TrackingRiskReason::LowCorrespondence;
            return makeRejectedResult(
                decision,
                TrackingRiskReason::LowCorrespondence,
                "large pose step has insufficient alignment correspondences");
        }
    }

    const bool largeInitialPoseUpdate =
        input.alignment.poseUpdateTranslationMm > options_.maxPoseUpdateTranslationMm ||
        input.alignment.poseUpdateRotationRad > options_.maxPoseUpdateRotationRad;
    const bool groundedAlignment = matureAnchor ||
        (input.reference.supportsLargeUpdateRecovery && !isCudaColoredCandidate(input.alignment.candidateSource) &&
         input.alignment.candidateSource != AlignmentCandidateSource::CudaMatureSurfaceAnchor) ||
        input.alignment.legacyProjectiveUsed;
    bool groundedLargeUpdateRecovery = false;
    bool pclGicpLargeUpdateRecovery = false;
    if (!bootstrap && largeInitialPoseUpdate &&
        groundedAlignment &&
        input.lastAcceptedPoseValid &&
        input.alignment.poseValid) {
        summary_.lastGroundedReferencePoseUpdateTranslationMm =
            poseStepTranslationMm(input.lastAcceptedPose, input.alignment.pose);
        summary_.lastGroundedReferencePoseUpdateRotationRad =
            poseStepRotationRad(input.lastAcceptedPose, input.alignment.pose);
        groundedLargeUpdateRecovery =
            options_.maxGroundedReferencePoseUpdateTranslationMm > 0.0 &&
            options_.maxGroundedReferencePoseUpdateRotationRad > 0.0 &&
            summary_.lastGroundedReferencePoseUpdateTranslationMm <=
                options_.maxGroundedReferencePoseUpdateTranslationMm &&
            summary_.lastGroundedReferencePoseUpdateRotationRad <=
                options_.maxGroundedReferencePoseUpdateRotationRad;
    }
    if (!bootstrap && largeInitialPoseUpdate &&
        !groundedLargeUpdateRecovery &&
        input.alignment.pclGicpRecoveryUsed &&
        input.lastAcceptedPoseValid &&
        input.alignment.poseValid) {
        summary_.lastPclGicpRecoveryPoseUpdateTranslationMm =
            poseStepTranslationMm(input.lastAcceptedPose, input.alignment.pose);
        summary_.lastPclGicpRecoveryPoseUpdateRotationRad =
            poseStepRotationRad(input.lastAcceptedPose, input.alignment.pose);
        pclGicpLargeUpdateRecovery =
            options_.maxPclGicpRecoveryPoseUpdateTranslationMm > 0.0 &&
            options_.maxPclGicpRecoveryPoseUpdateRotationRad > 0.0 &&
            summary_.lastPclGicpRecoveryPoseUpdateTranslationMm <=
                options_.maxPclGicpRecoveryPoseUpdateTranslationMm &&
            summary_.lastPclGicpRecoveryPoseUpdateRotationRad <=
                options_.maxPclGicpRecoveryPoseUpdateRotationRad;
    }

    if (!bootstrap && !matureAnchor && largeInitialPoseUpdate &&
        !groundedLargeUpdateRecovery &&
        !pclGicpLargeUpdateRecovery) {
        ++summary_.rejectedCount;
        ++summary_.largeJumpCount;
        summary_.lastDecisionType = TrackingDecisionType::RejectedRecoverable;
        summary_.lastReason = TrackingRiskReason::LargeJump;
        return makeRejectedResult(decision,
                                  TrackingRiskReason::LargeJump,
                                  "fine alignment pose update is above validator threshold");
    }

    const bool hasUngroundedReference = !groundedAlignment;
    const bool ungroundedTranslationGateEnabled =
        options_.maxUngroundedReferencePoseUpdateTranslationMm > 0.0;
    const bool ungroundedRotationGateEnabled =
        options_.maxUngroundedReferencePoseUpdateRotationRad > 0.0;
    if (!bootstrap && hasUngroundedReference &&
        !pclGicpLargeUpdateRecovery &&
        ((ungroundedTranslationGateEnabled &&
          input.alignment.poseUpdateTranslationMm >
              options_.maxUngroundedReferencePoseUpdateTranslationMm) ||
         (ungroundedRotationGateEnabled &&
          input.alignment.poseUpdateRotationRad >
              options_.maxUngroundedReferencePoseUpdateRotationRad))) {
        ++summary_.rejectedCount;
        ++summary_.ungroundedReferenceLargeUpdateCount;
        summary_.lastDecisionType = TrackingDecisionType::RejectedRecoverable;
        summary_.lastReason = TrackingRiskReason::ReferenceInsufficient;
        return makeRejectedResult(
            decision,
            TrackingRiskReason::ReferenceInsufficient,
            "ungrounded reference cannot support this fine alignment update");
    }

    const bool ungroundedStepTranslationGateEnabled =
        options_.maxUngroundedReferenceStepFromLastAcceptedTranslationMm > 0.0;
    const bool ungroundedStepRotationGateEnabled =
        options_.maxUngroundedReferenceStepFromLastAcceptedRotationRad > 0.0;
    const bool ungroundedStepFrameGapGateEnabled =
        options_.minUngroundedReferenceStepFromLastAcceptedFrameGap > 0;
    const bool ungroundedStepFrameGapReached =
        !ungroundedStepFrameGapGateEnabled ||
        frameGapFromLastAccepted >=
            options_.minUngroundedReferenceStepFromLastAcceptedFrameGap;
    if (!bootstrap && hasUngroundedReference &&
        !pclGicpLargeUpdateRecovery &&
        input.lastAcceptedPoseValid &&
        input.alignment.poseValid &&
        ungroundedStepFrameGapReached &&
        (ungroundedStepTranslationGateEnabled ||
         ungroundedStepRotationGateEnabled)) {
        summary_.lastUngroundedReferenceFrameGap = frameGapFromLastAccepted;
        summary_.lastUngroundedReferenceStepFromLastAcceptedTranslationMm = acceptedStepMm();
        summary_.lastUngroundedReferenceStepFromLastAcceptedRotationRad =
            poseStepRotationRad(input.lastAcceptedPose, input.alignment.pose);
        if ((ungroundedStepTranslationGateEnabled &&
             summary_.lastUngroundedReferenceStepFromLastAcceptedTranslationMm >
                 options_.maxUngroundedReferenceStepFromLastAcceptedTranslationMm) ||
            (ungroundedStepRotationGateEnabled &&
             summary_.lastUngroundedReferenceStepFromLastAcceptedRotationRad >
                 options_.maxUngroundedReferenceStepFromLastAcceptedRotationRad)) {
            ++summary_.rejectedCount;
            ++summary_.ungroundedReferenceLargeUpdateCount;
            summary_.lastDecisionType = TrackingDecisionType::RejectedRecoverable;
            summary_.lastReason = TrackingRiskReason::ReferenceInsufficient;
            return makeRejectedResult(
                decision,
                TrackingRiskReason::ReferenceInsufficient,
                "ungrounded reference cannot restart from a stale accepted pose");
        }
    }

    const bool staleStepTranslationGateEnabled =
        options_.maxStaleAcceptedPoseStepFromLastAcceptedTranslationMm > 0.0;
    const bool staleStepRotationGateEnabled =
        options_.maxStaleAcceptedPoseStepFromLastAcceptedRotationRad > 0.0;
    const bool staleStepFrameGapGateEnabled =
        options_.minStaleAcceptedPoseStepFromLastAcceptedFrameGap > 0;
    const bool staleStepFrameGapReached =
        !staleStepFrameGapGateEnabled ||
        frameGapFromLastAccepted >=
            options_.minStaleAcceptedPoseStepFromLastAcceptedFrameGap;
    if (!bootstrap && !matureAnchor &&
        input.lastAcceptedPoseValid &&
        input.alignment.poseValid &&
        staleStepFrameGapReached &&
        (staleStepTranslationGateEnabled || staleStepRotationGateEnabled)) {
        summary_.lastStaleAcceptedPoseFrameGap = frameGapFromLastAccepted;
        summary_.lastStaleAcceptedPoseStepFromLastAcceptedTranslationMm = acceptedStepMm();
        summary_.lastStaleAcceptedPoseStepFromLastAcceptedRotationRad =
            poseStepRotationRad(input.lastAcceptedPose, input.alignment.pose);
        if ((staleStepTranslationGateEnabled &&
             summary_.lastStaleAcceptedPoseStepFromLastAcceptedTranslationMm >
                 options_.maxStaleAcceptedPoseStepFromLastAcceptedTranslationMm) ||
            (staleStepRotationGateEnabled &&
             summary_.lastStaleAcceptedPoseStepFromLastAcceptedRotationRad >
                 options_.maxStaleAcceptedPoseStepFromLastAcceptedRotationRad)) {
            ++summary_.rejectedCount;
            ++summary_.largeJumpCount;
            ++summary_.staleAcceptedPoseRestartCount;
            summary_.lastDecisionType = TrackingDecisionType::RejectedRecoverable;
            summary_.lastReason = TrackingRiskReason::LargeJump;
            return makeRejectedResult(
                decision,
                TrackingRiskReason::LargeJump,
                "stale accepted pose restart step is above validator threshold");
        }
    }

    if (!bootstrap && groundedLargeUpdateRecovery) {
        ++summary_.groundedReferenceLargeUpdateCount;
    }
    if (!bootstrap && pclGicpLargeUpdateRecovery) {
        ++summary_.pclGicpRecoveryLargeUpdateCount;
    }
    if (!bootstrap && stableLegacyIcpTrackingPose) {
        ++summary_.legacyIcpTrackingAcceptedCount;
    }

    decision.type = TrackingDecisionType::Accepted;
    decision.reason = TrackingRiskReason::None;
    decision.largeUpdateRecoveryUsed =
        input.alignment.largeUpdateRecoveryUsed ||
        groundedLargeUpdateRecovery ||
        pclGicpLargeUpdateRecovery;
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

const SurfacePoseValidatorOptions& SurfacePoseValidator::options() const noexcept
{
    return options_;
}

void SurfacePoseValidator::reset() noexcept
{
    summary_ = {};
}

} // namespace aidite::slam::tracking_v3
