#include "TrackingV3/Workflow/RecoveryAttemptEligibility.h"

namespace aidite::slam::tracking_v3 {
namespace {

bool accepted(const TrackingPoseAttempt& attempt) noexcept
{
    return attempt.validationResult.value.type == TrackingDecisionType::Accepted &&
           attempt.validationResult.value.poseValid;
}

bool usesGroundedReference(const TrackingPoseAttempt& attempt) noexcept
{
    const ReferenceResult& reference = attempt.referenceResult.value;
    const auto source = attempt.alignmentResult.value.candidateSource;
    return source == AlignmentCandidateSource::CudaMatureSurfaceAnchor ||
           (!isCudaColoredCandidate(source) &&
            (reference.supportsLargeUpdateRecovery || reference.selectedFromGuideFrame));
}

bool usesTsdfRaycast(const TrackingPoseAttempt& attempt) noexcept
{
    if (!attempt.referenceResult) {
        return false;
    }
    const ReferenceResult& reference = attempt.referenceResult.value;
    return reference.source == ReferenceSource::TsdfRaycast ||
           reference.provenance.requestedSource == ReferenceSource::TsdfRaycast;
}

} // namespace

RecoveryAttemptEligibility RecoveryAttemptEligibilityEvaluator::evaluate(
    const RecoveryAttemptEligibilityInput& input) const noexcept
{
    RecoveryAttemptEligibility eligibility;
    const TrackingPoseAttempt& attempt = input.attempt;
    eligibility.needsAlternativeHypothesis =
        attempt.validationReachedRecoverableDecision ||
        (input.arbitrateAcceptedUngroundedReference && accepted(attempt) &&
         !attempt.alignmentResult.value.cudaKinematicVerified &&
         !usesGroundedReference(attempt));

    eligibility.legacyIcpReferenceRescueAllowed =
        input.retryRecoverableWithLegacyIcpReference &&
        attempt.validationReachedRecoverableDecision && attempt.referenceResult &&
        attempt.referenceResult.value.orderedReferencePoseValid &&
        (attempt.referenceResult.value.orderedReferenceFrame != nullptr ||
         (attempt.referenceResult.value.nativeReferenceViewKind ==
              ReferenceNativeViewKind::LegacyPointImage &&
          attempt.referenceResult.value.nativeReferenceView != nullptr)) &&
        !attempt.alignmentResult.value.legacyIcpUsed;

    eligibility.tsdfRetryAllowed =
        input.retryRecoverableWithTsdfRaycastReference &&
        eligibility.needsAlternativeHypothesis && !usesTsdfRaycast(attempt);

    if (!input.retryRecoverableWithTsdfRaycastReference ||
        !eligibility.needsAlternativeHypothesis || !attempt.referenceResult) {
        return eligibility;
    }
    const ReferenceResult& reference = attempt.referenceResult.value;
    const AlignmentResult& alignment = attempt.alignmentResult.value;
    const bool nativeReferenceMissing =
        reference.nativeReferenceViewKind != ReferenceNativeViewKind::LegacyPointImage ||
        reference.nativeReferenceView == nullptr;
    const int sourceValidCount =
        reference.quality.sourceValidCount > 0
            ? reference.quality.sourceValidCount
            : static_cast<int>(reference.provenance.pointCount);
    eligibility.nativeTsdfRetryRequired =
        reference.source == ReferenceSource::TsdfRaycast && nativeReferenceMissing &&
        alignment.legacyIcpAttempted && alignment.legacyIcpFailed &&
        !alignment.legacyIcpUsed &&
        (alignment.legacyIcpFixedValidCount <= 0 ||
         (sourceValidCount > 0 &&
          alignment.legacyIcpFixedValidCount < sourceValidCount));
    return eligibility;
}

} // namespace aidite::slam::tracking_v3
