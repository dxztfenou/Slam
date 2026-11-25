#include "TrackingV3/Workflow/CandidateSelector.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <optional>

namespace aidite::slam::tracking_v3 {
namespace {

constexpr double kFitDominanceRatio = 1.15;
constexpr double kScoreEpsilon = 1.0e-9;

bool accepted(const TrackingPoseAttempt& attempt) noexcept
{
    return attempt.validationResult.value.type == TrackingDecisionType::Accepted &&
           attempt.validationResult.value.poseValid;
}

double fitScore(const TrackingPoseAttempt& attempt) noexcept
{
    if (!accepted(attempt)) {
        return std::numeric_limits<double>::infinity();
    }
    const AlignmentResult& alignment = attempt.alignmentResult.value;
    const double residual = std::max(alignment.residual, 0.0);
    const double correspondenceCount = static_cast<double>(
        std::max(alignment.correspondenceCount, 1));
    const double overlap = std::max(alignment.overlap, 1.0e-3);
    return residual / (std::sqrt(correspondenceCount) * overlap);
}

double alignmentFitScore(const AlignmentResult& candidate) noexcept
{
    if (isFailure(candidate.status) || !candidate.poseValid) {
        return std::numeric_limits<double>::infinity();
    }
    if (candidate.correspondenceCount <= 0 || candidate.overlap <= 0.0) {
        return std::numeric_limits<double>::infinity();
    }
    const double residual = std::max(candidate.residual, 0.0);
    const double correspondenceCount = static_cast<double>(
        std::max(candidate.correspondenceCount, 1));
    const double overlap = std::max(candidate.overlap, 1.0e-3);
    return residual / (std::sqrt(correspondenceCount) * overlap);
}

double poseUpdateScore(const AlignmentResult& candidate) noexcept
{
    return std::log1p(std::max(candidate.poseUpdateTranslationMm, 0.0)) +
           std::max(candidate.poseUpdateRotationRad, 0.0);
}

bool prefersAlignmentCandidate(const AlignmentResult& candidate,
                               const AlignmentResult& current) noexcept
{
    const double candidateFit = alignmentFitScore(candidate);
    const double currentFit = alignmentFitScore(current);
    if (!std::isfinite(candidateFit)) {
        return false;
    }
    if (!std::isfinite(currentFit)) {
        return true;
    }
    if (candidateFit * kFitDominanceRatio + kScoreEpsilon < currentFit) {
        return true;
    }
    if (currentFit * kFitDominanceRatio + kScoreEpsilon < candidateFit) {
        return false;
    }
    const double candidateUpdate = poseUpdateScore(candidate);
    const double currentUpdate = poseUpdateScore(current);
    if (candidateUpdate + kScoreEpsilon < currentUpdate) {
        return true;
    }
    if (currentUpdate + kScoreEpsilon < candidateUpdate) {
        return false;
    }
    if (candidate.stable != current.stable) {
        return candidate.stable;
    }
    if (candidate.confidence > current.confidence + kScoreEpsilon) {
        return true;
    }
    if (current.confidence > candidate.confidence + kScoreEpsilon) {
        return false;
    }
    return false;
}

double continuityScore(const TrackingPoseAttempt& attempt,
                       const TrackingAcceptedState& acceptedState) noexcept
{
    if (!acceptedState.poseValid || !attempt.validationResult.value.poseValid) {
        return 0.0;
    }
    const Eigen::Vector3f translation =
        acceptedState.pose.block<3, 1>(0, 3) -
        attempt.validationResult.value.pose.block<3, 1>(0, 3);
    const double translationMm = static_cast<double>(translation.norm());
    const Eigen::Matrix3f rotation =
        acceptedState.pose.block<3, 3>(0, 0).transpose() *
        attempt.validationResult.value.pose.block<3, 3>(0, 0);
    const double cosine = std::max(-1.0,
                                   std::min(1.0,
                                            static_cast<double>((rotation.trace() - 1.0F) *
                                                                0.5F)));
    return std::log1p(translationMm) + std::acos(cosine);
}

bool usesRaycastCoarseReference(const TrackingPoseAttempt& attempt) noexcept
{
    return accepted(attempt) && attempt.initializerResult &&
           attempt.initializerResult.value.coarseAlignmentUsed &&
           attempt.referenceResult.value.source == ReferenceSource::TsdfRaycast &&
           (attempt.alignmentResult.value.legacyIcpUsed ||
            attempt.alignmentResult.value.orderedReferenceIcpUsed);
}

bool usesDirectParticlePrior(const TrackingPoseAttempt& attempt) noexcept
{
    return accepted(attempt) && attempt.initializerResult &&
           !attempt.initializerResult.value.coarseAlignmentUsed &&
           attempt.initializerResult.value.selectedPriorSource ==
               MotionPriorSource::ParticleFallback;
}

bool raycastCoarseCanBreakFitTie(const TrackingPoseAttempt& coarseAttempt,
                                 const TrackingPoseAttempt& otherAttempt) noexcept
{
    return usesRaycastCoarseReference(coarseAttempt) &&
           (!otherAttempt.initializerResult ||
            otherAttempt.initializerResult.value.selectedPriorSource !=
                MotionPriorSource::ParticleFallback);
}

} // namespace

std::optional<std::size_t> CandidateSelector::selectAlignmentCandidate(
    const std::vector<AlignmentResult>& candidates) noexcept
{
    std::optional<std::size_t> bestCandidate;
    for (std::size_t index = 0; index < candidates.size(); ++index) {
        const AlignmentResult& candidate = candidates[index];
        if (isFailure(candidate.status) || !candidate.poseValid) {
            continue;
        }
        if (!bestCandidate.has_value() ||
            prefersAlignmentCandidate(candidate, candidates[*bestCandidate])) {
            bestCandidate = index;
        }
    }
    if (bestCandidate.has_value()) {
        return bestCandidate;
    }
    return std::nullopt;
}

bool CandidateSelector::prefers(const TrackingPoseAttempt& candidate,
                                const TrackingPoseAttempt& current,
                                const TrackingAcceptedState& acceptedState) const noexcept
{
    return compare(candidate, current, acceptedState).prefersCandidate;
}

CandidatePreference CandidateSelector::compare(
    const TrackingPoseAttempt& candidate,
    const TrackingPoseAttempt& current,
    const TrackingAcceptedState& acceptedState) const noexcept
{
    using Reason = CandidatePreferenceReason;
    if (!accepted(candidate)) {
        return {false, Reason::Validation};
    }
    if (!accepted(current)) {
        return {true, Reason::Validation};
    }
    const double candidateFit = fitScore(candidate);
    const double currentFit = fitScore(current);
    if (!std::isfinite(candidateFit)) {
        return {false, Reason::NonFiniteFit};
    }
    if (!std::isfinite(currentFit)) {
        return {true, Reason::NonFiniteFit};
    }
    if (candidateFit * kFitDominanceRatio + kScoreEpsilon < currentFit) {
        return {true, Reason::FitDominance};
    }
    if (currentFit * kFitDominanceRatio + kScoreEpsilon < candidateFit) {
        return {false, Reason::FitDominance};
    }

    const bool candidateUsesRaycastCoarse = usesRaycastCoarseReference(candidate);
    const bool currentUsesRaycastCoarse = usesRaycastCoarseReference(current);
    const bool candidateUsesDirectParticle = usesDirectParticlePrior(candidate);
    const bool currentUsesDirectParticle = usesDirectParticlePrior(current);
    if (candidateUsesDirectParticle && currentUsesRaycastCoarse &&
        candidateFit + kScoreEpsilon < currentFit) {
        return {true, Reason::ParticleRaycastFit};
    }
    if (currentUsesDirectParticle && candidateUsesRaycastCoarse &&
        currentFit + kScoreEpsilon < candidateFit) {
        return {false, Reason::ParticleRaycastFit};
    }

    const double candidateContinuity = continuityScore(candidate, acceptedState);
    const double currentContinuity = continuityScore(current, acceptedState);
    if (candidateContinuity + kScoreEpsilon < currentContinuity) {
        return {true, Reason::Continuity};
    }
    if (currentContinuity + kScoreEpsilon < candidateContinuity) {
        return {false, Reason::Continuity};
    }
    if (candidateUsesRaycastCoarse != currentUsesRaycastCoarse) {
        if (candidateUsesRaycastCoarse) {
            return {candidateFit <= currentFit + kScoreEpsilon &&
                        raycastCoarseCanBreakFitTie(candidate, current),
                    Reason::RaycastFitTie};
        }
        if (currentFit <= candidateFit + kScoreEpsilon &&
            raycastCoarseCanBreakFitTie(current, candidate)) {
            return {false, Reason::RaycastFitTie};
        }
    }
    return {candidateFit + kScoreEpsilon < currentFit, Reason::FitTie};
}

} // namespace aidite::slam::tracking_v3
