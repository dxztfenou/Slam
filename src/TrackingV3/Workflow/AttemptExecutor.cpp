#include "TrackingV3/Workflow/AttemptExecutor.h"
#include "TrackingV3/Prior/KinematicTrajectoryFilter.h"

#include "TrackingV3/Pipeline/BasicTrackingPipeline.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <optional>
#include <string>

namespace aidite::slam::tracking_v3 {
namespace {

struct ScopedPipelineSeconds {
    explicit ScopedPipelineSeconds(double& targetSeconds)
        : target(targetSeconds)
        , start(std::chrono::steady_clock::now())
    {
    }

    ~ScopedPipelineSeconds()
    {
        target += std::chrono::duration<double>(
                      std::chrono::steady_clock::now() - start)
                      .count();
    }

    double& target;
    std::chrono::steady_clock::time_point start;
};

void appendStageStatus(TrackingPipelineResult& result,
                       TrackingPipelineStage stage,
                       TrackingStatusCode status,
                       TrackingStatusCode& firstFailure,
                       bool blocking)
{
    result.stageStatuses.push_back({stage, status});
    if (blocking && isOk(firstFailure) && isFailure(status)) {
        firstFailure = status;
    }
}

void markSelectedAlignmentCandidateUsed(AlignmentResult& candidate) noexcept
{
    switch (candidate.candidateSource) {
    case AlignmentCandidateSource::OrderedReferenceIcp:
        candidate.orderedReferenceIcpAttempted = true;
        candidate.orderedReferenceIcpUsed = true;
        candidate.orderedReferenceIcpFailed = false;
        candidate.orderedReferenceIcpCandidateValid = true;
        break;
    case AlignmentCandidateSource::LegacyProjectiveGuide:
        candidate.legacyProjectiveAttempted = true;
        candidate.legacyProjectiveUsed = true;
        candidate.legacyProjectiveFailed = false;
        candidate.legacyProjectiveCandidateValid = true;
        break;
    case AlignmentCandidateSource::LegacyIcpReference:
        candidate.legacyIcpAttempted = true;
        candidate.legacyIcpUsed = true;
        candidate.legacyIcpFailed = false;
        candidate.legacyIcpCandidateValid = true;
        break;
    case AlignmentCandidateSource::PclGicp:
        candidate.pclGicpAttempted = true;
        candidate.pclGicpUsed = true;
        candidate.pclGicpFailed = false;
        candidate.pclGicpCandidateValid = true;
        break;
    case AlignmentCandidateSource::InternalIcp:
        candidate.internalIcpValid = true;
        break;
    case AlignmentCandidateSource::InitialPose:
    case AlignmentCandidateSource::CudaColoredDirectTsdf:
    case AlignmentCandidateSource::CudaColoredPointToPlane:
    case AlignmentCandidateSource::CudaMatureSurfaceAnchor:
    case AlignmentCandidateSource::None:
        break;
    }
}

MotionPriorSource firstPriorSource(const MotionPriorCandidateSet& candidates)
{
    for (const auto& candidate : candidates) {
        if (candidate.source != MotionPriorSource::None) {
            return candidate.source;
        }
    }
    return MotionPriorSource::None;
}

constexpr std::size_t kCoarseAttemptKindCount = 6;
constexpr std::size_t kMotionPriorSourceCount = 7;
constexpr double kLowObservableRaycastReferenceCoverageRatio = 0.0075;
constexpr double kPrimaryCoarseArbiterMaxCvStepMm = 1.0;
constexpr double kPrimaryCoarseArbiterMaxCvStepRad =
    2.0 * 3.14159265358979323846 / 180.0;

std::optional<std::size_t> coarseAttemptKindIndex(int attemptKind) noexcept
{
    switch (attemptKind) {
    case attempt_kind::kPrimaryReference:
    case attempt_kind::kTsdfRetry:
    case attempt_kind::kParticlePriorRetry:
    case attempt_kind::kLegacyIcpReferenceRescue:
    case attempt_kind::kAcceptedCoarseValidation:
    case attempt_kind::kProvisionalRecoveryConfirmation:
        return static_cast<std::size_t>(attemptKind);
    default:
        return std::nullopt;
    }
}

const MotionPriorCandidate* bestUsablePriorCandidate(
    const MotionPriorCandidateSet& candidates)
{
    const MotionPriorCandidate* bestCandidate = nullptr;
    for (const auto& candidate : candidates) {
        if (!candidate.usable()) {
            continue;
        }
        if (bestCandidate == nullptr || candidate.confidence > bestCandidate->confidence) {
            bestCandidate = &candidate;
        }
    }
    return bestCandidate;
}

bool isPrimaryCoarseReplacementPrior(MotionPriorSource source) noexcept
{
    return source == MotionPriorSource::ConstantVelocity ||
           source == MotionPriorSource::SurfaceCorrespondence ||
           source == MotionPriorSource::SurfaceCentroid;
}

const MotionPriorCandidate* bestPrimaryCoarseReplacementPrior(
    const MotionPriorCandidateSet& candidates)
{
    const MotionPriorCandidate* bestCandidate = nullptr;
    for (const auto& candidate : candidates) {
        if (!candidate.usable() ||
            !isPrimaryCoarseReplacementPrior(candidate.source)) {
            continue;
        }
        if (bestCandidate == nullptr || candidate.confidence > bestCandidate->confidence) {
            bestCandidate = &candidate;
        }
    }
    return bestCandidate;
}

std::optional<std::size_t> motionPriorSourceIndex(
    MotionPriorSource source) noexcept
{
    const auto index = static_cast<std::size_t>(source);
    if (index < kMotionPriorSourceCount) {
        return index;
    }
    return std::nullopt;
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
    const Eigen::Matrix3f relative =
        from.block<3, 3>(0, 0).transpose() * to.block<3, 3>(0, 0);
    const double cosine = std::max(-1.0,
                                   std::min(1.0,
                                            static_cast<double>(
                                                (relative.trace() - 1.0F) * 0.5F)));
    return std::acos(cosine);
}

bool hasRaycastOrderedReference(const ReferenceResult& reference) noexcept
{
    return reference.source == ReferenceSource::TsdfRaycast &&
           reference.orderedReferencePoseValid &&
           (reference.orderedReferenceFrame != nullptr ||
            (reference.nativeReferenceViewKind ==
                 ReferenceNativeViewKind::LegacyPointImage &&
             reference.nativeReferenceView != nullptr));
}

bool attemptAccepted(const TrackingPoseAttempt& attempt) noexcept
{
    return attempt.validationResult.value.type == TrackingDecisionType::Accepted &&
           attempt.validationResult.value.poseValid;
}

bool attemptUsesGroundedReference(const TrackingPoseAttempt& attempt) noexcept
{
    const ReferenceResult& reference = attempt.referenceResult.value;
    const auto source = attempt.alignmentResult.value.candidateSource;
    return source == AlignmentCandidateSource::CudaMatureSurfaceAnchor ||
           (!isCudaColoredCandidate(source) &&
            (reference.supportsLargeUpdateRecovery || reference.selectedFromGuideFrame));
}

bool attemptUsesOrderedReferenceFineIcp(const TrackingPoseAttempt& attempt) noexcept
{
    return attempt.alignmentResult &&
           (attempt.alignmentResult.value.legacyIcpUsed ||
            attempt.alignmentResult.value.orderedReferenceIcpUsed);
}

bool acceptedLegacyRaycastParticleAttempt(
    const TrackingPoseAttempt& attempt) noexcept
{
    return attemptAccepted(attempt) &&
           attempt.referenceResult.value.source == ReferenceSource::TsdfRaycast &&
           attemptUsesOrderedReferenceFineIcp(attempt) &&
           attempt.initializerResult.value.selectedPriorSource ==
               MotionPriorSource::ParticleFallback;
}

bool failedLegacyRaycastParticleAttempt(
    const TrackingPoseAttempt& attempt) noexcept
{
    return attempt.referenceResult.value.source == ReferenceSource::TsdfRaycast &&
           attempt.alignmentResult.value.legacyIcpAttempted &&
           attempt.alignmentResult.value.legacyIcpFailed &&
           attempt.initializerResult.value.selectedPriorSource ==
               MotionPriorSource::ParticleFallback;
}

bool recoveryCapableTrackingOnlyPrior(MotionPriorSource source) noexcept
{
    return source == MotionPriorSource::Lk ||
           source == MotionPriorSource::ParticleFallback ||
           source == MotionPriorSource::Reloc;
}

bool posesNearlyEqual(const Eigen::Matrix4f& lhs,
                      const Eigen::Matrix4f& rhs) noexcept
{
    return poseStepTranslationMm(lhs, rhs) < 1.0e-4 &&
           poseStepRotationRad(lhs, rhs) < 1.0e-6;
}

TrackingResult<PoseInitializerResult> makePriorInitializerResult(
    int frameId,
    const ReferenceResult& reference,
    const MotionPriorCandidate& candidate)
{
    PoseInitializerResult result;
    result.frameId = frameId;
    result.status = TrackingStatusCode::Ok;
    result.pose = candidate.pose;
    result.poseValid = candidate.poseValid;
    result.selectedPriorSource = candidate.source;
    result.referenceSource = reference.source;
    result.confidence = candidate.confidence;
    result.residual = candidate.roughResidual;
    result.overlap = candidate.overlap;
    result.correspondenceCount = candidate.correspondenceCount;
    return TrackingResult<PoseInitializerResult>::success(result);
}

double referenceCoverageForPrimaryCoarseArbiter(
    const ReferenceResult& reference) noexcept
{
    const ReferenceQuality& quality = reference.quality;
    if (quality.validCount <= 0 || quality.sourceValidCount <= 0) {
        return 0.0;
    }
    return static_cast<double>(quality.validCount) /
           static_cast<double>(quality.sourceValidCount);
}

TrackingResult<CoarseAlignmentResult> skippedCoarseResult(int frameId)
{
    CoarseAlignmentResult coarse;
    coarse.frameId = frameId;
    coarse.status = TrackingStatusCode::NotImplemented;
    return TrackingResult<CoarseAlignmentResult>::success(coarse);
}

void recordIcpUpdateBucket(double translationMm,
                           double rotationRad,
                           int& comparisonCount,
                           int& withinHalfMmOneDegCount,
                           int& withinOneMmTwoDegCount,
                           int& overTwoMmFiveDegCount,
                           double& translationSumMm,
                           double& translationMaxMm,
                           double& rotationSumRad,
                           double& rotationMaxRad)
{
    constexpr double kOneDegRad = 3.14159265358979323846 / 180.0;
    ++comparisonCount;
    translationSumMm += translationMm;
    rotationSumRad += rotationRad;
    translationMaxMm = std::max(translationMaxMm, translationMm);
    rotationMaxRad = std::max(rotationMaxRad, rotationRad);
    if (translationMm <= 0.5 && rotationRad <= kOneDegRad) {
        ++withinHalfMmOneDegCount;
    }
    if (translationMm <= 1.0 && rotationRad <= 2.0 * kOneDegRad) {
        ++withinOneMmTwoDegCount;
    }
    if (translationMm > 2.0 || rotationRad > 5.0 * kOneDegRad) {
        ++overTwoMmFiveDegCount;
    }
}

void recordPrimaryCoarseTelemetry(
    const TrackingPoseAttempt& selectedAttempt,
    const MotionPriorCandidateSet& priorCandidates,
    const TrackingAcceptedState& accepted,
    int parentAttemptKind,
    BasicTrackingPipelineRuntimeSummary& runtimeSummary)
{
    constexpr double kOneDegRad = 3.14159265358979323846 / 180.0;

    if (parentAttemptKind == attempt_kind::kPrimaryReference &&
        selectedAttempt.coarseResult &&
        selectedAttempt.coarseResult.value.poseValid) {
        const MotionPriorCandidate* comparablePrior =
            bestPrimaryCoarseReplacementPrior(priorCandidates);
        if (comparablePrior != nullptr) {
            ++runtimeSummary.primaryCoarsePriorComparisonCount;
            const double coarseVsPriorTranslationMm = poseStepTranslationMm(
                comparablePrior->pose, selectedAttempt.coarseResult.value.pose);
            const double coarseVsPriorRotationRad = poseStepRotationRad(
                comparablePrior->pose, selectedAttempt.coarseResult.value.pose);
            runtimeSummary.primaryCoarseVsPriorTranslationSumMm +=
                coarseVsPriorTranslationMm;
            runtimeSummary.primaryCoarseVsPriorRotationSumRad +=
                coarseVsPriorRotationRad;
            runtimeSummary.primaryCoarseVsPriorTranslationMaxMm =
                std::max(runtimeSummary.primaryCoarseVsPriorTranslationMaxMm,
                         coarseVsPriorTranslationMm);
            runtimeSummary.primaryCoarseVsPriorRotationMaxRad =
                std::max(runtimeSummary.primaryCoarseVsPriorRotationMaxRad,
                         coarseVsPriorRotationRad);
            if (coarseVsPriorTranslationMm <= 0.5 &&
                coarseVsPriorRotationRad <= kOneDegRad) {
                ++runtimeSummary.primaryCoarseVsPriorWithinHalfMmOneDegCount;
            }
            if (coarseVsPriorTranslationMm <= 1.0 &&
                coarseVsPriorRotationRad <= 2.0 * kOneDegRad) {
                ++runtimeSummary.primaryCoarseVsPriorWithinOneMmTwoDegCount;
            }
            if (coarseVsPriorTranslationMm > 2.0 ||
                coarseVsPriorRotationRad > 5.0 * kOneDegRad) {
                ++runtimeSummary.primaryCoarseVsPriorOverTwoMmFiveDegCount;
            }

            if (selectedAttempt.initializerResult &&
                selectedAttempt.initializerResult.value.coarseAlignmentUsed &&
                attemptAccepted(selectedAttempt)) {
                ++runtimeSummary.primaryCoarseSelectedAcceptedComparisonCount;
                runtimeSummary.primaryCoarseSelectedAcceptedTranslationSumMm +=
                    coarseVsPriorTranslationMm;
                runtimeSummary.primaryCoarseSelectedAcceptedRotationSumRad +=
                    coarseVsPriorRotationRad;
                runtimeSummary.primaryCoarseSelectedAcceptedTranslationMaxMm =
                    std::max(runtimeSummary
                                 .primaryCoarseSelectedAcceptedTranslationMaxMm,
                             coarseVsPriorTranslationMm);
                runtimeSummary.primaryCoarseSelectedAcceptedRotationMaxRad =
                    std::max(runtimeSummary
                                 .primaryCoarseSelectedAcceptedRotationMaxRad,
                             coarseVsPriorRotationRad);
                if (coarseVsPriorTranslationMm <= 0.5 &&
                    coarseVsPriorRotationRad <= kOneDegRad) {
                    ++runtimeSummary
                          .primaryCoarseSelectedAcceptedWithinHalfMmOneDegCount;
                }
                if (coarseVsPriorTranslationMm <= 1.0 &&
                    coarseVsPriorRotationRad <= 2.0 * kOneDegRad) {
                    ++runtimeSummary
                          .primaryCoarseSelectedAcceptedWithinOneMmTwoDegCount;
                }
                if (coarseVsPriorTranslationMm > 2.0 ||
                    coarseVsPriorRotationRad > 5.0 * kOneDegRad) {
                    ++runtimeSummary
                          .primaryCoarseSelectedAcceptedOverTwoMmFiveDegCount;
                }

                const double priorStepMm = accepted.poseValid
                    ? poseStepTranslationMm(accepted.pose,
                                            comparablePrior->pose)
                    : 0.0;
                const double priorStepRotRad = accepted.poseValid
                    ? poseStepRotationRad(accepted.pose,
                                          comparablePrior->pose)
                    : 0.0;
                const bool closeToCoarse =
                    coarseVsPriorTranslationMm <= 1.0 &&
                    coarseVsPriorRotationRad <= 2.0 * kOneDegRad;
                const bool farFromCoarse =
                    coarseVsPriorTranslationMm > 2.0 ||
                    coarseVsPriorRotationRad > 5.0 * kOneDegRad;
                const auto priorIndex =
                    motionPriorSourceIndex(comparablePrior->source);
                const AlignmentResult& selectedAlignment =
                    selectedAttempt.alignmentResult.value;

                if (selectedAlignment.orderedReferenceIcpUsed) {
                    recordIcpUpdateBucket(
                        selectedAlignment
                            .orderedReferenceIcpPoseUpdateTranslationMm,
                        selectedAlignment.orderedReferenceIcpPoseUpdateRotationRad,
                        runtimeSummary
                            .primaryCoarseSelectedAcceptedOrderedIcpUpdateComparisonCount,
                        runtimeSummary
                            .primaryCoarseSelectedAcceptedOrderedIcpUpdateWithinHalfMmOneDegCount,
                        runtimeSummary
                            .primaryCoarseSelectedAcceptedOrderedIcpUpdateWithinOneMmTwoDegCount,
                        runtimeSummary
                            .primaryCoarseSelectedAcceptedOrderedIcpUpdateOverTwoMmFiveDegCount,
                        runtimeSummary
                            .primaryCoarseSelectedAcceptedOrderedIcpUpdateTranslationSumMm,
                        runtimeSummary
                            .primaryCoarseSelectedAcceptedOrderedIcpUpdateTranslationMaxMm,
                        runtimeSummary
                            .primaryCoarseSelectedAcceptedOrderedIcpUpdateRotationSumRad,
                        runtimeSummary
                            .primaryCoarseSelectedAcceptedOrderedIcpUpdateRotationMaxRad);
                }
                if (selectedAlignment.legacyIcpUsed) {
                    recordIcpUpdateBucket(
                        selectedAlignment.legacyIcpPoseUpdateTranslationMm,
                        selectedAlignment.legacyIcpPoseUpdateRotationRad,
                        runtimeSummary
                            .primaryCoarseSelectedAcceptedLegacyIcpUpdateComparisonCount,
                        runtimeSummary
                            .primaryCoarseSelectedAcceptedLegacyIcpUpdateWithinHalfMmOneDegCount,
                        runtimeSummary
                            .primaryCoarseSelectedAcceptedLegacyIcpUpdateWithinOneMmTwoDegCount,
                        runtimeSummary
                            .primaryCoarseSelectedAcceptedLegacyIcpUpdateOverTwoMmFiveDegCount,
                        runtimeSummary
                            .primaryCoarseSelectedAcceptedLegacyIcpUpdateTranslationSumMm,
                        runtimeSummary
                            .primaryCoarseSelectedAcceptedLegacyIcpUpdateTranslationMaxMm,
                        runtimeSummary
                            .primaryCoarseSelectedAcceptedLegacyIcpUpdateRotationSumRad,
                        runtimeSummary
                            .primaryCoarseSelectedAcceptedLegacyIcpUpdateRotationMaxRad);
                }

                if (selectedAttempt.validationResult.value.poseValid) {
                    const double priorToRefinedTranslationMm =
                        poseStepTranslationMm(
                            comparablePrior->pose,
                            selectedAttempt.validationResult.value.pose);
                    const double priorToRefinedRotationRad =
                        poseStepRotationRad(
                            comparablePrior->pose,
                            selectedAttempt.validationResult.value.pose);
                    ++runtimeSummary
                          .primaryCoarseSelectedAcceptedPriorToRefinedComparisonCount;
                    runtimeSummary
                        .primaryCoarseSelectedAcceptedPriorToRefinedTranslationSumMm +=
                        priorToRefinedTranslationMm;
                    runtimeSummary
                        .primaryCoarseSelectedAcceptedPriorToRefinedRotationSumRad +=
                        priorToRefinedRotationRad;
                    runtimeSummary
                        .primaryCoarseSelectedAcceptedPriorToRefinedTranslationMaxMm =
                        std::max(runtimeSummary
                                     .primaryCoarseSelectedAcceptedPriorToRefinedTranslationMaxMm,
                                 priorToRefinedTranslationMm);
                    runtimeSummary
                        .primaryCoarseSelectedAcceptedPriorToRefinedRotationMaxRad =
                        std::max(runtimeSummary
                                     .primaryCoarseSelectedAcceptedPriorToRefinedRotationMaxRad,
                                 priorToRefinedRotationRad);
                    const bool refinedCloseToPrior =
                        priorToRefinedTranslationMm <= 1.0 &&
                        priorToRefinedRotationRad <= 2.0 * kOneDegRad;
                    const bool refinedFarFromPrior =
                        priorToRefinedTranslationMm > 2.0 ||
                        priorToRefinedRotationRad > 5.0 * kOneDegRad;
                    if (priorToRefinedTranslationMm <= 0.5 &&
                        priorToRefinedRotationRad <= kOneDegRad) {
                        ++runtimeSummary
                              .primaryCoarseSelectedAcceptedPriorToRefinedWithinHalfMmOneDegCount;
                    }
                    if (refinedCloseToPrior) {
                        ++runtimeSummary
                              .primaryCoarseSelectedAcceptedPriorToRefinedWithinOneMmTwoDegCount;
                        if (selectedAlignment.orderedReferenceIcpUsed) {
                            ++runtimeSummary
                                  .primaryCoarseSelectedAcceptedPriorToRefinedCloseOrderedIcpUsedCount;
                        }
                        if (selectedAlignment.legacyIcpUsed) {
                            ++runtimeSummary
                                  .primaryCoarseSelectedAcceptedPriorToRefinedCloseLegacyIcpUsedCount;
                        }
                    }
                    if (refinedFarFromPrior) {
                        ++runtimeSummary
                              .primaryCoarseSelectedAcceptedPriorToRefinedOverTwoMmFiveDegCount;
                        if (selectedAlignment.orderedReferenceIcpUsed) {
                            ++runtimeSummary
                                  .primaryCoarseSelectedAcceptedPriorToRefinedLargeOrderedIcpUsedCount;
                        }
                        if (selectedAlignment.legacyIcpUsed) {
                            ++runtimeSummary
                                  .primaryCoarseSelectedAcceptedPriorToRefinedLargeLegacyIcpUsedCount;
                        }
                    }
                }

                if (closeToCoarse) {
                    if (priorIndex.has_value()) {
                        ++runtimeSummary
                              .primaryCoarseSelectedAcceptedCloseByPriorSource
                                  [*priorIndex];
                    }
                    runtimeSummary
                        .primaryCoarseSelectedAcceptedClosePriorConfidenceSum +=
                        comparablePrior->confidence;
                    runtimeSummary
                        .primaryCoarseSelectedAcceptedClosePriorResidualSum +=
                        comparablePrior->roughResidual;
                    runtimeSummary
                        .primaryCoarseSelectedAcceptedClosePriorStepSumMm +=
                        priorStepMm;
                    runtimeSummary
                        .primaryCoarseSelectedAcceptedClosePriorStepMaxMm =
                        std::max(runtimeSummary
                                     .primaryCoarseSelectedAcceptedClosePriorStepMaxMm,
                                 priorStepMm);
                    runtimeSummary
                        .primaryCoarseSelectedAcceptedClosePriorStepRotSumRad +=
                        priorStepRotRad;
                    runtimeSummary
                        .primaryCoarseSelectedAcceptedClosePriorStepRotMaxRad =
                        std::max(runtimeSummary
                                     .primaryCoarseSelectedAcceptedClosePriorStepRotMaxRad,
                                 priorStepRotRad);
                    if (selectedAlignment.orderedReferenceIcpUsed) {
                        ++runtimeSummary
                              .primaryCoarseSelectedAcceptedCloseOrderedIcpUsedCount;
                    }
                    if (selectedAlignment.legacyIcpUsed) {
                        ++runtimeSummary
                              .primaryCoarseSelectedAcceptedCloseLegacyIcpUsedCount;
                    }
                    if (selectedAlignment.legacyIcpFailed) {
                        ++runtimeSummary
                              .primaryCoarseSelectedAcceptedCloseLegacyIcpFailedCount;
                    }
                }
                if (farFromCoarse) {
                    if (priorIndex.has_value()) {
                        ++runtimeSummary
                              .primaryCoarseSelectedAcceptedLargeByPriorSource
                                  [*priorIndex];
                    }
                    runtimeSummary
                        .primaryCoarseSelectedAcceptedLargePriorConfidenceSum +=
                        comparablePrior->confidence;
                    runtimeSummary
                        .primaryCoarseSelectedAcceptedLargePriorResidualSum +=
                        comparablePrior->roughResidual;
                    runtimeSummary
                        .primaryCoarseSelectedAcceptedLargePriorStepSumMm +=
                        priorStepMm;
                    runtimeSummary
                        .primaryCoarseSelectedAcceptedLargePriorStepMaxMm =
                        std::max(runtimeSummary
                                     .primaryCoarseSelectedAcceptedLargePriorStepMaxMm,
                                 priorStepMm);
                    runtimeSummary
                        .primaryCoarseSelectedAcceptedLargePriorStepRotSumRad +=
                        priorStepRotRad;
                    runtimeSummary
                        .primaryCoarseSelectedAcceptedLargePriorStepRotMaxRad =
                        std::max(runtimeSummary
                                     .primaryCoarseSelectedAcceptedLargePriorStepRotMaxRad,
                                 priorStepRotRad);
                    if (selectedAlignment.orderedReferenceIcpUsed) {
                        ++runtimeSummary
                              .primaryCoarseSelectedAcceptedLargeOrderedIcpUsedCount;
                    }
                    if (selectedAlignment.legacyIcpUsed) {
                        ++runtimeSummary
                              .primaryCoarseSelectedAcceptedLargeLegacyIcpUsedCount;
                    }
                    if (selectedAlignment.legacyIcpFailed) {
                        ++runtimeSummary
                              .primaryCoarseSelectedAcceptedLargeLegacyIcpFailedCount;
                    }
                }
            }
        } else {
            ++runtimeSummary.primaryCoarseNoComparablePriorCount;
        }

        if (selectedAttempt.initializerResult &&
            selectedAttempt.initializerResult.value.coarseAlignmentUsed) {
            ++runtimeSummary.primaryCoarseSelectedCount;
            if (attemptAccepted(selectedAttempt)) {
                ++runtimeSummary.primaryCoarseSelectedAcceptedCount;
            } else {
                ++runtimeSummary.primaryCoarseSelectedRejectedCount;
            }
            if (selectedAttempt.alignmentResult.value.orderedReferenceIcpUsed) {
                ++runtimeSummary.primaryCoarseSelectedOrderedIcpUsedCount;
            }
            if (selectedAttempt.alignmentResult.value.legacyIcpUsed) {
                ++runtimeSummary.primaryCoarseSelectedLegacyIcpUsedCount;
            }
            if (selectedAttempt.alignmentResult.value.legacyIcpFailed) {
                ++runtimeSummary.primaryCoarseSelectedLegacyIcpFailedCount;
            }
        }
    }

    if (selectedAttempt.primaryCoarseArbiterBypassed) {
        if (attemptAccepted(selectedAttempt)) {
            ++runtimeSummary.primaryCoarseArbiterAcceptedCount;
        } else if (selectedAttempt.validationReachedRecoverableDecision) {
            ++runtimeSummary.primaryCoarseArbiterRecoverableCount;
        } else {
            ++runtimeSummary.primaryCoarseArbiterDroppedCount;
        }
    }
    if (selectedAttempt.nativePrimaryInitializerBypassed) {
        if (attemptAccepted(selectedAttempt)) {
            ++runtimeSummary.nativePrimaryInitializerAcceptedCount;
        } else if (selectedAttempt.validationReachedRecoverableDecision) {
            ++runtimeSummary.nativePrimaryInitializerRecoverableCount;
        } else {
            ++runtimeSummary.nativePrimaryInitializerDroppedCount;
        }
    }
}

} // namespace

AttemptExecutor::AttemptExecutor(ReferenceProvider& referenceProvider,
                                 CoarseAligner& coarseAligner,
                                 PoseInitializer& poseInitializer,
                                 FineAligner& fineAligner,
                                 PoseValidator& poseValidator)
    : referenceProvider_(referenceProvider)
    , coarseAligner_(coarseAligner)
    , poseInitializer_(poseInitializer)
    , fineAligner_(fineAligner)
    , poseValidator_(poseValidator)
{
}

TrackingResult<ReferenceResult> AttemptExecutor::buildReference(
    ReferenceRequest request,
    bool blocking,
    BasicTrackingPipelineRuntimeSummary& runtimeSummary,
    TrackingPipelineResult& pipelineResult,
    TrackingStatusCode& firstFailure)
{
    ++runtimeSummary.referenceBuildCount;
    auto result = [&]() {
        ScopedPipelineSeconds timer(runtimeSummary.referenceSeconds);
        return referenceProvider_.buildReference(request);
    }();
    appendStageStatus(pipelineResult,
                      TrackingPipelineStage::Reference,
                      result.code,
                      firstFailure,
                      blocking);
    return result;
}

TrackingPoseAttempt AttemptExecutor::execute(
    TrackingPoseAttempt attempt,
    const AttemptExecutionContext& context)
{
    const MotionPriorCandidate* predicted =
        bestUsablePriorCandidate(context.priorCandidates);
    const bool previousFrameAccepted =
        context.accepted.poseValid &&
        context.accepted.frameId + 1 == context.frameId;
    const bool isPrimaryAttempt =
        context.parentAttemptKind == attempt_kind::kPrimaryReference;
    const bool supportsPrimaryArbiter =
        isPrimaryAttempt && previousFrameAccepted &&
        hasRaycastOrderedReference(attempt.referenceResult.value) &&
        !context.pendingRecoveryActive;

    const auto applyCoarseArbiterEvidence = [&]() {
        attempt.primaryCoarseArbiterReferenceCoverage =
            referenceCoverageForPrimaryCoarseArbiter(attempt.referenceResult.value);
        attempt.primaryCoarseArbiterReferenceLowObservable =
            attempt.primaryCoarseArbiterReferenceCoverage <
            kLowObservableRaycastReferenceCoverageRatio;
        const MotionPriorCandidate* comparablePrior =
            bestPrimaryCoarseReplacementPrior(context.priorCandidates);
        if (comparablePrior == nullptr) {
            return false;
        }
        attempt.primaryCoarseArbiterComparablePriorSource = comparablePrior->source;
        attempt.primaryCoarseArbiterPriorStepMm =
            poseStepTranslationMm(context.accepted.pose, comparablePrior->pose);
        attempt.primaryCoarseArbiterPriorStepRad =
            poseStepRotationRad(context.accepted.pose, comparablePrior->pose);
        return true;
    };

    const bool deferCoarseAlignment =
        context.options.deferPrimaryCoarseAlignment && isPrimaryAttempt &&
        previousFrameAccepted && predicted != nullptr &&
        hasRaycastOrderedReference(attempt.referenceResult.value);
    bool coarseResolved = false;
    if (deferCoarseAlignment) {
        ++context.runtimeSummary.coarseDeferredCount;
        attempt.coarseResult = skippedCoarseResult(context.frameId);
        coarseResolved = true;
    } else if (context.options.useNativePrimaryInitializerArbiter &&
               supportsPrimaryArbiter) {
        ++context.runtimeSummary.nativePrimaryInitializerConsideredCount;
        if (applyCoarseArbiterEvidence()) {
            const bool largeUpdate =
                attempt.primaryCoarseArbiterPriorStepMm >
                    kPrimaryCoarseArbiterMaxCvStepMm ||
                attempt.primaryCoarseArbiterPriorStepRad >
                    kPrimaryCoarseArbiterMaxCvStepRad;
            if (attempt.primaryCoarseArbiterReferenceLowObservable) {
                ++context.runtimeSummary.nativePrimaryInitializerLowReferenceRejectCount;
            } else if (largeUpdate) {
                attempt.nativePrimaryInitializerRejectedLargeUpdate = true;
                ++context.runtimeSummary.nativePrimaryInitializerLargeUpdateRejectCount;
            } else if (context.options.nativePrimaryInitializerMaxConsecutiveBypassAccepted >
                           0 &&
                       context.primaryCoarseArbiterBypassAcceptCount >=
                           context.options.nativePrimaryInitializerMaxConsecutiveBypassAccepted) {
                ++context.runtimeSummary.nativePrimaryInitializerConsecutiveBypassRejectCount;
            } else {
                attempt.primaryCoarseArbiterBypassed = true;
                attempt.nativePrimaryInitializerBypassed = true;
                ++context.runtimeSummary.nativePrimaryInitializerBypassCount;
                attempt.coarseResult = skippedCoarseResult(context.frameId);
                coarseResolved = true;
            }
        } else {
            ++context.runtimeSummary.nativePrimaryInitializerNoPriorCount;
        }
    } else if (context.options.usePrimaryCoarseArbiter && supportsPrimaryArbiter) {
        ++context.runtimeSummary.primaryCoarseArbiterConsideredCount;
        if (!applyCoarseArbiterEvidence()) {
            ++context.runtimeSummary.primaryCoarseArbiterNoComparablePriorCount;
        } else if (attempt.primaryCoarseArbiterComparablePriorSource !=
                   MotionPriorSource::ConstantVelocity) {
            ++context.runtimeSummary.primaryCoarseArbiterNonCvPriorCount;
        } else if (attempt.primaryCoarseArbiterPriorStepMm >
                       kPrimaryCoarseArbiterMaxCvStepMm ||
                   attempt.primaryCoarseArbiterPriorStepRad >
                       kPrimaryCoarseArbiterMaxCvStepRad) {
            ++context.runtimeSummary.primaryCoarseArbiterLargeStepRejectCount;
        } else if (attempt.primaryCoarseArbiterReferenceLowObservable) {
            ++context.runtimeSummary.primaryCoarseArbiterLowReferenceRejectCount;
        } else {
            attempt.primaryCoarseArbiterBypassed = true;
            ++context.runtimeSummary.primaryCoarseArbiterBypassCount;
            attempt.coarseResult = skippedCoarseResult(context.frameId);
            coarseResolved = true;
        }
    }

    if (!coarseResolved) {
        CoarseAlignmentRequest coarseRequest;
        coarseRequest.frameId = context.frameId;
        coarseRequest.frame = context.frame;
        coarseRequest.reference = attempt.referenceResult.value;
        if (predicted != nullptr) {
            coarseRequest.predictedPose = predicted->pose;
            coarseRequest.predictedPoseValid = predicted->poseValid;
            coarseRequest.predictedPoseSource = predicted->source;
        }
        if (isPrimaryAttempt && context.kinematic != nullptr && context.kinematic->continuous()) {
            coarseRequest.predictedPose = context.kinematic->pose;
            coarseRequest.predictedPoseValid = true;
            coarseRequest.predictedPoseSource = MotionPriorSource::Kinematic;
        }
        coarseRequest.lastAcceptedPose = context.accepted.pose;
        coarseRequest.lastAcceptedPoseValid = context.accepted.poseValid;
        coarseRequest.lastAcceptedFrameId = context.accepted.frameId;
        const auto coarseKindIndex = coarseAttemptKindIndex(context.parentAttemptKind);
        if (coarseKindIndex.has_value() && *coarseKindIndex < kCoarseAttemptKindCount) {
            ++context.runtimeSummary.coarseAttemptCountByKind[*coarseKindIndex];
        }
        ++context.runtimeSummary.coarseAlignCount;
        double* coarseKindSeconds = nullptr;
        if (coarseKindIndex.has_value() && *coarseKindIndex < kCoarseAttemptKindCount) {
            coarseKindSeconds =
                &context.runtimeSummary.coarseAttemptSecondsByKind[*coarseKindIndex];
        }
        attempt.coarseResult = [&]() {
            ScopedPipelineSeconds timer(context.runtimeSummary.coarseSeconds);
            if (coarseKindSeconds != nullptr) {
                ScopedPipelineSeconds kindTimer(*coarseKindSeconds);
                return coarseAligner_.align(coarseRequest);
            }
            return coarseAligner_.align(coarseRequest);
        }();
        if (coarseKindIndex.has_value() && *coarseKindIndex < kCoarseAttemptKindCount) {
            if (attempt.coarseResult) {
                ++context.runtimeSummary.coarseAttemptSuccessCountByKind[*coarseKindIndex];
            } else {
                ++context.runtimeSummary.coarseAttemptFailureCountByKind[*coarseKindIndex];
            }
        }
        appendStageStatus(context.pipelineResult,
                          TrackingPipelineStage::CoarseAlign,
                          attempt.coarseResult.code,
                          context.firstFailure,
                          false);
    }

    PoseInitializerInput initializerInput;
    initializerInput.frameId = context.frameId;
    initializerInput.reference = attempt.referenceResult.value;
    initializerInput.priorCandidates = context.priorCandidates;
    initializerInput.coarseCandidateAvailable =
        attempt.coarseResult && attempt.coarseResult.value.poseValid;
    if (initializerInput.coarseCandidateAvailable) {
        initializerInput.coarseCandidate = attempt.coarseResult.value;
    }
    initializerInput.frameQuality = context.frameQuality;

    auto initializerResult = [&]() {
        ScopedPipelineSeconds timer(context.runtimeSummary.initializerSeconds);
        return poseInitializer_.select(initializerInput);
    }();
    if (!initializerResult.value.poseValid && isPrimaryAttempt && context.kinematic &&
        context.kinematic->continuous()) {
        MotionPriorCandidate seed;
        seed.pose = context.kinematic->pose;
        seed.poseValid = true;
        seed.source = MotionPriorSource::Kinematic;
        initializerResult = makePriorInitializerResult(context.frameId, attempt.referenceResult.value, seed);
    }
    return executeWithInitializer(std::move(attempt),
                                  std::move(initializerResult),
                                  context.parentAttemptKind,
                                  context);
}

std::optional<TrackingPoseAttempt>
AttemptExecutor::executeAlternatePriorHypothesis(
    const TrackingPoseAttempt& selectedAttempt,
    const AttemptExecutionContext& context)
{
    if (attemptAccepted(selectedAttempt) &&
        (selectedAttempt.alignmentResult.value.cudaKinematicVerified ||
         selectedAttempt.alignmentResult.value.candidateSource == AlignmentCandidateSource::CudaMatureSurfaceAnchor)) {
        return std::nullopt;
    }
    const bool selectedAttemptUsedCoarseAlignment =
        selectedAttempt.initializerResult &&
        selectedAttempt.initializerResult.value.coarseAlignmentUsed;
    const bool skipPriorHypothesis =
        (selectedAttemptUsedCoarseAlignment && attemptAccepted(selectedAttempt)) ||
        (!selectedAttemptUsedCoarseAlignment &&
         acceptedLegacyRaycastParticleAttempt(selectedAttempt)) ||
        (!selectedAttemptUsedCoarseAlignment &&
         failedLegacyRaycastParticleAttempt(selectedAttempt));
    const bool selectedAttemptNeedsAlternativeHypothesis =
        selectedAttempt.validationReachedRecoverableDecision ||
        (context.options.arbitrateAcceptedUngroundedReference &&
         attemptAccepted(selectedAttempt) &&
         !attemptUsesGroundedReference(selectedAttempt));
    const bool skipArbiterAcceptedPriorHypothesis =
        selectedAttempt.primaryCoarseArbiterBypassed &&
        context.parentAttemptKind == attempt_kind::kPrimaryReference &&
        attemptAccepted(selectedAttempt);
    const bool skipAcceptedOrderedPrimaryPriorHypothesis =
        context.options.skipAcceptedOrderedPrimaryPriorHypothesis &&
        context.parentAttemptKind == attempt_kind::kPrimaryReference &&
        attemptAccepted(selectedAttempt) && selectedAttempt.alignmentResult &&
        selectedAttempt.alignmentResult.value.orderedReferenceIcpUsed &&
        !selectedAttempt.alignmentResult.value.legacyIcpUsed &&
        !selectedAttemptNeedsAlternativeHypothesis;
    if (skipArbiterAcceptedPriorHypothesis) {
        ++context.runtimeSummary.primaryCoarseArbiterPriorHypothesisSkippedCount;
    }
    if (skipAcceptedOrderedPrimaryPriorHypothesis) {
        ++context.runtimeSummary.acceptedOrderedPrimaryPriorHypothesisSkippedCount;
    }
    const bool skipLegacyIcpRescuePriorHypothesis =
        context.parentAttemptKind == attempt_kind::kLegacyIcpReferenceRescue;
    if (skipLegacyIcpRescuePriorHypothesis) {
        ++context.runtimeSummary.legacyIcpRescuePriorHypothesisSkippedCount;
    }
    if (!context.allowAlternatePriorHypothesis ||
        !context.accepted.poseValid ||
        !selectedAttempt.initializerResult ||
        !selectedAttempt.initializerResult.value.poseValid ||
         skipPriorHypothesis ||
         skipArbiterAcceptedPriorHypothesis ||
         skipAcceptedOrderedPrimaryPriorHypothesis ||
         skipLegacyIcpRescuePriorHypothesis) {
        return std::nullopt;
    }

    const MotionPriorCandidate* priorHypothesis = nullptr;
    for (const auto& candidate : context.priorCandidates) {
        if (!candidate.usable() ||
            posesNearlyEqual(candidate.pose, selectedAttempt.initializerResult.value.pose)) {
            continue;
        }
        if (candidate.trackingOnlyChain &&
            (!selectedAttemptNeedsAlternativeHypothesis ||
             !recoveryCapableTrackingOnlyPrior(candidate.source))) {
            continue;
        }
        if (priorHypothesis == nullptr || candidate.confidence > priorHypothesis->confidence) {
            priorHypothesis = &candidate;
        }
    }
    if (priorHypothesis == nullptr) {
        return std::nullopt;
    }

    TrackingPoseAttempt priorAttempt;
    priorAttempt.referenceResult = selectedAttempt.referenceResult;
    priorAttempt.coarseResult = selectedAttempt.coarseResult;
    auto priorInitializer = makePriorInitializerResult(
        context.frameId, priorAttempt.referenceResult.value, *priorHypothesis);
    AttemptExecutionContext alternateContext = context;
    alternateContext.blocking = false;
    priorAttempt = executeWithInitializer(
        std::move(priorAttempt),
        std::move(priorInitializer),
        context.parentAttemptKind + attempt_kind::kPriorHypothesisOffset,
        alternateContext);
    return priorAttempt;
}

void AttemptExecutor::recordSelectedAttemptTelemetry(
    const TrackingPoseAttempt& selectedAttempt,
    const AttemptExecutionContext& context) const
{
    recordPrimaryCoarseTelemetry(selectedAttempt,
                                 context.priorCandidates,
                                 context.accepted,
                                 context.parentAttemptKind,
                                 context.runtimeSummary);
}

TrackingPoseAttempt AttemptExecutor::executeWithInitializer(
    TrackingPoseAttempt attempt,
    TrackingResult<PoseInitializerResult> initializerResult,
    int concreteAttemptKind,
    const AttemptExecutionContext& context)
{
    attempt.attemptKind = concreteAttemptKind;
    attempt.initializerResult = std::move(initializerResult);
    appendStageStatus(context.pipelineResult,
                      TrackingPipelineStage::PoseInitializer,
                      attempt.initializerResult.code,
                      context.firstFailure,
                      context.blocking);

    attempt.alignmentRequest.frameId = context.frameId;
    attempt.alignmentRequest.attemptKind = concreteAttemptKind;
    attempt.alignmentRequest.parentAttemptKind = context.parentAttemptKind;
    attempt.alignmentRequest.alternatePriorHypothesis =
        concreteAttemptKind != context.parentAttemptKind;
    attempt.alignmentRequest.frame = context.frame;
    attempt.alignmentRequest.reference = attempt.referenceResult.value;
    attempt.alignmentRequest.initialPose = attempt.initializerResult.value.pose;
    attempt.alignmentRequest.initialPoseValid = attempt.initializerResult.value.poseValid;
    attempt.alignmentRequest.kinematic = context.kinematic;
    attempt.alignmentRequest.matureSurface = concreteAttemptKind == attempt_kind::kPrimaryReference
        ? context.matureSurface : nullptr;
    if (concreteAttemptKind == attempt_kind::kPrimaryReference && context.kinematic &&
        attempt.coarseResult && attempt.coarseResult.value.poseValid &&
        context.kinematic->needsCompetingSeed(attempt.coarseResult.value.pose)) {
        attempt.alignmentRequest.competingCoarseSeed = &attempt.coarseResult.value;
    }
    attempt.alignmentRequest.lastAcceptedPose = context.accepted.pose;
    attempt.alignmentRequest.lastAcceptedPoseValid = context.accepted.poseValid;
    attempt.alignmentRequest.lastAcceptedFrameId = context.accepted.frameId;
    attempt.alignmentRequest.lastAcceptedFrame =
        context.accepted.frame.has_value()
            ? &context.accepted.frame.value()
            : nullptr;
    attempt.alignmentRequest.priorSource =
        attempt.initializerResult.value.selectedPriorSource != MotionPriorSource::None
            ? attempt.initializerResult.value.selectedPriorSource
            : firstPriorSource(context.priorCandidates);
    attempt.alignmentRequest.referenceSource =
        attempt.initializerResult.value.referenceSource != ReferenceSource::None
            ? attempt.initializerResult.value.referenceSource
            : attempt.referenceResult.value.source;
    attempt.alignmentRequest.allowLegacyIcpReferenceRescue =
        context.allowLegacyIcpReferenceRescue;
    attempt.alignmentRequest.diagnoseLegacyIcpReferenceAlignment =
        context.diagnoseLegacyIcpReferenceAlignment;

    const bool skipLostRecoveryLightweightLegacyIcp =
        context.options.skipLegacyIcpInLostRecoveryLightweightReacquisition &&
        context.lostRecoveryLightweightReacquisitionActive &&
        !context.sustainedLostRecoveryNeedsDenseLegacyIcp;
    const bool skipParticleRetryLegacyIcp =
        context.options.skipLegacyIcpInParticlePriorRetry &&
        concreteAttemptKind == attempt_kind::kParticlePriorRetry &&
        !context.sustainedLostRecoveryNeedsDenseLegacyIcp;
    const bool skipRescuePriorHypothesisLegacyIcp =
        context.options.skipLegacyIcpInRescuePriorHypothesis &&
        concreteAttemptKind >= attempt_kind::kPriorHypothesisOffset &&
        context.parentAttemptKind != attempt_kind::kPrimaryReference;
    const bool skipParticleRetryOrderedIcp =
        context.options.skipOrderedIcpInParticlePriorRetry &&
        concreteAttemptKind == attempt_kind::kParticlePriorRetry;
    const bool skipRescuePriorHypothesisOrderedIcp =
        context.options.skipOrderedIcpInRescuePriorHypothesis &&
        concreteAttemptKind >= attempt_kind::kPriorHypothesisOffset &&
        (context.parentAttemptKind == attempt_kind::kParticlePriorRetry ||
         context.parentAttemptKind == attempt_kind::kLegacyIcpReferenceRescue);
    attempt.alignmentRequest.skipOrderedReferenceIcp =
        skipParticleRetryOrderedIcp || skipRescuePriorHypothesisOrderedIcp;
    if (attempt.alignmentRequest.skipOrderedReferenceIcp) {
        if (skipParticleRetryOrderedIcp) {
            ++context.runtimeSummary.particlePriorRetryOrderedIcpSkippedCount;
        }
        if (skipRescuePriorHypothesisOrderedIcp) {
            ++context.runtimeSummary.rescuePriorHypothesisOrderedIcpSkippedCount;
        }
    }
    attempt.alignmentRequest.skipLegacyIcpReferenceAlignment =
        skipLostRecoveryLightweightLegacyIcp ||
        skipParticleRetryLegacyIcp ||
        skipRescuePriorHypothesisLegacyIcp;
    if (attempt.alignmentRequest.skipLegacyIcpReferenceAlignment) {
        if (skipLostRecoveryLightweightLegacyIcp) {
            ++context.runtimeSummary.lostRecoveryLightweightLegacyIcpSkippedCount;
        }
        if (skipParticleRetryLegacyIcp) {
            ++context.runtimeSummary.particlePriorRetryLegacyIcpSkippedCount;
        }
        if (skipRescuePriorHypothesisLegacyIcp) {
            ++context.runtimeSummary.rescuePriorHypothesisLegacyIcpSkippedCount;
        }
    }
    attempt.alignmentRequest.initialConfidence = attempt.initializerResult.value.confidence;
    attempt.alignmentRequest.initialResidual = attempt.initializerResult.value.residual;
    attempt.alignmentRequest.initialOverlap = attempt.initializerResult.value.overlap;
    attempt.alignmentRequest.initialCorrespondenceCount =
        attempt.initializerResult.value.correspondenceCount;
    attempt.alignmentRequest.initialFromCoarseAlignment =
        attempt.initializerResult.value.coarseAlignmentUsed;
    attempt.alignmentRequest.initialCoarseSource =
        attempt.initializerResult.value.coarseSource;
    attempt.alignmentRequest.initialCoarseReferenceSource =
        attempt.initializerResult.value.coarseReferenceSource;
    attempt.alignmentRequest.initialCoarseReferenceFrameId =
        attempt.initializerResult.value.coarseReferenceFrameId;
    ++context.runtimeSummary.fineAlignCount;
    auto alignmentCandidatesResult = [&]() {
        ScopedPipelineSeconds timer(context.runtimeSummary.fineAlignSeconds);
        return fineAligner_.alignCandidates(attempt.alignmentRequest);
    }();
    // The coarse result belongs to this local attempt; it cannot travel with the result.
    attempt.alignmentRequest.competingCoarseSeed = nullptr;
    attempt.alignmentRequest.matureSurface = nullptr;
    attempt.alignmentCandidates = alignmentCandidatesResult.value;
    const std::optional<std::size_t> selectedAlignmentCandidate =
        context.chooseAlignmentCandidate != nullptr
            ? context.chooseAlignmentCandidate(attempt.alignmentCandidates)
            : std::nullopt;
    const bool selectedAlignmentCandidateUsable =
        selectedAlignmentCandidate.has_value() &&
        !isFailure(attempt.alignmentCandidates[*selectedAlignmentCandidate].status) &&
        attempt.alignmentCandidates[*selectedAlignmentCandidate].poseValid;
    if (selectedAlignmentCandidateUsable) {
        for (auto& candidate : attempt.alignmentCandidates) {
            candidate.selectedCandidate = false;
        }
        attempt.alignmentCandidates[*selectedAlignmentCandidate].selectedCandidate =
            true;
        markSelectedAlignmentCandidateUsed(
            attempt.alignmentCandidates[*selectedAlignmentCandidate]);
        attempt.alignmentResult =
            TrackingResult<AlignmentResult>::success(
                attempt.alignmentCandidates[*selectedAlignmentCandidate]);
    } else {
        const TrackingStatusCode failureCode =
            isFailure(alignmentCandidatesResult.code)
                ? alignmentCandidatesResult.code
                : TrackingStatusCode::ComputeFailed;
        AlignmentResult fallbackAlignment;
        if (selectedAlignmentCandidate.has_value()) {
            fallbackAlignment = attempt.alignmentCandidates[*selectedAlignmentCandidate];
        } else if (!attempt.alignmentCandidates.empty()) {
            fallbackAlignment = attempt.alignmentCandidates.front();
        }
        fallbackAlignment.frameId = context.frameId;
        fallbackAlignment.status = failureCode;
        fallbackAlignment.selectedCandidate = false;
        fallbackAlignment.candidateSource = AlignmentCandidateSource::None;
        fallbackAlignment.poseValid = false;
        const std::string failureReason =
            !alignmentCandidatesResult.error.reason.empty()
                ? alignmentCandidatesResult.error.reason
                : (attempt.alignmentCandidates.empty()
                       ? "fine aligner returned no alignment candidates"
                       : "fine aligner returned no usable alignment candidates");
        attempt.alignmentResult =
            TrackingResult<AlignmentResult>::failure(
                failureCode,
                alignmentCandidatesResult.error.module,
                failureReason,
                alignmentCandidatesResult.error.legacyCode);
        attempt.alignmentResult.value = fallbackAlignment;
    }
    attempt.alignmentResult.value.initialFromCoarseAlignment =
        attempt.alignmentRequest.initialFromCoarseAlignment;
    attempt.alignmentResult.value.initialCoarseSource =
        attempt.alignmentRequest.initialCoarseSource;
    attempt.alignmentResult.value.initialCoarseReferenceSource =
        attempt.alignmentRequest.initialCoarseReferenceSource;
    attempt.alignmentResult.value.initialCoarseReferenceFrameId =
        attempt.alignmentRequest.initialCoarseReferenceFrameId;
    if (attempt.alignmentRequest.initialFromCoarseAlignment) {
        attempt.alignmentResult.value.initialCoarseResidual =
            attempt.alignmentRequest.initialResidual;
        attempt.alignmentResult.value.initialCoarseCorrespondenceCount =
            attempt.alignmentRequest.initialCorrespondenceCount;
    }
    appendStageStatus(context.pipelineResult,
                      TrackingPipelineStage::FineAlign,
                      attempt.alignmentResult.code,
                      context.firstFailure,
                      context.blocking);

    ValidationInput validationInput;
    validationInput.frameId = context.frameId;
    validationInput.alignment = attempt.alignmentResult.value;
    validationInput.reference = attempt.referenceResult.value;
    validationInput.referenceQuality = attempt.referenceResult.value.quality;
    validationInput.priorCandidates = context.priorCandidates;
    validationInput.frameQuality = context.frameQuality;
    validationInput.lastAcceptedPose = context.accepted.pose;
    validationInput.lastAcceptedPoseValid = context.accepted.poseValid;
    validationInput.lastAcceptedFrameId = context.accepted.frameId;
    ++context.runtimeSummary.validationCount;
    attempt.validationResult = [&]() {
        ScopedPipelineSeconds timer(context.runtimeSummary.validationSeconds);
        return poseValidator_.decide(validationInput);
    }();
    if (attempt.validationResult.value.type == TrackingDecisionType::Accepted &&
        !attempt.validationResult.value.poseValid) {
        attempt.validationResult.value.type = TrackingDecisionType::Dropped;
        attempt.validationResult.value.reason = TrackingRiskReason::AlignmentUnstable;
    }
    attempt.validationReachedRecoverableDecision =
        attempt.validationResult.value.type == TrackingDecisionType::RejectedRecoverable ||
        attempt.validationResult.value.type == TrackingDecisionType::NeedsReloc;
    appendStageStatus(context.pipelineResult,
                      TrackingPipelineStage::PoseValidate,
                      attempt.validationResult.code,
                      context.firstFailure,
                      context.blocking && !attempt.validationReachedRecoverableDecision);
    return attempt;
}

} // namespace aidite::slam::tracking_v3
