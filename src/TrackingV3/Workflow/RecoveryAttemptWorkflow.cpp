#include "TrackingV3/Workflow/RecoveryAttemptWorkflow.h"

#include "TrackingV3/Pipeline/BasicTrackingPipeline.h"

#include <chrono>
#include <limits>

namespace aidite::slam::tracking_v3 {
namespace {

constexpr int kAttemptKindTsdfRetry = 1;
constexpr int kAttemptKindParticlePriorRetry = 2;
constexpr int kAttemptKindLegacyIcpReferenceRescue = 3;
constexpr int kLowObservableOrderedReferenceIcpMaxCorrespondence = 512;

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

bool accepted(const TrackingPoseAttempt& attempt) noexcept
{
    return attempt.validationResult.value.type == TrackingDecisionType::Accepted &&
           attempt.validationResult.value.poseValid;
}

bool usesRaycastOrderedReference(const ReferenceResult& reference) noexcept
{
    return reference.source == ReferenceSource::TsdfRaycast &&
           reference.orderedReferencePoseValid &&
           (reference.orderedReferenceFrame != nullptr ||
            (reference.nativeReferenceViewKind ==
                 ReferenceNativeViewKind::LegacyPointImage &&
             reference.nativeReferenceView != nullptr));
}

bool selectedDirectParticlePrior(const TrackingPoseAttempt& attempt) noexcept
{
    return attempt.initializerResult &&
           !attempt.initializerResult.value.coarseAlignmentUsed &&
           attempt.initializerResult.value.selectedPriorSource ==
               MotionPriorSource::ParticleFallback;
}

MotionPriorSource firstPriorSource(const MotionPriorCandidateSet& candidates)
{
    for (const MotionPriorCandidate& candidate : candidates) {
        if (candidate.source != MotionPriorSource::None) {
            return candidate.source;
        }
    }
    return MotionPriorSource::None;
}

bool acceptedLowObservableLegacyIcpNeedsParticlePrior(
    const TrackingPoseAttempt& attempt,
    const TrackingAcceptedState& acceptedState) noexcept
{
    if (!accepted(attempt) || !acceptedState.poseValid ||
        !attempt.referenceResult || !attempt.initializerResult ||
        !attempt.alignmentResult ||
        attempt.referenceResult.value.source != ReferenceSource::TsdfRaycast ||
        attempt.initializerResult.value.selectedPriorSource ==
            MotionPriorSource::ParticleFallback) {
        return false;
    }

    const AlignmentResult& alignment = attempt.alignmentResult.value;
    return alignment.legacyIcpUsed && alignment.orderedReferenceIcpAttempted &&
           alignment.orderedReferenceIcpCandidateCorrespondenceCount <=
               kLowObservableOrderedReferenceIcpMaxCorrespondence;
}

struct RecoveryWorkDecision {
    RecoveryAttemptEligibility eligibility{};
    bool selectedDirectParticlePrior = false;
    bool particlePriorRetryAllowed = false;
    bool hasRecoveryWork = false;
    RecoveryNoWorkReason noWorkReason = RecoveryNoWorkReason::None;
};

bool orderedLegacyReferenceAvailable(const TrackingPoseAttempt& attempt) noexcept
{
    return attempt.referenceResult &&
           attempt.referenceResult.value.orderedReferencePoseValid &&
           (attempt.referenceResult.value.orderedReferenceFrame != nullptr ||
            (attempt.referenceResult.value.nativeReferenceViewKind ==
                 ReferenceNativeViewKind::LegacyPointImage &&
             attempt.referenceResult.value.nativeReferenceView != nullptr));
}

bool attemptUsesTsdfRaycast(const TrackingPoseAttempt& attempt) noexcept
{
    if (!attempt.referenceResult) {
        return false;
    }
    const ReferenceResult& reference = attempt.referenceResult.value;
    return reference.source == ReferenceSource::TsdfRaycast ||
           reference.provenance.requestedSource == ReferenceSource::TsdfRaycast;
}

bool lowLegacyFixedReference(const TrackingPoseAttempt& attempt,
                             std::size_t minValidPoints) noexcept
{
    if (minValidPoints == 0U) {
        return false;
    }
    const int fixedValid =
        attempt.alignmentResult.value.legacyIcpFixedValidCount > 0
            ? attempt.alignmentResult.value.legacyIcpFixedValidCount
            : attempt.coarseResult.value.fixedValidCount;
    return fixedValid > 0 &&
           static_cast<std::size_t>(fixedValid) < minValidPoints;
}

AcceptedFrameReferenceRescueDiagnostics makeAcceptedFrameReferenceRescueDiagnostics(
    const TrackingPoseAttempt& attempt,
    const RecoveryAttemptWorkflowContext& context) noexcept
{
    AcceptedFrameReferenceRescueDiagnostics diagnostics;
    diagnostics.sustainedLostRecoveryNeedsDenseLegacyIcp =
        context.sustainedLostRecoveryNeedsDenseLegacyIcp;
    diagnostics.attemptNotAccepted = !accepted(attempt);
    diagnostics.attemptUsesTsdfRaycast = attemptUsesTsdfRaycast(attempt);
    diagnostics.lowLegacyFixedReference =
        lowLegacyFixedReference(
            attempt,
            context.options.legacyIcpFailureRelocMinValidPoints);
    diagnostics.acceptedPoseValid = context.accepted.poseValid;
    diagnostics.acceptedFrameAvailable = context.accepted.frame.has_value();
    diagnostics.eligible =
        diagnostics.sustainedLostRecoveryNeedsDenseLegacyIcp &&
        diagnostics.attemptNotAccepted &&
        diagnostics.attemptUsesTsdfRaycast &&
        diagnostics.lowLegacyFixedReference &&
        diagnostics.acceptedPoseValid &&
        diagnostics.acceptedFrameAvailable;
    return diagnostics;
}

RecoveryNoWorkReason classifyNoRecoveryWork(
    const TrackingPoseAttempt& attempt,
    const RecoveryAttemptWorkflowContext& context,
    const RecoveryWorkDecision& decision) noexcept
{
    if (decision.hasRecoveryWork) {
        return RecoveryNoWorkReason::None;
    }
    if (!decision.eligibility.needsAlternativeHypothesis) {
        return RecoveryNoWorkReason::NoAlternativeHypothesis;
    }
    if (decision.selectedDirectParticlePrior) {
        return RecoveryNoWorkReason::SelectedDirectParticlePrior;
    }
    if (!context.options.retryRecoverableWithLegacyIcpReference &&
        !context.options.retryRecoverableWithTsdfRaycastReference &&
        !context.options.retryRecoverableWithParticlePrior) {
        return RecoveryNoWorkReason::RetryOptionsDisabled;
    }
    if (context.options.retryRecoverableWithLegacyIcpReference &&
        !orderedLegacyReferenceAvailable(attempt)) {
        return RecoveryNoWorkReason::LegacyReferenceUnavailable;
    }
    if (context.options.retryRecoverableWithTsdfRaycastReference &&
        attemptUsesTsdfRaycast(attempt)) {
        return RecoveryNoWorkReason::AlreadyUsesTsdfRaycast;
    }
    return RecoveryNoWorkReason::NoRetryConditionMatched;
}

RecoveryWorkDecision makeRecoveryWorkDecision(
    const TrackingPoseAttempt& attempt,
    const RecoveryAttemptWorkflowContext& context,
    const RecoveryAttemptEligibilityEvaluator& evaluator) noexcept
{
    RecoveryWorkDecision decision;
    decision.eligibility = evaluator.evaluate({
        attempt,
        context.accepted,
        context.options.arbitrateAcceptedUngroundedReference,
        context.options.retryRecoverableWithLegacyIcpReference,
        context.options.retryRecoverableWithTsdfRaycastReference});
    decision.selectedDirectParticlePrior = selectedDirectParticlePrior(attempt);
    decision.particlePriorRetryAllowed =
        context.options.retryRecoverableWithParticlePrior &&
        (decision.eligibility.needsAlternativeHypothesis ||
         (context.options.validateAcceptedLowObservableLegacyIcpWithParticlePrior &&
          acceptedLowObservableLegacyIcpNeedsParticlePrior(attempt,
                                                          context.accepted))) &&
        !decision.selectedDirectParticlePrior;
    decision.hasRecoveryWork =
        decision.eligibility.legacyIcpReferenceRescueAllowed ||
        decision.eligibility.tsdfRetryAllowed ||
        decision.eligibility.nativeTsdfRetryRequired ||
        decision.particlePriorRetryAllowed;
    decision.noWorkReason =
        classifyNoRecoveryWork(attempt, context, decision);
    return decision;
}

void recordInitialRecoveryTelemetry(RecoveryAttemptTelemetry& telemetry,
                                    const TrackingPoseAttempt& attempt,
                                    const RecoveryAttemptWorkflowContext& context,
                                    const RecoveryWorkDecision& decision) noexcept
{
    telemetry.initialAttemptRecoverable =
        attempt.validationReachedRecoverableDecision;
    telemetry.recoveryWorkAvailable = decision.hasRecoveryWork;
    telemetry.noWorkReason = decision.noWorkReason;
    telemetry.initialNeedsAlternativeHypothesis =
        decision.eligibility.needsAlternativeHypothesis;
    telemetry.initialLegacyIcpReferenceRescueAllowed =
        decision.eligibility.legacyIcpReferenceRescueAllowed;
    telemetry.initialTsdfRetryAllowed = decision.eligibility.tsdfRetryAllowed;
    telemetry.initialNativeTsdfRetryRequired =
        decision.eligibility.nativeTsdfRetryRequired;
    telemetry.initialParticlePriorRetryAllowed =
        decision.particlePriorRetryAllowed;
    telemetry.initialSelectedDirectParticlePrior =
        decision.selectedDirectParticlePrior;
    const AcceptedFrameReferenceRescueDiagnostics rescueDiagnostics =
        makeAcceptedFrameReferenceRescueDiagnostics(attempt, context);
    telemetry.acceptedFrameReferenceRescueSustainedLost =
        rescueDiagnostics.sustainedLostRecoveryNeedsDenseLegacyIcp;
    telemetry.acceptedFrameReferenceRescueAttemptNotAccepted =
        rescueDiagnostics.attemptNotAccepted;
    telemetry.acceptedFrameReferenceRescueUsesTsdfRaycast =
        rescueDiagnostics.attemptUsesTsdfRaycast;
    telemetry.acceptedFrameReferenceRescueLowLegacyFixedReference =
        rescueDiagnostics.lowLegacyFixedReference;
    telemetry.acceptedFrameReferenceRescueAcceptedPoseValid =
        rescueDiagnostics.acceptedPoseValid;
    telemetry.acceptedFrameReferenceRescueAcceptedFrameAvailable =
        rescueDiagnostics.acceptedFrameAvailable;
    telemetry.acceptedFrameReferenceRescueEligible =
        rescueDiagnostics.eligible;
}

} // namespace

RecoveryAttemptWorkflow::RecoveryAttemptWorkflow(
    AttemptPlanner& planner,
    AttemptExecutor& executor,
    CandidateSelector& selector,
    MotionPriorEstimator& motionPrior,
    TrackingReferenceRequestFactory& referenceRequests)
    : planner_(planner)
    , executor_(executor)
    , selector_(selector)
    , motionPrior_(motionPrior)
    , referenceRequests_(referenceRequests)
{
}

bool RecoveryAttemptWorkflow::hasRecoveryWork(
    const TrackingPoseAttempt& attempt,
    const RecoveryAttemptWorkflowContext& context) const noexcept
{
    return makeRecoveryWorkDecision(attempt, context, eligibilityEvaluator_)
               .hasRecoveryWork;
}

AcceptedFrameReferenceRescueDiagnostics
RecoveryAttemptWorkflow::acceptedFrameReferenceRescueDiagnostics(
    const TrackingPoseAttempt& attempt,
    const RecoveryAttemptWorkflowContext& context) const noexcept
{
    return makeAcceptedFrameReferenceRescueDiagnostics(attempt, context);
}

bool RecoveryAttemptWorkflow::needsLostRecoveryEscalation(
    const TrackingPoseAttempt& attempt,
    const RecoveryAttemptWorkflowContext& context) const noexcept
{
    return eligibilityEvaluator_.evaluate({
        attempt,
        context.accepted,
        context.options.arbitrateAcceptedUngroundedReference,
        context.options.retryRecoverableWithLegacyIcpReference,
        context.options.retryRecoverableWithTsdfRaycastReference})
        .needsAlternativeHypothesis;
}

RecoveryAttemptWorkflowOutcome RecoveryAttemptWorkflow::execute(
    TrackingPoseAttempt initialAttempt,
    const RecoveryAttemptWorkflowContext& context)
{
    RecoveryAttemptWorkflowOutcome outcome;
    outcome.selectedAttempt = std::move(initialAttempt);
    const RecoveryWorkDecision initialDecision =
        makeRecoveryWorkDecision(outcome.selectedAttempt,
                                 context,
                                 eligibilityEvaluator_);
    recordInitialRecoveryTelemetry(outcome.telemetry,
                                    outcome.selectedAttempt,
                                    context,
                                    initialDecision);
    if (!initialDecision.hasRecoveryWork) {
        return outcome;
    }

    const auto eligibilityFor = [&](const TrackingPoseAttempt& attempt) {
        return eligibilityEvaluator_.evaluate({
            attempt,
            context.accepted,
            context.options.arbitrateAcceptedUngroundedReference,
            context.options.retryRecoverableWithLegacyIcpReference,
            context.options.retryRecoverableWithTsdfRaycastReference});
    };
    const auto executeWithReference =
        [&](TrackingResult<ReferenceResult> reference,
            const MotionPriorCandidateSet& priors,
            int attemptKind,
            bool allowLegacyIcpReferenceRescue,
            bool diagnoseLegacyIcpReferenceAlignment) {
            if (reference && usesRaycastOrderedReference(reference.value)) {
                outcome.latestRaycastReference = reference.value;
            }
            TrackingPoseAttempt attempt;
            attempt.attemptKind = attemptKind;
            attempt.referenceResult = std::move(reference);
            const AttemptExecutionContext executionContext{
                context.frameId,
                context.frame,
                priors,
                CandidateSelector::selectAlignmentCandidate,
                context.accepted,
                context.pendingRecoveryActive,
                context.primaryCoarseArbiterBypassAcceptCount,
                context.frameQuality,
                attemptKind,
                false,
                allowLegacyIcpReferenceRescue,
                diagnoseLegacyIcpReferenceAlignment,
                true,
                context.lostRecoveryLightweightReacquisitionActive,
                context.sustainedLostRecoveryNeedsDenseLegacyIcp,
                context.options,
                context.runtimeSummary,
                context.pipelineResult,
                context.firstFailure,
                context.pendingRecoveryActive ? nullptr : context.kinematic};
            TrackingPoseAttempt selectedAttempt =
                executor_.execute(std::move(attempt), executionContext);
            std::optional<TrackingPoseAttempt> priorAttempt =
                executor_.executeAlternatePriorHypothesis(selectedAttempt,
                                                          executionContext);
            if (priorAttempt) {
                const auto preference =
                    selector_.compare(*priorAttempt, selectedAttempt, context.accepted);
                bool keepPrimary = false;
#if defined(AIDITE_SLAM_SAMPLE_SELECTION_REPLAY)
                keepPrimary = attemptKind == kAttemptKindTsdfRetry &&
                    preference.prefersCandidate &&
                    preference.reason == CandidatePreferenceReason::Continuity &&
                    accepted(selectedAttempt) && accepted(*priorAttempt) &&
                    context.options.keepPrimaryForSelectionReplay &&
                    context.options.keepPrimaryForSelectionReplay(
                        context.frameId, context.accepted, selectedAttempt, *priorAttempt);
#endif
                if (preference.prefersCandidate && !keepPrimary) {
                    selectedAttempt = std::move(*priorAttempt);
                }
            }
            executor_.recordSelectedAttemptTelemetry(selectedAttempt,
                                                     executionContext);
            return selectedAttempt;
        };
    const auto buildReference =
        [&](ReferenceSource source,
            const MotionPriorCandidateSet& priors,
            bool requireNativeLegacyReference) {
            TrackingReferenceRequestContext requestContext =
                context.referenceRequestContext;
            requestContext.accepted = context.accepted;
            requestContext.referenceAnchor = context.referenceAnchor;
            ReferenceRequest request = referenceRequests_.make(
                requestContext,
                source,
                priors,
                false,
                requireNativeLegacyReference);
            return executor_.buildReference(std::move(request),
                                            false,
                                            context.runtimeSummary,
                                            context.pipelineResult,
                                            context.firstFailure);
        };
    const auto replaceIfPreferred = [&](TrackingPoseAttempt candidate) {
        if (accepted(candidate) &&
            selector_.prefers(candidate,
                              outcome.selectedAttempt,
                              context.accepted)) {
            outcome.selectedAttempt = std::move(candidate);
        }
    };
    const auto runParticlePriorRetry = [&]() {
        const RecoveryAttemptEligibility eligibility =
            eligibilityFor(outcome.selectedAttempt);
        const bool particleRetryAllowed =
            context.options.retryRecoverableWithParticlePrior &&
            (eligibility.needsAlternativeHypothesis ||
             (context.options.validateAcceptedLowObservableLegacyIcpWithParticlePrior &&
               acceptedLowObservableLegacyIcpNeedsParticlePrior(
                   outcome.selectedAttempt, context.accepted))) &&
            !selectedDirectParticlePrior(outcome.selectedAttempt);
        if (!particleRetryAllowed) {
            return;
        }

        outcome.telemetry.particlePriorRetryAttempted = true;
        MotionPriorRequest request;
        request.frameId = context.frameId;
        request.frame = context.frame;
        request.useLkCandidate = false;
        request.allowParticleFallback = true;
        request.allowLargeStepParticleFallback = true;
        request.allowLowConfidenceParticleFallback = true;
        request.forceParticleFallback = true;
        const auto particlePrior = [&]() {
            ScopedPipelineSeconds timer(context.runtimeSummary.motionPriorSeconds);
            return motionPrior_.estimate(request);
        }();
        outcome.telemetry.particlePriorRetryStatus = particlePrior.code;
        outcome.telemetry.particlePriorRetryLegacyCode =
            particlePrior.error.legacyCode;
        outcome.telemetry.particlePriorRetryFailureReason =
            particlePrior.error.reason;
        appendStageStatus(context.pipelineResult,
                          TrackingPipelineStage::MotionPrior,
                          particlePrior.code,
                          context.firstFailure,
                          false);
        if (!particlePrior) {
            return;
        }

        outcome.telemetry.particlePriorRetryPriorAvailable =
            !particlePrior.value.empty();
        outcome.telemetry.particlePriorRetryPriorSource =
            firstPriorSource(particlePrior.value);
        const ReferenceSource source =
            context.options.preferTsdfRaycastReference &&
                    context.accepted.poseValid
                ? ReferenceSource::TsdfRaycast
                : ReferenceSource::ProjectiveMapAssociation;
        auto reference = buildReference(source, particlePrior.value, false);
        if (!reference) {
            return;
        }
        outcome.telemetry.particlePriorRetryReferenceAvailable = true;
        outcome.telemetry.particlePriorRetryReferenceSource = reference.value.source;
        TrackingPoseAttempt candidate = executeWithReference(
            std::move(reference),
            particlePrior.value,
            kAttemptKindParticlePriorRetry,
            false,
            context.options.diagnoseLegacyIcpReferenceForRelocTrigger);
        outcome.telemetry.particlePriorRetryDecision =
            candidate.validationResult.value;
        outcome.telemetry.particlePriorRetryResidual =
            candidate.alignmentResult.value.residual;
        outcome.telemetry.particlePriorRetryOverlap =
            candidate.alignmentResult.value.overlap;
        outcome.telemetry.particlePriorRetryCorrespondenceCount =
            candidate.alignmentResult.value.correspondenceCount;
        if (accepted(candidate) &&
            selector_.prefers(candidate,
                              outcome.selectedAttempt,
                              context.accepted)) {
            outcome.telemetry.particlePriorRetryAccepted = true;
            outcome.selectedAttempt = std::move(candidate);
        }
    };
    const RecoveryRetryOrder retryOrder =
        context.options.retryParticlePriorBeforeReferenceRescue
            ? RecoveryRetryOrder::ParticleBeforeReference
            : RecoveryRetryOrder::ReferenceBeforeParticle;
    const RecoveryAttemptPlan plan = planner_.planRecoveryAttempts(retryOrder);
    for (std::size_t index = 0; index < plan.size; ++index) {
        switch (plan[index]) {
        case RecoveryAttemptKind::NativeTsdfRetry: {
            if (!eligibilityFor(outcome.selectedAttempt).nativeTsdfRetryRequired) {
                break;
            }
            outcome.telemetry.tsdfRetryAttempted = true;
            auto reference = buildReference(ReferenceSource::TsdfRaycast,
                                            context.priorCandidates,
                                            true);
            if (reference) {
                TrackingPoseAttempt candidate = executeWithReference(
                    std::move(reference),
                    context.priorCandidates,
                    kAttemptKindTsdfRetry,
                    false,
                    context.options.diagnoseLegacyIcpReferenceForRelocTrigger);
                outcome.telemetry.tsdfRetryDecision = candidate.validationResult.value;
                if (accepted(candidate) &&
                    selector_.prefers(candidate,
                                      outcome.selectedAttempt,
                                      context.accepted)) {
                    outcome.telemetry.tsdfRetryAccepted = true;
                    outcome.selectedAttempt = std::move(candidate);
                }
            }
            break;
        }
        case RecoveryAttemptKind::LegacyIcpReferenceRescue: {
            if (!eligibilityFor(outcome.selectedAttempt)
                     .legacyIcpReferenceRescueAllowed) {
                break;
            }
            TrackingPoseAttempt candidate = executeWithReference(
                outcome.selectedAttempt.referenceResult,
                context.priorCandidates,
                kAttemptKindLegacyIcpReferenceRescue,
                true,
                false);
            replaceIfPreferred(std::move(candidate));
            break;
        }
        case RecoveryAttemptKind::TsdfRetry: {
            if (!eligibilityFor(outcome.selectedAttempt).tsdfRetryAllowed) {
                break;
            }
            outcome.telemetry.tsdfRetryAttempted = true;
            auto reference = buildReference(ReferenceSource::TsdfRaycast,
                                            context.priorCandidates,
                                            false);
            if (reference) {
                TrackingPoseAttempt candidate = executeWithReference(
                    std::move(reference),
                    context.priorCandidates,
                    kAttemptKindTsdfRetry,
                    false,
                    context.options.diagnoseLegacyIcpReferenceForRelocTrigger);
                outcome.telemetry.tsdfRetryDecision = candidate.validationResult.value;
                if (accepted(candidate) &&
                    selector_.prefers(candidate,
                                      outcome.selectedAttempt,
                                      context.accepted)) {
                    outcome.telemetry.tsdfRetryAccepted = true;
                    outcome.selectedAttempt = std::move(candidate);
                }
            }
            break;
        }
        case RecoveryAttemptKind::ParticlePriorRetry:
            runParticlePriorRetry();
            break;
        }
    }
    return outcome;
}

} // namespace aidite::slam::tracking_v3
