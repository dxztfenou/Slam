#include "TrackingV3/Workflow/TrackingAttemptOrchestrationWorkflow.h"

#include "TrackingV3/Pipeline/BasicTrackingPipeline.h"

#include <algorithm>

namespace aidite::slam::tracking_v3 {

TrackingAttemptOrchestrationWorkflow::TrackingAttemptOrchestrationWorkflow(
    InitialAttemptWorkflow& initialWorkflow,
    RecoveryAttemptWorkflow& recoveryWorkflow,
    AttemptExecutor& attemptExecutor,
    CandidateSelector& selector,
    TrackingModeStateMachine& modeState)
    : initialWorkflow_(initialWorkflow)
    , recoveryWorkflow_(recoveryWorkflow)
    , attemptExecutor_(attemptExecutor)
    , selector_(selector)
    , modeState_(modeState)
{
}

bool TrackingAttemptOrchestrationWorkflow::attemptAccepted(
    const TrackingPoseAttempt& attempt) noexcept
{
    return attempt.validationResult.value.type == TrackingDecisionType::Accepted &&
           attempt.validationResult.value.poseValid;
}

bool TrackingAttemptOrchestrationWorkflow::attemptUsesGroundedReference(
    const TrackingPoseAttempt& attempt) noexcept
{
    const ReferenceResult& reference = attempt.referenceResult.value;
    const auto source = attempt.alignmentResult.value.candidateSource;
    return source == AlignmentCandidateSource::CudaMatureSurfaceAnchor ||
           (!isCudaColoredCandidate(source) &&
            (reference.supportsLargeUpdateRecovery || reference.selectedFromGuideFrame));
}

bool TrackingAttemptOrchestrationWorkflow::hasRaycastOrderedReference(
    const ReferenceResult& reference) noexcept
{
    return reference.source == ReferenceSource::TsdfRaycast &&
           reference.orderedReferencePoseValid &&
           (reference.orderedReferenceFrame != nullptr ||
            (reference.nativeReferenceViewKind ==
                 ReferenceNativeViewKind::LegacyPointImage &&
             reference.nativeReferenceView != nullptr));
}

bool TrackingAttemptOrchestrationWorkflow::needsAlternativeHypothesis(
    const TrackingPoseAttempt& attempt,
    const BasicTrackingPipelineOptions& options) noexcept
{
    return attempt.validationReachedRecoverableDecision ||
           (options.arbitrateAcceptedUngroundedReference &&
            attemptAccepted(attempt) &&
            !attempt.alignmentResult.value.cudaKinematicVerified &&
            !attemptUsesGroundedReference(attempt));
}

bool TrackingAttemptOrchestrationWorkflow::
    shouldDeferUngroundedFallbackPriorPromotion(
        const TrackingPoseAttempt& attempt,
        const BasicTrackingPipelineOptions& options) noexcept
{
    if (!options.arbitrateAcceptedUngroundedReference ||
        !attemptAccepted(attempt) ||
        attempt.alignmentResult.value.cudaKinematicVerified ||
        attempt.attemptKind < attempt_kind::kPriorHypothesisOffset ||
        attemptUsesGroundedReference(attempt)) {
        return false;
    }

    const ReferenceResult& reference = attempt.referenceResult.value;
    const ReferenceProvenance& provenance = reference.provenance;
    return reference.source == ReferenceSource::ProjectiveMapAssociation &&
           provenance.requestedSource == ReferenceSource::TsdfRaycast &&
           provenance.selectionKind == ReferenceSelectionKind::Fallback &&
           provenance.qualityRejected;
}

TrackingAttemptOrchestrationPreflight
TrackingAttemptOrchestrationWorkflow::prepareFrame(
    const TrackingAttemptOrchestrationPreflightInput& input)
{
    TrackingAttemptOrchestrationPreflight preflight;
    preflight.continuingLostRecoveryEpisode =
        input.mode.continuingLostRecovery;
    preflight.lostRecoveryEpisodeAnchorFrameId =
        input.mode.lostRecoveryAnchorFrameId;

    if (!preflight.continuingLostRecoveryEpisode) {
        return preflight;
    }

    ++input.runtimeSummary.lostRecoveryEpisodeFrameCount;
    const bool lostRecoveryEscalationAlreadyUsed =
        modeState_.lostRecoveryEscalationAlreadyUsed(
            preflight.lostRecoveryEpisodeAnchorFrameId);

    if (input.options.useLostRecoveryLightweightReacquisition &&
        lostRecoveryEscalationAlreadyUsed) {
        const int minDeferredFramesBeforeLightweight =
            std::max(0,
                     input.options
                         .lostRecoveryLightweightReacquisitionMinDeferredFrames);
        const int stride =
            std::max(1,
                     input.options.lostRecoveryLightweightReacquisitionStride);
        const LostRecoveryLightweightCadence lightweightCadence =
            modeState_.updateLostRecoveryLightweightCadence(
                preflight.lostRecoveryEpisodeAnchorFrameId,
                minDeferredFramesBeforeLightweight,
                stride);
        if (lightweightCadence == LostRecoveryLightweightCadence::Skipped) {
            ++input.runtimeSummary.lostRecoveryLightweightSkippedCount;
            preflight.rejectBeforeAttempt = true;
            preflight.rejectionReason =
                TrackingRiskReason::ReferenceInsufficient;
            preflight.rejectionStatus = TrackingStatusCode::ComputeFailed;
            return preflight;
        }
        if (lightweightCadence != LostRecoveryLightweightCadence::Inactive) {
            ++input.runtimeSummary
                  .lostRecoveryLightweightReacquisitionAllowedCount;
            preflight.lostRecoveryLightweightReacquisitionActive = true;
        }
    }

    preflight.lostRecoveryEscalationDeferredCount =
        modeState_.lostRecoveryEscalationDeferredFrameCount();
    preflight.sustainedLostRecoveryNeedsDenseLegacyIcp =
        lostRecoveryEscalationAlreadyUsed &&
        preflight.lostRecoveryEscalationDeferredCount >=
            std::max(input.options.legacyIcpFailureRelocThreshold, 0);
    return preflight;
}

MotionPriorRequest
TrackingAttemptOrchestrationWorkflow::makeRoutineMotionPriorRequest(
    int frameId,
    const SurfaceFrame* frame,
    const TrackingAcceptedState& accepted,
    const BasicTrackingPipelineOptions& options,
    const TrackingAttemptOrchestrationPreflight* preflight)
{
    MotionPriorRequest request;
    request.frameId = frameId;
    request.frame = frame;
    const bool continuousAcceptedFrameForPrior =
        accepted.poseValid && accepted.frameId + 1 == frameId;
    const bool routinePrimaryCoarseWillHandlePrior =
        continuousAcceptedFrameForPrior &&
        !options.deferPrimaryCoarseAlignment &&
        options.skipLkWhenPrimaryCoarseAlignment;
    const bool routinePrimaryCoarseWillUseLightweightPrior =
        continuousAcceptedFrameForPrior &&
        options.deferPrimaryCoarseAlignment &&
        options.useLightweightPriorWhenPrimaryCoarseDeferred;
    request.useLkCandidate =
        !(continuousAcceptedFrameForPrior &&
          (routinePrimaryCoarseWillHandlePrior ||
           routinePrimaryCoarseWillUseLightweightPrior));
    const bool skipRoutineParticleFallback =
        continuousAcceptedFrameForPrior &&
        (routinePrimaryCoarseWillHandlePrior ||
         routinePrimaryCoarseWillUseLightweightPrior);
    // 在持续失跟等待重定位接管阶段，仅每 4 帧保留 1 次重型粒子滤波大步搜寻，避免每帧空烧 30+ ms 撑爆实时队列
    const bool throttleSustainedLostParticleFallback =
        preflight != nullptr &&
        preflight->continuingLostRecoveryEpisode &&
        preflight->sustainedLostRecoveryNeedsDenseLegacyIcp &&
        (preflight->lostRecoveryEscalationDeferredCount % 4 != 0);
    request.allowParticleFallback = !throttleSustainedLostParticleFallback;
    request.allowLargeStepParticleFallback =
        !skipRoutineParticleFallback && !throttleSustainedLostParticleFallback;
    request.allowLowConfidenceParticleFallback =
        !skipRoutineParticleFallback && !throttleSustainedLostParticleFallback;
    return request;
}

TrackingAttemptOrchestrationOutcome
TrackingAttemptOrchestrationWorkflow::execute(
    const TrackingAttemptOrchestrationInput& input)
{
    TrackingAttemptOrchestrationOutcome outcome;
    std::optional<ReferenceResult> raycastReferenceForGuideUpdate;

    const WorkflowAttemptExecution executeWorkflowAttempt =
        [&](TrackingResult<ReferenceResult> reference,
            const MotionPriorCandidateSet& priorCandidates,
            int attemptKind,
            bool blocking,
            bool allowLegacyIcpReferenceRescue,
            bool diagnoseLegacyIcpReferenceAlignment,
            bool allowAlternatePriorHypothesis,
            const TrackingAcceptedState& accepted,
            bool pendingRecoveryActive,
            int primaryCoarseArbiterBypassAcceptCount) -> TrackingPoseAttempt {
        TrackingPoseAttempt attempt;
        attempt.attemptKind = attemptKind;
        attempt.referenceResult = std::move(reference);
        if (attempt.referenceResult &&
            hasRaycastOrderedReference(attempt.referenceResult.value)) {
            raycastReferenceForGuideUpdate = attempt.referenceResult.value;
        }
        const AttemptExecutionContext executionContext{
            input.frameId,
            input.frame,
            priorCandidates,
            CandidateSelector::selectAlignmentCandidate,
            accepted,
            pendingRecoveryActive,
            primaryCoarseArbiterBypassAcceptCount,
            input.frameQuality,
            attemptKind,
            blocking,
            allowLegacyIcpReferenceRescue,
            diagnoseLegacyIcpReferenceAlignment,
            allowAlternatePriorHypothesis,
            input.preflight.lostRecoveryLightweightReacquisitionActive,
            input.preflight.sustainedLostRecoveryNeedsDenseLegacyIcp,
            input.options,
            input.runtimeSummary,
            input.pipelineResult,
            input.firstFailure,
            accepted.frameId == input.accepted.frameId && !pendingRecoveryActive
                ? input.kinematic : nullptr,
            attemptKind == attempt_kind::kPrimaryReference && !pendingRecoveryActive
                ? input.matureSurface : nullptr};
        TrackingPoseAttempt selectedAttempt =
            attemptExecutor_.execute(std::move(attempt), executionContext);
        std::optional<TrackingPoseAttempt> priorAttempt =
            attemptExecutor_.executeAlternatePriorHypothesis(selectedAttempt,
                                                             executionContext);
        if (priorAttempt) {
            const auto preference = selector_.compare(*priorAttempt, selectedAttempt, accepted);
            if (input.options.observeAlternatePriorComparison) {
                input.options.observeAlternatePriorComparison(input.frameId, accepted,
                                                              selectedAttempt, *priorAttempt,
                                                              preference);
            }
            bool keepPrimary = false;
#if defined(AIDITE_SLAM_SAMPLE_SELECTION_REPLAY)
            keepPrimary = preference.prefersCandidate &&
                preference.reason == CandidatePreferenceReason::Continuity &&
                attemptAccepted(selectedAttempt) && attemptAccepted(*priorAttempt) &&
                input.options.keepPrimaryForSelectionReplay &&
                input.options.keepPrimaryForSelectionReplay(
                    input.frameId, accepted, selectedAttempt, *priorAttempt);
#endif
            if (preference.prefersCandidate && !keepPrimary) {
                selectedAttempt = std::move(*priorAttempt);
            }
        }
        attemptExecutor_.recordSelectedAttemptTelemetry(selectedAttempt,
                                                        executionContext);
        return selectedAttempt;
    };

    InitialAttemptWorkflowContext initialWorkflowContext{
        input.frameId,
        input.frame,
        input.priorCandidates,
        input.mode,
        modeState_,
        input.accepted,
        input.frameQuality,
        input.referenceRequestContext,
        input.preflight.lostRecoveryLightweightReacquisitionActive,
        input.preflight.sustainedLostRecoveryNeedsDenseLegacyIcp,
        input.options,
        input.runtimeSummary,
        input.pipelineResult,
        input.firstFailure};
    InitialAttemptWorkflowOutcome initialOutcome =
        initialWorkflow_.execute(initialWorkflowContext,
                                 executeWorkflowAttempt);
    const bool primaryAttemptSkippedByPendingRecoveryConfirmation =
        initialOutcome.primaryAttemptSkippedByPendingRecoveryConfirmation;

    TrackingPoseAttempt finalAttempt = std::move(initialOutcome.selectedAttempt);
    outcome.primaryAttemptTrace =
        TrackingFramePublicationWorkflow::makePrimaryAttemptPublicationTrace(
            finalAttempt);

    const auto makeRecoveryContext = [&]() {
        return RecoveryAttemptWorkflowContext{
            input.frameId,
            input.frame,
            input.priorCandidates,
            input.accepted,
            &modeState_.state().referenceAnchor,
            modeState_.state().pendingRecovery.has_value(),
            modeState_.state().consecutivePrimaryCoarseArbiterBypassAcceptCount,
            input.frameQuality,
            input.referenceRequestContext,
            input.preflight.lostRecoveryLightweightReacquisitionActive,
            input.preflight.sustainedLostRecoveryNeedsDenseLegacyIcp,
            input.options,
            input.runtimeSummary,
            input.pipelineResult,
            input.firstFailure,
            input.kinematic};
    };

    const auto runRecoveryEscalationPlan = [&]() {
        RecoveryAttemptWorkflowContext recoveryContext = makeRecoveryContext();
        RecoveryAttemptWorkflowOutcome recoveryOutcome =
            recoveryWorkflow_.execute(std::move(finalAttempt), recoveryContext);
        if (recoveryOutcome.latestRaycastReference.has_value()) {
            raycastReferenceForGuideUpdate =
                recoveryOutcome.latestRaycastReference.value();
        }
        finalAttempt = std::move(recoveryOutcome.selectedAttempt);
        outcome.retryTrace =
            TrackingFramePublicationWorkflow::makeRetryPublicationTrace(
                recoveryOutcome.telemetry);
    };

    const auto runBoundedLostRecoveryPlan = [&]() {
        if (!needsAlternativeHypothesis(finalAttempt, input.options)) {
            return;
        }
        if (!modeState_.beginLostRecoveryEscalation(
                input.preflight.lostRecoveryEpisodeAnchorFrameId)) {
            RecoveryAttemptWorkflowContext recoveryContext = makeRecoveryContext();
            const AcceptedFrameReferenceRescueDiagnostics rescueDiagnostics =
                recoveryWorkflow_.acceptedFrameReferenceRescueDiagnostics(
                    finalAttempt, recoveryContext);
            ++input.runtimeSummary.lostRecoveryEscalationDeferredCount;
            outcome.retryTrace.initialAttemptRecoverable =
                finalAttempt.validationReachedRecoverableDecision;
            outcome.retryTrace.initialNeedsAlternativeHypothesis = true;
            outcome.retryTrace.acceptedFrameReferenceRescueSustainedLost =
                rescueDiagnostics.sustainedLostRecoveryNeedsDenseLegacyIcp;
            outcome.retryTrace.acceptedFrameReferenceRescueAttemptNotAccepted =
                rescueDiagnostics.attemptNotAccepted;
            outcome.retryTrace.acceptedFrameReferenceRescueUsesTsdfRaycast =
                rescueDiagnostics.attemptUsesTsdfRaycast;
            outcome.retryTrace.acceptedFrameReferenceRescueLowLegacyFixedReference =
                rescueDiagnostics.lowLegacyFixedReference;
            outcome.retryTrace.acceptedFrameReferenceRescueAcceptedPoseValid =
                rescueDiagnostics.acceptedPoseValid;
            outcome.retryTrace.acceptedFrameReferenceRescueAcceptedFrameAvailable =
                rescueDiagnostics.acceptedFrameAvailable;
            outcome.retryTrace.acceptedFrameReferenceRescueEligible =
                rescueDiagnostics.eligible;
            outcome.retryTrace.noWorkReason = static_cast<int>(
                RecoveryNoWorkReason::LostRecoveryEscalationDeferred);
            return;
        }
        ++input.runtimeSummary.lostRecoveryEscalationAllowedCount;
        runRecoveryEscalationPlan();
    };

    initialWorkflow_.maybeRunAcceptedCoarseValidation(
        initialWorkflowContext, finalAttempt, executeWorkflowAttempt);
    if (input.preflight.continuingLostRecoveryEpisode) {
        runBoundedLostRecoveryPlan();
    } else {
        runRecoveryEscalationPlan();
    }
    if (!primaryAttemptSkippedByPendingRecoveryConfirmation) {
        std::optional<TrackingPoseAttempt> confirmationAttempt =
            initialWorkflow_.executePendingRecoveryConfirmation(
                initialWorkflowContext, executeWorkflowAttempt);
        if (confirmationAttempt.has_value() &&
            confirmationAttempt->validationResult.value.type ==
                TrackingDecisionType::Accepted &&
            selector_.prefers(*confirmationAttempt,
                              finalAttempt,
                              input.accepted)) {
            finalAttempt = std::move(confirmationAttempt.value());
        }
    }

    outcome.selectedAttemptKind = finalAttempt.attemptKind;
    outcome.selectedAttemptWasAccepted = attemptAccepted(finalAttempt);
    outcome.selectedAttemptFollowsPrimaryCoarseArbiterBypass =
        modeState_.state().consecutivePrimaryCoarseArbiterBypassAcceptCount > 0;
    outcome.deferUngroundedFallbackPriorPromotion =
        shouldDeferUngroundedFallbackPriorPromotion(finalAttempt,
                                                    input.options);
    outcome.latestRaycastReference = std::move(raycastReferenceForGuideUpdate);
    outcome.selectedAttempt = std::move(finalAttempt);
    return outcome;
}

} // namespace aidite::slam::tracking_v3
