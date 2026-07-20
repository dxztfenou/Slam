#include "TrackingV3/Workflow/TrackingRecoveryTransitionWorkflow.h"

#include "TrackingV3/Pipeline/BasicTrackingPipeline.h"

namespace aidite::slam::tracking_v3 {

TrackingRecoveryTransitionResult TrackingRecoveryTransitionWorkflow::classify(
    const TrackingRecoveryTransitionRequest& request) const
{
    TrackingRecoveryTransitionResult result;

    const int selectedAttemptBaseKind =
        request.selectedAttemptKind >= attempt_kind::kPriorHypothesisOffset
            ? request.selectedAttemptKind - attempt_kind::kPriorHypothesisOffset
            : request.selectedAttemptKind;
    const bool currentFrameBridgesMissingFrame =
        request.contextLastAcceptedPoseValid &&
        request.contextLastAcceptedFrameId >= 0 &&
        request.contextLastAcceptedFrameId + 1 < request.decision.frameId;
    const bool selectedAttemptUsesRecoveryPrior =
        request.initializer.selectedPriorSource ==
            MotionPriorSource::ParticleFallback ||
        request.initializer.selectedPriorSource == MotionPriorSource::Reloc ||
        request.metrics.priorSource == MotionPriorSource::ParticleFallback ||
        request.metrics.priorSource == MotionPriorSource::Reloc;
    const bool selectedAttemptIsRecoveryBranch =
        selectedAttemptBaseKind == attempt_kind::kParticlePriorRetry ||
        (selectedAttemptBaseKind == attempt_kind::kLegacyIcpReferenceRescue &&
         selectedAttemptUsesRecoveryPrior) ||
        (selectedAttemptBaseKind !=
             attempt_kind::kProvisionalRecoveryConfirmation &&
         currentFrameBridgesMissingFrame && selectedAttemptUsesRecoveryPrior);
    const bool primaryParticleCoarseOrderedRefinementNeedsConfirmation =
        selectedAttemptBaseKind == attempt_kind::kPrimaryReference &&
        request.initializer.coarseAlignmentUsed &&
        request.initializer.selectedPriorSource ==
            MotionPriorSource::ParticleFallback &&
        request.metrics.referenceSource == ReferenceSource::TsdfRaycast &&
        request.alignment.orderedReferenceIcpUsed &&
        !request.alignment.legacyIcpUsed &&
        request.alignment.orderedReferenceIcpPoseUpdateTranslationMm >
            request.alignment.orderedReferenceIcpInitialStepTranslationMm;

    result.currentFrameStartsPendingRecovery =
        request.decision.type == TrackingDecisionType::Accepted &&
        !request.relocAccepted &&
        request.selectedAttemptWasAccepted &&
        (selectedAttemptIsRecoveryBranch ||
         primaryParticleCoarseOrderedRefinementNeedsConfirmation ||
         (request.stageLowObservableParticleAfterArbiterBypassAsPendingRecovery &&
          request.usePrimaryCoarseArbiter &&
          request.selectedAttemptFollowsPrimaryCoarseArbiterBypass &&
          request.primaryAttemptArbiterReferenceLowObservable &&
          request.selectedAttemptKind == attempt_kind::kPrimaryReference &&
          request.initializer.coarseAlignmentUsed &&
          request.initializer.selectedPriorSource ==
              MotionPriorSource::ParticleFallback)) &&
        request.contextLastAcceptedPoseValid;
    if (result.currentFrameStartsPendingRecovery &&
        request.selectedAttemptKind == attempt_kind::kPrimaryReference) {
        ++request.runtimeSummary.primaryCoarseArbiterLowObservableParticlePendingCount;
    }

    result.currentFrameConfirmsPendingRecovery =
        request.decision.type == TrackingDecisionType::Accepted &&
        !request.relocAccepted &&
        request.selectedAttemptWasAccepted &&
        request.selectedAttemptKind ==
            attempt_kind::kProvisionalRecoveryConfirmation &&
        request.pendingRecoveryWasContiguous &&
        request.workflow.pendingRecovery.has_value();

    return result;
}

} // namespace aidite::slam::tracking_v3
