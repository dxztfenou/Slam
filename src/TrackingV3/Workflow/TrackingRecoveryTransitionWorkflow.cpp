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
    // GPU 粗配准（NDT / FCGF / NDT->FCGF）属于高置信确定性主路粗对齐，不视作传统低可观测粒子滤波恢复分支，避免误挂起 TSDF 融合
    const bool selectedAttemptUsesGpuCoarse =
        request.initializer.coarseAlignmentUsed &&
        request.initializer.coarseSource != CoarseAlignmentSource::None &&
        request.initializer.coarseSource !=
            CoarseAlignmentSource::ReferenceParticle;
    const bool selectedAttemptUsesLegacyParticleFallback =
        !selectedAttemptUsesGpuCoarse &&
        (request.initializer.selectedPriorSource ==
             MotionPriorSource::ParticleFallback ||
         request.metrics.priorSource == MotionPriorSource::ParticleFallback);
    const bool selectedAttemptUsesRecoveryPrior =
        selectedAttemptUsesLegacyParticleFallback ||
        request.initializer.selectedPriorSource == MotionPriorSource::Reloc ||
        request.metrics.priorSource == MotionPriorSource::Reloc;
    const bool selectedAttemptIsRecoveryBranch =
        selectedAttemptBaseKind == attempt_kind::kParticlePriorRetry ||
        (selectedAttemptBaseKind == attempt_kind::kLegacyIcpReferenceRescue &&
         selectedAttemptUsesRecoveryPrior) ||
        (selectedAttemptBaseKind !=
             attempt_kind::kProvisionalRecoveryConfirmation &&
         currentFrameBridgesMissingFrame && selectedAttemptUsesRecoveryPrior);
    const bool primaryParticleCoarseOrderedRefinementNeedsConfirmation =
        !selectedAttemptUsesGpuCoarse &&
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
         (!selectedAttemptUsesGpuCoarse &&
          request.stageLowObservableParticleAfterArbiterBypassAsPendingRecovery &&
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
        request.pendingRecoveryActive;

    return result;
}

} // namespace aidite::slam::tracking_v3
