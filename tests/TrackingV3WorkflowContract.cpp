#include "TrackingV3RejectingComponents.h"
#include "TrackingV3WorkflowContract.h"

#include "TrackingV3/Workflow/AttemptPlanner.h"
#include "TrackingV3/Workflow/TrackingModeStateMachine.h"
#include "TrackingV3/Workflow/TrackingReferenceRequestFactory.h"
#include "TrackingV3/Align/FineAligner.h"
#include "TrackingV3/Coarse/CoarseAligner.h"
#include "TrackingV3/Init/PoseInitializer.h"
#include "TrackingV3/Pipeline/BasicTrackingPipeline.h"
#include "TrackingV3/Reference/ReferenceProvider.h"
#include "TrackingV3/Validate/PoseValidator.h"
#include "TrackingV3/Workflow/AttemptExecutor.h"
#include "TrackingV3/Workflow/CandidateSelector.h"
#include "TrackingV3/Workflow/InitialAttemptWorkflow.h"
#include "TrackingV3/Workflow/RecoveryAttemptEligibility.h"
#include "TrackingV3/Workflow/TrackingAttemptOrchestrationWorkflow.h"
#include "TrackingV3/Workflow/TrackingRecoveryTransitionWorkflow.h"

#ifdef NDEBUG
#undef NDEBUG
#endif
#include <cassert>
#include <memory>
#include <optional>
#include <utility>
#include <vector>

namespace aidite::slam::tracking_v3::tests {

void runTrackingV3WorkflowStateContract()
{
    TrackingModeStateMachine modeState;
    assert(modeState.beginFrame(10).mode == TrackingMode::Bootstrap);
    modeState.state().accepted.poseValid = true;
    modeState.state().accepted.frameId = 10;
    modeState.state().accepted.priorSource = MotionPriorSource::Lk;
    modeState.state().accepted.referenceSource = ReferenceSource::TsdfRaycast;
    const auto continuousMode = modeState.beginFrame(11);
    assert(continuousMode.mode == TrackingMode::Continuous);
    assert(continuousMode.accepted.frameId == 10);
    TrackingAcceptedState committedAccepted;
    committedAccepted.poseValid = true;
    committedAccepted.frameId = 12;
    const auto committedContinuousMode =
        modeState.beginFrame(13, committedAccepted);
    assert(committedContinuousMode.mode == TrackingMode::Continuous);
    assert(committedContinuousMode.accepted.frameId == 12);
    const auto committedLostRecoveryMode =
        modeState.beginFrame(15, committedAccepted);
    assert(committedLostRecoveryMode.mode == TrackingMode::LostRecovery);
    assert(committedLostRecoveryMode.lostRecoveryAnchorFrameId == 12);
    TrackingPendingRecoveryState pendingRecovery;
    pendingRecovery.poseValid = true;
    pendingRecovery.frameId = 11;
    modeState.state().pendingRecovery = pendingRecovery;
    const auto confirmationMode = modeState.beginFrame(12);
    assert(confirmationMode.mode ==
           TrackingMode::PendingRecoveryConfirmation);
    assert(confirmationMode.pendingRecoveryWasContiguous);
    const auto provisionalRecovery =
        modeState.provisionalRecoveryWorkflow(12);
    assert(provisionalRecovery.has_value());
    assert(provisionalRecovery->accepted.frameId == 11);
    assert(modeState.state().accepted.frameId == 10);
    const auto delayedProvisionalRecovery =
        modeState.provisionalRecoveryWorkflow(13);
    assert(delayedProvisionalRecovery.has_value());
    assert(delayedProvisionalRecovery->accepted.frameId == 11);
    const auto stalePendingMode = modeState.beginFrame(14);
    assert(stalePendingMode.mode == TrackingMode::LostRecovery);
    assert(!modeState.state().pendingRecovery.has_value());
    assert(!modeState.provisionalRecoveryWorkflow(14).has_value());

    TrackingModeStateMachine pendingTransitionState;
    TrackingPendingRecoveryState pendingTransition;
    pendingTransition.poseValid = true;
    pendingTransition.frameId = 21;
    pendingTransition.priorSource = MotionPriorSource::ParticleFallback;
    pendingTransition.referenceSource = ReferenceSource::TsdfRaycast;
    pendingTransitionState.beginPendingRecovery(pendingTransition);
    const auto confirmedPending =
        pendingTransitionState.confirmPendingRecovery();
    assert(confirmedPending.has_value());
    assert(confirmedPending->frameId == 21);
    assert(!pendingTransitionState.state().pendingRecovery.has_value());
    assert(pendingTransitionState.state().accepted.frameId == 21);
    pendingTransitionState.beginPendingRecovery(pendingTransition);
    pendingTransitionState.abandonPendingRecovery();
    assert(!pendingTransitionState.state().pendingRecovery.has_value());
    TrackingAcceptedState committedTransition;
    committedTransition.pose(0, 3) = 3.5F;
    committedTransition.poseValid = true;
    committedTransition.frameId = 34;
    committedTransition.priorSource = MotionPriorSource::Lk;
    committedTransition.referenceSource = ReferenceSource::ProjectiveMapAssociation;
    SurfaceFrameDescriptor committedFrameDescriptor;
    committedFrameDescriptor.frameId = 34;
    committedTransition.frame.emplace(committedFrameDescriptor,
                                      std::make_shared<int>(1));
    pendingTransitionState.state().featureRelocFailureCount = 2;
    pendingTransitionState.commitAccepted(committedTransition, true);
    assert(pendingTransitionState.state().accepted.frameId == 34);
    assert(pendingTransitionState.state().referenceAnchor.frameId == 34);
    assert(pendingTransitionState.state().referenceAnchor.pose(0, 3) == 3.5F);
    assert(pendingTransitionState.state().referenceAnchor.poseValid);
    assert(pendingTransitionState.state().referenceAnchor.priorSource ==
           MotionPriorSource::Lk);
    assert(pendingTransitionState.state().referenceAnchor.referenceSource ==
           ReferenceSource::ProjectiveMapAssociation);
    assert(pendingTransitionState.state().referenceAnchor.frame.has_value());
    assert(pendingTransitionState.state().referenceAnchor.frame->frameId() ==
           34);
    assert(pendingTransitionState.state().featureRelocFailureCount == 0);

    TrackingAcceptedState unpromotedTransition;
    unpromotedTransition.frameId = 35;
    pendingTransitionState.commitAccepted(std::move(unpromotedTransition), false);
    assert(pendingTransitionState.state().accepted.frameId == 35);
    assert(pendingTransitionState.state().referenceAnchor.frameId == 34);
    assert(pendingTransitionState.state().referenceAnchor.pose(0, 3) == 3.5F);
    assert(pendingTransitionState.state().referenceAnchor.poseValid);
    pendingTransitionState.recordAttemptResult(true);
    assert(pendingTransitionState
               .state()
               .consecutivePrimaryCoarseArbiterBypassAcceptCount == 1);
    pendingTransitionState.recordRejectedFrame();
    assert(pendingTransitionState
               .state()
               .consecutivePrimaryCoarseArbiterBypassAcceptCount == 0);
    assert(!pendingTransitionState.lostRecoveryEscalationAlreadyUsed(34));
    assert(pendingTransitionState.beginLostRecoveryEscalation(34));
    assert(pendingTransitionState.lostRecoveryEscalationAlreadyUsed(34));
    assert(pendingTransitionState.lostRecoveryEscalationDeferredFrameCount() ==
           0);
    assert(!pendingTransitionState.beginLostRecoveryEscalation(34));
    assert(pendingTransitionState.lostRecoveryEscalationDeferredFrameCount() ==
           1);
    assert(pendingTransitionState.updateLostRecoveryLightweightCadence(
               34, 2, 3) == LostRecoveryLightweightCadence::Allowed);
    assert(pendingTransitionState.updateLostRecoveryLightweightCadence(
               34, 1, 3) == LostRecoveryLightweightCadence::Allowed);
    assert(pendingTransitionState.updateLostRecoveryLightweightCadence(
               34, 1, 3) == LostRecoveryLightweightCadence::Skipped);
    assert(pendingTransitionState.updateLegacyIcpFailure(
               true, true, true, false) == 1);
    assert(pendingTransitionState.updateLegacyIcpFailure(
               true, true, true, false) == 2);
    assert(pendingTransitionState.updateLegacyIcpFailure(
               true, true, false, false) == 0);
    pendingTransitionState.recordFeatureRelocFailure(34);
    pendingTransitionState.recordFeatureRelocFailure(34);
    assert(pendingTransitionState.state().featureRelocFailureCount == 2);

    SurfaceFrame priorFrame;
    TrackingAcceptedState noAccepted;
    BasicTrackingPipelineOptions defaultOptions;
    const MotionPriorRequest bootstrapPrior =
        TrackingAttemptOrchestrationWorkflow::makeRoutineMotionPriorRequest(
            10, &priorFrame, noAccepted, defaultOptions);
    assert(bootstrapPrior.frameId == 10);
    assert(bootstrapPrior.frame == &priorFrame);
    assert(bootstrapPrior.useLkCandidate);
    assert(bootstrapPrior.allowParticleFallback);
    assert(bootstrapPrior.allowLargeStepParticleFallback);
    assert(bootstrapPrior.allowLowConfidenceParticleFallback);

    TrackingAcceptedState previousAccepted;
    previousAccepted.poseValid = true;
    previousAccepted.frameId = 10;
    BasicTrackingPipelineOptions primaryCoarseHandlesPrior;
    primaryCoarseHandlesPrior.skipLkWhenPrimaryCoarseAlignment = true;
    const MotionPriorRequest primaryCoarsePrior =
        TrackingAttemptOrchestrationWorkflow::makeRoutineMotionPriorRequest(
            11, &priorFrame, previousAccepted, primaryCoarseHandlesPrior);
    assert(!primaryCoarsePrior.useLkCandidate);
    assert(primaryCoarsePrior.allowParticleFallback);
    assert(!primaryCoarsePrior.allowLargeStepParticleFallback);
    assert(!primaryCoarsePrior.allowLowConfidenceParticleFallback);

    BasicTrackingPipelineOptions lightweightPriorOptions;
    lightweightPriorOptions.deferPrimaryCoarseAlignment = true;
    lightweightPriorOptions.useLightweightPriorWhenPrimaryCoarseDeferred = true;
    const MotionPriorRequest lightweightPrior =
        TrackingAttemptOrchestrationWorkflow::makeRoutineMotionPriorRequest(
            11, &priorFrame, previousAccepted, lightweightPriorOptions);
    assert(!lightweightPrior.useLkCandidate);
    assert(lightweightPrior.allowParticleFallback);
    assert(!lightweightPrior.allowLargeStepParticleFallback);
    assert(!lightweightPrior.allowLowConfidenceParticleFallback);

    const MotionPriorRequest nonContinuousPrior =
        TrackingAttemptOrchestrationWorkflow::makeRoutineMotionPriorRequest(
            12, &priorFrame, previousAccepted, primaryCoarseHandlesPrior);
    assert(nonContinuousPrior.useLkCandidate);
    assert(nonContinuousPrior.allowLargeStepParticleFallback);
    assert(nonContinuousPrior.allowLowConfidenceParticleFallback);

    TrackingAttemptOrchestrationPreflight sustainedLostPreflight;
    sustainedLostPreflight.continuingLostRecoveryEpisode = true;
    sustainedLostPreflight.sustainedLostRecoveryNeedsDenseLegacyIcp = true;
    sustainedLostPreflight.lostRecoveryEscalationDeferredCount = 3;
    const MotionPriorRequest throttledSustainedLostPrior =
        TrackingAttemptOrchestrationWorkflow::makeRoutineMotionPriorRequest(
            12, &priorFrame, previousAccepted, primaryCoarseHandlesPrior,
            &sustainedLostPreflight);
    assert(!throttledSustainedLostPrior.allowParticleFallback);
    assert(!throttledSustainedLostPrior.allowLargeStepParticleFallback);
    sustainedLostPreflight.lostRecoveryEscalationDeferredCount = 4;
    const MotionPriorRequest periodicSustainedLostPrior =
        TrackingAttemptOrchestrationWorkflow::makeRoutineMotionPriorRequest(
            12, &priorFrame, previousAccepted, primaryCoarseHandlesPrior,
            &sustainedLostPreflight);
    assert(periodicSustainedLostPrior.allowParticleFallback);
    assert(periodicSustainedLostPrior.allowLargeStepParticleFallback);
    assert(!pendingTransitionState.featureRelocAttemptedFor(34));
    pendingTransitionState.recordFeatureRelocAttempt(34);
    assert(pendingTransitionState.featureRelocAttemptedFor(34));
    pendingTransitionState.recordFeatureRelocFailure(35);
    assert(pendingTransitionState.state().featureRelocFailureCount == 1);
    assert(!pendingTransitionState.featureRelocAttemptedFor(35));
    pendingTransitionState.clearFeatureRelocEpisode();
    assert(pendingTransitionState.state().featureRelocFailureCount == 0);
    assert(!pendingTransitionState.featureRelocAttemptedFor(35));
    const auto lostRecoveryMode = modeState.beginFrame(14);
    assert(lostRecoveryMode.mode == TrackingMode::LostRecovery);
    assert(lostRecoveryMode.continuingLostRecovery);
    assert(lostRecoveryMode.lostRecoveryAnchorFrameId == 10);
    assert(!modeState.state().pendingRecovery.has_value());
    assert(modeState.beginLostRecoveryEscalation(10));
    assert(!modeState.beginLostRecoveryEscalation(10));
    assert(modeState.state().lostRecoveryEscalationAnchorFrameId == 10);
    assert(modeState.state().lostRecoveryEscalationDeferredAnchorFrameCount ==
           1);

    TrackingWorkflowState referenceRequestWorkflow;
    referenceRequestWorkflow.accepted.poseValid = true;
    referenceRequestWorkflow.accepted.frameId = 51;
    referenceRequestWorkflow.referenceAnchor.poseValid = true;
    referenceRequestWorkflow.referenceAnchor.frameId = 43;
    MotionPriorCandidate referenceRequestPrior;
    referenceRequestPrior.source = MotionPriorSource::ConstantVelocity;
    referenceRequestPrior.poseValid = true;
    referenceRequestPrior.confidence = 0.8;
    MotionPriorCandidateSet referenceRequestPriors{referenceRequestPrior};
    TrackingReferenceRequestContext referenceRequestContext;
    referenceRequestContext.frameId = 52;
    referenceRequestContext.accepted = referenceRequestWorkflow.accepted;
    referenceRequestContext.referenceAnchor = &referenceRequestWorkflow.referenceAnchor;
    referenceRequestContext.sustainedLostRecoveryNeedsDenseLegacyIcp = true;
    TrackingReferenceRequestFactory referenceRequestFactory;
    const ReferenceRequest raycastRequest = referenceRequestFactory.make(
        referenceRequestContext,
        ReferenceSource::TsdfRaycast,
        referenceRequestPriors,
        false,
        false);
    assert(raycastRequest.lastAcceptedFrameId == 51);
    assert(raycastRequest.guideFrameAvailable);
    assert(raycastRequest.requireNativeLegacyReference);
    assert(raycastRequest.forceUnguidedRaycast);
    assert(raycastRequest.predictedPoseSource ==
           MotionPriorSource::ConstantVelocity);
    referenceRequestContext.projectiveReferenceUsesAnchor = true;
    const ReferenceRequest projectiveRequest = referenceRequestFactory.make(
        referenceRequestContext,
        ReferenceSource::ProjectiveMapAssociation,
        referenceRequestPriors,
        false,
        true);
    assert(projectiveRequest.lastAcceptedFrameId == 43);
    assert(!projectiveRequest.requireNativeLegacyReference);
    assert(!projectiveRequest.forceUnguidedRaycast);

    AttemptPlanner attemptPlanner;
    AttemptPlannerInput continuousPlanningInput;
    continuousPlanningInput.mode = continuousMode;
    continuousPlanningInput.primaryReferencePolicy =
        PrimaryReferencePolicy::TsdfRaycastWhenAccepted;
    const AttemptPlan continuousPlan =
        attemptPlanner.planInitialAttempts(continuousPlanningInput);
    assert(continuousPlan.size == 1U);
    assert(continuousPlan[0].kind == TrackingAttemptKind::PrimaryReference);
    assert(continuousPlan[0].referenceSource == ReferenceSource::TsdfRaycast);
    AttemptPlannerInput recoveryPlanningInput;
    recoveryPlanningInput.mode = confirmationMode;
    recoveryPlanningInput.primaryReferencePolicy =
        PrimaryReferencePolicy::TsdfRaycastWhenAccepted;
    recoveryPlanningInput.pendingRecoveryPolicy =
        PendingRecoveryPolicy::ConfirmBeforePrimary;
    const AttemptPlan recoveryPlan =
        attemptPlanner.planInitialAttempts(recoveryPlanningInput);
    assert(recoveryPlan.size == 2U);
    assert(recoveryPlan[0].kind ==
           TrackingAttemptKind::PendingRecoveryConfirmation);
    assert(recoveryPlan[1].kind == TrackingAttemptKind::PrimaryReference);
    assert(recoveryPlan[1].referenceSource == ReferenceSource::TsdfRaycast);
    const RecoveryAttemptPlan referenceFirstRecoveryPlan =
        attemptPlanner.planRecoveryAttempts(
            RecoveryRetryOrder::ReferenceBeforeParticle);
    assert(referenceFirstRecoveryPlan.size == 4U);
    assert(referenceFirstRecoveryPlan[0] ==
           RecoveryAttemptKind::NativeTsdfRetry);
    assert(referenceFirstRecoveryPlan[1] ==
           RecoveryAttemptKind::LegacyIcpReferenceRescue);
    assert(referenceFirstRecoveryPlan[2] == RecoveryAttemptKind::TsdfRetry);
    assert(referenceFirstRecoveryPlan[3] ==
           RecoveryAttemptKind::ParticlePriorRetry);
    const RecoveryAttemptPlan particleFirstRecoveryPlan =
        attemptPlanner.planRecoveryAttempts(
            RecoveryRetryOrder::ParticleBeforeReference);
    assert(particleFirstRecoveryPlan.size == 4U);
    assert(particleFirstRecoveryPlan[2] ==
           RecoveryAttemptKind::ParticlePriorRetry);
    assert(particleFirstRecoveryPlan[3] == RecoveryAttemptKind::TsdfRetry);

    TrackingRecoveryTransitionWorkflow recoveryTransitionWorkflow;
    BasicTrackingPipelineRuntimeSummary transitionSummary;
    TrackingDecision transitionDecision;
    transitionDecision.frameId = 160;
    transitionDecision.type = TrackingDecisionType::Accepted;
    transitionDecision.poseValid = true;
    PoseInitializerResult transitionInitializer;
    transitionInitializer.frameId = 160;
    transitionInitializer.coarseAlignmentUsed = true;
    transitionInitializer.selectedPriorSource =
        MotionPriorSource::ParticleFallback;
    AlignmentResult transitionAlignment;
    transitionAlignment.frameId = 160;
    transitionAlignment.orderedReferenceIcpUsed = true;
    transitionAlignment.orderedReferenceIcpInitialStepTranslationMm = 0.25;
    transitionAlignment.orderedReferenceIcpPoseUpdateTranslationMm = 3.0;
    TrackingMetrics transitionMetrics;
    transitionMetrics.frameId = 160;
    transitionMetrics.priorSource = MotionPriorSource::ParticleFallback;
    transitionMetrics.referenceSource = ReferenceSource::TsdfRaycast;
    const TrackingRecoveryTransitionResult pendingPrimaryParticle =
        recoveryTransitionWorkflow.classify({
            transitionDecision,
            transitionInitializer,
            transitionAlignment,
            transitionMetrics,
            transitionSummary,
            attempt_kind::kPrimaryReference,
            true,
            false,
            true,
            159,
            false,
            false,
            false,
            false,
            false,
            false});
    assert(pendingPrimaryParticle.currentFrameStartsPendingRecovery);
    assert(!pendingPrimaryParticle.currentFrameConfirmsPendingRecovery);

    transitionAlignment.orderedReferenceIcpPoseUpdateTranslationMm = 0.10;
    const TrackingRecoveryTransitionResult ordinaryPrimaryParticle =
        recoveryTransitionWorkflow.classify({
            transitionDecision,
            transitionInitializer,
            transitionAlignment,
            transitionMetrics,
            transitionSummary,
            attempt_kind::kPrimaryReference,
            true,
            false,
            true,
            159,
            false,
            false,
            false,
            false,
            false,
            false});
    assert(!ordinaryPrimaryParticle.currentFrameStartsPendingRecovery);

    const TrackingRecoveryTransitionResult inactivePendingConfirmation =
        recoveryTransitionWorkflow.classify({
            transitionDecision,
            transitionInitializer,
            transitionAlignment,
            transitionMetrics,
            transitionSummary,
            attempt_kind::kProvisionalRecoveryConfirmation,
            true,
            false,
            true,
            159,
            true,
            false,
            false,
            false,
            false,
            false});
    assert(!inactivePendingConfirmation.currentFrameConfirmsPendingRecovery);
    const TrackingRecoveryTransitionResult delayedPendingConfirmation =
        recoveryTransitionWorkflow.classify({
            transitionDecision,
            transitionInitializer,
            transitionAlignment,
            transitionMetrics,
            transitionSummary,
            attempt_kind::kProvisionalRecoveryConfirmation,
            true,
            false,
            true,
            159,
            false,
            true,
            false,
            false,
            false,
            false});
    assert(delayedPendingConfirmation.currentFrameConfirmsPendingRecovery);
    const TrackingRecoveryTransitionResult activePendingConfirmation =
        recoveryTransitionWorkflow.classify({
            transitionDecision,
            transitionInitializer,
            transitionAlignment,
            transitionMetrics,
            transitionSummary,
            attempt_kind::kProvisionalRecoveryConfirmation,
            true,
            false,
            true,
            159,
            true,
            true,
            false,
            false,
            false,
            false});
    assert(activePendingConfirmation.currentFrameConfirmsPendingRecovery);
}

namespace {

class AcceptingReferenceProvider final : public ReferenceProvider {
public:
    TrackingResult<ReferenceResult> buildReference(const ReferenceRequest& request) override
    {
        requests.push_back(request);
        if (failTsdfRaycast && request.source == ReferenceSource::TsdfRaycast) {
            return TrackingResult<ReferenceResult>::failure(
                TrackingStatusCode::ComputeFailed,
                "AcceptingReferenceProvider",
                "injected TSDF reference failure");
        }
        ReferenceResult result;
        result.frameId = request.frameId;
        result.source = ReferenceSource::TsdfRaycast;
        result.quality.validCount = 128;
        result.quality.overlap = 0.82;
        result.supportsLargeUpdateRecovery = supportsLargeUpdateRecovery;
        return TrackingResult<ReferenceResult>::success(result);
    }

    std::vector<ReferenceRequest> requests;
    bool supportsLargeUpdateRecovery = false;
    bool failTsdfRaycast = false;
};


class StaticCoarseAligner final : public CoarseAligner {
public:
    TrackingResult<CoarseAlignmentResult> align(
        const CoarseAlignmentRequest& request) override
    {
        requests.push_back(request);
        if (requireLastAcceptedPose && !request.lastAcceptedPoseValid) {
            CoarseAlignmentResult result;
            result.frameId = request.frameId;
            result.status = TrackingStatusCode::NotImplemented;
            auto failure = TrackingResult<CoarseAlignmentResult>::failure(
                TrackingStatusCode::NotImplemented,
                "StaticCoarseAligner",
                "waiting for accepted tracking context");
            failure.value = result;
            return failure;
        }
        CoarseAlignmentResult result;
        result.frameId = request.frameId;
        result.status = TrackingStatusCode::Ok;
        result.source = CoarseAlignmentSource::ReferenceParticle;
        result.attempted = true;
        result.pose = Eigen::Matrix4f::Identity();
        result.pose(0, 3) = poseX;
        result.poseValid = true;
        result.confidence = confidence;
        result.roughResidual = roughResidual;
        result.correspondenceCount = correspondenceCount;
        result.referenceSource = request.reference.source;
        result.referenceFrameId = request.reference.frameId;
        return TrackingResult<CoarseAlignmentResult>::success(result);
    }

    std::vector<CoarseAlignmentRequest> requests;
    float poseX = 8.5F;
    double confidence = 0.95;
    double roughResidual = 0.02;
    int correspondenceCount = 2048;
    bool requireLastAcceptedPose = false;
};


class AcceptingPoseInitializer final : public PoseInitializer {
public:
    TrackingResult<PoseInitializerResult> select(const PoseInitializerInput& input) override
    {
        PoseInitializerResult result;
        result.frameId = input.frameId;
        result.status = TrackingStatusCode::Ok;
        result.pose = input.priorCandidates.empty() ? Eigen::Matrix4f::Identity()
                                                    : input.priorCandidates.front().pose;
        result.poseValid = true;
        result.selectedPriorSource = MotionPriorSource::Lk;
        result.referenceSource = input.reference.source;
        result.confidence = 0.85;
        return TrackingResult<PoseInitializerResult>::success(result);
    }
};


class AcceptingFineAligner final : public FineAligner {
public:
    TrackingResult<AlignmentResult> align(const AlignmentRequest& request) override
    {
        requests.push_back(request);
        AlignmentResult result;
        result.frameId = request.frameId;
        result.status = TrackingStatusCode::Ok;
        result.pose = request.initialPose;
        result.poseValid = request.initialPoseValid;
        result.residual = 0.12;
        result.overlap = 0.82;
        result.correspondenceCount = 128;
        result.iterationCount = 4;
        result.stable = true;
        return TrackingResult<AlignmentResult>::success(result);
    }

    std::vector<AlignmentRequest> requests;
};


class CandidateSurfaceFineAligner final : public FineAligner {
public:
    TrackingResult<AlignmentResult> align(const AlignmentRequest& request) override
    {
        ++alignCallCount;
        AlignmentResult result;
        result.frameId = request.frameId;
        result.status = TrackingStatusCode::ComputeFailed;
        auto failure = TrackingResult<AlignmentResult>::failure(
            TrackingStatusCode::ComputeFailed,
            "CandidateSurfaceFineAligner",
            "single-result align should not be called by AttemptExecutor");
        failure.value = result;
        return failure;
    }

    TrackingResult<std::vector<AlignmentResult>> alignCandidates(
        const AlignmentRequest& request) override
    {
        ++alignCandidatesCallCount;
        requests.push_back(request);

        AlignmentResult primary;
        primary.frameId = request.frameId;
        primary.status = TrackingStatusCode::Ok;
        primary.pose = request.initialPose;
        primary.poseValid = request.initialPoseValid;
        primary.residual = 0.10;
        primary.overlap = 0.80;
        primary.correspondenceCount = 128;
        primary.iterationCount = 3;
        primary.confidence = 0.75;
        primary.stable = true;
        primary.candidateSource = AlignmentCandidateSource::OrderedReferenceIcp;
        primary.orderedReferenceIcpAttempted = true;
        primary.orderedReferenceIcpUsed = true;
        primary.orderedReferenceIcpCandidateValid = true;

        if (returnInvalidOnly) {
            primary.status = TrackingStatusCode::ComputeFailed;
            primary.candidateSource = AlignmentCandidateSource::InitialPose;
            primary.poseValid = true;
            primary.correspondenceCount = 0;
            primary.overlap = 0.0;
            primary.selectedCandidate = false;
            return TrackingResult<std::vector<AlignmentResult>>::success({primary});
        }

        AlignmentResult alternate = primary;
        alternate.candidateSource = AlignmentCandidateSource::LegacyIcpReference;
        alternate.selectedCandidate = true;
        alternate.residual = 0.20;
        alternate.confidence = 0.50;
        alternate.orderedReferenceIcpUsed = false;
        alternate.legacyIcpAttempted = true;
        alternate.legacyIcpUsed = true;
        alternate.legacyIcpCandidateValid = true;

        std::vector<AlignmentResult> candidates{primary, alternate};
        if (returnFailure) {
            auto failure =
                TrackingResult<std::vector<AlignmentResult>>::failure(
                    TrackingStatusCode::ComputeFailed,
                    "CandidateSurfaceFineAligner",
                    "wrapper failure with usable candidate");
            failure.value = std::move(candidates);
            return failure;
        }

        return TrackingResult<std::vector<AlignmentResult>>::success(
            std::move(candidates));
    }

    int alignCallCount = 0;
    int alignCandidatesCallCount = 0;
    bool returnFailure = false;
    bool returnInvalidOnly = false;
    std::vector<AlignmentRequest> requests;
};


class AcceptingPoseValidator final : public PoseValidator {
public:
    TrackingResult<TrackingDecision> decide(const ValidationInput& input) override
    {
        TrackingDecision decision;
        decision.frameId = input.frameId;
        decision.type = TrackingDecisionType::Accepted;
        decision.reason = TrackingRiskReason::None;
        decision.pose = input.alignment.pose;
        decision.poseValid = input.alignment.poseValid;
        return TrackingResult<TrackingDecision>::success(decision);
    }
};


} // namespace

void runTrackingV3WorkflowExecutionContract()
{
    AttemptPlanner attemptPlanner;
    AcceptingReferenceProvider initialWorkflowReference;
    ContractRejectingCoarseAligner initialWorkflowCoarse;
    AcceptingPoseInitializer initialWorkflowInitializer;
    AcceptingFineAligner initialWorkflowAligner;
    AcceptingPoseValidator initialWorkflowValidator;
    CandidateSelector initialWorkflowSelector;
    AttemptExecutor initialWorkflowExecutor(initialWorkflowReference,
                                            initialWorkflowCoarse,
                                            initialWorkflowInitializer,
                                            initialWorkflowAligner,
                                            initialWorkflowValidator);
    TrackingReferenceRequestFactory initialWorkflowReferenceFactory;
    InitialAttemptWorkflow initialWorkflow(attemptPlanner,
                                           initialWorkflowExecutor,
                                           initialWorkflowSelector,
                                           initialWorkflowReferenceFactory);
    BasicTrackingPipelineOptions initialWorkflowOptions;
    initialWorkflowOptions.preferTsdfRaycastReference = true;
    initialWorkflowOptions.prioritizePendingRecoveryConfirmation = true;
    BasicTrackingPipelineRuntimeSummary initialWorkflowSummary;
    TrackingPipelineResult initialWorkflowResult;
    TrackingStatusCode initialWorkflowFirstFailure = TrackingStatusCode::Ok;
    FrameQuality initialWorkflowQuality;
    initialWorkflowQuality.frameId = 9;
    initialWorkflowQuality.status = TrackingStatusCode::Ok;
    MotionPriorCandidate initialWorkflowPrior;
    initialWorkflowPrior.source = MotionPriorSource::Lk;
    initialWorkflowPrior.poseValid = true;
    initialWorkflowPrior.confidence = 0.9;
    MotionPriorCandidateSet initialWorkflowPriors{initialWorkflowPrior};
    TrackingModeStateMachine initialWorkflowState;
    initialWorkflowState.state().accepted.poseValid = true;
    initialWorkflowState.state().accepted.frameId = 7;
    TrackingPendingRecoveryState initialWorkflowPending;
    initialWorkflowPending.poseValid = true;
    initialWorkflowPending.frameId = 8;
    initialWorkflowPending.priorSource = MotionPriorSource::ParticleFallback;
    initialWorkflowState.beginPendingRecovery(initialWorkflowPending);
    const TrackingModeSnapshot initialWorkflowMode =
        initialWorkflowState.beginFrame(9);
    TrackingReferenceRequestContext initialWorkflowReferenceContext;
    initialWorkflowReferenceContext.frameId = 9;
    const InitialAttemptWorkflowContext initialWorkflowContext{
        9,
        nullptr,
        initialWorkflowPriors,
        initialWorkflowMode,
        initialWorkflowState,
        initialWorkflowState.state().accepted,
        initialWorkflowQuality,
        initialWorkflowReferenceContext,
        false,
        false,
        initialWorkflowOptions,
        initialWorkflowSummary,
        initialWorkflowResult,
        initialWorkflowFirstFailure};

    AcceptingReferenceProvider candidateSurfaceReference;
    StaticCoarseAligner candidateSurfaceCoarse;
    AcceptingPoseInitializer candidateSurfaceInitializer;
    CandidateSurfaceFineAligner candidateSurfaceAligner;
    AcceptingPoseValidator candidateSurfaceValidator;
    AttemptExecutor candidateSurfaceExecutor(candidateSurfaceReference,
                                             candidateSurfaceCoarse,
                                             candidateSurfaceInitializer,
                                             candidateSurfaceAligner,
                                             candidateSurfaceValidator);
    BasicTrackingPipelineRuntimeSummary candidateSurfaceSummary;
    TrackingPipelineResult candidateSurfacePipelineResult;
    TrackingStatusCode candidateSurfaceFirstFailure = TrackingStatusCode::Ok;
    TrackingModeStateMachine candidateSurfaceState;
    (void)candidateSurfaceState.beginFrame(31);
    FrameQuality candidateSurfaceQuality;
    candidateSurfaceQuality.frameId = 31;
    candidateSurfaceQuality.status = TrackingStatusCode::Ok;
    MotionPriorCandidate candidateSurfacePrior;
    candidateSurfacePrior.source = MotionPriorSource::Lk;
    candidateSurfacePrior.poseValid = true;
    candidateSurfacePrior.confidence = 0.90;
    MotionPriorCandidateSet candidateSurfacePriors{candidateSurfacePrior};
    TrackingPoseAttempt candidateSurfaceAttempt;
    ReferenceResult candidateSurfaceReferenceResult;
    candidateSurfaceReferenceResult.frameId = 31;
    candidateSurfaceReferenceResult.source = ReferenceSource::TsdfRaycast;
    candidateSurfaceAttempt.referenceResult =
        TrackingResult<ReferenceResult>::success(candidateSurfaceReferenceResult);
    const AttemptExecutionContext candidateSurfaceContext{
        31,
        nullptr,
        candidateSurfacePriors,
        CandidateSelector::selectAlignmentCandidate,
        candidateSurfaceState.state().accepted,
        candidateSurfaceState.state().pendingRecovery.has_value(),
        candidateSurfaceState.state().consecutivePrimaryCoarseArbiterBypassAcceptCount,
        candidateSurfaceQuality,
        attempt_kind::kPrimaryReference,
        true,
        false,
        false,
        false,
        false,
        false,
        initialWorkflowOptions,
        candidateSurfaceSummary,
        candidateSurfacePipelineResult,
        candidateSurfaceFirstFailure};
    candidateSurfaceAttempt = candidateSurfaceExecutor.execute(
        std::move(candidateSurfaceAttempt),
        candidateSurfaceContext);
    assert(candidateSurfaceAligner.alignCallCount == 0);
    assert(candidateSurfaceAligner.alignCandidatesCallCount == 1);
    assert(candidateSurfaceAttempt.alignmentCandidates.size() == 2U);
    assert(candidateSurfaceAttempt.alignmentResult);
    assert(candidateSurfaceAttempt.alignmentResult.value.residual == 0.10);
    assert(candidateSurfaceAttempt.alignmentResult.value.candidateSource ==
           AlignmentCandidateSource::OrderedReferenceIcp);
    assert(candidateSurfaceAttempt.alignmentResult.value.orderedReferenceIcpUsed);
    assert(!candidateSurfaceAttempt.alignmentCandidates[1].selectedCandidate);
    assert(candidateSurfaceAttempt.alignmentCandidates[0].selectedCandidate);

    candidateSurfaceAligner.returnInvalidOnly = true;
    TrackingPoseAttempt invalidCandidateSurfaceAttempt;
    invalidCandidateSurfaceAttempt.referenceResult =
        TrackingResult<ReferenceResult>::success(candidateSurfaceReferenceResult);
    invalidCandidateSurfaceAttempt = candidateSurfaceExecutor.execute(
        std::move(invalidCandidateSurfaceAttempt),
        candidateSurfaceContext);
    assert(!invalidCandidateSurfaceAttempt.alignmentResult);
    assert(invalidCandidateSurfaceAttempt.alignmentResult.value.status ==
           TrackingStatusCode::ComputeFailed);
    assert(invalidCandidateSurfaceAttempt.alignmentResult.value.candidateSource ==
           AlignmentCandidateSource::None);
    assert(!invalidCandidateSurfaceAttempt.alignmentResult.value.poseValid);
    assert(invalidCandidateSurfaceAttempt.validationResult.value.type ==
           TrackingDecisionType::Dropped);
    assert(!invalidCandidateSurfaceAttempt.alignmentCandidates[0].selectedCandidate);
    candidateSurfaceAligner.returnInvalidOnly = false;

    candidateSurfaceAligner.returnFailure = true;
    TrackingPoseAttempt recoverableCandidateSurfaceAttempt;
    recoverableCandidateSurfaceAttempt.referenceResult =
        TrackingResult<ReferenceResult>::success(candidateSurfaceReferenceResult);
    recoverableCandidateSurfaceAttempt = candidateSurfaceExecutor.execute(
        std::move(recoverableCandidateSurfaceAttempt),
        candidateSurfaceContext);
    assert(recoverableCandidateSurfaceAttempt.alignmentResult);
    assert(recoverableCandidateSurfaceAttempt.alignmentResult.value.status ==
           TrackingStatusCode::Ok);
    assert(recoverableCandidateSurfaceAttempt.alignmentResult.value.candidateSource ==
           AlignmentCandidateSource::OrderedReferenceIcp);
    assert(recoverableCandidateSurfaceAttempt.alignmentCandidates[0].selectedCandidate);

    TrackingAcceptedState arbitrationAccepted;
    arbitrationAccepted.poseValid = true;
    arbitrationAccepted.frameId = 30;
    arbitrationAccepted.pose = Eigen::Matrix4f::Identity();
    MotionPriorCandidate closePrior;
    closePrior.source = MotionPriorSource::ConstantVelocity;
    closePrior.pose = Eigen::Matrix4f::Identity();
    closePrior.poseValid = true;
    closePrior.confidence = 0.95;
    MotionPriorCandidateSet arbitrationPriors{closePrior};
    TrackingPoseAttempt farPrimaryAttempt;
    farPrimaryAttempt.attemptKind = attempt_kind::kPrimaryReference;
    farPrimaryAttempt.referenceResult =
        TrackingResult<ReferenceResult>::success(candidateSurfaceReferenceResult);
    PoseInitializerResult farInitializer;
    farInitializer.pose = Eigen::Matrix4f::Identity();
    farInitializer.pose(0, 3) = 5.0F;
    farInitializer.poseValid = true;
    farInitializer.selectedPriorSource = MotionPriorSource::Lk;
    farPrimaryAttempt.initializerResult =
        TrackingResult<PoseInitializerResult>::success(farInitializer);
    AlignmentResult farAlignment;
    farAlignment.pose = farInitializer.pose;
    farAlignment.poseValid = true;
    farAlignment.status = TrackingStatusCode::Ok;
    farAlignment.residual = 0.50;
    farAlignment.overlap = 0.80;
    farAlignment.correspondenceCount = 128;
    farPrimaryAttempt.alignmentResult =
        TrackingResult<AlignmentResult>::success(farAlignment);
    TrackingDecision farDecision;
    farDecision.type = TrackingDecisionType::Accepted;
    farDecision.pose = farAlignment.pose;
    farDecision.poseValid = true;
    farPrimaryAttempt.validationResult =
        TrackingResult<TrackingDecision>::success(farDecision);
    const AttemptExecutionContext arbitrationContext{
        31,
        nullptr,
        arbitrationPriors,
        CandidateSelector::selectAlignmentCandidate,
        arbitrationAccepted,
        false,
        0,
        candidateSurfaceQuality,
        attempt_kind::kPrimaryReference,
        false,
        false,
        false,
        true,
        false,
        false,
        initialWorkflowOptions,
        candidateSurfaceSummary,
        candidateSurfacePipelineResult,
        candidateSurfaceFirstFailure};
    std::optional<TrackingPoseAttempt> priorHypothesisAttempt =
        candidateSurfaceExecutor.executeAlternatePriorHypothesis(
            farPrimaryAttempt,
            arbitrationContext);
    assert(priorHypothesisAttempt.has_value());
    assert(farPrimaryAttempt.attemptKind == attempt_kind::kPrimaryReference);
    assert(priorHypothesisAttempt->attemptKind ==
           attempt_kind::kPrimaryReference + attempt_kind::kPriorHypothesisOffset);
    TrackingPoseAttempt workflowSelectedAttempt = farPrimaryAttempt;
    if (initialWorkflowSelector.prefers(*priorHypothesisAttempt,
                                        workflowSelectedAttempt,
                                        arbitrationAccepted)) {
        workflowSelectedAttempt = std::move(*priorHypothesisAttempt);
    }
    assert(workflowSelectedAttempt.attemptKind ==
           attempt_kind::kPrimaryReference + attempt_kind::kPriorHypothesisOffset);

    const WorkflowAttemptExecution executeInitialWorkflowAttempt =
        [&](TrackingResult<ReferenceResult> reference,
            const MotionPriorCandidateSet& priors,
            int attemptKind,
            bool blocking,
            bool allowLegacyIcpReferenceRescue,
            bool diagnoseLegacyIcpReferenceAlignment,
            bool allowAlternatePriorHypothesis,
            const TrackingAcceptedState& accepted,
            bool pendingRecoveryActive,
            int primaryCoarseArbiterBypassAcceptCount) {
            TrackingPoseAttempt attempt;
            attempt.attemptKind = attemptKind;
            attempt.referenceResult = std::move(reference);
            const AttemptExecutionContext context{
                9,
                nullptr,
                priors,
                CandidateSelector::selectAlignmentCandidate,
                accepted,
                pendingRecoveryActive,
                primaryCoarseArbiterBypassAcceptCount,
                initialWorkflowQuality,
                attemptKind,
                blocking,
                allowLegacyIcpReferenceRescue,
                diagnoseLegacyIcpReferenceAlignment,
                allowAlternatePriorHypothesis,
                false,
                false,
                initialWorkflowOptions,
                initialWorkflowSummary,
                initialWorkflowResult,
                initialWorkflowFirstFailure};
            TrackingPoseAttempt selectedAttempt =
                initialWorkflowExecutor.execute(std::move(attempt), context);
            std::optional<TrackingPoseAttempt> priorAttempt =
                initialWorkflowExecutor.executeAlternatePriorHypothesis(
                    selectedAttempt,
                    context);
            if (priorAttempt.has_value() &&
                initialWorkflowSelector.prefers(*priorAttempt,
                                                selectedAttempt,
                                                accepted)) {
                selectedAttempt = std::move(*priorAttempt);
            }
            initialWorkflowExecutor.recordSelectedAttemptTelemetry(
                selectedAttempt,
                context);
            return selectedAttempt;
        };
    const InitialAttemptWorkflowOutcome pendingFirstOutcome =
        initialWorkflow.execute(initialWorkflowContext,
                                executeInitialWorkflowAttempt);
    assert(pendingFirstOutcome.primaryAttemptSkippedByPendingRecoveryConfirmation);
    assert(pendingFirstOutcome.pendingRecoveryConfirmationAttempted);
    assert(initialWorkflowReference.requests.size() == 1U);
    assert(initialWorkflowReference.requests.front().lastAcceptedFrameId == 8);
    const WorkflowAttemptExecution executeAcceptedInvalidPendingAttempt =
        [&](TrackingResult<ReferenceResult> reference,
            const MotionPriorCandidateSet& priors,
            int attemptKind,
            bool blocking,
            bool allowLegacyIcpReferenceRescue,
            bool diagnoseLegacyIcpReferenceAlignment,
            bool allowAlternatePriorHypothesis,
            const TrackingAcceptedState& accepted,
            bool pendingRecoveryActive,
            int primaryCoarseArbiterBypassAcceptCount) {
            TrackingPoseAttempt attempt = executeInitialWorkflowAttempt(
                std::move(reference),
                priors,
                attemptKind,
                blocking,
                allowLegacyIcpReferenceRescue,
                diagnoseLegacyIcpReferenceAlignment,
                allowAlternatePriorHypothesis,
                accepted,
                pendingRecoveryActive,
                primaryCoarseArbiterBypassAcceptCount);
            attempt.validationResult.value.poseValid = false;
            return attempt;
        };
    const InitialAttemptWorkflowOutcome acceptedInvalidPendingOutcome =
        initialWorkflow.execute(initialWorkflowContext,
                                executeAcceptedInvalidPendingAttempt);
    assert(acceptedInvalidPendingOutcome
               .primaryAttemptSkippedByPendingRecoveryConfirmation);
    assert(!acceptedInvalidPendingOutcome.selectedAttempt
                .validationResult.value.poseValid);

    AcceptingReferenceProvider fallbackWorkflowReference;
    fallbackWorkflowReference.failTsdfRaycast = true;
    AttemptExecutor fallbackWorkflowExecutor(fallbackWorkflowReference,
                                             initialWorkflowCoarse,
                                             initialWorkflowInitializer,
                                             initialWorkflowAligner,
                                             initialWorkflowValidator);
    InitialAttemptWorkflow fallbackWorkflow(attemptPlanner,
                                            fallbackWorkflowExecutor,
                                            initialWorkflowSelector,
                                            initialWorkflowReferenceFactory);
    TrackingModeStateMachine fallbackWorkflowState;
    fallbackWorkflowState.state().accepted.poseValid = true;
    fallbackWorkflowState.state().accepted.frameId = 7;
    const TrackingModeSnapshot fallbackWorkflowMode =
        fallbackWorkflowState.beginFrame(8);
    BasicTrackingPipelineRuntimeSummary fallbackWorkflowSummary;
    TrackingPipelineResult fallbackWorkflowResult;
    TrackingStatusCode fallbackWorkflowFirstFailure = TrackingStatusCode::Ok;
    FrameQuality fallbackWorkflowQuality;
    fallbackWorkflowQuality.frameId = 8;
    fallbackWorkflowQuality.status = TrackingStatusCode::Ok;
    TrackingReferenceRequestContext fallbackReferenceContext;
    fallbackReferenceContext.frameId = 8;
    const InitialAttemptWorkflowContext fallbackWorkflowContext{
        8,
        nullptr,
        initialWorkflowPriors,
        fallbackWorkflowMode,
        fallbackWorkflowState,
        fallbackWorkflowState.state().accepted,
        fallbackWorkflowQuality,
        fallbackReferenceContext,
        false,
        false,
        initialWorkflowOptions,
        fallbackWorkflowSummary,
        fallbackWorkflowResult,
        fallbackWorkflowFirstFailure};
    const WorkflowAttemptExecution executeFallbackWorkflowAttempt =
        [&](TrackingResult<ReferenceResult> reference,
            const MotionPriorCandidateSet& priors,
            int attemptKind,
            bool blocking,
            bool allowLegacyIcpReferenceRescue,
            bool diagnoseLegacyIcpReferenceAlignment,
            bool allowAlternatePriorHypothesis,
            const TrackingAcceptedState& accepted,
            bool pendingRecoveryActive,
            int primaryCoarseArbiterBypassAcceptCount) {
            TrackingPoseAttempt attempt;
            attempt.attemptKind = attemptKind;
            attempt.referenceResult = std::move(reference);
            const AttemptExecutionContext context{
                8,
                nullptr,
                priors,
                CandidateSelector::selectAlignmentCandidate,
                accepted,
                pendingRecoveryActive,
                primaryCoarseArbiterBypassAcceptCount,
                fallbackWorkflowQuality,
                attemptKind,
                blocking,
                allowLegacyIcpReferenceRescue,
                diagnoseLegacyIcpReferenceAlignment,
                allowAlternatePriorHypothesis,
                false,
                false,
                initialWorkflowOptions,
                fallbackWorkflowSummary,
                fallbackWorkflowResult,
                fallbackWorkflowFirstFailure};
            TrackingPoseAttempt selectedAttempt =
                fallbackWorkflowExecutor.execute(std::move(attempt), context);
            std::optional<TrackingPoseAttempt> priorAttempt =
                fallbackWorkflowExecutor.executeAlternatePriorHypothesis(
                    selectedAttempt,
                    context);
            if (priorAttempt.has_value() &&
                initialWorkflowSelector.prefers(*priorAttempt,
                                                selectedAttempt,
                                                accepted)) {
                selectedAttempt = std::move(*priorAttempt);
            }
            fallbackWorkflowExecutor.recordSelectedAttemptTelemetry(
                selectedAttempt,
                context);
            return selectedAttempt;
        };
    const InitialAttemptWorkflowOutcome fallbackOutcome =
        fallbackWorkflow.execute(fallbackWorkflowContext,
                                 executeFallbackWorkflowAttempt);
    assert(!fallbackOutcome.primaryAttemptSkippedByPendingRecoveryConfirmation);
    assert(fallbackWorkflowReference.requests.size() == 2U);
    assert(fallbackWorkflowReference.requests[0].source ==
           ReferenceSource::TsdfRaycast);
    assert(fallbackWorkflowReference.requests[1].source ==
           ReferenceSource::ProjectiveMapAssociation);

    const auto makeSelectionAttempt = [](float translationX,
                                         double residual,
                                         bool coarseAlignmentUsed,
                                         MotionPriorSource priorSource,
                                         ReferenceSource referenceSource) {
        TrackingPoseAttempt attempt;

        TrackingDecision decision;
        decision.type = TrackingDecisionType::Accepted;
        decision.pose = Eigen::Matrix4f::Identity();
        decision.pose(0, 3) = translationX;
        decision.poseValid = true;
        attempt.validationResult = TrackingResult<TrackingDecision>::success(decision);

        AlignmentResult alignment;
        alignment.residual = residual;
        alignment.overlap = 0.8;
        alignment.correspondenceCount = 2400;
        alignment.orderedReferenceIcpUsed = coarseAlignmentUsed;
        attempt.alignmentResult = TrackingResult<AlignmentResult>::success(alignment);

        PoseInitializerResult initializer;
        initializer.coarseAlignmentUsed = coarseAlignmentUsed;
        initializer.selectedPriorSource = priorSource;
        attempt.initializerResult =
            TrackingResult<PoseInitializerResult>::success(initializer);

        ReferenceResult reference;
        reference.source = referenceSource;
        attempt.referenceResult = TrackingResult<ReferenceResult>::success(reference);
        return attempt;
    };

    CandidateSelector candidateSelector;
    TrackingAcceptedState acceptedForSelection;
    acceptedForSelection.poseValid = true;
    acceptedForSelection.pose = Eigen::Matrix4f::Identity();
    const TrackingPoseAttempt currentAttempt = makeSelectionAttempt(
        3.0F,
        0.5,
        false,
        MotionPriorSource::ConstantVelocity,
        ReferenceSource::ProjectiveMapAssociation);
    TrackingPoseAttempt rejectedCandidate = currentAttempt;
    rejectedCandidate.validationResult.value.type = TrackingDecisionType::Dropped;
    rejectedCandidate.validationResult.value.poseValid = false;
    assert(!candidateSelector.prefers(
        rejectedCandidate, currentAttempt, acceptedForSelection));

    const TrackingPoseAttempt betterFitCandidate = makeSelectionAttempt(
        3.0F,
        0.2,
        false,
        MotionPriorSource::ConstantVelocity,
        ReferenceSource::ProjectiveMapAssociation);
    assert(candidateSelector.prefers(
        betterFitCandidate, currentAttempt, acceptedForSelection));

    const TrackingPoseAttempt continuousCandidate = makeSelectionAttempt(
        0.2F,
        0.5,
        false,
        MotionPriorSource::ConstantVelocity,
        ReferenceSource::ProjectiveMapAssociation);
    assert(candidateSelector.prefers(
        continuousCandidate, currentAttempt, acceptedForSelection));

    const TrackingPoseAttempt raycastCoarseCandidate = makeSelectionAttempt(
        3.0F,
        0.5,
        true,
        MotionPriorSource::ConstantVelocity,
        ReferenceSource::TsdfRaycast);
    assert(candidateSelector.prefers(
        raycastCoarseCandidate, currentAttempt, acceptedForSelection));

    const TrackingPoseAttempt directParticleCandidate = makeSelectionAttempt(
        3.0F,
        0.49,
        false,
        MotionPriorSource::ParticleFallback,
        ReferenceSource::ProjectiveMapAssociation);
    assert(candidateSelector.prefers(
        directParticleCandidate, raycastCoarseCandidate, acceptedForSelection));

    auto makeAlignmentCandidate = [](AlignmentCandidateSource source,
                                     double residual,
                                     double overlap,
                                     int correspondenceCount,
                                     double updateTranslationMm,
                                     double updateRotationRad) {
        AlignmentResult result;
        result.status = TrackingStatusCode::Ok;
        result.candidateSource = source;
        result.poseValid = true;
        result.residual = residual;
        result.overlap = overlap;
        result.correspondenceCount = correspondenceCount;
        result.confidence = 0.80;
        result.poseUpdateTranslationMm = updateTranslationMm;
        result.poseUpdateRotationRad = updateRotationRad;
        result.stable = true;
        return result;
    };
    const std::vector<AlignmentResult> closeFitAlignmentCandidates{
        makeAlignmentCandidate(AlignmentCandidateSource::InitialPose,
                               1.10,
                               0.78,
                               800,
                               0.0,
                               0.0),
        makeAlignmentCandidate(AlignmentCandidateSource::InternalIcp,
                               1.00,
                               0.80,
                               820,
                               35.0,
                               0.45)};
    const std::optional<std::size_t> closeFitAlignmentSelection =
        CandidateSelector::selectAlignmentCandidate(closeFitAlignmentCandidates);
    assert(closeFitAlignmentSelection.has_value());
    assert(*closeFitAlignmentSelection == 0U);

    std::vector<AlignmentResult> strongFitAlignmentCandidates =
        closeFitAlignmentCandidates;
    strongFitAlignmentCandidates[1].residual = 0.75;
    const std::optional<std::size_t> strongFitAlignmentSelection =
        CandidateSelector::selectAlignmentCandidate(strongFitAlignmentCandidates);
    assert(strongFitAlignmentSelection.has_value());
    assert(*strongFitAlignmentSelection == 1U);

    std::vector<AlignmentResult> missingInitialEvidenceCandidates =
        closeFitAlignmentCandidates;
    missingInitialEvidenceCandidates[0].residual = 0.0;
    missingInitialEvidenceCandidates[0].overlap = 0.0;
    missingInitialEvidenceCandidates[0].correspondenceCount = 0;
    const std::optional<std::size_t> missingInitialEvidenceSelection =
        CandidateSelector::selectAlignmentCandidate(missingInitialEvidenceCandidates);
    assert(missingInitialEvidenceSelection.has_value());
    assert(*missingInitialEvidenceSelection == 1U);

    TrackingPoseAttempt recoverableProjectiveAttempt = currentAttempt;
    recoverableProjectiveAttempt.validationResult.value.type =
        TrackingDecisionType::RejectedRecoverable;
    recoverableProjectiveAttempt.validationResult.value.poseValid = false;
    RecoveryAttemptEligibilityEvaluator recoveryEligibilityEvaluator;
    const RecoveryAttemptEligibility missingExecutionEvidenceEligibility =
        recoveryEligibilityEvaluator.evaluate({
            recoverableProjectiveAttempt,
            acceptedForSelection,
            false,
            true,
            true});
    assert(!missingExecutionEvidenceEligibility.needsAlternativeHypothesis);

    recoverableProjectiveAttempt.validationReachedRecoverableDecision = true;
    const RecoveryAttemptEligibility recoveryEligibility =
        recoveryEligibilityEvaluator.evaluate({
            recoverableProjectiveAttempt,
            acceptedForSelection,
            false,
            true,
            true});
    assert(recoveryEligibility.needsAlternativeHypothesis);
    assert(recoveryEligibility.tsdfRetryAllowed);
    assert(!recoveryEligibility.nativeTsdfRetryRequired);

}


} // namespace aidite::slam::tracking_v3::tests
