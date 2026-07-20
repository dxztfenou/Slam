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
#include "TrackingV3/Workflow/TrackingRecoveryTransitionWorkflow.h"

#ifdef NDEBUG
#undef NDEBUG
#endif
#include <cassert>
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
    assert(!modeState.provisionalRecoveryWorkflow(13).has_value());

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
    committedTransition.poseValid = true;
    committedTransition.frameId = 34;
    pendingTransitionState.state().featureRelocFailureCount = 2;
    pendingTransitionState.commitAccepted(committedTransition, true);
    assert(pendingTransitionState.state().accepted.frameId == 34);
    assert(pendingTransitionState.state().referenceAnchor.frameId == 34);
    assert(pendingTransitionState.state().featureRelocFailureCount == 0);
    pendingTransitionState.recordAttemptResult(true);
    pendingTransitionState.recordAcceptedFrame();
    assert(pendingTransitionState
               .state()
               .consecutivePrimaryCoarseArbiterBypassAcceptCount == 1);
    assert(pendingTransitionState.state().acceptedFrameCount == 1);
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
    referenceRequestContext.sustainedLostRecoveryNeedsDenseLegacyIcp = true;
    TrackingReferenceRequestFactory referenceRequestFactory;
    const ReferenceRequest raycastRequest = referenceRequestFactory.make(
        referenceRequestContext,
        referenceRequestWorkflow,
        ReferenceSource::TsdfRaycast,
        referenceRequestPriors,
        false,
        false);
    assert(raycastRequest.lastAcceptedFrameId == 51);
    assert(raycastRequest.guideFrameAvailable);
    assert(raycastRequest.requireNativeLegacyReference);
    assert(raycastRequest.predictedPoseSource ==
           MotionPriorSource::ConstantVelocity);
    referenceRequestContext.projectiveReferenceUsesAnchor = true;
    const ReferenceRequest projectiveRequest = referenceRequestFactory.make(
        referenceRequestContext,
        referenceRequestWorkflow,
        ReferenceSource::ProjectiveMapAssociation,
        referenceRequestPriors,
        false,
        true);
    assert(projectiveRequest.lastAcceptedFrameId == 43);
    assert(!projectiveRequest.requireNativeLegacyReference);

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
    TrackingWorkflowState transitionWorkflow;
    transitionWorkflow.accepted.poseValid = true;
    transitionWorkflow.accepted.frameId = 159;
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
            transitionWorkflow,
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
            transitionWorkflow,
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
            false});
    assert(!ordinaryPrimaryParticle.currentFrameStartsPendingRecovery);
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
                                            initialWorkflowValidator,
                                            initialWorkflowSelector);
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
    CandidateSelector candidateSurfaceSelector;
    AttemptExecutor candidateSurfaceExecutor(candidateSurfaceReference,
                                             candidateSurfaceCoarse,
                                             candidateSurfaceInitializer,
                                             candidateSurfaceAligner,
                                             candidateSurfaceValidator,
                                             candidateSurfaceSelector);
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
        candidateSurfaceState.state(),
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

    const WorkflowAttemptExecution executeInitialWorkflowAttempt =
        [&](TrackingResult<ReferenceResult> reference,
            const MotionPriorCandidateSet& priors,
            int attemptKind,
            bool blocking,
            bool allowLegacyIcpReferenceRescue,
            bool diagnoseLegacyIcpReferenceAlignment,
            bool allowAlternatePriorHypothesis,
            const TrackingWorkflowState& workflow) {
            TrackingPoseAttempt attempt;
            attempt.attemptKind = attemptKind;
            attempt.referenceResult = std::move(reference);
            const AttemptExecutionContext context{
                9,
                nullptr,
                priors,
                workflow,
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
            return initialWorkflowExecutor.execute(std::move(attempt), context);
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
            const TrackingWorkflowState& workflow) {
            TrackingPoseAttempt attempt = executeInitialWorkflowAttempt(
                std::move(reference),
                priors,
                attemptKind,
                blocking,
                allowLegacyIcpReferenceRescue,
                diagnoseLegacyIcpReferenceAlignment,
                allowAlternatePriorHypothesis,
                workflow);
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
                                             initialWorkflowValidator,
                                             initialWorkflowSelector);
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
            const TrackingWorkflowState& workflow) {
            TrackingPoseAttempt attempt;
            attempt.attemptKind = attemptKind;
            attempt.referenceResult = std::move(reference);
            const AttemptExecutionContext context{
                8,
                nullptr,
                priors,
                workflow,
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
            return fallbackWorkflowExecutor.execute(std::move(attempt), context);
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
