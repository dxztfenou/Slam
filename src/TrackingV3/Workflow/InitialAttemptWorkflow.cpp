#include "TrackingV3/Workflow/InitialAttemptWorkflow.h"

#include "TrackingV3/Pipeline/BasicTrackingPipeline.h"

namespace aidite::slam::tracking_v3 {
namespace {

constexpr int kAttemptKindPrimaryReference = 0;
constexpr int kAttemptKindAcceptedCoarseValidation = 4;
constexpr int kAttemptKindProvisionalRecoveryConfirmation = 5;
constexpr int kLowObservableOrderedReferenceIcpMaxCorrespondence = 512;
constexpr double kLowObservableRaycastReferenceCoverageRatio = 0.0075;

} // namespace

InitialAttemptWorkflow::InitialAttemptWorkflow(
    AttemptPlanner& planner,
    AttemptExecutor& executor,
    CandidateSelector& selector,
    TrackingReferenceRequestFactory& referenceRequests)
    : planner_(planner)
    , executor_(executor)
    , selector_(selector)
    , referenceRequests_(referenceRequests)
{
}

TrackingResult<ReferenceResult> InitialAttemptWorkflow::buildReference(
    const InitialAttemptWorkflowContext& context,
    const TrackingAcceptedState& accepted,
    const TrackingReferenceAnchorState* referenceAnchor,
    ReferenceSource source,
    const MotionPriorCandidateSet& priorCandidates,
    bool blocking) const
{
    TrackingReferenceRequestContext requestContext = context.referenceRequestContext;
    requestContext.accepted = accepted;
    requestContext.referenceAnchor = referenceAnchor;
    ReferenceRequest request = referenceRequests_.make(
        requestContext,
        source,
        priorCandidates,
        false,
        false);
    return executor_.buildReference(std::move(request),
                                    blocking,
                                    context.runtimeSummary,
                                    context.pipelineResult,
                                    context.firstFailure);
}

bool InitialAttemptWorkflow::isRaycastOrderedReference(
    const ReferenceResult& reference) noexcept
{
    return reference.source == ReferenceSource::TsdfRaycast &&
           reference.orderedReferencePoseValid &&
           (reference.orderedReferenceFrame != nullptr ||
            (reference.nativeReferenceViewKind ==
                 ReferenceNativeViewKind::LegacyPointImage &&
             reference.nativeReferenceView != nullptr));
}

std::optional<TrackingPoseAttempt>
InitialAttemptWorkflow::executePendingRecoveryConfirmation(
    const InitialAttemptWorkflowContext& context,
    const WorkflowAttemptExecution& executeAttempt,
    ReferenceSource source)
{
    const auto provisionalWorkflow =
        context.modeState.provisionalRecoveryWorkflow(context.frameId);
    if (!provisionalWorkflow.has_value() ||
        !context.modeState.state().pendingRecovery.has_value()) {
        return std::nullopt;
    }
    const TrackingPendingRecoveryState& pendingRecovery =
        *context.modeState.state().pendingRecovery;
    MotionPriorCandidate branchCandidate;
    branchCandidate.source = pendingRecovery.priorSource != MotionPriorSource::None
        ? pendingRecovery.priorSource
        : MotionPriorSource::ParticleFallback;
    branchCandidate.pose = pendingRecovery.pose;
    branchCandidate.poseValid = true;
    branchCandidate.confidence = 0.95;
    branchCandidate.roughResidual = 0.0;
    branchCandidate.overlap = 0.80;
    branchCandidate.correspondenceCount = 2048;
    branchCandidate.trackingOnlyChain = true;
    MotionPriorCandidateSet branchPriors = context.priorCandidates;
    branchPriors.insert(branchPriors.begin(), branchCandidate);
    auto reference = buildReference(context,
                                    provisionalWorkflow->accepted,
                                    &provisionalWorkflow->referenceAnchor,
                                    source,
                                    branchPriors,
                                    false);
    if (!reference) {
        return std::nullopt;
    }
    return executeAttempt(std::move(reference),
                          branchPriors,
                          kAttemptKindProvisionalRecoveryConfirmation,
                          false,
                          false,
                          context.options.diagnoseLegacyIcpReferenceForRelocTrigger,
                          true,
                          provisionalWorkflow->accepted,
                          provisionalWorkflow->pendingRecovery.has_value(),
                          provisionalWorkflow
                              ->consecutivePrimaryCoarseArbiterBypassAcceptCount);
}

void InitialAttemptWorkflow::maybeRunAcceptedCoarseValidation(
    const InitialAttemptWorkflowContext& context,
    TrackingPoseAttempt& selectedAttempt,
    const WorkflowAttemptExecution& executeAttempt) const
{
    const auto acceptedLocalBasinLooksUnstable = [&]() noexcept {
        if (!context.options.validateAcceptedLocalBasinWithCoarseAlignment ||
            !context.options.deferPrimaryCoarseAlignment ||
            selectedAttempt.attemptKind != kAttemptKindPrimaryReference ||
            selectedAttempt.validationResult.value.type !=
                TrackingDecisionType::Accepted ||
            !selectedAttempt.validationResult.value.poseValid ||
            !selectedAttempt.referenceResult ||
            !selectedAttempt.initializerResult ||
            !selectedAttempt.alignmentResult ||
            selectedAttempt.initializerResult.value.coarseAlignmentUsed ||
            !isRaycastOrderedReference(selectedAttempt.referenceResult.value)) {
            return false;
        }

        const AlignmentResult& alignment = selectedAttempt.alignmentResult.value;
        if (!alignment.orderedReferenceIcpUsed || alignment.legacyIcpUsed ||
            alignment.initialFromCoarseAlignment) {
            return false;
        }

        return alignment.orderedReferenceIcpPoseUpdateTranslationMm >
                   alignment.orderedReferenceIcpInitialStepTranslationMm ||
               alignment.orderedReferenceIcpPoseUpdateRotationRad >
                   alignment.orderedReferenceIcpInitialStepRotationRad;
    };

    const auto acceptedLowObservableLegacyIcpNeedsCoarseValidation = [&]() noexcept {
        if (!context.options.validateLowObservableLegacyIcpWithCoarseAlignment ||
            !context.options.deferPrimaryCoarseAlignment ||
            selectedAttempt.attemptKind != kAttemptKindPrimaryReference ||
            selectedAttempt.validationResult.value.type !=
                TrackingDecisionType::Accepted ||
            !selectedAttempt.validationResult.value.poseValid ||
            !selectedAttempt.referenceResult ||
            !selectedAttempt.initializerResult ||
            !selectedAttempt.alignmentResult ||
            selectedAttempt.initializerResult.value.coarseAlignmentUsed ||
            !isRaycastOrderedReference(selectedAttempt.referenceResult.value)) {
            return false;
        }

        if (selectedAttempt.initializerResult.value.selectedPriorSource ==
            MotionPriorSource::ParticleFallback) {
            return false;
        }

        const AlignmentResult& alignment = selectedAttempt.alignmentResult.value;
        if (!alignment.legacyIcpUsed || alignment.initialFromCoarseAlignment ||
            !alignment.orderedReferenceIcpAttempted ||
            alignment.orderedReferenceIcpCandidateCorrespondenceCount >=
                kLowObservableOrderedReferenceIcpMaxCorrespondence) {
            return false;
        }

        const ReferenceQuality& quality = selectedAttempt.referenceResult.value.quality;
        if (quality.validCount <= 0 || quality.sourceValidCount <= 0) {
            return false;
        }
        const double raycastCoverage = static_cast<double>(quality.validCount) /
            static_cast<double>(quality.sourceValidCount);
        return raycastCoverage < kLowObservableRaycastReferenceCoverageRatio;
    };

    if (!acceptedLocalBasinLooksUnstable() &&
        !acceptedLowObservableLegacyIcpNeedsCoarseValidation()) {
        return;
    }

    TrackingPoseAttempt coarseValidationAttempt = executeAttempt(
        selectedAttempt.referenceResult,
        context.priorCandidates,
        kAttemptKindAcceptedCoarseValidation,
        false,
        false,
        context.options.diagnoseLegacyIcpReferenceForRelocTrigger,
        true,
        context.accepted,
        context.modeState.state().pendingRecovery.has_value(),
        context.modeState.state().consecutivePrimaryCoarseArbiterBypassAcceptCount);
    if (coarseValidationAttempt.validationResult.value.type ==
            TrackingDecisionType::Accepted &&
        selector_.prefers(coarseValidationAttempt,
                          selectedAttempt,
                          context.accepted)) {
        selectedAttempt = std::move(coarseValidationAttempt);
    }
}
InitialAttemptWorkflowOutcome InitialAttemptWorkflow::execute(
    const InitialAttemptWorkflowContext& context,
    const WorkflowAttemptExecution& executeAttempt)
{
    InitialAttemptWorkflowOutcome outcome;
    AttemptPlannerInput planningInput;
    planningInput.mode = context.mode;
    planningInput.primaryReferencePolicy = context.options.preferTsdfRaycastReference
        ? PrimaryReferencePolicy::TsdfRaycastWhenAccepted
        : PrimaryReferencePolicy::ProjectiveMap;
    planningInput.pendingRecoveryPolicy = context.options.prioritizePendingRecoveryConfirmation
        ? PendingRecoveryPolicy::ConfirmBeforePrimary
        : PendingRecoveryPolicy::PrimaryFirst;
    const AttemptPlan plan = planner_.planInitialAttempts(planningInput);

    for (std::size_t index = 0;
         index < plan.size && !outcome.primaryAttemptSkippedByPendingRecoveryConfirmation;
         ++index) {
        const AttemptSpec& spec = plan[index];
        if (spec.kind == TrackingAttemptKind::PendingRecoveryConfirmation) {
            ++context.runtimeSummary.pendingRecoveryConfirmationPrioritizedCount;
            outcome.pendingRecoveryConfirmationAttempted = true;
            auto confirmation = executePendingRecoveryConfirmation(
                context, executeAttempt, spec.referenceSource);
            if (confirmation.has_value() &&
                confirmation->validationResult.value.type ==
                    TrackingDecisionType::Accepted) {
                ++context.runtimeSummary.pendingRecoveryConfirmationShortCircuitCount;
                outcome.primaryAttemptSkippedByPendingRecoveryConfirmation = true;
                outcome.selectedAttempt = std::move(*confirmation);
            }
            continue;
        }
        if (spec.kind != TrackingAttemptKind::PrimaryReference) {
            continue;
        }
        if (outcome.pendingRecoveryConfirmationAttempted) {
            ++context.runtimeSummary.pendingRecoveryConfirmationFallbackToPrimaryCount;
        }
        auto reference = buildReference(context,
                                        context.accepted,
                                        &context.modeState.state().referenceAnchor,
                                        spec.referenceSource,
                                        context.priorCandidates,
                                        false);
        if (!reference && spec.referenceSource == ReferenceSource::TsdfRaycast) {
            reference = buildReference(context,
                                       context.accepted,
                                       &context.modeState.state().referenceAnchor,
                                       ReferenceSource::ProjectiveMapAssociation,
                                       context.priorCandidates,
                                       true);
        }
        outcome.selectedAttempt = executeAttempt(
            std::move(reference),
            context.priorCandidates,
            kAttemptKindPrimaryReference,
            true,
            false,
            context.options.diagnoseLegacyIcpReferenceForRelocTrigger,
            true,
            context.accepted,
            context.modeState.state().pendingRecovery.has_value(),
            context.modeState.state().consecutivePrimaryCoarseArbiterBypassAcceptCount);
    }
    outcome.primaryAttemptDecision = outcome.selectedAttempt.validationResult.value;
    return outcome;
}

} // namespace aidite::slam::tracking_v3
