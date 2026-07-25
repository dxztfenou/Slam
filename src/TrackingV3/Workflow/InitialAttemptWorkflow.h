#pragma once

#include "TrackingV3/Workflow/AttemptExecutor.h"
#include "TrackingV3/Workflow/AttemptPlanner.h"
#include "TrackingV3/Workflow/CandidateSelector.h"
#include "TrackingV3/Workflow/TrackingReferenceRequestFactory.h"

#include <functional>
#include <optional>

namespace aidite::slam::tracking_v3 {

struct BasicTrackingPipelineOptions;
struct BasicTrackingPipelineRuntimeSummary;

struct InitialAttemptWorkflowContext {
    int frameId = -1;
    const SurfaceFrame* frame = nullptr;
    const MotionPriorCandidateSet& priorCandidates;
    const TrackingModeSnapshot& mode;
    const TrackingModeStateMachine& modeState;
    TrackingAcceptedState accepted{};
    const FrameQuality& frameQuality;
    TrackingReferenceRequestContext referenceRequestContext{};
    bool lostRecoveryLightweightReacquisitionActive = false;
    bool sustainedLostRecoveryNeedsDenseLegacyIcp = false;
    const BasicTrackingPipelineOptions& options;
    BasicTrackingPipelineRuntimeSummary& runtimeSummary;
    TrackingPipelineResult& pipelineResult;
    TrackingStatusCode& firstFailure;
};

using WorkflowAttemptExecution = std::function<TrackingPoseAttempt(
    TrackingResult<ReferenceResult>,
    const MotionPriorCandidateSet&,
    int,
    bool,
    bool,
    bool,
    bool,
    const TrackingAcceptedState&,
    bool,
    int)>;

struct InitialAttemptWorkflowOutcome {
    TrackingPoseAttempt selectedAttempt{};
    TrackingDecision primaryAttemptDecision{};
    bool primaryAttemptSkippedByPendingRecoveryConfirmation = false;
    bool pendingRecoveryConfirmationAttempted = false;
    std::optional<ReferenceResult> latestRaycastReference{};
};

// Owns initial planner traversal and pending-recovery confirmation. The
// supplied execution boundary preserves the existing primary-attempt telemetry
// while it is moved out of BasicTrackingPipeline in the following cut.
class InitialAttemptWorkflow final {
public:
    InitialAttemptWorkflow(AttemptPlanner& planner,
                           AttemptExecutor& executor,
                           CandidateSelector& selector,
                           TrackingReferenceRequestFactory& referenceRequests);

    InitialAttemptWorkflowOutcome execute(
        const InitialAttemptWorkflowContext& context,
        const WorkflowAttemptExecution& executeAttempt);

    std::optional<TrackingPoseAttempt> executePendingRecoveryConfirmation(
        const InitialAttemptWorkflowContext& context,
        const WorkflowAttemptExecution& executeAttempt,
        ReferenceSource source = ReferenceSource::TsdfRaycast);

    void maybeRunAcceptedCoarseValidation(
        const InitialAttemptWorkflowContext& context,
        TrackingPoseAttempt& selectedAttempt,
        const WorkflowAttemptExecution& executeAttempt) const;

private:
    TrackingResult<ReferenceResult> buildReference(
        const InitialAttemptWorkflowContext& context,
        const TrackingAcceptedState& accepted,
        const TrackingReferenceAnchorState* referenceAnchor,
        ReferenceSource source,
        const MotionPriorCandidateSet& priorCandidates,
        bool blocking) const;

    static bool isRaycastOrderedReference(const ReferenceResult& reference) noexcept;

    AttemptPlanner& planner_;
    AttemptExecutor& executor_;
    CandidateSelector& selector_;
    TrackingReferenceRequestFactory& referenceRequests_;
};

} // namespace aidite::slam::tracking_v3
