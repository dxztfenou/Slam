#pragma once

#include "TrackingV3/Pipeline/TrackingPipelineTypes.h"
#include "TrackingV3/Prior/MotionPriorEstimator.h"
#include "TrackingV3/Quality/FrameQualityTypes.h"
#include "TrackingV3/Reference/ReferenceTypes.h"
#include "TrackingV3/Surface/SurfaceFrame.h"
#include "TrackingV3/Workflow/CandidateSelector.h"
#include "TrackingV3/Workflow/InitialAttemptWorkflow.h"
#include "TrackingV3/Workflow/RecoveryAttemptWorkflow.h"
#include "TrackingV3/Workflow/TrackingFramePublicationWorkflow.h"
#include "TrackingV3/Workflow/TrackingModeStateMachine.h"
#include "TrackingV3/Workflow/TrackingReferenceRequestFactory.h"

#include <optional>

namespace aidite::slam::tracking_v3 {

struct BasicTrackingPipelineOptions;
struct BasicTrackingPipelineRuntimeSummary;

struct TrackingAttemptOrchestrationPreflightInput {
    int frameId = -1;
    const TrackingModeSnapshot& mode;
    const BasicTrackingPipelineOptions& options;
    BasicTrackingPipelineRuntimeSummary& runtimeSummary;
};

struct TrackingAttemptOrchestrationPreflight {
    bool continuingLostRecoveryEpisode = false;
    int lostRecoveryEpisodeAnchorFrameId = -1;
    int lostRecoveryEscalationDeferredCount = 0;
    bool lostRecoveryLightweightReacquisitionActive = false;
    bool sustainedLostRecoveryNeedsDenseLegacyIcp = false;
    bool rejectBeforeAttempt = false;
    TrackingRiskReason rejectionReason =
        TrackingRiskReason::ReferenceInsufficient;
    TrackingStatusCode rejectionStatus = TrackingStatusCode::Ok;
};

struct TrackingAttemptOrchestrationInput {
    int frameId = -1;
    const SurfaceFrame* frame = nullptr;
    const MotionPriorCandidateSet& priorCandidates;
    const TrackingModeSnapshot& mode;
    TrackingAcceptedState accepted{};
    const FrameQuality& frameQuality;
    TrackingReferenceRequestContext referenceRequestContext{};
    TrackingAttemptOrchestrationPreflight preflight{};
    const BasicTrackingPipelineOptions& options;
    BasicTrackingPipelineRuntimeSummary& runtimeSummary;
    TrackingPipelineResult& pipelineResult;
    TrackingStatusCode& firstFailure;
    const KinematicPrediction* kinematic = nullptr;
    const MatureSurfaceQuery* matureSurface = nullptr;
};

struct TrackingAttemptOrchestrationOutcome {
    TrackingPoseAttempt selectedAttempt{};
    TrackingFinalFramePrimaryAttemptPublicationTrace primaryAttemptTrace{};
    TrackingFrameRetryPublicationTrace retryTrace{};
    std::optional<ReferenceResult> latestRaycastReference{};
    int selectedAttemptKind = 0;
    bool selectedAttemptWasAccepted = false;
    bool selectedAttemptFollowsPrimaryCoarseArbiterBypass = false;
    bool deferUngroundedFallbackPriorPromotion = false;
};

// Owns production attempt orchestration across initial, pending-recovery, and
// lost-recovery flows. The pipeline remains the stage-order shell; mode policy,
// retry sequencing, and final selected-attempt arbitration live here.
class TrackingAttemptOrchestrationWorkflow final {
public:
    TrackingAttemptOrchestrationWorkflow(
        InitialAttemptWorkflow& initialWorkflow,
        RecoveryAttemptWorkflow& recoveryWorkflow,
        AttemptExecutor& attemptExecutor,
        CandidateSelector& selector,
        TrackingModeStateMachine& modeState);

    TrackingAttemptOrchestrationPreflight prepareFrame(
        const TrackingAttemptOrchestrationPreflightInput& input);

    static MotionPriorRequest makeRoutineMotionPriorRequest(
        int frameId,
        const SurfaceFrame* frame,
        const TrackingAcceptedState& accepted,
        const BasicTrackingPipelineOptions& options,
        const TrackingAttemptOrchestrationPreflight* preflight = nullptr);

    TrackingAttemptOrchestrationOutcome execute(
        const TrackingAttemptOrchestrationInput& input);

private:
    static bool attemptAccepted(const TrackingPoseAttempt& attempt) noexcept;
    static bool attemptUsesGroundedReference(
        const TrackingPoseAttempt& attempt) noexcept;
    static bool hasRaycastOrderedReference(
        const ReferenceResult& reference) noexcept;
    static bool needsAlternativeHypothesis(
        const TrackingPoseAttempt& attempt,
        const BasicTrackingPipelineOptions& options) noexcept;
    static bool shouldDeferUngroundedFallbackPriorPromotion(
        const TrackingPoseAttempt& attempt,
        const BasicTrackingPipelineOptions& options) noexcept;

    InitialAttemptWorkflow& initialWorkflow_;
    RecoveryAttemptWorkflow& recoveryWorkflow_;
    AttemptExecutor& attemptExecutor_;
    CandidateSelector& selector_;
    TrackingModeStateMachine& modeState_;
};

} // namespace aidite::slam::tracking_v3
