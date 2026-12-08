#pragma once

#include "TrackingV3/Prior/MotionPriorEstimator.h"
#include "TrackingV3/Workflow/AttemptExecutor.h"
#include "TrackingV3/Workflow/AttemptPlanner.h"
#include "TrackingV3/Workflow/CandidateSelector.h"
#include "TrackingV3/Workflow/RecoveryAttemptEligibility.h"
#include "TrackingV3/Workflow/TrackingReferenceRequestFactory.h"

#include <cstdint>
#include <optional>
#include <string>

namespace aidite::slam::tracking_v3 {

struct BasicTrackingPipelineOptions;
struct BasicTrackingPipelineRuntimeSummary;

enum class RecoveryNoWorkReason : uint8_t {
    None,
    NoAlternativeHypothesis,
    SelectedDirectParticlePrior,
    RetryOptionsDisabled,
    LegacyReferenceUnavailable,
    AlreadyUsesTsdfRaycast,
    NoRetryConditionMatched,
    LostRecoveryEscalationDeferred,
};

struct AcceptedFrameReferenceRescueDiagnostics {
    bool sustainedLostRecoveryNeedsDenseLegacyIcp = false;
    bool attemptNotAccepted = false;
    bool attemptUsesTsdfRaycast = false;
    bool lowLegacyFixedReference = false;
    bool acceptedPoseValid = false;
    bool acceptedFrameAvailable = false;
    bool eligible = false;
};

// Retry telemetry is an execution result, not state retained by the pipeline.
struct RecoveryAttemptTelemetry {
    bool initialAttemptRecoverable = false;
    bool recoveryWorkAvailable = false;
    RecoveryNoWorkReason noWorkReason = RecoveryNoWorkReason::None;
    bool initialNeedsAlternativeHypothesis = false;
    bool initialLegacyIcpReferenceRescueAllowed = false;
    bool initialTsdfRetryAllowed = false;
    bool initialNativeTsdfRetryRequired = false;
    bool initialParticlePriorRetryAllowed = false;
    bool initialSelectedDirectParticlePrior = false;
    bool acceptedFrameReferenceRescueSustainedLost = false;
    bool acceptedFrameReferenceRescueAttemptNotAccepted = false;
    bool acceptedFrameReferenceRescueUsesTsdfRaycast = false;
    bool acceptedFrameReferenceRescueLowLegacyFixedReference = false;
    bool acceptedFrameReferenceRescueAcceptedPoseValid = false;
    bool acceptedFrameReferenceRescueAcceptedFrameAvailable = false;
    bool acceptedFrameReferenceRescueEligible = false;
    bool tsdfRetryAttempted = false;
    bool tsdfRetryAccepted = false;
    TrackingDecision tsdfRetryDecision{};
    bool particlePriorRetryAttempted = false;
    TrackingStatusCode particlePriorRetryStatus =
        TrackingStatusCode::NotImplemented;
    int particlePriorRetryLegacyCode = 0;
    std::string particlePriorRetryFailureReason;
    bool particlePriorRetryPriorAvailable = false;
    bool particlePriorRetryReferenceAvailable = false;
    bool particlePriorRetryAccepted = false;
    MotionPriorSource particlePriorRetryPriorSource = MotionPriorSource::None;
    ReferenceSource particlePriorRetryReferenceSource = ReferenceSource::None;
    TrackingDecision particlePriorRetryDecision{};
    double particlePriorRetryResidual = 0.0;
    double particlePriorRetryOverlap = 0.0;
    int particlePriorRetryCorrespondenceCount = 0;
};

struct RecoveryAttemptWorkflowContext {
    int frameId = -1;
    const SurfaceFrame* frame = nullptr;
    const MotionPriorCandidateSet& priorCandidates;
    TrackingAcceptedState accepted{};
    const TrackingReferenceAnchorState* referenceAnchor = nullptr;
    bool pendingRecoveryActive = false;
    int primaryCoarseArbiterBypassAcceptCount = 0;
    const FrameQuality& frameQuality;
    TrackingReferenceRequestContext referenceRequestContext{};
    bool lostRecoveryLightweightReacquisitionActive = false;
    bool sustainedLostRecoveryNeedsDenseLegacyIcp = false;
    const BasicTrackingPipelineOptions& options;
    BasicTrackingPipelineRuntimeSummary& runtimeSummary;
    TrackingPipelineResult& pipelineResult;
    TrackingStatusCode& firstFailure;
    const KinematicPrediction* kinematic = nullptr;
};

struct RecoveryAttemptWorkflowOutcome {
    TrackingPoseAttempt selectedAttempt{};
    RecoveryAttemptTelemetry telemetry{};
    std::optional<ReferenceResult> latestRaycastReference{};
};

// Owns bounded recovery sequencing. Eligibility is re-evaluated after every
// selected candidate, adapters execute through AttemptExecutor, and retry
// telemetry is returned as an immutable outcome.
class RecoveryAttemptWorkflow final {
public:
    RecoveryAttemptWorkflow(AttemptPlanner& planner,
                            AttemptExecutor& executor,
                            CandidateSelector& selector,
                            MotionPriorEstimator& motionPrior,
                            TrackingReferenceRequestFactory& referenceRequests);

    bool hasRecoveryWork(const TrackingPoseAttempt& attempt,
                         const RecoveryAttemptWorkflowContext& context) const noexcept;

    AcceptedFrameReferenceRescueDiagnostics acceptedFrameReferenceRescueDiagnostics(
        const TrackingPoseAttempt& attempt,
        const RecoveryAttemptWorkflowContext& context) const noexcept;

    bool needsLostRecoveryEscalation(
        const TrackingPoseAttempt& attempt,
        const RecoveryAttemptWorkflowContext& context) const noexcept;

    RecoveryAttemptWorkflowOutcome execute(
        TrackingPoseAttempt initialAttempt,
        const RecoveryAttemptWorkflowContext& context);

private:
    AttemptPlanner& planner_;
    AttemptExecutor& executor_;
    CandidateSelector& selector_;
    MotionPriorEstimator& motionPrior_;
    TrackingReferenceRequestFactory& referenceRequests_;
    RecoveryAttemptEligibilityEvaluator eligibilityEvaluator_{};
};

} // namespace aidite::slam::tracking_v3
