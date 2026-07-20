#pragma once

#include "TrackingV3/Align/AlignmentTypes.h"
#include "TrackingV3/TrackingTypes.h"
#include "TrackingV3/Workflow/AttemptTypes.h"
#include "TrackingV3/Workflow/TrackingModeStateMachine.h"

namespace aidite::slam::tracking_v3 {

struct BasicTrackingPipelineRuntimeSummary;

struct TrackingRecoveryTransitionRequest {
    const TrackingDecision& decision;
    const PoseInitializerResult& initializer;
    const AlignmentResult& alignment;
    const TrackingMetrics& metrics;
    const TrackingWorkflowState& workflow;
    BasicTrackingPipelineRuntimeSummary& runtimeSummary;
    int selectedAttemptKind = 0;
    bool selectedAttemptWasAccepted = false;
    bool relocAccepted = false;
    bool contextLastAcceptedPoseValid = false;
    int contextLastAcceptedFrameId = -1;
    bool pendingRecoveryWasContiguous = false;
    bool stageLowObservableParticleAfterArbiterBypassAsPendingRecovery = false;
    bool usePrimaryCoarseArbiter = false;
    bool selectedAttemptFollowsPrimaryCoarseArbiterBypass = false;
    bool primaryAttemptArbiterReferenceLowObservable = false;
};

struct TrackingRecoveryTransitionResult {
    bool currentFrameStartsPendingRecovery = false;
    bool currentFrameConfirmsPendingRecovery = false;
};

// Owns the post-selection recovery-transition classification that decides
// whether an accepted candidate starts or confirms pending recovery. It does not
// select candidates, run ReLOC, or change thresholds.
class TrackingRecoveryTransitionWorkflow final {
public:
    TrackingRecoveryTransitionResult classify(
        const TrackingRecoveryTransitionRequest& request) const;
};

} // namespace aidite::slam::tracking_v3
