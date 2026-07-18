#pragma once

#include "TrackingV3/Metrics/TrackingMetricsTypes.h"
#include "TrackingV3/Pipeline/TrackingPipelineTypes.h"
#include "TrackingV3/Quality/FrameQualityTypes.h"
#include "TrackingV3/Workflow/TrackingFramePublicationWorkflow.h"
#include "TrackingV3/Workflow/TrackingFrameSchedulerWorkflow.h"
#include "TrackingV3/Workflow/TrackingModeStateMachine.h"

namespace aidite::slam::tracking_v3 {

struct RejectedFrameTransitionInput {
    int frameId = -1;
    bool pendingRecoveryWasContiguous = false;
    TrackingRiskReason reason = TrackingRiskReason::ReferenceInsufficient;
    int correspondenceCount = 0;
    double overlap = 0.0;
};

struct RejectedFrameWorkflowInput {
    int frameId = -1;
    TrackingRiskReason reason = TrackingRiskReason::ReferenceInsufficient;
    TrackingStatusCode summaryStatus = TrackingStatusCode::ComputeFailed;
    FrameQuality frameQuality{};
    bool lastAcceptedPoseValid = false;
    int lastAcceptedFrameId = -1;
    int acceptedFrameOrdinalBeforeFrame = 0;
    MotionPriorSource lastAcceptedPriorSource = MotionPriorSource::None;
    ReferenceSource lastAcceptedReferenceSource = ReferenceSource::None;
};

struct RejectedFrameWorkflowResult {
    TrackingStatusCode schedulerStatus = TrackingStatusCode::Ok;
    TrackingStatusCode metricsStatus = TrackingStatusCode::Ok;
    TrackingStatusCode publishStatus = TrackingStatusCode::Ok;
    double schedulerSeconds = 0.0;
    double metricsSeconds = 0.0;
    double publishSeconds = 0.0;
    double stageLogSeconds = 0.0;
};

// Owns publication of frames that are intentionally rejected by workflow state
// before alignment attempts. It does not decide whether a frame should be
// skipped; callers provide the reason and current context.
class RejectedFrameWorkflow final {
public:
    RejectedFrameWorkflow(TrackingModeStateMachine& modeState,
                          TrackingFrameSchedulerWorkflow& schedulerWorkflow,
                          TrackingFramePublicationWorkflow& publicationWorkflow);

    RejectedFrameWorkflowResult recordRejectedTransition(
        const RejectedFrameTransitionInput& input,
        TrackingPipelineResult& result,
        TrackingStatusCode& firstFailure);

    RejectedFrameWorkflowResult publishRejectedFrame(
        const RejectedFrameWorkflowInput& input,
        TrackingPipelineResult& result,
        TrackingStatusCode& firstFailure);

private:
    TrackingModeStateMachine& modeState_;
    TrackingFrameSchedulerWorkflow& schedulerWorkflow_;
    TrackingFramePublicationWorkflow& publicationWorkflow_;
};

} // namespace aidite::slam::tracking_v3
