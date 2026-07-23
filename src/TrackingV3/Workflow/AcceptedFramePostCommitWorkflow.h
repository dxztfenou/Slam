#pragma once

#include "TrackingV3/Commit/AcceptedFrameCommitCoordinator.h"
#include "TrackingV3/Metrics/TrackingMetricsSink.h"
#include "TrackingV3/Prior/MotionPriorEstimator.h"
#include "TrackingV3/Publish/ResultPublisher.h"
#include "TrackingV3/Surface/SurfaceFrame.h"
#include "TrackingV3/Workflow/TrackingFrameSchedulerWorkflow.h"
#include "TrackingV3/Workflow/TrackingModeStateMachine.h"

#include <array>
#include <cstddef>

namespace aidite::slam::tracking_v3 {

struct AcceptedFrameStateAdvanceRequest {
    const SurfaceFrame& frame;
    const TrackingDecision& decision;
    const TrackingMetrics& metrics;
    bool currentFrameConfirmsPendingRecovery = false;
    bool currentFrameStartsPendingRecovery = false;
    bool pendingRecoveryWasContiguous = false;
    bool promoteReferenceAnchor = false;
    bool reuseRetainedFrameForMotionPriorNotify = false;
    bool primaryCoarseArbiterBypassed = false;
    const SurfaceFrame* storedFrame = nullptr;
    const AcceptedFrameRecord* committedRecord = nullptr;
};

struct AcceptedFrameStateAdvanceResult {
    std::array<TrackingStatusCode, 2> motionPriorStatuses{
        TrackingStatusCode::Ok,
        TrackingStatusCode::Ok};
    std::size_t motionPriorStatusCount = 0;
    double retainSnapshotSeconds = 0.0;
    bool retainedSnapshotCreated = false;
    bool acceptedFrameRecorded = false;
};

// Owns the externally visible continuation after an accepted-frame record has
// passed the critical projection barrier. BasicTrackingPipeline may decide when
// a degraded record should be replayed, but the replayed commit is published and
// advanced here so half-committed records never leak through process-local state.
class AcceptedFramePostCommitWorkflow final {
public:
    AcceptedFramePostCommitWorkflow(TrackingModeStateMachine& modeState,
                                    MotionPriorEstimator& motionPrior,
                                    TrackingMetricsSink& metricsSink,
                                    ResultPublisher& resultPublisher,
                                    TrackingFrameSchedulerWorkflow& schedulerWorkflow);

    TrackingStatusCode continueReplayCommit(
        const AcceptedFrameRecord& record,
        const AcceptedFrameCommitReport& report,
        const TrackingDecision& decision,
        const TrackingMetrics& metrics);

    AcceptedFrameStateAdvanceResult advanceAcceptedState(
        const AcceptedFrameStateAdvanceRequest& request);

private:
    static void appendMotionPriorStatus(AcceptedFrameStateAdvanceResult& result,
                                        TrackingStatusCode status) noexcept;

    TrackingModeStateMachine& modeState_;
    MotionPriorEstimator& motionPrior_;
    TrackingMetricsSink& metricsSink_;
    ResultPublisher& resultPublisher_;
    TrackingFrameSchedulerWorkflow& schedulerWorkflow_;
};

} // namespace aidite::slam::tracking_v3
