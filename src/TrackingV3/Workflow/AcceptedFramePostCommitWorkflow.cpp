#include "TrackingV3/Workflow/AcceptedFramePostCommitWorkflow.h"

#include "TrackingV3/Surface/RetainedSurfaceFrame.h"

#include <chrono>
#include <cstddef>
#include <optional>
#include <utility>

namespace aidite::slam::tracking_v3 {

AcceptedFramePostCommitWorkflow::AcceptedFramePostCommitWorkflow(
    TrackingModeStateMachine& modeState,
    MotionPriorEstimator& motionPrior,
    TrackingMetricsSink& metricsSink,
    ResultPublisher& resultPublisher,
    OptimizationScheduler& optimizationScheduler)
    : modeState_(modeState)
    , motionPrior_(motionPrior)
    , metricsSink_(metricsSink)
    , resultPublisher_(resultPublisher)
    , optimizationScheduler_(optimizationScheduler)
{
}

TrackingStatusCode AcceptedFramePostCommitWorkflow::continueReplayCommit(
    const AcceptedFrameRecord& record,
    const AcceptedFrameCommitReport& report,
    const TrackingDecision& decision,
    const TrackingMetrics& metrics)
{
    TrackingFrameRecord frameRecord;
    frameRecord.frameId = record.frameId;
    frameRecord.pose = record.pose;
    frameRecord.poseValid = record.decision.poseValid;
    TrackingStatusCode status =
        optimizationScheduler_.notifyFrameAccepted(frameRecord,
                                                   decision,
                                                   metrics);

    TrackingFrameSummary summary;
    summary.frameId = record.frameId;
    summary.status = status;
    summary.priorSource = metrics.priorSource;
    summary.referenceSource = metrics.referenceSource;
    summary.residual = metrics.residual;
    summary.overlap = metrics.overlap;
    summary.correspondenceCount = metrics.correspondenceCount;
    summary.decisionReason = decision.reason;
    summary.preRelocDecisionType = decision.type;
    summary.preRelocDecisionReason = decision.reason;
    summary.event = TrackingMetricsEvent::FrameAccepted;
    summary.acceptedCommitOrdinal = record.commitOrdinal;
    summary.acceptedTrackingMapProjectionOrdinal =
        report.applied.trackingMapOrdinal;
    summary.acceptedMotionHistoryProjectionOrdinal =
        report.applied.motionHistoryOrdinal;
    summary.acceptedMapProjectionFrameId = record.frameId;
    summary.acceptedMotionHistoryProjectionFrameId = record.frameId;
    summary.acceptedMotionHistorySize =
        static_cast<std::size_t>(report.applied.motionHistoryOrdinal);
    summary.acceptedMapProjectionStatus =
        report.projectionStatuses[static_cast<std::size_t>(
            AcceptedFrameProjection::TrackingMap)];
    summary.acceptedMotionHistoryProjectionStatus =
        report.projectionStatuses[static_cast<std::size_t>(
            AcceptedFrameProjection::MotionHistory)];
    summary.acceptedMapProjectionUsesAcceptedHandle = true;
    summary.acceptedInputHandleMatchesRecord = true;
    summary.acceptedRecordCommitted = true;
    if (isOk(status)) {
        status = metricsSink_.publishFrameSummary(summary);
    }

    TrackingPublishRecord publishRecord;
    publishRecord.frameId = record.frameId;
    publishRecord.status = status;
    publishRecord.decision = decision;
    publishRecord.committed = isOk(status);
    if (isOk(status)) {
        status = resultPublisher_.publish(publishRecord);
    }
    if (!isOk(status)) {
        return status;
    }

    TrackingAcceptedState accepted;
    accepted.pose = record.pose;
    accepted.poseValid = record.decision.poseValid;
    accepted.frameId = record.frameId;
    accepted.priorSource = metrics.priorSource;
    accepted.referenceSource = metrics.referenceSource;
    accepted.frame = record.frame;
    modeState_.commitAccepted(std::move(accepted), false);
    modeState_.recordAcceptedFrame();
    return motionPrior_.notifyFrameAccepted(record.frame, record.pose);
}

AcceptedFrameStateAdvanceResult
AcceptedFramePostCommitWorkflow::advanceAcceptedState(
    const AcceptedFrameStateAdvanceRequest& request)
{
    AcceptedFrameStateAdvanceResult result;

    if (request.currentFrameConfirmsPendingRecovery) {
        const auto confirmedPending = modeState_.confirmPendingRecovery();
        if (confirmedPending.has_value() &&
            confirmedPending->frame.has_value()) {
            const TrackingStatusCode status =
                request.reuseRetainedFrameForMotionPriorNotify
                    ? motionPrior_.notifyFrameAccepted(
                          confirmedPending->frame.value(),
                          confirmedPending->pose)
                    : motionPrior_.notifyFrameAccepted(
                          confirmedPending->frame->frame,
                          confirmedPending->pose);
            appendMotionPriorStatus(result, status);
        }
    }

    std::optional<RetainedSurfaceFrame> retainedCurrentFrame;
    if (request.retainedFrame != nullptr) {
        retainedCurrentFrame = *request.retainedFrame;
    } else {
        const auto retainStart = std::chrono::steady_clock::now();
        retainedCurrentFrame = retainSurfaceFrame(request.frame);
        result.retainSnapshotSeconds =
            std::chrono::duration<double>(std::chrono::steady_clock::now() -
                                          retainStart)
                .count();
        result.retainedSnapshotCreated = true;
    }

    if (request.currentFrameStartsPendingRecovery) {
        TrackingPendingRecoveryState pending;
        pending.pose = request.decision.pose;
        pending.poseValid = request.decision.poseValid;
        pending.frameId = request.frame.frameId();
        pending.priorSource = request.metrics.priorSource;
        pending.referenceSource = request.metrics.referenceSource;
        pending.frame = std::move(retainedCurrentFrame);
        modeState_.beginPendingRecovery(std::move(pending));
    } else {
        if (request.pendingRecoveryWasContiguous &&
            !request.currentFrameConfirmsPendingRecovery) {
            modeState_.abandonPendingRecovery();
        }

        TrackingAcceptedState accepted;
        accepted.pose = request.decision.pose;
        accepted.poseValid = true;
        accepted.frameId = request.frame.frameId();
        accepted.priorSource = request.metrics.priorSource;
        accepted.referenceSource = request.metrics.referenceSource;
        accepted.frame = std::move(retainedCurrentFrame);
        modeState_.commitAccepted(std::move(accepted),
                                  request.promoteReferenceAnchor);

        const TrackingStatusCode status =
            request.reuseRetainedFrameForMotionPriorNotify &&
                    modeState_.state().accepted.frame.has_value()
                ? motionPrior_.notifyFrameAccepted(
                      modeState_.state().accepted.frame.value(),
                      request.decision.pose)
                : motionPrior_.notifyFrameAccepted(request.frame,
                                                   request.decision.pose);
        appendMotionPriorStatus(result, status);
    }

    modeState_.recordAttemptResult(request.primaryCoarseArbiterBypassed);
    modeState_.recordAcceptedFrame();
    result.acceptedFrameRecorded = true;
    return result;
}

void AcceptedFramePostCommitWorkflow::appendMotionPriorStatus(
    AcceptedFrameStateAdvanceResult& result,
    TrackingStatusCode status) noexcept
{
    if (result.motionPriorStatusCount < result.motionPriorStatuses.size()) {
        result.motionPriorStatuses[result.motionPriorStatusCount] = status;
        ++result.motionPriorStatusCount;
    }
}

} // namespace aidite::slam::tracking_v3
