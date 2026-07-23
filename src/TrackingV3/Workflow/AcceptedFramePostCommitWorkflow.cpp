#include "TrackingV3/Workflow/AcceptedFramePostCommitWorkflow.h"

#include <chrono>
#include <cstddef>
#include <optional>
#include <utility>

namespace aidite::slam::tracking_v3 {
namespace {

bool hasCapturedFrameStorage(const SurfaceFrame& frame) noexcept
{
    return frame.handle() && frame.handle()->payloadOwner() &&
           !frame.handle()->storage().empty();
}

} // namespace

AcceptedFramePostCommitWorkflow::AcceptedFramePostCommitWorkflow(
    TrackingModeStateMachine& modeState,
    MotionPriorEstimator& motionPrior,
    TrackingMetricsSink& metricsSink,
    ResultPublisher& resultPublisher,
    TrackingFrameSchedulerWorkflow& schedulerWorkflow)
    : modeState_(modeState)
    , motionPrior_(motionPrior)
    , metricsSink_(metricsSink)
    , resultPublisher_(resultPublisher)
    , schedulerWorkflow_(schedulerWorkflow)
{
}

TrackingStatusCode AcceptedFramePostCommitWorkflow::continueReplayCommit(
    const AcceptedFrameRecord& record,
    const AcceptedFrameCommitReport& report,
    const TrackingDecision& decision,
    const TrackingMetrics& metrics)
{
    TrackingStatusCode status =
        schedulerWorkflow_.notifyFrameAccepted(record, decision, metrics).status;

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
    return motionPrior_.notifyFrameAccepted(record.frame, record.pose);
}

AcceptedFrameStateAdvanceResult
AcceptedFramePostCommitWorkflow::advanceAcceptedState(
    const AcceptedFrameStateAdvanceRequest& request)
{
    AcceptedFrameStateAdvanceResult result;

    const AcceptedFrameRecord* committedRecord = request.committedRecord;
    const SurfaceFrame* committedStateFrame = committedRecord != nullptr
        ? &committedRecord->frame
        : request.storedFrame;
    const SurfaceFrame& stateFrame = committedStateFrame != nullptr
        ? *committedStateFrame
        : request.frame;
    const Eigen::Matrix4f& statePose = committedRecord != nullptr
        ? committedRecord->pose
        : request.decision.pose;
    const TrackingDecision& stateDecision = committedRecord != nullptr
        ? committedRecord->decision
        : request.decision;
    const int stateFrameId = committedRecord != nullptr
        ? committedRecord->frameId
        : request.frame.frameId();

    if (request.currentFrameConfirmsPendingRecovery) {
        const auto confirmedPending = modeState_.confirmPendingRecovery();
        if (confirmedPending.has_value() &&
            confirmedPending->frame.has_value()) {
            const TrackingStatusCode status =
                motionPrior_.notifyFrameAccepted(
                    confirmedPending->frame.value(),
                    confirmedPending->pose);
            appendMotionPriorStatus(result, status);
        }
    }

    std::optional<SurfaceFrame> storedCurrentFrame;
    if (committedStateFrame != nullptr) {
        storedCurrentFrame = *committedStateFrame;
    } else {
        const auto retainStart = std::chrono::steady_clock::now();
        if (hasCapturedFrameStorage(request.frame)) {
            storedCurrentFrame = request.frame;
        }
        result.retainSnapshotSeconds =
            std::chrono::duration<double>(std::chrono::steady_clock::now() -
                                          retainStart)
                .count();
        result.retainedSnapshotCreated = true;
    }

    if (request.currentFrameStartsPendingRecovery) {
        TrackingPendingRecoveryState pending;
        pending.pose = statePose;
        pending.poseValid = stateDecision.poseValid;
        pending.frameId = stateFrameId;
        pending.priorSource = request.metrics.priorSource;
        pending.referenceSource = request.metrics.referenceSource;
        pending.frame = std::move(storedCurrentFrame);
        modeState_.beginPendingRecovery(std::move(pending));
    } else {
        if (request.pendingRecoveryWasContiguous &&
            !request.currentFrameConfirmsPendingRecovery) {
            modeState_.abandonPendingRecovery();
        }

        const SurfaceFrame motionPriorFrame =
            request.reuseRetainedFrameForMotionPriorNotify &&
                    storedCurrentFrame.has_value()
                ? storedCurrentFrame.value()
                : stateFrame;

        TrackingAcceptedState accepted;
        accepted.pose = statePose;
        accepted.poseValid = stateDecision.poseValid;
        accepted.frameId = stateFrameId;
        accepted.priorSource = request.metrics.priorSource;
        accepted.referenceSource = request.metrics.referenceSource;
        accepted.frame = std::move(storedCurrentFrame);
        modeState_.commitAccepted(std::move(accepted),
                                  request.promoteReferenceAnchor);

        const TrackingStatusCode status =
            motionPrior_.notifyFrameAccepted(motionPriorFrame, statePose);
        appendMotionPriorStatus(result, status);
    }

    modeState_.recordAttemptResult(request.primaryCoarseArbiterBypassed);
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
