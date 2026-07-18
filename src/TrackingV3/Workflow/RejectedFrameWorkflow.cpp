#include "TrackingV3/Workflow/RejectedFrameWorkflow.h"

namespace aidite::slam::tracking_v3 {
namespace {

bool isFailureStatus(TrackingStatusCode status) noexcept
{
    return status != TrackingStatusCode::Ok;
}

void appendStageStatus(TrackingPipelineResult& result,
                       TrackingPipelineStage stage,
                       TrackingStatusCode status,
                       TrackingStatusCode& firstFailure,
                       bool blocking = true)
{
    result.stageStatuses.push_back({stage, status});
    if (blocking && firstFailure == TrackingStatusCode::Ok &&
        isFailureStatus(status)) {
        firstFailure = status;
    }
}

} // namespace

RejectedFrameWorkflow::RejectedFrameWorkflow(
    TrackingModeStateMachine& modeState,
    TrackingFrameSchedulerWorkflow& schedulerWorkflow,
    TrackingFramePublicationWorkflow& publicationWorkflow)
    : modeState_(modeState)
    , schedulerWorkflow_(schedulerWorkflow)
    , publicationWorkflow_(publicationWorkflow)
{
}

RejectedFrameWorkflowResult RejectedFrameWorkflow::recordRejectedTransition(
    const RejectedFrameTransitionInput& input,
    TrackingPipelineResult& result,
    TrackingStatusCode& firstFailure)
{
    RejectedFrameWorkflowResult output;

    if (input.pendingRecoveryWasContiguous) {
        modeState_.abandonPendingRecovery();
    }
    modeState_.recordRejectedFrame();

    TrackingMetrics metrics;
    metrics.frameId = input.frameId;
    metrics.correspondenceCount = input.correspondenceCount;
    metrics.overlap = input.overlap;
    metrics.riskReason = input.reason;

    const TrackingFrameSchedulerResult schedulerResult =
        schedulerWorkflow_.notifyFrameRejected(input.frameId,
                                               input.reason,
                                               metrics);
    output.schedulerStatus = schedulerResult.status;
    output.schedulerSeconds = schedulerResult.seconds;
    appendStageStatus(result,
                      TrackingPipelineStage::OptimizationScheduler,
                      schedulerResult.status,
                      firstFailure);
    return output;
}

RejectedFrameWorkflowResult RejectedFrameWorkflow::publishRejectedFrame(
    const RejectedFrameWorkflowInput& input,
    TrackingPipelineResult& result,
    TrackingStatusCode& firstFailure)
{
    RejectedFrameWorkflowResult output;

    result.decision.frameId = input.frameId;
    result.decision.type = TrackingDecisionType::RejectedRecoverable;
    result.decision.reason = input.reason;
    result.decision.poseValid = false;

    TrackingMetrics metrics;
    metrics.frameId = input.frameId;
    metrics.priorSource = MotionPriorSource::None;
    metrics.referenceSource = ReferenceSource::None;
    metrics.riskReason = result.decision.reason;

    const TrackingFrameSchedulerResult schedulerResult =
        schedulerWorkflow_.notifyFrameRejected(input.frameId,
                                               result.decision.reason,
                                               metrics);
    output.schedulerStatus = schedulerResult.status;
    output.schedulerSeconds = schedulerResult.seconds;
    appendStageStatus(result,
                      TrackingPipelineStage::OptimizationScheduler,
                      schedulerResult.status,
                      firstFailure);

    TrackingFrameSummary summary;
    summary.frameId = input.frameId;
    summary.status = input.summaryStatus;
    summary.priorSource = metrics.priorSource;
    summary.referenceSource = metrics.referenceSource;
    summary.decisionReason = result.decision.reason;
    summary.preRelocDecisionType = result.decision.type;
    summary.preRelocDecisionReason = result.decision.reason;
    summary.frameQualityStatus = input.frameQuality.status;
    summary.frameQualityReason = input.frameQuality.reason;
    summary.frameValidPointCount = input.frameQuality.validPointCount;
    summary.frameTotalPointCount = input.frameQuality.totalPointCount;
    summary.frameValidRatio = input.frameQuality.validRatio;
    summary.lastAcceptedPoseValid = input.lastAcceptedPoseValid;
    summary.lastAcceptedFrameId = input.lastAcceptedFrameId;
    summary.acceptedFrameOrdinalBeforeFrame =
        input.acceptedFrameOrdinalBeforeFrame;
    summary.lastAcceptedPriorSource = input.lastAcceptedPriorSource;
    summary.lastAcceptedReferenceSource = input.lastAcceptedReferenceSource;
    summary.event = TrackingMetricsEvent::FrameRejected;

    TrackingPublishRecord publishRecord;
    publishRecord.frameId = input.frameId;
    publishRecord.status = summary.status;
    publishRecord.decision = result.decision;
    publishRecord.committed = false;
    const TrackingFramePublicationResult publicationResult =
        publicationWorkflow_.publishFrameOutcome(summary, publishRecord);
    output.metricsStatus = publicationResult.metricsStatus;
    output.publishStatus = publicationResult.publishStatus;
    output.metricsSeconds = publicationResult.metricsSeconds;
    output.publishSeconds = publicationResult.publishSeconds;
    appendStageStatus(result,
                      TrackingPipelineStage::Metrics,
                      publicationResult.metricsStatus,
                      firstFailure);
    appendStageStatus(result,
                      TrackingPipelineStage::ResultPublisher,
                      publicationResult.publishStatus,
                      firstFailure);

    output.stageLogSeconds =
        publicationWorkflow_.publishStageStatuses(input.frameId,
                                                  result.stageStatuses,
                                                  result.decision.reason);

    return output;
}

} // namespace aidite::slam::tracking_v3
