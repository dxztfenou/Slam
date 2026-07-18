#include "TrackingV3/Workflow/TrackingFramePublicationWorkflow.h"

#include <chrono>

namespace aidite::slam::tracking_v3 {
namespace {

TrackingMetricsModule moduleForStage(TrackingPipelineStage stage) noexcept
{
    switch (stage) {
    case TrackingPipelineStage::Preprocess:
    case TrackingPipelineStage::FrameQuality:
        return TrackingMetricsModule::FrameIngress;
    case TrackingPipelineStage::Reference:
        return TrackingMetricsModule::ReferenceProvider;
    case TrackingPipelineStage::CoarseAlign:
    case TrackingPipelineStage::MotionPrior:
    case TrackingPipelineStage::PoseInitializer:
        return TrackingMetricsModule::MotionPrior;
    case TrackingPipelineStage::FineAlign:
        return TrackingMetricsModule::FineAligner;
    case TrackingPipelineStage::PoseValidate:
        return TrackingMetricsModule::PoseValidator;
    case TrackingPipelineStage::ReLOC:
        return TrackingMetricsModule::ReLOCAdapter;
    case TrackingPipelineStage::StateCommit:
        return TrackingMetricsModule::StateCommitStage;
    case TrackingPipelineStage::MapUpdate:
        return TrackingMetricsModule::SurfaceMap;
    case TrackingPipelineStage::OptimizationScheduler:
        return TrackingMetricsModule::OptimizationScheduler;
    case TrackingPipelineStage::Metrics:
    case TrackingPipelineStage::ResultPublisher:
    case TrackingPipelineStage::Pipeline:
    default:
        return TrackingMetricsModule::TrackingSession;
    }
}

TrackingStageLogRecord makeStageLog(int frameId,
                                    const TrackingPipelineStageStatus& status,
                                    TrackingRiskReason reason)
{
    TrackingStageLogRecord record;
    record.module = moduleForStage(status.stage);
    record.event = TrackingMetricsEvent::StageDiagnostic;
    record.level = TrackingMetricsLogLevel::Debug;
    record.frameId = frameId;
    record.status = status.status;
    record.reason = reason;
    return record;
}

void appendStageStatus(TrackingPipelineResult& result,
                       TrackingPipelineStage stage,
                       TrackingStatusCode status,
                       TrackingStatusCode& firstFailure) noexcept
{
    result.stageStatuses.push_back({stage, status});
    if (isOk(firstFailure) && isFailure(status)) {
        firstFailure = status;
    }
}

TrackingFrameSummary makeFinalFrameSummary(
    const TrackingFinalFramePublicationInput& input)
{
    const TrackingDecision& decision = *input.decision;
    const TrackingMetrics& metrics = *input.metrics;
    const AlignmentResult& alignment = *input.alignment;
    const ReLOCResult& reloc = *input.reloc;
    const CoarseAlignmentResult& coarse = input.coarseResult->value;
    const PoseInitializerResult& initializer =
        input.initializerResult->value;
    const ReferenceResult& reference = input.referenceResult->value;
    const FrameQuality& frameQuality = *input.frameQuality;
    const TrackingPoseAttempt& finalAttempt = *input.finalAttempt;

    const TrackingStatusCode decisionStatus =
        decision.type == TrackingDecisionType::Accepted
            ? TrackingStatusCode::Ok
            : TrackingStatusCode::ComputeFailed;

    TrackingFrameSummary summary;
    summary.frameId = input.frameId;
    summary.status =
        isOk(input.pipelineStatus) ? decisionStatus : input.pipelineStatus;
    summary.priorSource = metrics.priorSource;
    summary.referenceSource = metrics.referenceSource;
    summary.residual = metrics.residual;
    summary.overlap = metrics.overlap;
    summary.correspondenceCount = metrics.correspondenceCount;
    summary.poseUpdateTranslationMm = alignment.poseUpdateTranslationMm;
    summary.poseUpdateRotationRad = alignment.poseUpdateRotationRad;
    summary.alignmentConfidence = alignment.confidence;
    summary.alignmentStable = alignment.stable;
    summary.alignmentLargeUpdateRecoveryUsed =
        alignment.largeUpdateRecoveryUsed;
    summary.legacyProjectiveUsed = alignment.legacyProjectiveUsed;
    summary.legacyIcpUsed = alignment.legacyIcpUsed;
    summary.legacyParticleReferenceUsed =
        alignment.legacyParticleReferenceUsed;
    summary.pclGicpUsed = alignment.pclGicpUsed;
    summary.pclGicpRecoveryUsed = alignment.pclGicpRecoveryUsed;
    summary.pclGicpDecision = static_cast<int>(alignment.pclGicpDecision);
    summary.legacyIcpRelocEligible = input.legacyIcpRelocEligible;
    summary.legacyIcpFailureCount = input.legacyIcpFailureCount;
    summary.legacyIcpRelocTriggered =
        input.sustainedLegacyIcpFailureReloc;
    summary.relocAttempted = input.relocAttempted;
    summary.relocAccepted = input.relocAccepted;
    summary.relocFailureStage = reloc.failureStage;
    summary.relocCandidateCount = reloc.candidateCount;
    summary.relocSelectedCandidateSource = reloc.selectedCandidateSource;
    summary.relocSelectedDelta = reloc.selectedDelta;
    summary.relocMapMeshVertexCount = reloc.mapMeshVertexCount;
    summary.relocMapMeshFaceCount = reloc.mapMeshFaceCount;
    summary.relocFrameMeshVertexCount = reloc.frameMeshVertexCount;
    summary.relocFrameMeshFaceCount = reloc.frameMeshFaceCount;
    summary.relocReferenceValidCount = reloc.referenceValidCount;
    summary.relocReferenceOverlap = reloc.referenceOverlap;
    summary.relocCoarseResidual = reloc.coarseResidual;
    summary.relocCoarseCorrespondenceCount =
        reloc.coarseCorrespondenceCount;
    summary.relocCoarsePoseValid = reloc.coarsePoseValid;
    summary.relocFineResidual = reloc.fineResidual;
    summary.relocFineOverlap = reloc.fineOverlap;
    summary.relocFineCorrespondenceCount = reloc.fineCorrespondenceCount;
    summary.relocFineCandidateValid = reloc.fineCandidateValid;
    summary.relocFineRetVal = reloc.fineRetVal;
    summary.coarseAttempted = coarse.attempted;
    summary.coarseUsed = initializer.coarseAlignmentUsed;
    summary.coarseSource = coarse.source;
    summary.coarseResidual = coarse.roughResidual;
    summary.coarseCorrespondenceCount = coarse.correspondenceCount;
    summary.coarseReferenceSource =
        initializer.coarseReferenceSource != ReferenceSource::None
            ? initializer.coarseReferenceSource
            : coarse.referenceSource;
    summary.coarseReferenceFrameId =
        initializer.coarseReferenceFrameId >= 0
            ? initializer.coarseReferenceFrameId
            : coarse.referenceFrameId;
    if (initializer.coarseAlignmentUsed) {
        summary.coarseInitialToRefinedMm =
            alignment.poseUpdateTranslationMm;
        summary.coarseInitialToRefinedRad =
            alignment.poseUpdateRotationRad;
    }
    summary.referenceValidCount = reference.quality.validCount;
    summary.referenceSourceValidCount = reference.quality.sourceValidCount;
    summary.referenceOverlap = reference.quality.overlap;
    summary.referenceSupportsLargeUpdateRecovery =
        reference.supportsLargeUpdateRecovery;
    summary.selectedFromGuideFrame = reference.selectedFromGuideFrame;
    const ReferenceProvenance& referenceProvenance = reference.provenance;
    summary.referenceRequestedSource = referenceProvenance.requestedSource;
    summary.referenceSelectionKind = referenceProvenance.selectionKind;
    summary.referenceProvenanceDiagnosticOnly =
        referenceProvenance.diagnosticOnly;
    summary.referenceProvenanceRiskRejected =
        referenceProvenance.riskRejected;
    summary.referenceProvenanceQualityRejected =
        referenceProvenance.qualityRejected;
    summary.referenceProvenanceContributingFrames =
        referenceProvenance.contributingFrameCount;
    summary.referenceProvenanceGroundedFrames =
        referenceProvenance.groundedFrameCount;
    summary.referenceProvenanceProvisionalFrames =
        referenceProvenance.provisionalFrameCount;
    summary.referenceProvenancePointCount = referenceProvenance.pointCount;
    summary.decisionReason = decision.reason;
    summary.preRelocDecisionType = input.preRelocDecision.type;
    summary.preRelocDecisionReason = input.preRelocDecision.reason;
    summary.frameQualityStatus = frameQuality.status;
    summary.frameQualityReason = frameQuality.reason;
    summary.frameValidPointCount = frameQuality.validPointCount;
    summary.frameTotalPointCount = frameQuality.totalPointCount;
    summary.frameValidRatio = frameQuality.validRatio;
    summary.lastAcceptedPoseValid = input.contextLastAcceptedPoseValid;
    summary.lastAcceptedFrameId = input.contextLastAcceptedFrameId;
    summary.acceptedFrameOrdinalBeforeFrame =
        input.acceptedFrameOrdinalBeforeFrame;
    summary.lastAcceptedPriorSource = input.contextLastAcceptedPriorSource;
    summary.lastAcceptedReferenceSource =
        input.contextLastAcceptedReferenceSource;
    summary.acceptedCommitOrdinal = input.acceptedCommitOrdinal;
    summary.acceptedTrackingMapProjectionOrdinal =
        input.acceptedTrackingMapProjectionOrdinal;
    summary.acceptedMotionHistoryProjectionOrdinal =
        input.acceptedMotionHistoryProjectionOrdinal;
    summary.acceptedMapProjectionFrameId =
        input.acceptedMapProjectionFrameId;
    summary.acceptedMotionHistoryProjectionFrameId =
        input.acceptedMotionHistoryProjectionFrameId;
    summary.acceptedMotionHistorySize = input.acceptedMotionHistorySize;
    summary.acceptedMapProjectionStatus = input.acceptedMapProjectionStatus;
    summary.acceptedMotionHistoryProjectionStatus =
        input.acceptedMotionHistoryProjectionStatus;
    summary.acceptedMapProjectionUsesAcceptedHandle =
        input.acceptedMapProjectionUsesAcceptedHandle;
    summary.acceptedInputHandleMatchesRecord =
        input.acceptedInputHandleMatchesRecord;
    summary.acceptedRecordCommitted = input.acceptedRecordCommitted;
    summary.statePromotionDeferred = input.statePromotionDeferred;
    summary.finalAttemptKind = finalAttempt.attemptKind;
    summary.primaryCoarseArbiterBypassed =
        finalAttempt.primaryCoarseArbiterBypassed;
    summary.primaryCoarseArbiterComparablePriorSource =
        input.primaryCoarseArbiterComparablePriorSource;
    summary.primaryCoarseArbiterPriorStepMm =
        input.primaryCoarseArbiterPriorStepMm;
    summary.primaryCoarseArbiterPriorStepRad =
        input.primaryCoarseArbiterPriorStepRad;
    summary.primaryCoarseArbiterReferenceCoverage =
        input.primaryCoarseArbiterReferenceCoverage;
    summary.primaryCoarseArbiterReferenceLowObservable =
        input.primaryCoarseArbiterReferenceLowObservable;
    summary.nativePrimaryInitializerBypassed =
        finalAttempt.nativePrimaryInitializerBypassed;
    summary.nativePrimaryInitializerRejectedLargeUpdate =
        finalAttempt.nativePrimaryInitializerRejectedLargeUpdate;
    summary.primaryAttemptDecisionType = input.primaryAttemptDecision.type;
    summary.primaryAttemptDecisionReason = input.primaryAttemptDecision.reason;
    summary.tsdfRetryAttempted = input.retry.tsdfRetryAttempted;
    summary.tsdfRetryAccepted = input.retry.tsdfRetryAccepted;
    summary.tsdfRetryDecisionType = input.retry.tsdfRetryDecision.type;
    summary.tsdfRetryDecisionReason = input.retry.tsdfRetryDecision.reason;
    summary.particlePriorRetryAttempted =
        input.retry.particlePriorRetryAttempted;
    summary.particlePriorRetryStatus =
        input.retry.particlePriorRetryStatus;
    summary.particlePriorRetryLegacyCode =
        input.retry.particlePriorRetryLegacyCode;
    summary.particlePriorRetryFailureReason =
        input.retry.particlePriorRetryFailureReason;
    summary.particlePriorRetryPriorAvailable =
        input.retry.particlePriorRetryPriorAvailable;
    summary.particlePriorRetryReferenceAvailable =
        input.retry.particlePriorRetryReferenceAvailable;
    summary.particlePriorRetryAccepted =
        input.retry.particlePriorRetryAccepted;
    summary.particlePriorRetryPriorSource =
        input.retry.particlePriorRetryPriorSource;
    summary.particlePriorRetryReferenceSource =
        input.retry.particlePriorRetryReferenceSource;
    summary.particlePriorRetryDecisionType =
        input.retry.particlePriorRetryDecision.type;
    summary.particlePriorRetryDecisionReason =
        input.retry.particlePriorRetryDecision.reason;
    summary.particlePriorRetryResidual =
        input.retry.particlePriorRetryResidual;
    summary.particlePriorRetryOverlap =
        input.retry.particlePriorRetryOverlap;
    summary.particlePriorRetryCorrespondenceCount =
        input.retry.particlePriorRetryCorrespondenceCount;
    summary.event = decision.type == TrackingDecisionType::Accepted
        ? TrackingMetricsEvent::FrameAccepted
        : TrackingMetricsEvent::FrameRejected;
    return summary;
}

} // namespace

TrackingFramePublicationWorkflow::TrackingFramePublicationWorkflow(
    TrackingMetricsSink& metricsSink,
    ResultPublisher& resultPublisher)
    : metricsSink_(metricsSink)
    , resultPublisher_(resultPublisher)
{
}

TrackingFramePublicationResult
TrackingFramePublicationWorkflow::publishFrameOutcome(
    const TrackingFrameSummary& summary,
    const TrackingPublishRecord& publishRecord)
{
    TrackingFramePublicationResult result;

    const auto metricsStart = std::chrono::steady_clock::now();
    result.metricsStatus = metricsSink_.publishFrameSummary(summary);
    result.metricsSeconds =
        std::chrono::duration<double>(std::chrono::steady_clock::now() -
                                      metricsStart)
            .count();

    const auto publishStart = std::chrono::steady_clock::now();
    result.publishStatus = resultPublisher_.publish(publishRecord);
    result.publishSeconds =
        std::chrono::duration<double>(std::chrono::steady_clock::now() -
                                      publishStart)
            .count();

    return result;
}

TrackingFramePublicationResult
TrackingFramePublicationWorkflow::publishFinalFrameOutcome(
    const TrackingFinalFramePublicationInput& input,
    TrackingPipelineResult& pipelineResult,
    TrackingStatusCode& firstFailure)
{
    const TrackingFrameSummary summary = makeFinalFrameSummary(input);

    TrackingPublishRecord publishRecord;
    publishRecord.frameId = input.frameId;
    publishRecord.status = summary.status;
    publishRecord.decision = *input.decision;
    publishRecord.committed = input.committed;

    TrackingFramePublicationResult result =
        publishFrameOutcome(summary, publishRecord);

    appendStageStatus(pipelineResult,
                      TrackingPipelineStage::Metrics,
                      result.metricsStatus,
                      firstFailure);
    appendStageStatus(pipelineResult,
                      TrackingPipelineStage::ResultPublisher,
                      result.publishStatus,
                      firstFailure);
    result.stageLogSeconds = publishStageStatuses(input.frameId,
                                                  pipelineResult.stageStatuses,
                                                  input.decision->reason);
    return result;
}

double TrackingFramePublicationWorkflow::publishStageLogs(
    const std::vector<TrackingStageLogRecord>& records)
{
    const auto start = std::chrono::steady_clock::now();
    for (const TrackingStageLogRecord& record : records) {
        (void)metricsSink_.publishStageLog(record);
    }
    return std::chrono::duration<double>(std::chrono::steady_clock::now() -
                                         start)
        .count();
}

double TrackingFramePublicationWorkflow::publishStageStatuses(
    int frameId,
    const std::vector<TrackingPipelineStageStatus>& statuses,
    TrackingRiskReason reason)
{
    std::vector<TrackingStageLogRecord> records;
    records.reserve(statuses.size());
    for (const auto& status : statuses) {
        records.push_back(makeStageLog(frameId, status, reason));
    }
    return publishStageLogs(records);
}

} // namespace aidite::slam::tracking_v3
