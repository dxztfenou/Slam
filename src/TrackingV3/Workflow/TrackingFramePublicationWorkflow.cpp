#include "TrackingV3/Workflow/TrackingFramePublicationWorkflow.h"

#include "TrackingV3/Workflow/RecoveryAttemptWorkflow.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <iomanip>
#include <limits>
#include <sstream>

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

double alignmentCandidateFitScore(const AlignmentResult& candidate) noexcept
{
    if (isFailure(candidate.status) || !candidate.poseValid ||
        candidate.correspondenceCount <= 0 || candidate.overlap <= 0.0) {
        return std::numeric_limits<double>::infinity();
    }
    const double residual = std::max(candidate.residual, 0.0);
    const double correspondenceCount = static_cast<double>(
        std::max(candidate.correspondenceCount, 1));
    const double overlap = std::max(candidate.overlap, 1.0e-3);
    return residual / (std::sqrt(correspondenceCount) * overlap);
}

std::string formatAlignmentCandidateSummary(
    const std::vector<AlignmentResult>& candidates,
    const AlignmentResult& selected)
{
    std::ostringstream oss;
    oss << std::fixed << std::setprecision(6);
    for (std::size_t i = 0; i < candidates.size(); ++i) {
        const AlignmentResult& candidate = candidates[i];
        if (i != 0U) {
            oss << ';';
        }
        const double fit = alignmentCandidateFitScore(candidate);
        const bool selectedCandidate =
            candidate.selectedCandidate ||
            (candidate.candidateSource != AlignmentCandidateSource::None &&
             candidate.candidateSource == selected.candidateSource);
        oss << static_cast<int>(candidate.candidateSource) << ':'
            << static_cast<int>(candidate.status) << ':'
            << (candidate.poseValid ? 1 : 0) << ':'
            << candidate.residual << ':' << candidate.overlap << ':'
            << candidate.correspondenceCount << ':'
            << candidate.poseUpdateTranslationMm << ':'
            << candidate.poseUpdateRotationRad << ':';
        if (std::isfinite(fit)) {
            oss << fit;
        } else {
            oss << "inf";
        }
        oss << ':' << (selectedCandidate ? 1 : 0);
    }
    return oss.str();
}

TrackingFrameSummary makeFinalFrameSummary(
    const TrackingFinalFramePublicationInput& input)
{
    const TrackingDecision& decision = *input.decision;
    const TrackingMetrics& metrics = *input.metrics;
    const ReLOCResult& reloc = *input.reloc;
    const TrackingPostSelectedAttemptPublicationTrace& postSelected =
        *input.postSelectedAttempt;
    const AlignmentResult& alignment = postSelected.alignment;
    const CoarseAlignmentResult& coarse = postSelected.coarseResult.value;
    const PoseInitializerResult& initializer =
        postSelected.initializerResult.value;
    const ReferenceResult& reference = postSelected.referenceResult.value;
    const FrameQuality& frameQuality = postSelected.frameQuality;
    const TrackingPoseAttempt& finalAttempt = postSelected.finalAttempt;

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
    summary.relocFrameMeshBuildMode = reloc.frameMeshBuildMode;
    summary.relocFrameMeshFallbackUsed = reloc.frameMeshFallbackUsed;
    summary.relocFrameMeshDiagnostics = reloc.frameMeshDiagnostics;
    summary.relocReferenceValidCount = reloc.referenceValidCount;
    summary.relocReferenceOverlap = reloc.referenceOverlap;
    summary.relocCoarseResidual = reloc.coarseResidual;
    summary.relocCoarseCorrespondenceCount =
        reloc.coarseCorrespondenceCount;
    summary.relocCoarseCorrespondenceIsSupportProxy =
        reloc.coarseCorrespondenceIsSupportProxy;
    summary.relocCoarsePoseValid = reloc.coarsePoseValid;
    summary.relocFineResidual = reloc.fineResidual;
    summary.relocFineOverlap = reloc.fineOverlap;
    summary.relocFineCorrespondenceCount = reloc.fineCorrespondenceCount;
    summary.relocFineInitialCorrespondenceCount =
        reloc.fineInitialCorrespondenceCount;
    summary.relocFineFinalCorrespondenceCount =
        reloc.fineFinalCorrespondenceCount;
    summary.relocFineCandidateValid = reloc.fineCandidateValid;
    summary.relocFineRetVal = reloc.fineRetVal;
    summary.relocFineCoreRetVal = reloc.fineCoreRetVal;
    summary.relocFinePostCheckRetVal = reloc.finePostCheckRetVal;
    summary.relocFineExitCause = reloc.fineExitCause;
    summary.relocRawFeature = reloc.rawFeature;
    summary.relocRefinementInput = reloc.refinementInput;
    summary.relocFeaturePoseFine = reloc.featurePoseFine;
    summary.relocPoseChain = reloc.poseChain;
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
    summary.coarseNativeReferenceUsed = coarse.nativeReferenceUsed;
    summary.coarseFixedValidCount = coarse.fixedValidCount;
    summary.coarseMovingValidCount = coarse.movingValidCount;
    summary.coarsePredictedSearchCenterUsed =
        coarse.predictedSearchCenterUsed;
    summary.coarsePredictedSearchCenterSource =
        coarse.predictedSearchCenterSource;
    summary.coarsePredictedSearchCenterStepMm =
        coarse.predictedSearchCenterStepMm;
    summary.coarsePredictedSearchCenterStepRad =
        coarse.predictedSearchCenterStepRad;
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
    summary.lostRecoveryEpisodeAnchorFrameId =
        input.lostRecoveryEpisodeAnchorFrameId;
    summary.contextAcceptedRecoveryEpisodeId =
        input.contextAcceptedRecoveryEpisodeId;
    summary.contextAcceptedPoseFingerprint =
        input.contextAcceptedPoseFingerprint;
    summary.contextAcceptedSequenceFingerprint =
        input.contextAcceptedSequenceFingerprint;
    summary.acceptedRecoveryEpisodeId = input.acceptedRecoveryEpisodeId;
    summary.acceptedPoseFingerprint = input.acceptedPoseFingerprint;
    summary.acceptedSequenceFingerprint = input.acceptedSequenceFingerprint;
    summary.acceptedTrackingMapIntegrated =
        input.acceptedTrackingMapIntegrated;
    summary.statePromotionDeferred = postSelected.primaryAttempt.statePromotionDeferred;
    summary.pendingRecoveryActiveAtFrameStart =
        input.pendingRecovery.activeAtFrameStart;
    summary.pendingRecoveryWasContiguous = input.pendingRecovery.wasContiguous;
    summary.pendingRecoveryFrameId = input.pendingRecovery.frameId;
    summary.currentFrameStartsPendingRecovery =
        input.pendingRecovery.startsCurrentFrame;
    summary.currentFrameConfirmsPendingRecovery =
        input.pendingRecovery.confirmsCurrentFrame;
    summary.finalAttemptKind = finalAttempt.attemptKind;
    summary.primaryCoarseArbiterBypassed =
        finalAttempt.primaryCoarseArbiterBypassed;
    summary.primaryCoarseArbiterComparablePriorSource =
        postSelected.primaryAttempt.primaryCoarseArbiterComparablePriorSource;
    summary.primaryCoarseArbiterPriorStepMm =
        postSelected.primaryAttempt.primaryCoarseArbiterPriorStepMm;
    summary.primaryCoarseArbiterPriorStepRad =
        postSelected.primaryAttempt.primaryCoarseArbiterPriorStepRad;
    summary.primaryCoarseArbiterReferenceCoverage =
        postSelected.primaryAttempt.primaryCoarseArbiterReferenceCoverage;
    summary.primaryCoarseArbiterReferenceLowObservable =
        postSelected.primaryAttempt.primaryCoarseArbiterReferenceLowObservable;
    summary.nativePrimaryInitializerBypassed =
        finalAttempt.nativePrimaryInitializerBypassed;
    summary.nativePrimaryInitializerRejectedLargeUpdate =
        finalAttempt.nativePrimaryInitializerRejectedLargeUpdate;
    summary.primaryAttemptDecisionType = postSelected.primaryAttempt.primaryAttemptDecision.type;
    summary.primaryAttemptDecisionReason = postSelected.primaryAttempt.primaryAttemptDecision.reason;
    summary.recoveryInitialAttemptRecoverable =
        postSelected.retry.initialAttemptRecoverable;
    summary.recoveryWorkAvailable = postSelected.retry.recoveryWorkAvailable;
    summary.recoveryNoWorkReason = postSelected.retry.noWorkReason;
    summary.recoveryInitialNeedsAlternativeHypothesis =
        postSelected.retry.initialNeedsAlternativeHypothesis;
    summary.recoveryInitialLegacyIcpReferenceRescueAllowed =
        postSelected.retry.initialLegacyIcpReferenceRescueAllowed;
    summary.recoveryInitialTsdfRetryAllowed =
        postSelected.retry.initialTsdfRetryAllowed;
    summary.recoveryInitialNativeTsdfRetryRequired =
        postSelected.retry.initialNativeTsdfRetryRequired;
    summary.recoveryInitialParticlePriorRetryAllowed =
        postSelected.retry.initialParticlePriorRetryAllowed;
    summary.recoveryInitialSelectedDirectParticlePrior =
        postSelected.retry.initialSelectedDirectParticlePrior;
    summary.acceptedFrameReferenceRescueSustainedLost =
        postSelected.retry.acceptedFrameReferenceRescueSustainedLost;
    summary.acceptedFrameReferenceRescueAttemptNotAccepted =
        postSelected.retry.acceptedFrameReferenceRescueAttemptNotAccepted;
    summary.acceptedFrameReferenceRescueUsesTsdfRaycast =
        postSelected.retry.acceptedFrameReferenceRescueUsesTsdfRaycast;
    summary.acceptedFrameReferenceRescueLowLegacyFixedReference =
        postSelected.retry.acceptedFrameReferenceRescueLowLegacyFixedReference;
    summary.acceptedFrameReferenceRescueAcceptedPoseValid =
        postSelected.retry.acceptedFrameReferenceRescueAcceptedPoseValid;
    summary.acceptedFrameReferenceRescueAcceptedFrameAvailable =
        postSelected.retry.acceptedFrameReferenceRescueAcceptedFrameAvailable;
    summary.acceptedFrameReferenceRescueEligible =
        postSelected.retry.acceptedFrameReferenceRescueEligible;
    summary.tsdfRetryAttempted = postSelected.retry.tsdfRetryAttempted;
    summary.tsdfRetryAccepted = postSelected.retry.tsdfRetryAccepted;
    summary.tsdfRetryDecisionType = postSelected.retry.tsdfRetryDecision.type;
    summary.tsdfRetryDecisionReason = postSelected.retry.tsdfRetryDecision.reason;
    summary.particlePriorRetryAttempted =
        postSelected.retry.particlePriorRetryAttempted;
    summary.particlePriorRetryStatus =
        postSelected.retry.particlePriorRetryStatus;
    summary.particlePriorRetryLegacyCode =
        postSelected.retry.particlePriorRetryLegacyCode;
    summary.particlePriorRetryFailureReason =
        postSelected.retry.particlePriorRetryFailureReason;
    summary.particlePriorRetryPriorAvailable =
        postSelected.retry.particlePriorRetryPriorAvailable;
    summary.particlePriorRetryReferenceAvailable =
        postSelected.retry.particlePriorRetryReferenceAvailable;
    summary.particlePriorRetryAccepted =
        postSelected.retry.particlePriorRetryAccepted;
    summary.particlePriorRetryPriorSource =
        postSelected.retry.particlePriorRetryPriorSource;
    summary.particlePriorRetryReferenceSource =
        postSelected.retry.particlePriorRetryReferenceSource;
    summary.particlePriorRetryDecisionType =
        postSelected.retry.particlePriorRetryDecision.type;
    summary.particlePriorRetryDecisionReason =
        postSelected.retry.particlePriorRetryDecision.reason;
    summary.particlePriorRetryResidual =
        postSelected.retry.particlePriorRetryResidual;
    summary.particlePriorRetryOverlap =
        postSelected.retry.particlePriorRetryOverlap;
    summary.particlePriorRetryCorrespondenceCount =
        postSelected.retry.particlePriorRetryCorrespondenceCount;
    summary.alignmentCandidateCount =
        static_cast<int>(finalAttempt.alignmentCandidates.size());
    summary.selectedAlignmentCandidateSource =
        static_cast<int>(alignment.candidateSource);
    summary.selectedAlignmentCandidateStatus = alignment.status;
    summary.selectedAlignmentCandidatePoseValid = alignment.poseValid;
    const double selectedFit = alignmentCandidateFitScore(alignment);
    summary.selectedAlignmentCandidateFitScore =
        std::isfinite(selectedFit) ? selectedFit : -1.0;
    summary.selectedAlignmentCandidateUpdateMm =
        alignment.poseUpdateTranslationMm;
    summary.selectedAlignmentCandidateUpdateRad =
        alignment.poseUpdateRotationRad;
    summary.selectedAlignmentCandidateStepFromLastAcceptedMm =
        alignment.competingCandidateStepFromLastAcceptedTranslationMm;
    summary.selectedAlignmentCandidateStepFromLastAcceptedRad =
        alignment.competingCandidateStepFromLastAcceptedRotationRad;
    summary.alignmentCandidateSummary =
        formatAlignmentCandidateSummary(finalAttempt.alignmentCandidates,
                                        alignment);
    summary.event = decision.type == TrackingDecisionType::Accepted
        ? TrackingMetricsEvent::FrameAccepted
        : TrackingMetricsEvent::FrameRejected;
    return summary;
}

TrackingFinalFramePublicationInput makeFinalFramePublicationInput(
    const TrackingFinalFramePublicationAssemblyInput& input)
{
    TrackingFinalFramePublicationInput output;
    output.frameId = input.frameId;
    output.pipelineStatus = input.pipelineStatus;
    output.decision = &input.decision;
    output.metrics = &input.metrics;
    output.reloc = &input.reloc;
    output.postSelectedAttempt = &input.postSelectedAttempt;

    output.preRelocDecision = input.relocTrace.preRelocDecision;
    output.legacyIcpRelocEligible =
        input.relocTrace.legacyIcpRelocEligible;
    output.legacyIcpFailureCount = input.relocTrace.legacyIcpFailureCount;
    output.sustainedLegacyIcpFailureReloc =
        input.relocTrace.sustainedLegacyIcpFailureReloc;
    output.relocAttempted = input.relocTrace.relocAttempted;
    output.relocAccepted = input.relocTrace.relocAccepted;

    output.contextLastAcceptedPoseValid =
        input.acceptedContext.lastAcceptedPoseValid;
    output.contextLastAcceptedFrameId =
        input.acceptedContext.lastAcceptedFrameId;
    output.acceptedFrameOrdinalBeforeFrame =
        input.acceptedContext.acceptedFrameOrdinalBeforeFrame;
    output.contextLastAcceptedPriorSource =
        input.acceptedContext.lastAcceptedPriorSource;
    output.contextLastAcceptedReferenceSource =
        input.acceptedContext.lastAcceptedReferenceSource;
    output.lostRecoveryEpisodeAnchorFrameId =
        input.acceptedContext.lostRecoveryEpisodeAnchorFrameId;
    output.contextAcceptedRecoveryEpisodeId =
        input.acceptedContext.acceptedRecoveryEpisodeId;
    output.contextAcceptedPoseFingerprint =
        input.acceptedContext.acceptedPoseFingerprint;
    output.contextAcceptedSequenceFingerprint =
        input.acceptedContext.acceptedSequenceFingerprint;

    output.acceptedCommitOrdinal =
        input.acceptedCommit.acceptedCommitOrdinal;
    output.acceptedTrackingMapProjectionOrdinal =
        input.acceptedCommit.acceptedTrackingMapProjectionOrdinal;
    output.acceptedMotionHistoryProjectionOrdinal =
        input.acceptedCommit.acceptedMotionHistoryProjectionOrdinal;
    output.acceptedMapProjectionFrameId =
        input.acceptedCommit.acceptedMapProjectionFrameId;
    output.acceptedMotionHistoryProjectionFrameId =
        input.acceptedCommit.acceptedMotionHistoryProjectionFrameId;
    output.acceptedMotionHistorySize =
        input.acceptedCommit.acceptedMotionHistorySize;
    output.acceptedMapProjectionStatus =
        input.acceptedCommit.acceptedMapProjectionStatus;
    output.acceptedMotionHistoryProjectionStatus =
        input.acceptedCommit.acceptedMotionHistoryProjectionStatus;
    output.acceptedMapProjectionUsesAcceptedHandle =
        input.acceptedCommit.acceptedMapProjectionUsesAcceptedHandle;
    output.acceptedInputHandleMatchesRecord =
        input.acceptedCommit.acceptedInputHandleMatchesRecord;
    output.acceptedRecordCommitted =
        input.acceptedCommit.acceptedRecordCommitted;
    output.acceptedRecoveryEpisodeId =
        input.acceptedCommit.acceptedRecoveryEpisodeId;
    output.acceptedPoseFingerprint =
        input.acceptedCommit.acceptedPoseFingerprint;
    output.acceptedSequenceFingerprint =
        input.acceptedCommit.acceptedSequenceFingerprint;
    output.acceptedTrackingMapIntegrated =
        input.acceptedCommit.acceptedTrackingMapIntegrated;
    output.pendingRecovery = input.pendingRecovery;

    output.committed = input.committed;
    return output;
}

} // namespace

TrackingFramePublicationWorkflow::TrackingFramePublicationWorkflow(
    TrackingMetricsSink& metricsSink,
    ResultPublisher& resultPublisher)
    : metricsSink_(metricsSink)
    , resultPublisher_(resultPublisher)
{
}

TrackingFrameRetryPublicationTrace
TrackingFramePublicationWorkflow::makeRetryPublicationTrace(
    const RecoveryAttemptTelemetry& telemetry)
{
    TrackingFrameRetryPublicationTrace trace;
    trace.initialAttemptRecoverable =
        telemetry.initialAttemptRecoverable;
    trace.recoveryWorkAvailable = telemetry.recoveryWorkAvailable;
    trace.noWorkReason = static_cast<int>(telemetry.noWorkReason);
    trace.initialNeedsAlternativeHypothesis =
        telemetry.initialNeedsAlternativeHypothesis;
    trace.initialLegacyIcpReferenceRescueAllowed =
        telemetry.initialLegacyIcpReferenceRescueAllowed;
    trace.initialTsdfRetryAllowed = telemetry.initialTsdfRetryAllowed;
    trace.initialNativeTsdfRetryRequired =
        telemetry.initialNativeTsdfRetryRequired;
    trace.initialParticlePriorRetryAllowed =
        telemetry.initialParticlePriorRetryAllowed;
    trace.initialSelectedDirectParticlePrior =
        telemetry.initialSelectedDirectParticlePrior;
    trace.acceptedFrameReferenceRescueSustainedLost =
        telemetry.acceptedFrameReferenceRescueSustainedLost;
    trace.acceptedFrameReferenceRescueAttemptNotAccepted =
        telemetry.acceptedFrameReferenceRescueAttemptNotAccepted;
    trace.acceptedFrameReferenceRescueUsesTsdfRaycast =
        telemetry.acceptedFrameReferenceRescueUsesTsdfRaycast;
    trace.acceptedFrameReferenceRescueLowLegacyFixedReference =
        telemetry.acceptedFrameReferenceRescueLowLegacyFixedReference;
    trace.acceptedFrameReferenceRescueAcceptedPoseValid =
        telemetry.acceptedFrameReferenceRescueAcceptedPoseValid;
    trace.acceptedFrameReferenceRescueAcceptedFrameAvailable =
        telemetry.acceptedFrameReferenceRescueAcceptedFrameAvailable;
    trace.acceptedFrameReferenceRescueEligible =
        telemetry.acceptedFrameReferenceRescueEligible;
    trace.tsdfRetryAttempted = telemetry.tsdfRetryAttempted;
    trace.tsdfRetryAccepted = telemetry.tsdfRetryAccepted;
    trace.tsdfRetryDecision = telemetry.tsdfRetryDecision;
    trace.particlePriorRetryAttempted =
        telemetry.particlePriorRetryAttempted;
    trace.particlePriorRetryStatus = telemetry.particlePriorRetryStatus;
    trace.particlePriorRetryLegacyCode =
        telemetry.particlePriorRetryLegacyCode;
    trace.particlePriorRetryFailureReason =
        telemetry.particlePriorRetryFailureReason;
    trace.particlePriorRetryPriorAvailable =
        telemetry.particlePriorRetryPriorAvailable;
    trace.particlePriorRetryReferenceAvailable =
        telemetry.particlePriorRetryReferenceAvailable;
    trace.particlePriorRetryAccepted = telemetry.particlePriorRetryAccepted;
    trace.particlePriorRetryPriorSource =
        telemetry.particlePriorRetryPriorSource;
    trace.particlePriorRetryReferenceSource =
        telemetry.particlePriorRetryReferenceSource;
    trace.particlePriorRetryDecision =
        telemetry.particlePriorRetryDecision;
    trace.particlePriorRetryResidual = telemetry.particlePriorRetryResidual;
    trace.particlePriorRetryOverlap = telemetry.particlePriorRetryOverlap;
    trace.particlePriorRetryCorrespondenceCount =
        telemetry.particlePriorRetryCorrespondenceCount;
    return trace;
}

TrackingFinalFramePrimaryAttemptPublicationTrace
TrackingFramePublicationWorkflow::makePrimaryAttemptPublicationTrace(
    const TrackingPoseAttempt& attempt)
{
    TrackingFinalFramePrimaryAttemptPublicationTrace trace;
    trace.primaryCoarseArbiterComparablePriorSource =
        attempt.primaryCoarseArbiterComparablePriorSource;
    trace.primaryCoarseArbiterPriorStepMm =
        attempt.primaryCoarseArbiterPriorStepMm;
    trace.primaryCoarseArbiterPriorStepRad =
        attempt.primaryCoarseArbiterPriorStepRad;
    trace.primaryCoarseArbiterReferenceCoverage =
        attempt.primaryCoarseArbiterReferenceCoverage;
    trace.primaryCoarseArbiterReferenceLowObservable =
        attempt.primaryCoarseArbiterReferenceLowObservable;
    trace.primaryAttemptDecision = attempt.validationResult.value;
    return trace;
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
    publishRecord.committed =
        input.committed && !summary.statePromotionDeferred;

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

TrackingFramePublicationResult
TrackingFramePublicationWorkflow::publishFinalFrameOutcome(
    const TrackingFinalFramePublicationAssemblyInput& input,
    TrackingPipelineResult& pipelineResult,
    TrackingStatusCode& firstFailure)
{
    return publishFinalFrameOutcome(makeFinalFramePublicationInput(input),
                                    pipelineResult,
                                    firstFailure);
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
