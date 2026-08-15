#pragma once

#include "TrackingV3/Coarse/CoarseAlignmentTypes.h"
#include "TrackingV3/Quality/FrameQualityTypes.h"
#include "TrackingV3/Recovery/ReLOCTypes.h"
#include "TrackingV3/Reference/ReferenceTypes.h"
#include "TrackingV3/Source/FrameSourceDiagnostics.h"
#include "TrackingV3/TrackingStatusCode.h"
#include "TrackingV3/TrackingTypes.h"

#include <array>
#include <cstddef>
#include <cstdint>
#include <string>

namespace aidite::slam::tracking_v3 {

enum class TrackingMetricsLogLevel : uint8_t {
    Info,
    Warn,
    Error,
    Debug,
    Trace,
};

enum class TrackingMetricsEvent : uint8_t {
    SessionStarted,
    SessionStopped,
    FrameAccepted,
    FrameRejected,
    ReLOCResult,
    OptimizationSchedulerEvent,
    BackendSelected,
    StageDiagnostic,
    FrameSourceSummary,
};

enum class TrackingMetricsModule : uint8_t {
    Unknown,
    FrameIngress,
    ReferenceProvider,
    MotionPrior,
    FineAligner,
    PoseValidator,
    ReLOCAdapter,
    StateCommitStage,
    SurfaceMap,
    OptimizationScheduler,
    ComputeBackend,
    TrackingSession,
};

struct TrackingFrameSummary {
    TrackingMetricsLogLevel logLevel = TrackingMetricsLogLevel::Info;
    TrackingMetricsEvent event = TrackingMetricsEvent::FrameAccepted;
    int frameId = -1;
    TrackingStatusCode status = TrackingStatusCode::Ok;
    MotionPriorSource priorSource = MotionPriorSource::None;
    ReferenceSource referenceSource = ReferenceSource::None;
    double residual = 0.0;
    double overlap = 0.0;
    int correspondenceCount = 0;
    double poseUpdateTranslationMm = 0.0;
    double poseUpdateRotationRad = 0.0;
    double alignmentConfidence = 0.0;
    bool alignmentStable = false;
    bool alignmentLargeUpdateRecoveryUsed = false;
    bool legacyProjectiveUsed = false;
    bool legacyIcpUsed = false;
    bool legacyParticleReferenceUsed = false;
    bool pclGicpUsed = false;
    bool pclGicpRecoveryUsed = false;
    int pclGicpDecision = 0;
    bool legacyIcpRelocEligible = false;
    int legacyIcpFailureCount = 0;
    bool legacyIcpRelocTriggered = false;
    bool relocAttempted = false;
    bool relocAccepted = false;
    ReLOCFailureStage relocFailureStage = ReLOCFailureStage::None;
    int relocCandidateCount = 0;
    ReLOCCandidateSource relocSelectedCandidateSource =
        ReLOCCandidateSource::None;
    double relocSelectedDelta = 0.0;
    int relocMapMeshVertexCount = 0;
    int relocMapMeshFaceCount = 0;
    int relocFrameMeshVertexCount = 0;
    int relocFrameMeshFaceCount = 0;
    int relocFrameMeshBuildMode = 0;
    int relocFrameMeshFallbackUsed = 0;
    ReLOCFrameMeshDiagnostics relocFrameMeshDiagnostics{};
    int relocReferenceValidCount = 0;
    double relocReferenceOverlap = 0.0;
    double relocCoarseResidual = 0.0;
    int relocCoarseCorrespondenceCount = 0;
    bool relocCoarseCorrespondenceIsSupportProxy = false;
    bool relocCoarsePoseValid = false;
    double relocFineResidual = 0.0;
    double relocFineOverlap = 0.0;
    int relocFineCorrespondenceCount = 0;
    int relocFineInitialCorrespondenceCount = -1;
    int relocFineFinalCorrespondenceCount = 0;
    bool relocFineCandidateValid = false;
    int relocFineRetVal = 0;
    int relocFineCoreRetVal = -1;
    int relocFinePostCheckRetVal = -1;
    ReLOCFineIcpExitCause relocFineExitCause =
        ReLOCFineIcpExitCause::NotRun;
    ReLOCRawFeatureDiagnostics relocRawFeature{};
    ReLOCRefinementInputDiagnostics relocRefinementInput{};
    ReLOCFineHypothesisDiagnostics relocFeaturePoseFine{};
    ReLOCPoseChainDiagnostics relocPoseChain{};
    bool coarseAttempted = false;
    bool coarseUsed = false;
    CoarseAlignmentSource coarseSource = CoarseAlignmentSource::None;
    double coarseResidual = 0.0;
    int coarseCorrespondenceCount = 0;
    ReferenceSource coarseReferenceSource = ReferenceSource::None;
    int coarseReferenceFrameId = -1;
    bool coarseNativeReferenceUsed = false;
    int coarseFixedValidCount = 0;
    int coarseMovingValidCount = 0;
    bool coarsePredictedSearchCenterUsed = false;
    MotionPriorSource coarsePredictedSearchCenterSource =
        MotionPriorSource::None;
    double coarsePredictedSearchCenterStepMm = 0.0;
    double coarsePredictedSearchCenterStepRad = 0.0;
    double coarseInitialToRefinedMm = 0.0;
    double coarseInitialToRefinedRad = 0.0;
    int referenceValidCount = 0;
    int referenceSourceValidCount = 0;
    double referenceOverlap = 0.0;
    bool referenceSupportsLargeUpdateRecovery = false;
    bool selectedFromGuideFrame = false;
    ReferenceSource referenceRequestedSource = ReferenceSource::None;
    ReferenceSelectionKind referenceSelectionKind =
        ReferenceSelectionKind::Unknown;
    bool referenceProvenanceDiagnosticOnly = false;
    bool referenceProvenanceRiskRejected = false;
    bool referenceProvenanceQualityRejected = false;
    int referenceProvenanceContributingFrames = 0;
    int referenceProvenanceGroundedFrames = 0;
    int referenceProvenanceProvisionalFrames = 0;
    std::size_t referenceProvenancePointCount = 0;
    TrackingRiskReason decisionReason = TrackingRiskReason::None;
    TrackingDecisionType preRelocDecisionType = TrackingDecisionType::Dropped;
    TrackingRiskReason preRelocDecisionReason = TrackingRiskReason::None;
    TrackingStatusCode frameQualityStatus = TrackingStatusCode::NotImplemented;
    FrameQualityReason frameQualityReason = FrameQualityReason::NotEvaluated;
    std::size_t frameValidPointCount = 0;
    std::size_t frameTotalPointCount = 0;
    double frameValidRatio = 0.0;
    bool lastAcceptedPoseValid = false;
    int lastAcceptedFrameId = -1;
    int acceptedFrameOrdinalBeforeFrame = 0;
    uint64_t acceptedCommitOrdinal = 0;
    uint64_t acceptedTrackingMapProjectionOrdinal = 0;
    uint64_t acceptedMotionHistoryProjectionOrdinal = 0;
    int acceptedMapProjectionFrameId = -1;
    int acceptedMotionHistoryProjectionFrameId = -1;
    std::size_t acceptedMotionHistorySize = 0;
    TrackingStatusCode acceptedMapProjectionStatus =
        TrackingStatusCode::NotImplemented;
    TrackingStatusCode acceptedMotionHistoryProjectionStatus =
        TrackingStatusCode::NotImplemented;
    bool acceptedMapProjectionUsesAcceptedHandle = false;
    bool acceptedInputHandleMatchesRecord = false;
    bool acceptedRecordCommitted = false;
    int lostRecoveryEpisodeAnchorFrameId = -1;
    uint64_t contextAcceptedRecoveryEpisodeId = 0;
    uint64_t contextAcceptedPoseFingerprint = 0;
    uint64_t contextAcceptedSequenceFingerprint = 0;
    uint64_t acceptedRecoveryEpisodeId = 0;
    uint64_t acceptedPoseFingerprint = 0;
    uint64_t acceptedSequenceFingerprint = 0;
    bool acceptedTrackingMapIntegrated = false;
    MotionPriorSource lastAcceptedPriorSource = MotionPriorSource::None;
    ReferenceSource lastAcceptedReferenceSource = ReferenceSource::None;
    bool statePromotionDeferred = false;
    bool pendingRecoveryActiveAtFrameStart = false;
    bool pendingRecoveryWasContiguous = false;
    int pendingRecoveryFrameId = -1;
    bool currentFrameStartsPendingRecovery = false;
    bool currentFrameConfirmsPendingRecovery = false;
    int finalAttemptKind = 0;
    bool primaryCoarseArbiterBypassed = false;
    MotionPriorSource primaryCoarseArbiterComparablePriorSource =
        MotionPriorSource::None;
    double primaryCoarseArbiterPriorStepMm = 0.0;
    double primaryCoarseArbiterPriorStepRad = 0.0;
    double primaryCoarseArbiterReferenceCoverage = 0.0;
    bool primaryCoarseArbiterReferenceLowObservable = false;
    bool nativePrimaryInitializerBypassed = false;
    bool nativePrimaryInitializerRejectedLargeUpdate = false;
    TrackingDecisionType primaryAttemptDecisionType = TrackingDecisionType::Dropped;
    TrackingRiskReason primaryAttemptDecisionReason = TrackingRiskReason::None;
    bool recoveryInitialAttemptRecoverable = false;
    bool recoveryWorkAvailable = false;
    int recoveryNoWorkReason = 0;
    bool recoveryInitialNeedsAlternativeHypothesis = false;
    bool recoveryInitialLegacyIcpReferenceRescueAllowed = false;
    bool recoveryInitialTsdfRetryAllowed = false;
    bool recoveryInitialNativeTsdfRetryRequired = false;
    bool recoveryInitialParticlePriorRetryAllowed = false;
    bool recoveryInitialSelectedDirectParticlePrior = false;
    bool acceptedFrameReferenceRescueSustainedLost = false;
    bool acceptedFrameReferenceRescueAttemptNotAccepted = false;
    bool acceptedFrameReferenceRescueUsesTsdfRaycast = false;
    bool acceptedFrameReferenceRescueLowLegacyFixedReference = false;
    bool acceptedFrameReferenceRescueAcceptedPoseValid = false;
    bool acceptedFrameReferenceRescueAcceptedFrameAvailable = false;
    bool acceptedFrameReferenceRescueEligible = false;
    bool tsdfRetryAttempted = false;
    bool tsdfRetryAccepted = false;
    TrackingDecisionType tsdfRetryDecisionType = TrackingDecisionType::Dropped;
    TrackingRiskReason tsdfRetryDecisionReason = TrackingRiskReason::None;
    bool particlePriorRetryAttempted = false;
    TrackingStatusCode particlePriorRetryStatus = TrackingStatusCode::NotImplemented;
    int particlePriorRetryLegacyCode = 0;
    std::string particlePriorRetryFailureReason;
    bool particlePriorRetryPriorAvailable = false;
    bool particlePriorRetryReferenceAvailable = false;
    bool particlePriorRetryAccepted = false;
    MotionPriorSource particlePriorRetryPriorSource = MotionPriorSource::None;
    ReferenceSource particlePriorRetryReferenceSource = ReferenceSource::None;
    TrackingDecisionType particlePriorRetryDecisionType = TrackingDecisionType::Dropped;
    TrackingRiskReason particlePriorRetryDecisionReason = TrackingRiskReason::None;
    double particlePriorRetryResidual = 0.0;
    double particlePriorRetryOverlap = 0.0;
    int particlePriorRetryCorrespondenceCount = 0;
    int alignmentCandidateCount = 0;
    int selectedAlignmentCandidateSource = 0;
    TrackingStatusCode selectedAlignmentCandidateStatus =
        TrackingStatusCode::NotImplemented;
    bool selectedAlignmentCandidatePoseValid = false;
    double selectedAlignmentCandidateFitScore = -1.0;
    double selectedAlignmentCandidateUpdateMm = 0.0;
    double selectedAlignmentCandidateUpdateRad = 0.0;
    double selectedAlignmentCandidateStepFromLastAcceptedMm = 0.0;
    double selectedAlignmentCandidateStepFromLastAcceptedRad = 0.0;
    std::string alignmentCandidateSummary;
};

struct TrackingFrameDecisionSummary {
    TrackingMetricsLogLevel logLevel = TrackingMetricsLogLevel::Info;
    TrackingMetricsEvent event = TrackingMetricsEvent::FrameAccepted;
    int frameId = -1;
    TrackingStatusCode status = TrackingStatusCode::Ok;
    MotionPriorSource priorSource = MotionPriorSource::None;
    ReferenceSource referenceSource = ReferenceSource::None;
    double residual = 0.0;
    double overlap = 0.0;
    int correspondenceCount = 0;
    TrackingRiskReason decisionReason = TrackingRiskReason::None;
};

inline TrackingFrameDecisionSummary frameDecisionSummary(
    const TrackingFrameSummary& summary) noexcept
{
    TrackingFrameDecisionSummary stableSummary;
    stableSummary.logLevel = summary.logLevel;
    stableSummary.event = summary.event;
    stableSummary.frameId = summary.frameId;
    stableSummary.status = summary.status;
    stableSummary.priorSource = summary.priorSource;
    stableSummary.referenceSource = summary.referenceSource;
    stableSummary.residual = summary.residual;
    stableSummary.overlap = summary.overlap;
    stableSummary.correspondenceCount = summary.correspondenceCount;
    stableSummary.decisionReason = summary.decisionReason;
    return stableSummary;
}

struct TrackingFrameAlignmentTrace {
    double poseUpdateTranslationMm = 0.0;
    double poseUpdateRotationRad = 0.0;
    double alignmentConfidence = 0.0;
    bool alignmentStable = false;
    bool alignmentLargeUpdateRecoveryUsed = false;
    bool legacyProjectiveUsed = false;
    bool legacyIcpUsed = false;
    bool legacyParticleReferenceUsed = false;
    bool pclGicpUsed = false;
    bool pclGicpRecoveryUsed = false;
    int pclGicpDecision = 0;
};

struct TrackingFrameReferenceTrace {
    int referenceValidCount = 0;
    double referenceOverlap = 0.0;
    bool referenceSupportsLargeUpdateRecovery = false;
    bool selectedFromGuideFrame = false;
};

struct TrackingFrameRecoveryTrace {
    TrackingDecisionType preRelocDecisionType = TrackingDecisionType::Dropped;
    TrackingRiskReason preRelocDecisionReason = TrackingRiskReason::None;
    bool legacyIcpRelocEligible = false;
    int legacyIcpFailureCount = 0;
    bool legacyIcpRelocTriggered = false;
    bool relocAttempted = false;
    bool relocAccepted = false;
    int lostRecoveryEpisodeAnchorFrameId = -1;
    uint64_t contextAcceptedRecoveryEpisodeId = 0;
    uint64_t contextAcceptedPoseFingerprint = 0;
    uint64_t contextAcceptedSequenceFingerprint = 0;
    uint64_t acceptedRecoveryEpisodeId = 0;
    uint64_t acceptedPoseFingerprint = 0;
    uint64_t acceptedSequenceFingerprint = 0;
    uint64_t acceptedCommitOrdinal = 0;
    uint64_t acceptedTrackingMapProjectionOrdinal = 0;
    uint64_t acceptedMotionHistoryProjectionOrdinal = 0;
    bool acceptedTrackingMapIntegrated = false;
};

struct TrackingFrameCoarseTrace {
    bool coarseAttempted = false;
    bool coarseUsed = false;
    CoarseAlignmentSource coarseSource = CoarseAlignmentSource::None;
    double coarseResidual = 0.0;
    int coarseCorrespondenceCount = 0;
    ReferenceSource coarseReferenceSource = ReferenceSource::None;
    int coarseReferenceFrameId = -1;
    double coarseInitialToRefinedMm = 0.0;
    double coarseInitialToRefinedRad = 0.0;
};

struct TrackingFrameQualityTrace {
    std::size_t frameValidPointCount = 0;
    double frameValidRatio = 0.0;
    int lastAcceptedFrameId = -1;
};

struct TrackingFrameDiagnosticTrace {
    TrackingFrameAlignmentTrace alignment;
    TrackingFrameReferenceTrace reference;
    TrackingFrameRecoveryTrace recovery;
    TrackingFrameCoarseTrace coarse;
    TrackingFrameQualityTrace quality;
};

inline TrackingFrameDiagnosticTrace frameDiagnosticTrace(
    const TrackingFrameSummary& summary) noexcept
{
    TrackingFrameDiagnosticTrace trace;
    trace.alignment.poseUpdateTranslationMm = summary.poseUpdateTranslationMm;
    trace.alignment.poseUpdateRotationRad = summary.poseUpdateRotationRad;
    trace.alignment.alignmentConfidence = summary.alignmentConfidence;
    trace.alignment.alignmentStable = summary.alignmentStable;
    trace.alignment.alignmentLargeUpdateRecoveryUsed =
        summary.alignmentLargeUpdateRecoveryUsed;
    trace.alignment.legacyProjectiveUsed = summary.legacyProjectiveUsed;
    trace.alignment.legacyIcpUsed = summary.legacyIcpUsed;
    trace.alignment.legacyParticleReferenceUsed =
        summary.legacyParticleReferenceUsed;
    trace.alignment.pclGicpUsed = summary.pclGicpUsed;
    trace.alignment.pclGicpRecoveryUsed = summary.pclGicpRecoveryUsed;
    trace.alignment.pclGicpDecision = summary.pclGicpDecision;

    trace.reference.referenceValidCount = summary.referenceValidCount;
    trace.reference.referenceOverlap = summary.referenceOverlap;
    trace.reference.referenceSupportsLargeUpdateRecovery =
        summary.referenceSupportsLargeUpdateRecovery;
    trace.reference.selectedFromGuideFrame = summary.selectedFromGuideFrame;

    trace.recovery.preRelocDecisionType = summary.preRelocDecisionType;
    trace.recovery.preRelocDecisionReason = summary.preRelocDecisionReason;
    trace.recovery.legacyIcpRelocEligible = summary.legacyIcpRelocEligible;
    trace.recovery.legacyIcpFailureCount = summary.legacyIcpFailureCount;
    trace.recovery.legacyIcpRelocTriggered = summary.legacyIcpRelocTriggered;
    trace.recovery.relocAttempted = summary.relocAttempted;
    trace.recovery.relocAccepted = summary.relocAccepted;
    trace.recovery.lostRecoveryEpisodeAnchorFrameId =
        summary.lostRecoveryEpisodeAnchorFrameId;
    trace.recovery.contextAcceptedRecoveryEpisodeId =
        summary.contextAcceptedRecoveryEpisodeId;
    trace.recovery.contextAcceptedPoseFingerprint =
        summary.contextAcceptedPoseFingerprint;
    trace.recovery.contextAcceptedSequenceFingerprint =
        summary.contextAcceptedSequenceFingerprint;
    trace.recovery.acceptedRecoveryEpisodeId =
        summary.acceptedRecoveryEpisodeId;
    trace.recovery.acceptedPoseFingerprint =
        summary.acceptedPoseFingerprint;
    trace.recovery.acceptedSequenceFingerprint =
        summary.acceptedSequenceFingerprint;
    trace.recovery.acceptedCommitOrdinal = summary.acceptedCommitOrdinal;
    trace.recovery.acceptedTrackingMapProjectionOrdinal =
        summary.acceptedTrackingMapProjectionOrdinal;
    trace.recovery.acceptedMotionHistoryProjectionOrdinal =
        summary.acceptedMotionHistoryProjectionOrdinal;
    trace.recovery.acceptedTrackingMapIntegrated =
        summary.acceptedTrackingMapIntegrated;

    trace.coarse.coarseAttempted = summary.coarseAttempted;
    trace.coarse.coarseUsed = summary.coarseUsed;
    trace.coarse.coarseSource = summary.coarseSource;
    trace.coarse.coarseResidual = summary.coarseResidual;
    trace.coarse.coarseCorrespondenceCount =
        summary.coarseCorrespondenceCount;
    trace.coarse.coarseReferenceSource = summary.coarseReferenceSource;
    trace.coarse.coarseReferenceFrameId = summary.coarseReferenceFrameId;
    trace.coarse.coarseInitialToRefinedMm =
        summary.coarseInitialToRefinedMm;
    trace.coarse.coarseInitialToRefinedRad =
        summary.coarseInitialToRefinedRad;

    trace.quality.frameValidPointCount = summary.frameValidPointCount;
    trace.quality.frameValidRatio = summary.frameValidRatio;
    trace.quality.lastAcceptedFrameId = summary.lastAcceptedFrameId;
    return trace;
}

struct TrackingFrameSourceSummary {
    TrackingMetricsLogLevel logLevel = TrackingMetricsLogLevel::Info;
    TrackingMetricsEvent event = TrackingMetricsEvent::FrameSourceSummary;
    FrameSourceDiagnostics diagnostics{};

    std::array<FrameSourceDiagnosticValue, 8> values() const noexcept
    {
        return frameSourceDiagnosticValues(diagnostics);
    }
};

struct TrackingStageLogRecord {
    TrackingMetricsModule module = TrackingMetricsModule::Unknown;
    TrackingMetricsEvent event = TrackingMetricsEvent::StageDiagnostic;
    TrackingMetricsLogLevel level = TrackingMetricsLogLevel::Debug;
    int frameId = -1;
    TrackingStatusCode status = TrackingStatusCode::Ok;
    TrackingRiskReason reason = TrackingRiskReason::None;
    double elapsedMs = 0.0;
    std::string detail;
};

} // namespace aidite::slam::tracking_v3
