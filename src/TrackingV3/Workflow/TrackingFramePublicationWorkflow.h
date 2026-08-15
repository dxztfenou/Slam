#pragma once

#include "TrackingV3/Quality/FrameQualityTypes.h"
#include "TrackingV3/TrackingResult.h"
#include "TrackingV3/Workflow/AttemptTypes.h"
#include "TrackingV3/Metrics/TrackingMetricsSink.h"
#include "TrackingV3/Pipeline/TrackingPipelineTypes.h"
#include "TrackingV3/Publish/ResultPublisher.h"

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace aidite::slam::tracking_v3 {

struct RecoveryAttemptTelemetry;

struct TrackingFramePublicationResult {
    TrackingStatusCode metricsStatus = TrackingStatusCode::Ok;
    TrackingStatusCode publishStatus = TrackingStatusCode::Ok;
    double metricsSeconds = 0.0;
    double publishSeconds = 0.0;
    double stageLogSeconds = 0.0;
};

struct TrackingFrameRetryPublicationTrace {
    bool initialAttemptRecoverable = false;
    bool recoveryWorkAvailable = false;
    int noWorkReason = 0;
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

struct TrackingFinalFrameRelocPublicationTrace {
    TrackingDecision preRelocDecision{};
    bool legacyIcpRelocEligible = false;
    int legacyIcpFailureCount = 0;
    bool sustainedLegacyIcpFailureReloc = false;
    bool relocAttempted = false;
    bool relocAccepted = false;
};

struct TrackingFinalFrameAcceptedContextPublicationTrace {
    bool lastAcceptedPoseValid = false;
    int lastAcceptedFrameId = -1;
    int acceptedFrameOrdinalBeforeFrame = 0;
    MotionPriorSource lastAcceptedPriorSource = MotionPriorSource::None;
    ReferenceSource lastAcceptedReferenceSource = ReferenceSource::None;
    int lostRecoveryEpisodeAnchorFrameId = -1;
    uint64_t acceptedRecoveryEpisodeId = 0U;
    uint64_t acceptedPoseFingerprint = 0U;
    uint64_t acceptedSequenceFingerprint = 0U;
};

struct TrackingFinalFrameAcceptedCommitPublicationTrace {
    uint64_t acceptedCommitOrdinal = 0U;
    uint64_t acceptedTrackingMapProjectionOrdinal = 0U;
    uint64_t acceptedMotionHistoryProjectionOrdinal = 0U;
    int acceptedMapProjectionFrameId = -1;
    int acceptedMotionHistoryProjectionFrameId = -1;
    std::size_t acceptedMotionHistorySize = 0U;
    TrackingStatusCode acceptedMapProjectionStatus =
        TrackingStatusCode::NotImplemented;
    TrackingStatusCode acceptedMotionHistoryProjectionStatus =
        TrackingStatusCode::NotImplemented;
    bool acceptedMapProjectionUsesAcceptedHandle = false;
    bool acceptedInputHandleMatchesRecord = false;
    bool acceptedRecordCommitted = false;
    uint64_t acceptedRecoveryEpisodeId = 0U;
    uint64_t acceptedPoseFingerprint = 0U;
    uint64_t acceptedSequenceFingerprint = 0U;
    bool acceptedTrackingMapIntegrated = false;
};

struct TrackingFinalFramePrimaryAttemptPublicationTrace {
    bool statePromotionDeferred = false;
    MotionPriorSource primaryCoarseArbiterComparablePriorSource =
        MotionPriorSource::None;
    double primaryCoarseArbiterPriorStepMm = 0.0;
    double primaryCoarseArbiterPriorStepRad = 0.0;
    double primaryCoarseArbiterReferenceCoverage = 0.0;
    bool primaryCoarseArbiterReferenceLowObservable = false;
    TrackingDecision primaryAttemptDecision{};
};

struct TrackingFinalFramePendingRecoveryPublicationTrace {
    bool activeAtFrameStart = false;
    bool wasContiguous = false;
    int frameId = -1;
    bool startsCurrentFrame = false;
    bool confirmsCurrentFrame = false;
};

struct TrackingPostSelectedAttemptPublicationTrace {
    const AlignmentResult& alignment;
    const TrackingResult<CoarseAlignmentResult>& coarseResult;
    const TrackingResult<PoseInitializerResult>& initializerResult;
    const TrackingResult<ReferenceResult>& referenceResult;
    const FrameQuality& frameQuality;
    const TrackingPoseAttempt& finalAttempt;
    TrackingFinalFramePrimaryAttemptPublicationTrace primaryAttempt{};
    TrackingFrameRetryPublicationTrace retry{};
};

struct TrackingFinalFramePublicationInput {
    int frameId = -1;
    TrackingStatusCode pipelineStatus = TrackingStatusCode::Ok;
    const TrackingDecision* decision = nullptr;
    const TrackingMetrics* metrics = nullptr;
    const ReLOCResult* reloc = nullptr;
    const TrackingPostSelectedAttemptPublicationTrace* postSelectedAttempt = nullptr;

    TrackingDecision preRelocDecision{};
    bool legacyIcpRelocEligible = false;
    int legacyIcpFailureCount = 0;
    bool sustainedLegacyIcpFailureReloc = false;
    bool relocAttempted = false;
    bool relocAccepted = false;

    bool contextLastAcceptedPoseValid = false;
    int contextLastAcceptedFrameId = -1;
    int acceptedFrameOrdinalBeforeFrame = 0;
    MotionPriorSource contextLastAcceptedPriorSource =
        MotionPriorSource::None;
    ReferenceSource contextLastAcceptedReferenceSource = ReferenceSource::None;
    int lostRecoveryEpisodeAnchorFrameId = -1;
    uint64_t contextAcceptedRecoveryEpisodeId = 0U;
    uint64_t contextAcceptedPoseFingerprint = 0U;
    uint64_t contextAcceptedSequenceFingerprint = 0U;

    uint64_t acceptedCommitOrdinal = 0U;
    uint64_t acceptedTrackingMapProjectionOrdinal = 0U;
    uint64_t acceptedMotionHistoryProjectionOrdinal = 0U;
    int acceptedMapProjectionFrameId = -1;
    int acceptedMotionHistoryProjectionFrameId = -1;
    std::size_t acceptedMotionHistorySize = 0U;
    TrackingStatusCode acceptedMapProjectionStatus =
        TrackingStatusCode::NotImplemented;
    TrackingStatusCode acceptedMotionHistoryProjectionStatus =
        TrackingStatusCode::NotImplemented;
    bool acceptedMapProjectionUsesAcceptedHandle = false;
    bool acceptedInputHandleMatchesRecord = false;
    bool acceptedRecordCommitted = false;
    uint64_t acceptedRecoveryEpisodeId = 0U;
    uint64_t acceptedPoseFingerprint = 0U;
    uint64_t acceptedSequenceFingerprint = 0U;
    bool acceptedTrackingMapIntegrated = false;

    TrackingFinalFramePendingRecoveryPublicationTrace pendingRecovery{};

    bool committed = false;
};

struct TrackingFinalFramePublicationAssemblyInput {
    int frameId = -1;
    TrackingStatusCode pipelineStatus = TrackingStatusCode::Ok;
    const TrackingDecision& decision;
    const TrackingMetrics& metrics;
    const ReLOCResult& reloc;
    const TrackingPostSelectedAttemptPublicationTrace& postSelectedAttempt;
    TrackingFinalFrameRelocPublicationTrace relocTrace{};
    TrackingFinalFrameAcceptedContextPublicationTrace acceptedContext{};
    TrackingFinalFrameAcceptedCommitPublicationTrace acceptedCommit{};
    TrackingFinalFramePendingRecoveryPublicationTrace pendingRecovery{};

    bool committed = false;
};

// Owns the final externally-visible frame publication boundary. The pipeline
// owns frame summary / publish-record / stage-log emission, and it now owns the
// final publication input assembly from grouped workflow facts.
class TrackingFramePublicationWorkflow final {
public:
    TrackingFramePublicationWorkflow(TrackingMetricsSink& metricsSink,
                                     ResultPublisher& resultPublisher);

    static TrackingFrameRetryPublicationTrace makeRetryPublicationTrace(
        const RecoveryAttemptTelemetry& telemetry);
    static TrackingFinalFramePrimaryAttemptPublicationTrace
    makePrimaryAttemptPublicationTrace(const TrackingPoseAttempt& attempt);

    TrackingFramePublicationResult publishFrameOutcome(
        const TrackingFrameSummary& summary,
        const TrackingPublishRecord& publishRecord);

    TrackingFramePublicationResult publishFinalFrameOutcome(
        const TrackingFinalFramePublicationInput& input,
        TrackingPipelineResult& pipelineResult,
        TrackingStatusCode& firstFailure);

    TrackingFramePublicationResult publishFinalFrameOutcome(
        const TrackingFinalFramePublicationAssemblyInput& input,
        TrackingPipelineResult& pipelineResult,
        TrackingStatusCode& firstFailure);

    double publishStageLogs(const std::vector<TrackingStageLogRecord>& records);
    double publishStageStatuses(
        int frameId,
        const std::vector<TrackingPipelineStageStatus>& statuses,
        TrackingRiskReason reason);

private:
    TrackingMetricsSink& metricsSink_;
    ResultPublisher& resultPublisher_;
};

} // namespace aidite::slam::tracking_v3
