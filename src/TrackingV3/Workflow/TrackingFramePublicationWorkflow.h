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

struct TrackingFramePublicationResult {
    TrackingStatusCode metricsStatus = TrackingStatusCode::Ok;
    TrackingStatusCode publishStatus = TrackingStatusCode::Ok;
    double metricsSeconds = 0.0;
    double publishSeconds = 0.0;
    double stageLogSeconds = 0.0;
};

struct TrackingFrameRetryPublicationTrace {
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

struct TrackingFinalFramePublicationInput {
    int frameId = -1;
    TrackingStatusCode pipelineStatus = TrackingStatusCode::Ok;
    const TrackingDecision* decision = nullptr;
    const TrackingMetrics* metrics = nullptr;
    const AlignmentResult* alignment = nullptr;
    const ReLOCResult* reloc = nullptr;
    const TrackingResult<CoarseAlignmentResult>* coarseResult = nullptr;
    const TrackingResult<PoseInitializerResult>* initializerResult = nullptr;
    const TrackingResult<ReferenceResult>* referenceResult = nullptr;
    const FrameQuality* frameQuality = nullptr;
    const TrackingPoseAttempt* finalAttempt = nullptr;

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

    bool statePromotionDeferred = false;
    MotionPriorSource primaryCoarseArbiterComparablePriorSource =
        MotionPriorSource::None;
    double primaryCoarseArbiterPriorStepMm = 0.0;
    double primaryCoarseArbiterPriorStepRad = 0.0;
    double primaryCoarseArbiterReferenceCoverage = 0.0;
    bool primaryCoarseArbiterReferenceLowObservable = false;
    TrackingDecision primaryAttemptDecision{};
    TrackingFrameRetryPublicationTrace retry{};
    bool committed = false;
};

// Owns the final externally-visible frame publication boundary. The pipeline
// may still assemble the rich summary while workflow ownership is being split,
// but it no longer calls metrics or result publishers directly.
class TrackingFramePublicationWorkflow final {
public:
    TrackingFramePublicationWorkflow(TrackingMetricsSink& metricsSink,
                                     ResultPublisher& resultPublisher);

    TrackingFramePublicationResult publishFrameOutcome(
        const TrackingFrameSummary& summary,
        const TrackingPublishRecord& publishRecord);

    TrackingFramePublicationResult publishFinalFrameOutcome(
        const TrackingFinalFramePublicationInput& input,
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
