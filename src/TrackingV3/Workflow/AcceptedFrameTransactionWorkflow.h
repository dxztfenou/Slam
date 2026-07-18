#pragma once

#include "TrackingV3/Align/AlignmentTypes.h"
#include "TrackingV3/Commit/AcceptedFrameCommitCoordinator.h"
#include "TrackingV3/Commit/StateCommitStage.h"
#include "TrackingV3/Commit/StateCommitTypes.h"
#include "TrackingV3/Map/SurfaceMap.h"
#include "TrackingV3/Pipeline/TrackingPipelineTypes.h"
#include "TrackingV3/Quality/FrameQualityTypes.h"
#include "TrackingV3/Reference/ReferenceTypes.h"
#include "TrackingV3/Reference/TrackingReferenceMapService.h"
#include "TrackingV3/Workflow/AcceptedFramePostCommitWorkflow.h"

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>

namespace aidite::slam::tracking_v3 {

struct BasicTrackingPipelineRuntimeSummary;

struct AcceptedFrameTransactionRequest {
    const SurfaceFrame& frame;
    const TrackingDecision& decision;
    const TrackingMetrics& metrics;
    const FrameQuality& quality;
    MotionPriorSource priorSource = MotionPriorSource::None;
    ReferenceSource referenceSource = ReferenceSource::None;
    const AlignmentResult& alignment;
    const ReferenceResult& reference;
    const std::optional<ReferenceResult>& raycastReferenceForGuideUpdate;
    BasicTrackingPipelineRuntimeSummary& runtimeSummary;
    int acceptedFrameCountBeforeCommit = 0;
    bool hadAcceptedPoseBeforeCommit = false;
    bool currentFrameStartsPendingRecovery = false;
    bool currentFrameConfirmsPendingRecovery = false;
    bool pendingRecoveryWasContiguous = false;
    bool reuseRetainedFrameForMotionPriorNotify = false;
    bool primaryCoarseArbiterBypassed = false;
};

struct AcceptedFrameTransactionResult {
    TrackingResult<AcceptedFrameRecord> commit =
        TrackingResult<AcceptedFrameRecord>::failure(
            TrackingStatusCode::NotImplemented,
            "AcceptedFrameTransactionWorkflow",
            "transaction did not run");
    StateCommitResult commitResult{};
    AcceptedFrameStateAdvanceResult stateAdvance{};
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
    bool committed = false;
    bool promoteReferenceAnchor = false;
    bool retainedSnapshotAttempted = false;
    double retainedSnapshotSeconds = 0.0;
    double commitSeconds = 0.0;
    double mapUpdateSeconds = 0.0;
    bool mapUpdateAttempted = false;
    bool pendingReplayRequired = false;
    TrackingStatusCode transactionStatus = TrackingStatusCode::NotImplemented;
    TrackingStatusCode continuationStatus = TrackingStatusCode::Ok;
    std::array<TrackingPipelineStageStatus, 5> stageStatuses{};
    std::size_t stageStatusCount = 0U;
};

class AcceptedFrameTransactionWorkflow final {
public:
    AcceptedFrameTransactionWorkflow(
        AcceptedFrameCommitCoordinator* commitCoordinator,
        StateCommitStage* stateCommit,
        AcceptedFramePostCommitWorkflow& postCommitWorkflow,
        TrackingReferenceMapService* trackingMapService,
        SurfaceMap* surfaceMap);

    AcceptedFrameTransactionResult commitAcceptedFrame(
        const AcceptedFrameTransactionRequest& request);

private:
    static void appendStageStatus(AcceptedFrameTransactionResult& result,
                                  TrackingPipelineStage stage,
                                  TrackingStatusCode status) noexcept;

    AcceptedFrameTransactionResult commitWithCoordinator(
        const AcceptedFrameTransactionRequest& request);
    AcceptedFrameTransactionResult commitWithLegacyFallback(
        const AcceptedFrameTransactionRequest& request);

    AcceptedFrameCommitCoordinator* commitCoordinator_ = nullptr;
    StateCommitStage* stateCommit_ = nullptr;
    AcceptedFramePostCommitWorkflow& postCommitWorkflow_;
    TrackingReferenceMapService* trackingMapService_ = nullptr;
    SurfaceMap* surfaceMap_ = nullptr;
};

} // namespace aidite::slam::tracking_v3
