#include "TrackingV3/Workflow/AcceptedFrameTransactionWorkflow.h"

#include "TrackingV3/Pipeline/BasicTrackingPipeline.h"
#include "TrackingV3/Commit/AcceptedFrameProjections.h"
#include "TrackingV3/Surface/RetainedSurfaceFrame.h"

#include <chrono>
#include <memory>
#include <utility>
#include <vector>

namespace aidite::slam::tracking_v3 {
namespace {

bool hasRaycastOrderedReference(const ReferenceResult& reference) noexcept
{
    return reference.source == ReferenceSource::TsdfRaycast &&
           reference.orderedReferencePoseValid &&
           (reference.orderedReferenceFrame != nullptr ||
            (reference.nativeReferenceViewKind ==
                 ReferenceNativeViewKind::LegacyPointImage &&
             reference.nativeReferenceView != nullptr));
}

TrackingReferenceUpdateRequest makeUpdateRequest(
    const AcceptedFrameTransactionRequest& request)
{
    SurfaceMapIntegrationRequest mapRequest;
    mapRequest.frameToMapPose = request.decision.pose;
    mapRequest.poseValid = request.decision.poseValid;
    mapRequest.integrationMode = request.currentFrameStartsPendingRecovery
        ? SurfaceMapIntegrationMode::ReferenceOnlyProvisional
        : SurfaceMapIntegrationMode::Full;
    mapRequest.frameValidPointCount = request.quality.validPointCount;
    mapRequest.frameTotalPointCount = request.quality.totalPointCount;
    mapRequest.frameValidRatio = request.quality.validRatio;
    mapRequest.priorSource = request.priorSource;
    mapRequest.referenceSource = request.referenceSource;
    mapRequest.alignmentResidual = request.alignment.residual;
    mapRequest.alignmentOverlap = request.alignment.overlap;
    mapRequest.alignmentCorrespondenceCount =
        request.alignment.correspondenceCount;
    mapRequest.alignmentIterationCount = request.alignment.iterationCount;
    mapRequest.alignmentConfidence = request.alignment.confidence;
    mapRequest.poseUpdateTranslationMm =
        request.alignment.poseUpdateTranslationMm;
    mapRequest.poseUpdateRotationRad = request.alignment.poseUpdateRotationRad;
    mapRequest.alignmentLargeUpdateRecovery =
        request.decision.largeUpdateRecoveryUsed;
    mapRequest.alignmentStable = request.alignment.stable;
    mapRequest.selectedFromGuideFrame = request.reference.selectedFromGuideFrame;

    const ReferenceResult* guideUpdateReference = &request.reference;
    if (!hasRaycastOrderedReference(*guideUpdateReference) &&
        request.raycastReferenceForGuideUpdate.has_value()) {
        guideUpdateReference = &request.raycastReferenceForGuideUpdate.value();
    }
    mapRequest.orderedReferenceFrame =
        guideUpdateReference->orderedReferenceFrame;
    mapRequest.orderedReferencePose = guideUpdateReference->orderedReferencePose;
    mapRequest.orderedReferencePoseValid =
        guideUpdateReference->orderedReferencePoseValid;
    mapRequest.orderedReferenceNativeView =
        guideUpdateReference->nativeReferenceView;
    mapRequest.orderedReferenceNativeViewKind =
        guideUpdateReference->nativeReferenceViewKind;
    mapRequest.bootstrapFrame = !request.hadAcceptedPoseBeforeCommit &&
                                request.alignment.iterationCount == 0 &&
                                request.reference.quality.validCount == 0;

    TrackingReferenceUpdateRequest updateRequest;
    updateRequest.mapRequest = mapRequest;
    updateRequest.poseAccepted = true;
    updateRequest.fusionEligible =
        mapRequest.integrationMode == SurfaceMapIntegrationMode::Full;
    updateRequest.needsReferenceNow = true;
    updateRequest.finalMeshOnly = false;
    return updateRequest;
}

StateCommitResult makeStoreCommitResult(const AcceptedFrameRecord& record)
{
    StateCommitResult result;
    result.frameId = record.frameId;
    result.status = TrackingStatusCode::Ok;
    result.committed = true;
    result.historySize = static_cast<std::size_t>(record.commitOrdinal);
    result.frameRecord.frameId = record.frameId;
    result.frameRecord.pose = record.pose;
    result.frameRecord.poseValid = record.decision.poseValid;
    return result;
}

void recordTransactionRuntime(const AcceptedFrameTransactionResult& result,
                              BasicTrackingPipelineRuntimeSummary& summary)
{
    if (result.retainedSnapshotAttempted) {
        ++summary.retainedSnapshotCount;
        summary.retainSnapshotSeconds += result.retainedSnapshotSeconds;
    }
    if (result.mapUpdateAttempted) {
        ++summary.mapUpdateCount;
    }
    summary.stateCommitSeconds += result.commitSeconds;
    summary.mapUpdateSeconds += result.mapUpdateSeconds;
}

void appendTransactionStageStatus(AcceptedFrameTransactionResult& result,
                                  TrackingPipelineStage stage,
                                  TrackingStatusCode status) noexcept
{
    if (result.stageStatusCount < result.stageStatuses.size()) {
        result.stageStatuses[result.stageStatusCount] = {stage, status};
        ++result.stageStatusCount;
    }
}

void appendAcceptedStateAdvanceStages(AcceptedFrameTransactionResult& result)
{
    if (!result.committed) {
        return;
    }
    for (std::size_t i = 0;
         i < result.stateAdvance.motionPriorStatusCount;
         ++i) {
        appendTransactionStageStatus(
            result,
            TrackingPipelineStage::MotionPrior,
            result.stateAdvance.motionPriorStatuses[i]);
    }
}

void recordPrimaryCoarseArbiterAcceptedBucket(
    const AcceptedFrameTransactionRequest& request,
    const AcceptedFrameTransactionResult& result)
{
    if (!result.stateAdvance.acceptedFrameRecorded ||
        !request.primaryCoarseArbiterBypassed) {
        return;
    }
    if (request.acceptedFrameCountBeforeCommit < 16) {
        ++request.runtimeSummary.primaryCoarseArbiterBypassBefore16AcceptedCount;
    } else if (request.acceptedFrameCountBeforeCommit < 32) {
        ++request.runtimeSummary.primaryCoarseArbiterBypassBefore32AcceptedCount;
    } else {
        ++request.runtimeSummary.primaryCoarseArbiterBypassAfter32AcceptedCount;
    }
}

} // namespace

AcceptedFrameTransactionWorkflow::AcceptedFrameTransactionWorkflow(
    AcceptedFrameCommitCoordinator* commitCoordinator,
    StateCommitStage* stateCommit,
    AcceptedFramePostCommitWorkflow& postCommitWorkflow,
    TrackingReferenceMapService* trackingMapService,
    SurfaceMap* surfaceMap)
    : commitCoordinator_(commitCoordinator)
    , stateCommit_(stateCommit)
    , postCommitWorkflow_(postCommitWorkflow)
    , trackingMapService_(trackingMapService)
    , surfaceMap_(surfaceMap)
{
}

AcceptedFrameTransactionResult
AcceptedFrameTransactionWorkflow::commitAcceptedFrame(
    const AcceptedFrameTransactionRequest& request)
{
    if (commitCoordinator_ != nullptr) {
        return commitWithCoordinator(request);
    }
    return commitWithLegacyFallback(request);
}

AcceptedFrameTransactionResult
AcceptedFrameTransactionWorkflow::commitWithCoordinator(
    const AcceptedFrameTransactionRequest& request)
{
    AcceptedFrameTransactionResult result;
    result.promoteReferenceAnchor =
        surfaceMap_ == nullptr && trackingMapService_ == nullptr;
    result.retainedSnapshotAttempted = true;
    const auto retainStart = std::chrono::steady_clock::now();
    std::optional<RetainedSurfaceFrame> retainedFrame =
        retainSurfaceFrame(request.frame);
    result.retainedSnapshotSeconds =
        std::chrono::duration<double>(std::chrono::steady_clock::now() -
                                      retainStart)
            .count();
    RetainedSurfaceFrame retainedCurrentFrame = retainedFrame.has_value()
        ? std::move(*retainedFrame)
        : RetainedSurfaceFrame{};

    TrackingReferenceUpdateRequest updateRequest = makeUpdateRequest(request);
    auto trackingMapProjection =
        std::make_unique<TrackingMapAcceptedFrameProjection>(
            trackingMapService_, surfaceMap_, std::move(updateRequest));
    auto motionHistoryProjection =
        std::make_unique<StoreMotionHistoryAcceptedFrameProjection>();
    std::vector<std::unique_ptr<AcceptedFrameProjectionStage>> projections;
    projections.push_back(std::move(trackingMapProjection));
    projections.push_back(std::move(motionHistoryProjection));

    AcceptedFrameDraft draft;
    draft.frameId = request.frame.frameId();
    draft.frame = std::move(retainedCurrentFrame);
    draft.pose = request.decision.pose;
    draft.decision = request.decision;
    draft.metrics = request.metrics;
    draft.mapRequest = makeUpdateRequest(request).mapRequest;
    draft.recoveryEpisodeId =
        request.currentFrameStartsPendingRecovery ||
                request.currentFrameConfirmsPendingRecovery
            ? static_cast<uint64_t>(request.frame.frameId())
            : 0U;

    result.mapUpdateAttempted = true;
    const auto commitStart = std::chrono::steady_clock::now();
    result.commit =
        commitCoordinator_->commitOwned(std::move(draft), std::move(projections));
    result.commitSeconds =
        std::chrono::duration<double>(std::chrono::steady_clock::now() -
                                      commitStart)
            .count();
    result.transactionStatus = result.commit.code;

    const AcceptedFrameCommitReport& report = commitCoordinator_->lastReport();
    result.mapUpdateSeconds =
        report.projectionSeconds[static_cast<std::size_t>(
            AcceptedFrameProjection::TrackingMap)];
    result.commitSeconds =
        report.projectionSeconds[static_cast<std::size_t>(
            AcceptedFrameProjection::MotionHistory)];
    result.acceptedCommitOrdinal = report.commitOrdinal;
    result.acceptedTrackingMapProjectionOrdinal =
        report.applied.trackingMapOrdinal;
    result.acceptedMotionHistoryProjectionOrdinal =
        report.applied.motionHistoryOrdinal;
    result.acceptedMapProjectionStatus =
        report.projectionStatuses[static_cast<std::size_t>(
            AcceptedFrameProjection::TrackingMap)];
    result.acceptedMotionHistoryProjectionStatus =
        report.projectionStatuses[static_cast<std::size_t>(
            AcceptedFrameProjection::MotionHistory)];
    result.acceptedMapProjectionFrameId =
        result.acceptedTrackingMapProjectionOrdinal ==
                result.acceptedCommitOrdinal
            ? request.frame.frameId()
            : -1;
    result.acceptedMotionHistoryProjectionFrameId =
        result.acceptedMotionHistoryProjectionOrdinal ==
                result.acceptedCommitOrdinal
            ? request.frame.frameId()
            : -1;
    result.acceptedMotionHistorySize =
        static_cast<std::size_t>(result.acceptedMotionHistoryProjectionOrdinal);
    result.acceptedMapProjectionUsesAcceptedHandle =
        result.acceptedTrackingMapProjectionOrdinal ==
            result.acceptedCommitOrdinal &&
        result.acceptedMapProjectionStatus == TrackingStatusCode::Ok;
    appendTransactionStageStatus(result,
                                 TrackingPipelineStage::MapUpdate,
                                 result.acceptedMapProjectionStatus);
    appendTransactionStageStatus(result,
                                 TrackingPipelineStage::StateCommit,
                                 result.acceptedMotionHistoryProjectionStatus);
    result.committed =
        result.commit &&
        result.commit.value.state == AcceptedFrameRecordState::Committed;
    result.acceptedRecordCommitted = result.committed;
    result.acceptedInputHandleMatchesRecord =
        result.committed &&
        result.commit.value.frameHandle == request.frame.handle();
    if (result.committed) {
        result.commitResult = makeStoreCommitResult(result.commit.value);
    }
    result.promoteReferenceAnchor =
        !request.currentFrameStartsPendingRecovery &&
        (trackingMapService_ == nullptr && surfaceMap_ == nullptr ||
         report.trackingMapIntegrated);

    if (result.committed && request.decision.poseValid) {
        const RetainedSurfaceFrame& committedFrame = result.commit.value.frame;
        result.stateAdvance = postCommitWorkflow_.advanceAcceptedState({
            request.frame,
            request.decision,
            request.metrics,
            request.currentFrameConfirmsPendingRecovery,
            request.currentFrameStartsPendingRecovery,
            request.pendingRecoveryWasContiguous,
            result.promoteReferenceAnchor,
            request.reuseRetainedFrameForMotionPriorNotify,
            request.primaryCoarseArbiterBypassed,
            &committedFrame});
    }

    appendAcceptedStateAdvanceStages(result);
    recordPrimaryCoarseArbiterAcceptedBucket(request, result);

    if (!result.committed) {
        result.pendingReplayRequired = true;
        result.continuationStatus =
            commitCoordinator_->setPendingContinuation(
                result.acceptedCommitOrdinal,
                [this, decision = request.decision, metrics = request.metrics](
                    const AcceptedFrameRecord& record,
                    const AcceptedFrameCommitReport& replayReport) {
                    return postCommitWorkflow_.continueReplayCommit(
                        record, replayReport, decision, metrics);
                });
    }

    recordTransactionRuntime(result, request.runtimeSummary);
    return result;
}

AcceptedFrameTransactionResult
AcceptedFrameTransactionWorkflow::commitWithLegacyFallback(
    const AcceptedFrameTransactionRequest& request)
{
    AcceptedFrameTransactionResult result;
    result.promoteReferenceAnchor =
        surfaceMap_ == nullptr && trackingMapService_ == nullptr;

    StateCommitInput commitInput;
    commitInput.frameId = request.frame.frameId();
    commitInput.decision = request.decision;
    commitInput.metrics = request.metrics;

    const auto commitStart = std::chrono::steady_clock::now();
    const TrackingResult<StateCommitResult> commit = stateCommit_ != nullptr
        ? stateCommit_->commit(commitInput)
        : TrackingResult<StateCommitResult>::failure(
              TrackingStatusCode::InvalidInput,
              "AcceptedFrameTransactionWorkflow",
              "accepted frames require a state-commit stage or coordinator");
    result.commitSeconds =
        std::chrono::duration<double>(std::chrono::steady_clock::now() -
                                      commitStart)
            .count();
    result.transactionStatus = commit.code;
    result.commitResult = commit.value;
    result.committed = commit && commit.value.committed;
    result.acceptedRecordCommitted = result.committed;
    appendTransactionStageStatus(result, TrackingPipelineStage::StateCommit, commit.code);

    if (result.committed &&
        (surfaceMap_ != nullptr || trackingMapService_ != nullptr)) {
        TrackingReferenceUpdateRequest updateRequest = makeUpdateRequest(request);
        updateRequest.mapRequest.frame = &request.frame;
        result.mapUpdateAttempted = true;
        const auto mapStart = std::chrono::steady_clock::now();
        const TrackingResult<SurfaceMapUpdateResult> mapUpdate =
            trackingMapService_ != nullptr
                ? trackingMapService_->updateAcceptedFrame(updateRequest)
                : surfaceMap_->integrate(updateRequest.mapRequest);
        result.mapUpdateSeconds =
            std::chrono::duration<double>(std::chrono::steady_clock::now() -
                                          mapStart)
                .count();
        appendTransactionStageStatus(result,
                                     TrackingPipelineStage::MapUpdate,
                                     mapUpdate.code);
        result.promoteReferenceAnchor =
            !request.currentFrameStartsPendingRecovery &&
            mapUpdate &&
            mapUpdate.value.integrated;
    }

    if (result.committed && request.decision.poseValid) {
        result.stateAdvance = postCommitWorkflow_.advanceAcceptedState({
            request.frame,
            request.decision,
            request.metrics,
            request.currentFrameConfirmsPendingRecovery,
            request.currentFrameStartsPendingRecovery,
            request.pendingRecoveryWasContiguous,
            result.promoteReferenceAnchor,
            request.reuseRetainedFrameForMotionPriorNotify,
            request.primaryCoarseArbiterBypassed});
    }

    appendAcceptedStateAdvanceStages(result);
    recordPrimaryCoarseArbiterAcceptedBucket(request, result);
    recordTransactionRuntime(result, request.runtimeSummary);
    return result;
}

} // namespace aidite::slam::tracking_v3
