#include "TrackingV3AcceptedFrameStoreContract.h"

#include "TrackingV3/Commit/AcceptedFrameCommitCoordinator.h"
#include "TrackingV3/Commit/AcceptedFrameMapProjections.h"
#include "TrackingV3/Commit/AcceptedFrameStore.h"
#include "TrackingV3/Map/PointCloudSurfaceMap.h"
#include "TrackingV3/Surface/SurfaceTensor.h"
#include "TrackingV3/TrackingFacade.h"

#ifdef NDEBUG
#undef NDEBUG
#endif
#include <cassert>
#include <cstdint>
#include <memory>
#include <utility>
#include <vector>

namespace aidite::slam::tracking_v3::tests {

namespace {

SurfaceFrame makeCapturedSinglePointFrame(int frameId,
                                                  float x,
                                                  float y,
                                                  float z)
{
    auto payload = std::make_shared<std::vector<float>>(
        std::initializer_list<float>{x, y, z});

    SurfaceFrameDescriptor descriptor;
    descriptor.frameId = frameId;
    descriptor.timestampNs = static_cast<int64_t>(frameId) * 1000000;
    descriptor.extent.width = 1;
    descriptor.extent.height = 1;
    descriptor.residency = FrameResidency::HostOnly;

    SurfaceFrame frame(descriptor, payload);
    assert(frame.storage().setTensor(SurfaceTensor::external(
               SurfaceAttributeKey::Positions,
               SurfaceScalarType::Float32,
               SurfaceTensorShape::image(1, 1, 3),
               payload->data(),
               FrameResidency::HostOnly)) == TrackingStatusCode::Ok);
    assert(frame.captureStorage(payload) == TrackingStatusCode::Ok);
    SurfaceFrame restored(frame.handle());
    const auto restoredPositions =
        restored.storage().tensor(SurfaceAttributeKey::Positions);
    assert(restoredPositions);
    assert(static_cast<const float*>(restoredPositions.value->data())[0] == x);

    assert(frame.handle());
    assert(frame.handle()->payloadOwner());
    assert(!frame.handle()->storage().empty());

    payload.reset();
    const auto capturedPositions =
        frame.storage().tensor(SurfaceAttributeKey::Positions);
    assert(capturedPositions);
    assert(static_cast<const float*>(capturedPositions.value->data())[0] == x);
    return frame;
}

class TestAcceptedProjection final : public AcceptedFrameProjectionStage {
public:
    explicit TestAcceptedProjection(AcceptedFrameProjection projection,
                                    std::vector<uint64_t>* applied = nullptr)
        : projection_(projection)
        , applied_(applied)
    {
    }

    AcceptedFrameProjection projection() const noexcept override
    {
        return projection_;
    }

    TrackingStatusCode apply(const AcceptedFrameRecord& record) override
    {
        lastOrdinal = record.commitOrdinal;
        ++applyCount;
        if (applied_ != nullptr && result == TrackingStatusCode::Ok) {
            applied_->push_back(record.commitOrdinal);
        }
        return result;
    }

    AcceptedFrameProjection projection_;
    TrackingStatusCode result = TrackingStatusCode::Ok;
    uint64_t lastOrdinal = 0;
    int applyCount = 0;

private:
    std::vector<uint64_t>* applied_;
};

AcceptedFrameDraft makeScratchDraft(int id, float x, float translationX)
{
    AcceptedFrameDraft draft;
    draft.frameId = id;
    draft.frame = makeCapturedSinglePointFrame(id, x, 0.0F, 10.0F);
    draft.pose(0, 3) = translationX;
    draft.decision.frameId = id;
    draft.decision.type = TrackingDecisionType::Accepted;
    draft.decision.poseValid = true;
    draft.decision.pose = draft.pose;
    draft.metrics.frameId = id;
    draft.mapRequest.frameToMapPose = draft.pose;
    draft.mapRequest.poseValid = true;
    return draft;
}

void verifyDisposableScratchPair(const AcceptedFrameStore& original)
{
    const auto before = original.summary();
    const auto prefix = original.committedRecords();
    AcceptedFrameStore scratch = original;
    std::vector<uint64_t> mapEffects;
    std::vector<uint64_t> motionEffects;
    AcceptedFrameCommitCoordinator scratchCoordinator(scratch);
    PointCloudSurfaceMap privateOutputMap;
    OutputFusionProjection privateOutput(scratch, privateOutputMap);

    const auto commitScratchFrame = [&](int id, float x, float translationX,
                                        bool failMotion) {
        auto motion = std::make_unique<TestAcceptedProjection>(
            AcceptedFrameProjection::MotionHistory, &motionEffects);
        motion->result = failMotion ? TrackingStatusCode::ComputeFailed
                                    : TrackingStatusCode::Ok;
        auto* pendingMotion = motion.get();
        std::vector<std::unique_ptr<AcceptedFrameProjectionStage>> stages;
        stages.push_back(std::make_unique<TestAcceptedProjection>(
            AcceptedFrameProjection::TrackingMap, &mapEffects));
        stages.push_back(std::move(motion));
        const auto result = scratchCoordinator.commitOwned(
            makeScratchDraft(id, x, translationX), std::move(stages));
        return std::make_pair(result, failMotion ? pendingMotion : nullptr);
    };

    const int firstId = prefix.back().frameId + 50;
    const auto firstOrdinal = before.nextCommitOrdinal;
    const auto secondOrdinal = firstOrdinal + 1U;
    const auto first = commitScratchFrame(firstId, 30.0F, 2.0F, false).first;
    assert(first && first.value.state == AcceptedFrameRecordState::Committed);
    assert(first.value.commitOrdinal == firstOrdinal);
    const auto [second, pendingMotion] = commitScratchFrame(firstId + 1, 40.0F, 3.0F, true);
    assert(!second && second.code == TrackingStatusCode::ComputeFailed);
    assert(scratchCoordinator.hasPendingCommit());
    assert(scratchCoordinator.pendingCommitOrdinal() == secondOrdinal);
    const auto degraded = scratch.record(secondOrdinal);
    assert(degraded && degraded.value.has_value());
    assert(degraded.value->state == AcceptedFrameRecordState::Degraded);
    assert(degraded.value->applied.trackingMapOrdinal == secondOrdinal);
    assert(degraded.value->applied.motionHistoryOrdinal == 0U);
    assert(scratch.summary().committedOrdinal == firstOrdinal);
    assert(scratch.committedRecords().size() == prefix.size() + 1U);
    assert(pendingMotion->applyCount == 1 && pendingMotion->lastOrdinal == secondOrdinal);
    assert((mapEffects == std::vector<uint64_t>{firstOrdinal, secondOrdinal}));
    assert((motionEffects == std::vector<uint64_t>{firstOrdinal}));
    assert(privateOutput.consumedCommitOrdinal() == 0U);
    assert(privateOutputMap.integratedFrameCount() == 0);

    pendingMotion->result = TrackingStatusCode::Ok;
    const auto resumed = scratchCoordinator.replayPending();
    assert(resumed && resumed.value.state == AcceptedFrameRecordState::Committed);
    assert(!scratchCoordinator.hasPendingCommit());
    assert(resumed.value.commitOrdinal == secondOrdinal);
    assert(resumed.value.frameId == firstId + 1);
    assert(resumed.value.frame.handle() == degraded.value->frame.handle());
    assert(resumed.value.poseFingerprint == degraded.value->poseFingerprint);
    assert(resumed.value.sequenceFingerprint == degraded.value->sequenceFingerprint);
    assert(scratch.summary().nextCommitOrdinal == secondOrdinal + 1U);
    assert((mapEffects == std::vector<uint64_t>{firstOrdinal, secondOrdinal}));
    assert((motionEffects == std::vector<uint64_t>{firstOrdinal, secondOrdinal}));

    const auto output = privateOutput.catchUp();
    assert(output && output.value.integrated && output.value.integratedPointCount == 1U);
    assert(privateOutput.consumedCommitOrdinal() == secondOrdinal);
    assert(scratch.summary().applied.outputFusionOrdinal == secondOrdinal);
    assert(privateOutput.stats().lastConsumedFrameId == firstId + 1);
    assert(privateOutput.stats().lastConsumedPoseFingerprint == resumed.value.poseFingerprint);
    assert(privateOutputMap.vertexCount() == prefix.size() + 2U);
    assert(privateOutputMap.vertices()[prefix.size()].x() == 32.0F);
    assert(privateOutputMap.vertices().back().x() == 43.0F);
    assert(privateOutput.catchUp());
    assert(privateOutput.stats().integrationAttemptCount == static_cast<int>(prefix.size()) + 2);

    const auto after = original.summary();
    assert(after.nextCommitOrdinal == before.nextCommitOrdinal);
    assert(after.committedOrdinal == before.committedOrdinal);
    assert(after.preparedCount == before.preparedCount);
    assert(after.committedCount == before.committedCount);
    assert(after.degradedCount == before.degradedCount);
    assert(after.acceptedSequenceFingerprint == before.acceptedSequenceFingerprint);
    assert(after.applied.trackingMapOrdinal == before.applied.trackingMapOrdinal);
    assert(after.applied.motionHistoryOrdinal == before.applied.motionHistoryOrdinal);
    assert(after.applied.recoveryMapOrdinal == before.applied.recoveryMapOrdinal);
    assert(after.applied.outputFusionOrdinal == before.applied.outputFusionOrdinal);
    const auto unchanged = original.committedRecords();
    assert(unchanged.size() == prefix.size());
    for (std::size_t i = 0; i < prefix.size(); ++i) {
        assert(unchanged[i].frameId == prefix[i].frameId);
        assert(unchanged[i].frame.handle() == prefix[i].frame.handle());
        assert(unchanged[i].commitOrdinal == prefix[i].commitOrdinal);
        assert(unchanged[i].poseFingerprint == prefix[i].poseFingerprint);
        assert(unchanged[i].sequenceFingerprint == prefix[i].sequenceFingerprint);
    }
}

} // namespace

void runTrackingV3AcceptedFrameStoreContract()
{
    SurfaceFrameDescriptor transientDescriptor;
    transientDescriptor.frameId = 880;
    SurfaceFrame transientFrame(transientDescriptor);
    assert(!transientFrame.handle());

    const SurfaceFrame lifetimeFrame =
        makeCapturedSinglePointFrame(881, 7.0F, 8.0F, 9.0F);

    AcceptedFrameStore acceptedFrameStore;
    TrackingDecision acceptedDecision;
    acceptedDecision.frameId = 881;
    acceptedDecision.type = TrackingDecisionType::Accepted;
    acceptedDecision.poseValid = true;
    AcceptedFrameDraft firstAcceptedDraft;
    firstAcceptedDraft.frameId = 881;
    firstAcceptedDraft.frame = lifetimeFrame;
    firstAcceptedDraft.decision = acceptedDecision;
    const auto firstPrepared = acceptedFrameStore.prepare(std::move(firstAcceptedDraft));
    assert(firstPrepared);
    assert(firstPrepared.value.commitOrdinal == 1U);
    assert(firstPrepared.value.state == AcceptedFrameRecordState::Prepared);
    assert(firstPrepared.value.poseFingerprint != 0U);
    assert(firstPrepared.value.sequenceFingerprint != 0U);
    const auto unpublished = acceptedFrameStore.lastCommitted();
    assert(unpublished && !unpublished.value.has_value());
    assert(acceptedFrameStore.markProjectionApplied(
               firstPrepared.value.commitOrdinal,
               AcceptedFrameProjection::TrackingMap) == TrackingStatusCode::Ok);
    const auto incompleteCommit = acceptedFrameStore.commit(firstPrepared.value.commitOrdinal);
    assert(!incompleteCommit);
    assert(incompleteCommit.code == TrackingStatusCode::ComputeFailed);
    assert(acceptedFrameStore.markProjectionApplied(
               firstPrepared.value.commitOrdinal,
               AcceptedFrameProjection::MotionHistory) == TrackingStatusCode::Ok);
    const auto firstCommitted = acceptedFrameStore.commit(firstPrepared.value.commitOrdinal);
    assert(firstCommitted);
    assert(firstCommitted.value.state == AcceptedFrameRecordState::Committed);
    assert(acceptedFrameStore.summary().committedOrdinal == 1U);
    assert(acceptedFrameStore.summary().acceptedSequenceFingerprint ==
           firstCommitted.value.sequenceFingerprint);

    const SurfaceFrame secondFrame =
        makeCapturedSinglePointFrame(882, 10.0F, 11.0F, 12.0F);
    TrackingDecision secondAcceptedDecision = acceptedDecision;
    secondAcceptedDecision.frameId = 882;
    AcceptedFrameDraft secondAcceptedDraft;
    secondAcceptedDraft.frameId = 882;
    secondAcceptedDraft.frame = secondFrame;
    secondAcceptedDraft.decision = secondAcceptedDecision;
    const auto secondPrepared = acceptedFrameStore.prepare(std::move(secondAcceptedDraft));
    assert(secondPrepared && secondPrepared.value.commitOrdinal == 2U);
    assert(acceptedFrameStore.degrade(secondPrepared.value.commitOrdinal) ==
           TrackingStatusCode::Ok);
    assert(acceptedFrameStore.summary().committedOrdinal == 1U);
    const auto replayed = acceptedFrameStore.beginReplay(secondPrepared.value.commitOrdinal);
    assert(replayed && replayed.value.state == AcceptedFrameRecordState::Prepared);
    assert(acceptedFrameStore.markProjectionApplied(
               secondPrepared.value.commitOrdinal,
               AcceptedFrameProjection::TrackingMap) == TrackingStatusCode::Ok);
    assert(acceptedFrameStore.markProjectionApplied(
               secondPrepared.value.commitOrdinal,
               AcceptedFrameProjection::MotionHistory) == TrackingStatusCode::Ok);
    const auto secondCommitted =
        acceptedFrameStore.commit(secondPrepared.value.commitOrdinal);
    assert(secondCommitted);
    assert(acceptedFrameStore.summary().committedOrdinal == 2U);
    assert(acceptedFrameStore.summary().degradedCount == 1U);
    assert(secondCommitted.value.poseFingerprint != 0U);
    assert(secondCommitted.value.sequenceFingerprint !=
           firstCommitted.value.sequenceFingerprint);
    assert(acceptedFrameStore.summary().acceptedSequenceFingerprint ==
           secondCommitted.value.sequenceFingerprint);
    const auto committedStoreRecords = acceptedFrameStore.committedRecords();
    assert(committedStoreRecords.size() == 2U);
    assert(committedStoreRecords[0].commitOrdinal == 1U);
    assert(committedStoreRecords[0].frameId == 881);
    assert(committedStoreRecords[1].commitOrdinal == 2U);
    assert(committedStoreRecords[1].frameId == 882);
    verifyDisposableScratchPair(acceptedFrameStore);

    TrackingFacade storeSummaryFacade;
    TrackingDecision summaryDecision = acceptedDecision;
    summaryDecision.frameId = 882;
    AcceptedFrameDraft summaryDraft;
    summaryDraft.frameId = 882;
    summaryDraft.frame = secondFrame;
    summaryDraft.decision = summaryDecision;
    const auto summaryPrepared =
        storeSummaryFacade.acceptedFrames().prepare(std::move(summaryDraft));
    assert(summaryPrepared && summaryPrepared.value.commitOrdinal == 1U);
    assert(storeSummaryFacade.acceptedFrames().markProjectionApplied(
               1U, AcceptedFrameProjection::TrackingMap) == TrackingStatusCode::Ok);
    assert(storeSummaryFacade.acceptedFrames().markProjectionApplied(
               1U, AcceptedFrameProjection::MotionHistory) == TrackingStatusCode::Ok);
    assert(storeSummaryFacade.acceptedFrames().commit(1U));
    assert(storeSummaryFacade.snapshotSummary().historySize == 1U);

    AcceptedFrameStore coordinatorStore;
    AcceptedFrameCommitCoordinator coordinator(coordinatorStore);
    TestAcceptedProjection coordinatorTrackingMap(AcceptedFrameProjection::TrackingMap);
    TestAcceptedProjection coordinatorMotionHistory(AcceptedFrameProjection::MotionHistory);
    coordinatorMotionHistory.result = TrackingStatusCode::ComputeFailed;
    AcceptedFrameDraft coordinatorDraft;
    coordinatorDraft.frameId = 881;
    coordinatorDraft.frame = lifetimeFrame;
    coordinatorDraft.decision = acceptedDecision;
    const auto failedCoordinatedCommit = coordinator.commit(
        std::move(coordinatorDraft),
        {&coordinatorTrackingMap, &coordinatorMotionHistory});
    assert(!failedCoordinatedCommit);
    assert(failedCoordinatedCommit.code == TrackingStatusCode::ComputeFailed);
    const auto degradedRecord = coordinatorStore.record(1U);
    assert(degradedRecord && degradedRecord.value.has_value());
    assert(degradedRecord.value->state == AcceptedFrameRecordState::Degraded);
    assert(coordinatorStore.summary().committedOrdinal == 0U);
    coordinatorMotionHistory.result = TrackingStatusCode::Ok;
    const auto replayedCoordinatedCommit = coordinator.replay(
        1U, {&coordinatorTrackingMap, &coordinatorMotionHistory});
    assert(replayedCoordinatedCommit);
    assert(replayedCoordinatedCommit.value.state == AcceptedFrameRecordState::Committed);
    assert(coordinatorStore.summary().committedOrdinal == 1U);
    assert(coordinatorTrackingMap.applyCount == 1);
    assert(coordinatorMotionHistory.applyCount == 2);
}

} // namespace aidite::slam::tracking_v3::tests
