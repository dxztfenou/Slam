#include "TrackingV3AcceptedFrameStoreContract.h"

#include "TrackingV3/Commit/AcceptedFrameCommitCoordinator.h"
#include "TrackingV3/Commit/AcceptedFrameStore.h"
#include "TrackingV3/Surface/SurfaceTensor.h"
#include "TrackingV3/TrackingFacade.h"

#ifdef NDEBUG
#undef NDEBUG
#endif
#include <cassert>
#include <cstdint>
#include <memory>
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
    explicit TestAcceptedProjection(AcceptedFrameProjection projection)
        : projection_(projection)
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
        return result;
    }

    AcceptedFrameProjection projection_;
    TrackingStatusCode result = TrackingStatusCode::Ok;
    uint64_t lastOrdinal = 0;
    int applyCount = 0;
};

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
