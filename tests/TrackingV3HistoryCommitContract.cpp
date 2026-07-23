#include "TrackingV3HistoryCommitContract.h"

#include "TrackingV3/Commit/HistoryStateCommitStage.h"
#include "TrackingV3/History/FrameHistory.h"
#include "TrackingV3/History/InMemoryFrameHistory.h"
#include "TrackingV3/Metrics/TrackingMetricsTypes.h"

#ifdef NDEBUG
#undef NDEBUG
#endif
#include <cassert>

namespace aidite::slam::tracking_v3::tests {
namespace {

class ContractRejectingFrameHistory final : public FrameHistory {
public:
    TrackingStatusCode append(const TrackingFrameRecord& record) override
    {
        (void)record;
        return TrackingStatusCode::NotImplemented;
    }

    TrackingResult<OptionalTrackingFrameRecord> lastFrame() const override
    {
        auto failure = TrackingResult<OptionalTrackingFrameRecord>::failure(
            TrackingStatusCode::NotImplemented,
            "ContractRejectingFrameHistory",
            "history-commit contract intentionally has no frame history");
        failure.value = std::nullopt;
        return failure;
    }

    std::size_t size() const noexcept override
    {
        return 0;
    }
};

} // namespace

void runTrackingV3HistoryCommitContract()
{
    ContractRejectingFrameHistory rejectingFrameHistory;
    TrackingFrameRecord historyRecord;
    historyRecord.frameId = 31;
    historyRecord.poseValid = true;
    assert(rejectingFrameHistory.append(historyRecord) ==
           TrackingStatusCode::NotImplemented);
    assert(rejectingFrameHistory.size() == 0);
    auto lastHistoryFrame = rejectingFrameHistory.lastFrame();
    assert(!lastHistoryFrame);
    assert(lastHistoryFrame.code == TrackingStatusCode::NotImplemented);
    assert(lastHistoryFrame.error.module == "ContractRejectingFrameHistory");
    assert(!lastHistoryFrame.value.has_value());

    InMemoryFrameHistory inMemoryFrameHistory;
    assert(inMemoryFrameHistory.size() == 0);
    auto emptyInMemoryLastFrame = inMemoryFrameHistory.lastFrame();
    assert(!emptyInMemoryLastFrame);
    assert(emptyInMemoryLastFrame.code == TrackingStatusCode::InvalidInput);
    assert(emptyInMemoryLastFrame.error.module == "InMemoryFrameHistory");
    assert(!emptyInMemoryLastFrame.value.has_value());
    assert(inMemoryFrameHistory.append(historyRecord) == TrackingStatusCode::Ok);
    assert(inMemoryFrameHistory.size() == 1);
    assert(inMemoryFrameHistory.records().size() == 1);
    assert(inMemoryFrameHistory.records().front().frameId == 31);
    auto inMemoryLastFrame = inMemoryFrameHistory.lastFrame();
    assert(inMemoryLastFrame);
    assert(inMemoryLastFrame.value.has_value());
    assert(inMemoryLastFrame.value->frameId == 31);
    assert(inMemoryLastFrame.value->poseValid);

    InMemoryFrameHistory commitFrameHistory;
    HistoryStateCommitStage historyCommitStage(commitFrameHistory);
    TrackingDecision historyCommitDecision;
    historyCommitDecision.type = TrackingDecisionType::Accepted;
    historyCommitDecision.reason = TrackingRiskReason::None;
    historyCommitDecision.frameId = 31;
    historyCommitDecision.pose = Eigen::Matrix4f::Identity();
    historyCommitDecision.poseValid = true;

    TrackingMetrics historyCommitMetrics;
    historyCommitMetrics.frameId = 7;
    historyCommitMetrics.priorSource = MotionPriorSource::ParticleFallback;
    historyCommitMetrics.referenceSource = ReferenceSource::TsdfRaycast;
    historyCommitMetrics.riskReason = TrackingRiskReason::LowOverlap;

    StateCommitInput historyCommitInput;
    historyCommitInput.frameId = 31;
    historyCommitInput.decision = historyCommitDecision;
    historyCommitInput.metrics = historyCommitMetrics;
    auto historyCommitResult = historyCommitStage.commit(historyCommitInput);
    assert(historyCommitResult);
    assert(historyCommitResult.code == TrackingStatusCode::Ok);
    assert(historyCommitResult.value.frameId == 31);
    assert(historyCommitResult.value.committed);
    assert(historyCommitResult.value.frameRecord.frameId == 31);
    assert(historyCommitResult.value.frameRecord.poseValid);
    assert(historyCommitResult.value.historyEvent.historyUpdated);
    assert(historyCommitResult.value.log.event == StateCommitLogEvent::CommitAccepted);
    assert(commitFrameHistory.size() == 1);
    assert(commitFrameHistory.records().size() == 1);
    assert(commitFrameHistory.records().front().frameId == 31);
    auto committedLastFrame = commitFrameHistory.lastFrame();
    assert(committedLastFrame);
    assert(committedLastFrame.value->frameId == 31);
}

} // namespace aidite::slam::tracking_v3::tests
