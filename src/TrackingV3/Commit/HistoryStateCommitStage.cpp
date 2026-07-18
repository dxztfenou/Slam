#include "TrackingV3/Commit/HistoryStateCommitStage.h"

namespace aidite::slam::tracking_v3 {
namespace {

StateCommitResult makeResult(const StateCommitInput& input,
                             TrackingStatusCode status,
                             bool committed,
                             StateCommitLogEvent event,
                             StateCommitLogLevel level,
                             std::size_t historySize = 0)
{
    StateCommitResult result;
    result.frameId = input.frameId;
    result.status = status;
    result.committed = committed;
    result.historySize = historySize;
    result.frameRecord.frameId = input.frameId;
    result.frameRecord.pose = input.decision.pose;
    result.frameRecord.poseValid = committed && input.decision.poseValid;
    result.historyEvent.frameId = input.frameId;
    result.historyEvent.decisionType = input.decision.type;
    result.historyEvent.reason = input.decision.reason;
    result.historyEvent.historyUpdated = committed;
    result.log.frameId = input.frameId;
    result.log.decisionType = input.decision.type;
    result.log.reason = input.decision.reason;
    result.log.status = status;
    result.log.event = event;
    result.log.level = level;
    return result;
}

} // namespace

HistoryStateCommitStage::HistoryStateCommitStage(FrameHistory& history)
    : history_(history)
{
}

TrackingResult<StateCommitResult> HistoryStateCommitStage::commit(const StateCommitInput& input)
{
    if (input.decision.type != TrackingDecisionType::Accepted) {
        auto failure = TrackingResult<StateCommitResult>::failure(TrackingStatusCode::InvalidInput,
                                                                  "HistoryStateCommitStage",
                                                                  "state commit requires an accepted decision");
        failure.value = makeResult(input,
                                   TrackingStatusCode::InvalidInput,
                                   false,
                                   StateCommitLogEvent::CommitRejected,
                                   StateCommitLogLevel::Warn);
        return failure;
    }

    TrackingFrameRecord record;
    record.frameId = input.frameId;
    record.pose = input.decision.pose;
    record.poseValid = input.decision.poseValid;

    const TrackingStatusCode appendStatus = history_.append(record);
    if (appendStatus != TrackingStatusCode::Ok) {
        auto failure = TrackingResult<StateCommitResult>::failure(appendStatus,
                                                                  "HistoryStateCommitStage",
                                                                  "frame history append failed");
        failure.value = makeResult(input, appendStatus, false, StateCommitLogEvent::CommitRejected, StateCommitLogLevel::Warn);
        return failure;
    }

    return TrackingResult<StateCommitResult>::success(makeResult(input,
                                                                 TrackingStatusCode::Ok,
                                                                 true,
                                                                 StateCommitLogEvent::CommitAccepted,
                                                                 StateCommitLogLevel::Info,
                                                                 history_.size()));
}

} // namespace aidite::slam::tracking_v3
