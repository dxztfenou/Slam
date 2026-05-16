#include "TrackingV3/Commit/NullStateCommitStage.h"

namespace aidite::slam::tracking_v3 {
namespace {

StateCommitResult makeEmptyCommitResult(const StateCommitInput& input,
                                        TrackingStatusCode status,
                                        StateCommitLogEvent event,
                                        StateCommitLogLevel level)
{
    StateCommitResult result;
    result.frameId = input.frameId;
    result.status = status;
    result.committed = false;
    result.frameRecord.frameId = input.frameId;
    result.frameRecord.poseValid = false;
    result.historyEvent.frameId = input.frameId;
    result.historyEvent.decisionType = input.decision.type;
    result.historyEvent.reason = input.decision.reason;
    result.historyEvent.historyUpdated = false;
    result.log.frameId = input.frameId;
    result.log.decisionType = input.decision.type;
    result.log.reason = input.decision.reason;
    result.log.status = status;
    result.log.event = event;
    result.log.level = level;
    return result;
}

} // namespace

TrackingResult<StateCommitResult> NullStateCommitStage::commit(const StateCommitInput& input)
{
    if (input.decision.type != TrackingDecisionType::Accepted) {
        auto failure = TrackingResult<StateCommitResult>::failure(TrackingStatusCode::InvalidInput,
                                                                  "NullStateCommitStage",
                                                                  "state commit requires an accepted decision");
        failure.value = makeEmptyCommitResult(input,
                                              TrackingStatusCode::InvalidInput,
                                              StateCommitLogEvent::CommitRejected,
                                              StateCommitLogLevel::Warn);
        return failure;
    }

    auto failure = TrackingResult<StateCommitResult>::failure(TrackingStatusCode::NotImplemented,
                                                              "NullStateCommitStage",
                                                              "state commit stage is not connected");
    failure.value = makeEmptyCommitResult(input,
                                          TrackingStatusCode::NotImplemented,
                                          StateCommitLogEvent::CommitSkipped,
                                          StateCommitLogLevel::Info);
    return failure;
}

} // namespace aidite::slam::tracking_v3
