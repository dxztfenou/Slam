#include "TrackingV3/Commit/AcceptedFrameProjections.h"

#include <chrono>

namespace aidite::slam::tracking_v3 {

TrackingMapAcceptedFrameProjection::TrackingMapAcceptedFrameProjection(
    TrackingReferenceMapService* trackingMapService,
    SurfaceMap* surfaceMap,
    TrackingReferenceUpdateRequest request)
    : trackingMapService_(trackingMapService)
    , surfaceMap_(surfaceMap)
    , request_(std::move(request))
{
}

AcceptedFrameProjection TrackingMapAcceptedFrameProjection::projection() const noexcept
{
    return AcceptedFrameProjection::TrackingMap;
}

bool TrackingMapAcceptedFrameProjection::integrated() const noexcept
{
    return updateResult_.has_value() && updateResult_->integrated;
}

TrackingStatusCode TrackingMapAcceptedFrameProjection::apply(const AcceptedFrameRecord& record)
{
    const auto start = std::chrono::steady_clock::now();
    const auto finish = [this, start]() {
        elapsedSeconds_ = std::chrono::duration<double>(
                              std::chrono::steady_clock::now() - start)
                              .count();
    };
    request_.mapRequest.frame = &record.frame;
    request_.mapRequest.frameToMapPose = record.pose;
    request_.mapRequest.poseValid = record.decision.poseValid;
    request_.commitOrdinal = record.commitOrdinal;
    request_.poseAccepted = record.decision.type == TrackingDecisionType::Accepted;
    lastAppliedFrameId_ = record.frameId;
    lastAppliedFrameUsesAcceptedHandle_ =
        request_.mapRequest.frame != nullptr &&
        request_.mapRequest.frame->handle() == record.frame.handle();

    if (trackingMapService_ != nullptr) {
        const auto update = trackingMapService_->updateAcceptedFrame(request_);
        if (update) {
            updateResult_ = update.value;
        }
        lastStatus_ = update.code;
        finish();
        return lastStatus_;
    }
    if (surfaceMap_ != nullptr) {
        const auto update = surfaceMap_->integrate(request_.mapRequest);
        if (update) {
            updateResult_ = update.value;
        }
        lastStatus_ = update.code;
        finish();
        return lastStatus_;
    }

    updateResult_ = SurfaceMapUpdateResult{};
    lastStatus_ = TrackingStatusCode::Ok;
    finish();
    return lastStatus_;
}

const std::optional<SurfaceMapUpdateResult>&
TrackingMapAcceptedFrameProjection::updateResult() const noexcept
{
    return updateResult_;
}

TrackingStatusCode TrackingMapAcceptedFrameProjection::lastStatus() const noexcept
{
    return lastStatus_;
}

int TrackingMapAcceptedFrameProjection::lastAppliedFrameId() const noexcept
{
    return lastAppliedFrameId_;
}

bool TrackingMapAcceptedFrameProjection::lastAppliedFrameUsesAcceptedHandle() const noexcept
{
    return lastAppliedFrameUsesAcceptedHandle_;
}

double TrackingMapAcceptedFrameProjection::elapsedSeconds() const noexcept
{
    return elapsedSeconds_;
}

MotionHistoryAcceptedFrameProjection::MotionHistoryAcceptedFrameProjection(
    StateCommitStage& stateCommit)
    : stateCommit_(stateCommit)
{
}

AcceptedFrameProjection MotionHistoryAcceptedFrameProjection::projection() const noexcept
{
    return AcceptedFrameProjection::MotionHistory;
}

TrackingStatusCode MotionHistoryAcceptedFrameProjection::apply(const AcceptedFrameRecord& record)
{
    const auto start = std::chrono::steady_clock::now();
    StateCommitInput input;
    input.frameId = record.frameId;
    input.decision = record.decision;
    input.metrics = record.metrics;
    const auto commit = stateCommit_.commit(input);
    if (commit.value.frameId == record.frameId) {
        commitResult_ = commit.value;
        lastHistorySize_ = commit.value.historySize;
    }
    lastAppliedFrameId_ = record.frameId;
    lastStatus_ = commit.code;
    elapsedSeconds_ = std::chrono::duration<double>(
                          std::chrono::steady_clock::now() - start)
                          .count();
    return lastStatus_;
}

const std::optional<StateCommitResult>&
MotionHistoryAcceptedFrameProjection::commitResult() const noexcept
{
    return commitResult_;
}

TrackingStatusCode MotionHistoryAcceptedFrameProjection::lastStatus() const noexcept
{
    return lastStatus_;
}

int MotionHistoryAcceptedFrameProjection::lastAppliedFrameId() const noexcept
{
    return lastAppliedFrameId_;
}

std::size_t MotionHistoryAcceptedFrameProjection::lastHistorySize() const noexcept
{
    return lastHistorySize_;
}

double MotionHistoryAcceptedFrameProjection::elapsedSeconds() const noexcept
{
    return elapsedSeconds_;
}

AcceptedFrameProjection StoreMotionHistoryAcceptedFrameProjection::projection() const noexcept
{
    return AcceptedFrameProjection::MotionHistory;
}

TrackingStatusCode StoreMotionHistoryAcceptedFrameProjection::apply(
    const AcceptedFrameRecord& record)
{
    const auto start = std::chrono::steady_clock::now();
    StateCommitResult result;
    result.frameId = record.frameId;
    result.status = TrackingStatusCode::Ok;
    result.committed = true;
    result.historySize = static_cast<std::size_t>(record.commitOrdinal);
    result.frameRecord.frameId = record.frameId;
    result.frameRecord.pose = record.pose;
    result.frameRecord.poseValid = record.decision.poseValid;
    result.historyEvent.frameId = record.frameId;
    result.historyEvent.decisionType = record.decision.type;
    result.historyEvent.reason = record.decision.reason;
    result.historyEvent.historyUpdated = true;
    result.log.frameId = record.frameId;
    result.log.decisionType = record.decision.type;
    result.log.reason = record.decision.reason;
    result.log.status = TrackingStatusCode::Ok;
    result.log.event = StateCommitLogEvent::CommitAccepted;
    result.log.level = StateCommitLogLevel::Info;
    commitResult_ = std::move(result);
    lastStatus_ = TrackingStatusCode::Ok;
    lastAppliedFrameId_ = record.frameId;
    lastHistorySize_ = static_cast<std::size_t>(record.commitOrdinal);
    elapsedSeconds_ = std::chrono::duration<double>(
                          std::chrono::steady_clock::now() - start)
                          .count();
    return lastStatus_;
}

const std::optional<StateCommitResult>&
StoreMotionHistoryAcceptedFrameProjection::commitResult() const noexcept
{
    return commitResult_;
}

TrackingStatusCode StoreMotionHistoryAcceptedFrameProjection::lastStatus() const noexcept
{
    return lastStatus_;
}

int StoreMotionHistoryAcceptedFrameProjection::lastAppliedFrameId() const noexcept
{
    return lastAppliedFrameId_;
}

std::size_t StoreMotionHistoryAcceptedFrameProjection::lastHistorySize() const noexcept
{
    return lastHistorySize_;
}

double StoreMotionHistoryAcceptedFrameProjection::elapsedSeconds() const noexcept
{
    return elapsedSeconds_;
}

} // namespace aidite::slam::tracking_v3
