#include "TrackingV3/Commit/AcceptedFrameCommitCoordinator.h"

#include <array>
#include <chrono>

namespace aidite::slam::tracking_v3 {
namespace {

bool isCritical(AcceptedFrameProjection projection) noexcept
{
    return projection == AcceptedFrameProjection::TrackingMap ||
           projection == AcceptedFrameProjection::MotionHistory;
}

std::size_t projectionIndex(AcceptedFrameProjection projection) noexcept
{
    return static_cast<std::size_t>(projection);
}

bool alreadyApplied(const AcceptedFrameRecord& record,
                    AcceptedFrameProjection projection) noexcept
{
    switch (projection) {
    case AcceptedFrameProjection::TrackingMap:
        return record.applied.trackingMapOrdinal == record.commitOrdinal;
    case AcceptedFrameProjection::MotionHistory:
        return record.applied.motionHistoryOrdinal == record.commitOrdinal;
    case AcceptedFrameProjection::RecoveryMap:
        return record.applied.recoveryMapOrdinal == record.commitOrdinal;
    case AcceptedFrameProjection::OutputFusion:
        return record.applied.outputFusionOrdinal == record.commitOrdinal;
    }
    return false;
}

TrackingResult<AcceptedFrameRecord> failure(TrackingStatusCode status,
                                            const char* reason)
{
    return TrackingResult<AcceptedFrameRecord>::failure(
        status, "AcceptedFrameCommitCoordinator", reason);
}

} // namespace

AcceptedFrameCommitCoordinator::AcceptedFrameCommitCoordinator(AcceptedFrameStore& store)
    : store_(store)
{
}

TrackingResult<AcceptedFrameRecord> AcceptedFrameCommitCoordinator::commit(
    AcceptedFrameDraft draft,
    const std::vector<AcceptedFrameProjectionStage*>& projections)
{
    auto prepared = store_.prepare(std::move(draft));
    if (!prepared) {
        return prepared;
    }
    return applyPrepared(std::move(prepared.value), projections);
}

TrackingResult<AcceptedFrameRecord> AcceptedFrameCommitCoordinator::commitOwned(
    AcceptedFrameDraft draft,
    std::vector<std::unique_ptr<AcceptedFrameProjectionStage>> projections)
{
    if (pendingCommit_.has_value()) {
        return failure(TrackingStatusCode::InvalidInput,
                       "accepted-frame replay is required before another commit");
    }

    auto prepared = store_.prepare(std::move(draft));
    if (!prepared) {
        return prepared;
    }

    PendingCommit pending;
    pending.commitOrdinal = prepared.value.commitOrdinal;
    pending.projections = std::move(projections);
    pendingCommit_ = std::move(pending);
    return applyPending();
}

TrackingStatusCode AcceptedFrameCommitCoordinator::setPendingContinuation(
    uint64_t commitOrdinal,
    AcceptedFramePostCommitContinuation continuation)
{
    if (!pendingCommit_.has_value() || pendingCommit_->commitOrdinal != commitOrdinal ||
        !continuation) {
        return TrackingStatusCode::InvalidInput;
    }

    const auto record = store_.record(commitOrdinal);
    if (!record || !record.value.has_value() ||
        record.value->state != AcceptedFrameRecordState::Degraded) {
        return TrackingStatusCode::InvalidInput;
    }

    pendingCommit_->continuation = std::move(continuation);
    return TrackingStatusCode::Ok;
}

TrackingResult<AcceptedFrameRecord> AcceptedFrameCommitCoordinator::replayPending()
{
    if (!pendingCommit_.has_value()) {
        return failure(TrackingStatusCode::InvalidInput,
                       "no accepted-frame commit is pending replay");
    }

    auto prepared = store_.beginReplay(pendingCommit_->commitOrdinal);
    if (!prepared) {
        return prepared;
    }
    return applyPending();
}

bool AcceptedFrameCommitCoordinator::hasPendingCommit() const noexcept
{
    return pendingCommit_.has_value();
}

uint64_t AcceptedFrameCommitCoordinator::pendingCommitOrdinal() const noexcept
{
    return pendingCommit_.has_value() ? pendingCommit_->commitOrdinal : 0U;
}

const AcceptedFrameCommitReport& AcceptedFrameCommitCoordinator::lastReport() const noexcept
{
    return lastReport_;
}

TrackingResult<AcceptedFrameRecord> AcceptedFrameCommitCoordinator::replay(
    uint64_t commitOrdinal,
    const std::vector<AcceptedFrameProjectionStage*>& projections)
{
    auto prepared = store_.beginReplay(commitOrdinal);
    if (!prepared) {
        return prepared;
    }
    return applyPrepared(std::move(prepared.value), projections);
}

const AcceptedFrameStore& AcceptedFrameCommitCoordinator::store() const noexcept
{
    return store_;
}

TrackingResult<AcceptedFrameRecord> AcceptedFrameCommitCoordinator::applyPrepared(
    AcceptedFrameRecord record,
    const std::vector<AcceptedFrameProjectionStage*>& projections)
{
    lastReport_ = {};
    lastReport_.commitOrdinal = record.commitOrdinal;
    lastReport_.applied = record.applied;
    std::array<bool, 4> seen{};
    for (AcceptedFrameProjectionStage* const stage : projections) {
        if (stage == nullptr) {
            (void)store_.degrade(record.commitOrdinal);
            return failure(TrackingStatusCode::InvalidInput,
                           "accepted-frame projection stage is null");
        }
        const AcceptedFrameProjection projection = stage->projection();
        const std::size_t index = projectionIndex(projection);
        if (index >= seen.size() || seen[index]) {
            (void)store_.degrade(record.commitOrdinal);
            return failure(TrackingStatusCode::InvalidInput,
                           "accepted-frame projection must be unique");
        }
        seen[index] = true;
        if (alreadyApplied(record, projection)) {
            lastReport_.projectionStatuses[index] = TrackingStatusCode::Ok;
            if (projection == AcceptedFrameProjection::TrackingMap) {
                lastReport_.trackingMapIntegrated = stage->integrated();
            }
            continue;
        }
        const auto projectionStart = std::chrono::steady_clock::now();
        const TrackingStatusCode status = stage->apply(record);
        lastReport_.projectionSeconds[index] += std::chrono::duration<double>(
            std::chrono::steady_clock::now() - projectionStart).count();
        lastReport_.projectionStatuses[index] = status;
        if (projection == AcceptedFrameProjection::TrackingMap) {
            lastReport_.trackingMapIntegrated = stage->integrated();
        }
        if (isFailure(status)) {
            if (isCritical(projection)) {
                (void)store_.degrade(record.commitOrdinal);
            }
            return failure(status, "accepted-frame projection failed");
        }
        const TrackingStatusCode cursorStatus =
            store_.markProjectionApplied(record.commitOrdinal, projection);
        if (isFailure(cursorStatus)) {
            (void)store_.degrade(record.commitOrdinal);
            return failure(cursorStatus, "accepted-frame projection cursor rejected ordinal");
        }
        const auto updated = store_.record(record.commitOrdinal);
        if (updated && updated.value.has_value()) {
            record = *updated.value;
            lastReport_.applied = record.applied;
        }
    }

    if (!seen[projectionIndex(AcceptedFrameProjection::TrackingMap)] ||
        !seen[projectionIndex(AcceptedFrameProjection::MotionHistory)]) {
        (void)store_.degrade(record.commitOrdinal);
        return failure(TrackingStatusCode::InvalidInput,
                       "accepted-frame commit requires tracking-map and motion-history projections");
    }
    auto committed = store_.commit(record.commitOrdinal);
    if (committed) {
        lastReport_.applied = committed.value.applied;
        lastReport_.committed = true;
    }
    return committed;
}

TrackingResult<AcceptedFrameRecord> AcceptedFrameCommitCoordinator::applyPending()
{
    if (!pendingCommit_.has_value()) {
        return failure(TrackingStatusCode::InvalidInput,
                       "accepted-frame pending commit is missing");
    }

    const auto record = store_.record(pendingCommit_->commitOrdinal);
    if (!record || !record.value.has_value()) {
        return failure(TrackingStatusCode::InvalidInput,
                       "accepted-frame pending record is missing");
    }

    std::vector<AcceptedFrameProjectionStage*> projections;
    projections.reserve(pendingCommit_->projections.size());
    for (const auto& stage : pendingCommit_->projections) {
        projections.push_back(stage.get());
    }
    return completePending(applyPrepared(*record.value, projections));
}

TrackingResult<AcceptedFrameRecord> AcceptedFrameCommitCoordinator::completePending(
    TrackingResult<AcceptedFrameRecord> commitResult)
{
    if (!commitResult) {
        return commitResult;
    }

    if (pendingCommit_.has_value() && pendingCommit_->continuation) {
        const TrackingStatusCode continuationStatus =
            pendingCommit_->continuation(commitResult.value, lastReport_);
        pendingCommit_.reset();
        if (isFailure(continuationStatus)) {
            return failure(continuationStatus,
                           "accepted-frame post-commit continuation failed");
        }
        return commitResult;
    }
    pendingCommit_.reset();
    return commitResult;
}

} // namespace aidite::slam::tracking_v3
