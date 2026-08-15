#include "TrackingV3/Commit/AcceptedFrameStore.h"

#include <algorithm>
#include <cstring>

namespace aidite::slam::tracking_v3 {
namespace {

TrackingResult<AcceptedFrameRecord> failure(TrackingStatusCode status,
                                            const char* reason)
{
    return TrackingResult<AcceptedFrameRecord>::failure(
        status, "AcceptedFrameStore", reason);
}

uint64_t appendFingerprint(uint64_t hash, uint64_t value) noexcept
{
    constexpr uint64_t kPrime = 1099511628211ULL;
    for (int byte = 0; byte < 8; ++byte) {
        hash ^= (value >> (byte * 8)) & 0xffULL;
        hash *= kPrime;
    }
    return hash;
}

uint64_t poseFingerprint(const Eigen::Matrix4f& pose) noexcept
{
    uint64_t hash = 1469598103934665603ULL;
    for (int row = 0; row < 4; ++row) {
        for (int col = 0; col < 4; ++col) {
            uint32_t bits = 0U;
            const float value = pose(row, col);
            static_assert(sizeof(bits) == sizeof(value));
            std::memcpy(&bits, &value, sizeof(bits));
            hash = appendFingerprint(hash, bits);
        }
    }
    return hash;
}

} // namespace

TrackingResult<AcceptedFrameRecord> AcceptedFrameStore::prepare(AcceptedFrameDraft draft)
{
    if (draft.frameId < 0 || draft.frame.frameId() != draft.frameId ||
        !draft.frame.handle() || !draft.frame.handle()->payloadOwner() ||
        draft.frame.handle()->storage().empty() ||
        draft.decision.type != TrackingDecisionType::Accepted || !draft.decision.poseValid) {
        return failure(TrackingStatusCode::InvalidInput,
                       "prepared accepted record requires a captured immutable frame handle");
    }
    if (!records_.empty() && draft.frameId <= records_.back().frameId) {
        return failure(TrackingStatusCode::InvalidInput,
                       "accepted frame ids must be strictly monotonic");
    }

    AcceptedFrameRecord record;
    record.commitOrdinal = summary_.nextCommitOrdinal++;
    record.frameId = draft.frameId;
    record.frame = std::move(draft.frame);
    record.pose = draft.pose;
    record.decision = std::move(draft.decision);
    record.metrics = std::move(draft.metrics);
    record.mapRequest = std::move(draft.mapRequest);
    record.recoveryEpisodeId = draft.recoveryEpisodeId;
    record.poseFingerprint = poseFingerprint(record.pose);
    uint64_t sequenceFingerprint = summary_.acceptedSequenceFingerprint;
    sequenceFingerprint = appendFingerprint(sequenceFingerprint,
                                            record.commitOrdinal);
    sequenceFingerprint = appendFingerprint(
        sequenceFingerprint,
        static_cast<uint64_t>(static_cast<uint32_t>(record.frameId)));
    sequenceFingerprint = appendFingerprint(sequenceFingerprint,
                                            record.recoveryEpisodeId);
    sequenceFingerprint = appendFingerprint(sequenceFingerprint,
                                            record.poseFingerprint);
    record.sequenceFingerprint = sequenceFingerprint;
    records_.push_back(record);
    ++summary_.preparedCount;
    return TrackingResult<AcceptedFrameRecord>::success(std::move(record));
}

TrackingStatusCode AcceptedFrameStore::markProjectionApplied(
    uint64_t commitOrdinal,
    AcceptedFrameProjection projection)
{
    AcceptedFrameRecord* const target = findMutable(commitOrdinal);
    if (target == nullptr) {
        return TrackingStatusCode::InvalidInput;
    }

    const bool criticalProjection =
        projection == AcceptedFrameProjection::TrackingMap ||
        projection == AcceptedFrameProjection::MotionHistory;
    if ((criticalProjection && target->state != AcceptedFrameRecordState::Prepared) ||
        (!criticalProjection && target->state != AcceptedFrameRecordState::Committed)) {
        return TrackingStatusCode::InvalidInput;
    }

    uint64_t& targetCursor = cursor(target->applied, projection);
    if (targetCursor == commitOrdinal) {
        return TrackingStatusCode::Ok;
    }
    const uint64_t priorCursor = cursor(summary_.applied, projection);
    if (commitOrdinal != priorCursor + 1U) {
        return TrackingStatusCode::InvalidInput;
    }
    targetCursor = commitOrdinal;
    cursor(summary_.applied, projection) = commitOrdinal;
    return TrackingStatusCode::Ok;
}

TrackingResult<AcceptedFrameRecord> AcceptedFrameStore::commit(uint64_t commitOrdinal)
{
    AcceptedFrameRecord* const target = findMutable(commitOrdinal);
    if (target == nullptr || target->state != AcceptedFrameRecordState::Prepared) {
        return failure(TrackingStatusCode::InvalidInput,
                       "only prepared accepted records can be committed");
    }
    if (!criticalProjectionsApplied(*target)) {
        return failure(TrackingStatusCode::ComputeFailed,
                       "critical accepted-frame projections have not caught up");
    }

    target->state = AcceptedFrameRecordState::Committed;
    ++summary_.committedCount;
    summary_.committedOrdinal = commitOrdinal;
    summary_.acceptedSequenceFingerprint = target->sequenceFingerprint;
    return TrackingResult<AcceptedFrameRecord>::success(*target);
}

TrackingStatusCode AcceptedFrameStore::degrade(uint64_t commitOrdinal)
{
    AcceptedFrameRecord* const target = findMutable(commitOrdinal);
    if (target == nullptr || target->state != AcceptedFrameRecordState::Prepared) {
        return TrackingStatusCode::InvalidInput;
    }
    target->state = AcceptedFrameRecordState::Degraded;
    ++summary_.degradedCount;
    return TrackingStatusCode::Ok;
}

TrackingResult<AcceptedFrameRecord> AcceptedFrameStore::beginReplay(uint64_t commitOrdinal)
{
    AcceptedFrameRecord* const target = findMutable(commitOrdinal);
    if (target == nullptr || target->state != AcceptedFrameRecordState::Degraded) {
        return failure(TrackingStatusCode::InvalidInput,
                       "only degraded accepted records can be replayed");
    }
    if (commitOrdinal != summary_.committedOrdinal + 1U) {
        return failure(TrackingStatusCode::InvalidInput,
                       "replay must resume at the next unpublished ordinal");
    }
    target->state = AcceptedFrameRecordState::Prepared;
    return TrackingResult<AcceptedFrameRecord>::success(*target);
}

TrackingResult<std::optional<AcceptedFrameRecord>> AcceptedFrameStore::lastCommitted() const
{
    if (summary_.committedOrdinal == 0U) {
        return TrackingResult<std::optional<AcceptedFrameRecord>>::success(std::nullopt);
    }
    const AcceptedFrameRecord* const committed = find(summary_.committedOrdinal);
    if (committed == nullptr || committed->state != AcceptedFrameRecordState::Committed) {
        return TrackingResult<std::optional<AcceptedFrameRecord>>::failure(
            TrackingStatusCode::ComputeFailed,
            "AcceptedFrameStore",
            "committed ordinal does not name a committed frame");
    }
    return TrackingResult<std::optional<AcceptedFrameRecord>>::success(*committed);
}

TrackingResult<std::optional<AcceptedFrameRecord>> AcceptedFrameStore::record(
    uint64_t commitOrdinal) const
{
    const AcceptedFrameRecord* const selected = find(commitOrdinal);
    return TrackingResult<std::optional<AcceptedFrameRecord>>::success(
        selected == nullptr ? std::nullopt : std::optional<AcceptedFrameRecord>(*selected));
}

std::vector<AcceptedFrameRecord> AcceptedFrameStore::committedRecords() const
{
    std::vector<AcceptedFrameRecord> result;
    result.reserve(static_cast<std::size_t>(summary_.committedOrdinal));
    for (const AcceptedFrameRecord& record : records_) {
        if (record.state == AcceptedFrameRecordState::Committed) {
            result.push_back(record);
        }
    }
    return result;
}

const AcceptedFrameStoreSummary& AcceptedFrameStore::summary() const noexcept
{
    return summary_;
}

uint64_t& AcceptedFrameStore::cursor(AcceptedFrameProjectionCursor& cursors,
                                     AcceptedFrameProjection projection) noexcept
{
    switch (projection) {
    case AcceptedFrameProjection::TrackingMap:
        return cursors.trackingMapOrdinal;
    case AcceptedFrameProjection::MotionHistory:
        return cursors.motionHistoryOrdinal;
    case AcceptedFrameProjection::RecoveryMap:
        return cursors.recoveryMapOrdinal;
    case AcceptedFrameProjection::OutputFusion:
        return cursors.outputFusionOrdinal;
    }
    return cursors.trackingMapOrdinal;
}

bool AcceptedFrameStore::criticalProjectionsApplied(const AcceptedFrameRecord& record) noexcept
{
    return record.applied.trackingMapOrdinal == record.commitOrdinal &&
           record.applied.motionHistoryOrdinal == record.commitOrdinal;
}

AcceptedFrameRecord* AcceptedFrameStore::findMutable(uint64_t commitOrdinal) noexcept
{
    const auto found = std::find_if(records_.begin(), records_.end(),
                                    [commitOrdinal](const AcceptedFrameRecord& record) {
                                        return record.commitOrdinal == commitOrdinal;
                                    });
    return found == records_.end() ? nullptr : &*found;
}

const AcceptedFrameRecord* AcceptedFrameStore::find(uint64_t commitOrdinal) const noexcept
{
    const auto found = std::find_if(records_.begin(), records_.end(),
                                    [commitOrdinal](const AcceptedFrameRecord& record) {
                                        return record.commitOrdinal == commitOrdinal;
                                    });
    return found == records_.end() ? nullptr : &*found;
}

} // namespace aidite::slam::tracking_v3
