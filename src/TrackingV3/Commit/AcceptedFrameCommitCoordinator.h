#pragma once

#include "TrackingV3/Commit/AcceptedFrameStore.h"

#include <array>
#include <functional>
#include <memory>
#include <optional>
#include <vector>

namespace aidite::slam::tracking_v3 {

class AcceptedFrameProjectionStage {
public:
    virtual ~AcceptedFrameProjectionStage() = default;

    virtual AcceptedFrameProjection projection() const noexcept = 0;
    virtual TrackingStatusCode apply(const AcceptedFrameRecord& record) = 0;
    virtual bool integrated() const noexcept
    {
        return false;
    }
};

struct AcceptedFrameCommitReport {
    uint64_t commitOrdinal = 0;
    AcceptedFrameProjectionCursor applied{};
    std::array<TrackingStatusCode, 4> projectionStatuses{
        TrackingStatusCode::NotImplemented,
        TrackingStatusCode::NotImplemented,
        TrackingStatusCode::NotImplemented,
        TrackingStatusCode::NotImplemented};
    std::array<double, 4> projectionSeconds{};
    bool trackingMapIntegrated = false;
    bool committed = false;
};

using AcceptedFramePostCommitContinuation = std::function<TrackingStatusCode(
    const AcceptedFrameRecord&,
    const AcceptedFrameCommitReport&)>;

// Runs every projection against one prepared ordinal. Tracking-map and
// motion-history are the commit barrier; an error there leaves the record
// degraded and unpublished until explicit replay.
class AcceptedFrameCommitCoordinator final {
public:
    explicit AcceptedFrameCommitCoordinator(AcceptedFrameStore& store);

    TrackingResult<AcceptedFrameRecord> commit(
        AcceptedFrameDraft draft,
        const std::vector<AcceptedFrameProjectionStage*>& projections);
    TrackingResult<AcceptedFrameRecord> replay(
        uint64_t commitOrdinal,
        const std::vector<AcceptedFrameProjectionStage*>& projections);
    TrackingResult<AcceptedFrameRecord> commitOwned(
        AcceptedFrameDraft draft,
        std::vector<std::unique_ptr<AcceptedFrameProjectionStage>> projections);
    TrackingStatusCode setPendingContinuation(
        uint64_t commitOrdinal,
        AcceptedFramePostCommitContinuation continuation);
    TrackingResult<AcceptedFrameRecord> replayPending();
    bool hasPendingCommit() const noexcept;
    uint64_t pendingCommitOrdinal() const noexcept;
    const AcceptedFrameCommitReport& lastReport() const noexcept;
    const AcceptedFrameStore& store() const noexcept;

private:
    TrackingResult<AcceptedFrameRecord> applyPrepared(
        AcceptedFrameRecord record,
        const std::vector<AcceptedFrameProjectionStage*>& projections);
    TrackingResult<AcceptedFrameRecord> applyPending();
    TrackingResult<AcceptedFrameRecord> completePending(
        TrackingResult<AcceptedFrameRecord> commitResult);

    struct PendingCommit {
        uint64_t commitOrdinal = 0;
        std::vector<std::unique_ptr<AcceptedFrameProjectionStage>> projections{};
        AcceptedFramePostCommitContinuation continuation{};
    };

    AcceptedFrameStore& store_;
    std::optional<PendingCommit> pendingCommit_{};
    AcceptedFrameCommitReport lastReport_{};
};

} // namespace aidite::slam::tracking_v3
