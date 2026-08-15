#pragma once

#include "TrackingV3/Map/SurfaceMapTypes.h"
#include "TrackingV3/Surface/SurfaceFrame.h"
#include "TrackingV3/TrackingResult.h"
#include "TrackingV3/TrackingTypes.h"

#include <cstdint>
#include <optional>
#include <vector>

namespace aidite::slam::tracking_v3 {

enum class AcceptedFrameRecordState : uint8_t {
    Prepared,
    Committed,
    Degraded,
};

enum class AcceptedFrameProjection : uint8_t {
    TrackingMap,
    MotionHistory,
    RecoveryMap,
    OutputFusion,
};

struct AcceptedFrameProjectionCursor {
    uint64_t trackingMapOrdinal = 0;
    uint64_t motionHistoryOrdinal = 0;
    uint64_t recoveryMapOrdinal = 0;
    uint64_t outputFusionOrdinal = 0;
};

struct AcceptedFrameDraft {
    int frameId = -1;
    SurfaceFrame frame{};
    Eigen::Matrix4f pose = Eigen::Matrix4f::Identity();
    TrackingDecision decision{};
    TrackingMetrics metrics{};
    // Captures map-relevant decision evidence once. Projections always rebind
    // its frame pointer to the immutable record frame before consuming it.
    SurfaceMapIntegrationRequest mapRequest{};
    uint64_t recoveryEpisodeId = 0;
};

struct AcceptedFrameRecord {
    uint64_t commitOrdinal = 0;
    int frameId = -1;
    SurfaceFrame frame{};
    Eigen::Matrix4f pose = Eigen::Matrix4f::Identity();
    TrackingDecision decision{};
    TrackingMetrics metrics{};
    SurfaceMapIntegrationRequest mapRequest{};
    uint64_t recoveryEpisodeId = 0;
    uint64_t poseFingerprint = 0;
    uint64_t sequenceFingerprint = 0;
    AcceptedFrameRecordState state = AcceptedFrameRecordState::Prepared;
    AcceptedFrameProjectionCursor applied{};
};

struct AcceptedFrameStoreSummary {
    uint64_t nextCommitOrdinal = 1;
    uint64_t committedOrdinal = 0;
    std::size_t preparedCount = 0;
    std::size_t committedCount = 0;
    std::size_t degradedCount = 0;
    uint64_t acceptedSequenceFingerprint = 0;
    AcceptedFrameProjectionCursor applied{};
};

// The session's only accepted-frame history. A record becomes externally
// visible only after the tracking-map and motion-history projections consume
// its ordinal. Recovery/output cursors may lag but never invent history.
class AcceptedFrameStore final {
public:
    TrackingResult<AcceptedFrameRecord> prepare(AcceptedFrameDraft draft);
    TrackingStatusCode markProjectionApplied(uint64_t commitOrdinal,
                                              AcceptedFrameProjection projection);
    TrackingResult<AcceptedFrameRecord> commit(uint64_t commitOrdinal);
    TrackingStatusCode degrade(uint64_t commitOrdinal);
    TrackingResult<AcceptedFrameRecord> beginReplay(uint64_t commitOrdinal);

    TrackingResult<std::optional<AcceptedFrameRecord>> lastCommitted() const;
    TrackingResult<std::optional<AcceptedFrameRecord>> record(uint64_t commitOrdinal) const;
    std::vector<AcceptedFrameRecord> committedRecords() const;
    const AcceptedFrameStoreSummary& summary() const noexcept;

private:
    static uint64_t& cursor(AcceptedFrameProjectionCursor& cursors,
                            AcceptedFrameProjection projection) noexcept;
    static bool criticalProjectionsApplied(const AcceptedFrameRecord& record) noexcept;
    AcceptedFrameRecord* findMutable(uint64_t commitOrdinal) noexcept;
    const AcceptedFrameRecord* find(uint64_t commitOrdinal) const noexcept;

    std::vector<AcceptedFrameRecord> records_{};
    AcceptedFrameStoreSummary summary_{};
};

} // namespace aidite::slam::tracking_v3
