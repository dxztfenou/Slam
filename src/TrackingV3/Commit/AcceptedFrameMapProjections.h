#pragma once

#include "TrackingV3/Commit/AcceptedFrameStore.h"
#include "TrackingV3/Map/SurfaceMap.h"

#include <cstdint>
#include <atomic>
#include <optional>

namespace aidite::slam::tracking_v3 {

struct AcceptedFrameStoreProjectionStats {
    uint64_t consumedCommitOrdinal = 0;
    int integrationAttemptCount = 0;
    int integrationSuccessCount = 0;
    int integrationSkippedInputCount = 0;
    int lastConsumedFrameId = -1;
    uint64_t lastConsumedRecoveryEpisodeId = 0;
    uint64_t lastConsumedPoseFingerprint = 0;
    uint64_t lastConsumedSequenceFingerprint = 0;
    TrackingStatusCode lastUpdateStatus = TrackingStatusCode::NotImplemented;
    bool lastUpdateIntegrated = false;
    std::size_t lastUpdateIntegratedPointCount = 0;
    double catchUpSeconds = 0.0;
};

// Replays committed records from the session's sole accepted-frame history.
// The projection never retains frames: every request is rebuilt from the
// record's immutable FrameHandle immediately before backend consumption.
class AcceptedFrameStoreMapProjection {
public:
    TrackingResult<SurfaceMapUpdateResult> catchUp(const std::atomic_bool* cancelled = nullptr);
    uint64_t consumedCommitOrdinal() const noexcept;
    const AcceptedFrameStoreProjectionStats& stats() const noexcept;

protected:
    AcceptedFrameStoreMapProjection(AcceptedFrameStore& store,
                                    SurfaceMap& map,
                                    AcceptedFrameProjection projection,
                                    SurfaceMapIntegrationAttribution attribution);

    TrackingResult<SurfaceMapUpdateResult> consumeRecord(
        const AcceptedFrameRecord& record);
    SurfaceMap& map() noexcept;
    const SurfaceMap& map() const noexcept;

private:
    AcceptedFrameStore& store_;
    SurfaceMap& map_;
    AcceptedFrameProjection projection_;
    SurfaceMapIntegrationAttribution attribution_;
    AcceptedFrameStoreProjectionStats stats_{};
};

// Dedicated native recovery reference cache. It is a SurfaceMap only because
// the frozen ReLOC adapter accepts that boundary; its accepted input comes
// exclusively from AcceptedFrameStore.
class RecoveryMapProjection final : public SurfaceMap,
                                    public AcceptedFrameStoreMapProjection {
public:
    RecoveryMapProjection(AcceptedFrameStore& store, SurfaceMap& recoveryMap);

    SurfaceMapBackendKind backendKind() const noexcept override;
    const char* name() const noexcept override;
    TrackingResult<SurfaceMapUpdateResult> integrate(
        const SurfaceMapIntegrationRequest& request) override;
    TrackingResult<SurfaceMapReferenceResult> buildReference(
        const SurfaceMapReferenceRequest& request) override;
    TrackingResult<SurfaceMapMeshResult> extractMesh() override;
    void setCancelled(bool cancelled) noexcept;
    const SurfaceMap& projectedMap() const noexcept;

private:
    std::atomic_bool cancelled_{false};
};

// Final-mesh producer. It catches the output projection up to the committed
// head before extraction and records exactly which ordinal was consumed.
class OutputFusionProjection final : public AcceptedFrameStoreMapProjection {
public:
    OutputFusionProjection(AcceptedFrameStore& store, SurfaceMap& outputMap);

    TrackingResult<SurfaceMapMeshResult> extractFinalMesh();
};

} // namespace aidite::slam::tracking_v3
