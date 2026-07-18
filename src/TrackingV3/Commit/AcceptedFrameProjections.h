#pragma once

#include "TrackingV3/Commit/AcceptedFrameCommitCoordinator.h"
#include "TrackingV3/Commit/StateCommitStage.h"
#include "TrackingV3/Map/SurfaceMap.h"
#include "TrackingV3/Reference/TrackingReferenceMapService.h"

#include <cstddef>
#include <optional>

namespace aidite::slam::tracking_v3 {

// These adapters turn the remaining legacy map/history sinks into ordered
// AcceptedFrameStore projections. They do not own the sinks or the request.
class TrackingMapAcceptedFrameProjection final : public AcceptedFrameProjectionStage {
public:
    TrackingMapAcceptedFrameProjection(TrackingReferenceMapService* trackingMapService,
                                       SurfaceMap* surfaceMap,
                                       TrackingReferenceUpdateRequest request);

    AcceptedFrameProjection projection() const noexcept override;
    TrackingStatusCode apply(const AcceptedFrameRecord& record) override;
    bool integrated() const noexcept override;

    const std::optional<SurfaceMapUpdateResult>& updateResult() const noexcept;
    TrackingStatusCode lastStatus() const noexcept;
    int lastAppliedFrameId() const noexcept;
    bool lastAppliedFrameUsesAcceptedHandle() const noexcept;
    double elapsedSeconds() const noexcept;

private:
    TrackingReferenceMapService* trackingMapService_ = nullptr;
    SurfaceMap* surfaceMap_ = nullptr;
    TrackingReferenceUpdateRequest request_{};
    std::optional<SurfaceMapUpdateResult> updateResult_{};
    TrackingStatusCode lastStatus_ = TrackingStatusCode::NotImplemented;
    int lastAppliedFrameId_ = -1;
    bool lastAppliedFrameUsesAcceptedHandle_ = false;
    double elapsedSeconds_ = 0.0;
};

class MotionHistoryAcceptedFrameProjection final : public AcceptedFrameProjectionStage {
public:
    explicit MotionHistoryAcceptedFrameProjection(StateCommitStage& stateCommit);

    AcceptedFrameProjection projection() const noexcept override;
    TrackingStatusCode apply(const AcceptedFrameRecord& record) override;

    const std::optional<StateCommitResult>& commitResult() const noexcept;
    TrackingStatusCode lastStatus() const noexcept;
    int lastAppliedFrameId() const noexcept;
    std::size_t lastHistorySize() const noexcept;
    double elapsedSeconds() const noexcept;

private:
    StateCommitStage& stateCommit_;
    std::optional<StateCommitResult> commitResult_{};
    TrackingStatusCode lastStatus_ = TrackingStatusCode::NotImplemented;
    int lastAppliedFrameId_ = -1;
    std::size_t lastHistorySize_ = 0;
    double elapsedSeconds_ = 0.0;
};

// Production motion history is the committed AcceptedFrameStore itself. This
// projection supplies the legacy scheduler record without creating another
// mutable accepted-frame history.
class StoreMotionHistoryAcceptedFrameProjection final : public AcceptedFrameProjectionStage {
public:
    AcceptedFrameProjection projection() const noexcept override;
    TrackingStatusCode apply(const AcceptedFrameRecord& record) override;

    const std::optional<StateCommitResult>& commitResult() const noexcept;
    TrackingStatusCode lastStatus() const noexcept;
    int lastAppliedFrameId() const noexcept;
    std::size_t lastHistorySize() const noexcept;
    double elapsedSeconds() const noexcept;

private:
    std::optional<StateCommitResult> commitResult_{};
    TrackingStatusCode lastStatus_ = TrackingStatusCode::NotImplemented;
    int lastAppliedFrameId_ = -1;
    std::size_t lastHistorySize_ = 0;
    double elapsedSeconds_ = 0.0;
};

} // namespace aidite::slam::tracking_v3
