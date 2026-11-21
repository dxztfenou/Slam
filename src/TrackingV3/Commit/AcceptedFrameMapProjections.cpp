#include "TrackingV3/Commit/AcceptedFrameMapProjections.h"

#include <chrono>
#include <string>
#include <utility>

namespace aidite::slam::tracking_v3 {
namespace {

TrackingResult<SurfaceMapUpdateResult> projectionFailure(
    TrackingStatusCode status,
    const char* component,
    const std::string& reason)
{
    return TrackingResult<SurfaceMapUpdateResult>::failure(status, component, reason);
}

TrackingResult<SurfaceMapIntegrationRequest> makeReplayRequest(
    const AcceptedFrameRecord& record,
    SurfaceMapIntegrationAttribution attribution)
{
    if (!record.frame.handle() || !record.frame.handle()->payloadOwner() ||
        record.frame.handle()->storage().empty() ||
        !record.decision.poseValid) {
        return TrackingResult<SurfaceMapIntegrationRequest>::failure(
            TrackingStatusCode::InvalidInput,
            "AcceptedFrameStoreMapProjection",
            "committed record does not carry a valid immutable frame handle");
    }

    SurfaceMapIntegrationRequest request = record.mapRequest;
    request.frame = &record.frame;
    request.frameToMapPose = record.pose;
    request.poseValid = true;
    request.integrationMode = SurfaceMapIntegrationMode::Full;
    request.attribution = attribution;
    request.orderedReferenceFrame = nullptr;
    request.orderedReferencePose = Eigen::Matrix4f::Identity();
    request.orderedReferencePoseValid = false;
    request.orderedReferenceNativeView = nullptr;
    request.orderedReferenceNativeViewKind = ReferenceNativeViewKind::None;
    return TrackingResult<SurfaceMapIntegrationRequest>::success(std::move(request));
}

template <typename T>
TrackingResult<T> withProjectionFailure(TrackingStatusCode status,
                                        const char* component,
                                        const std::string& reason)
{
    return TrackingResult<T>::failure(status, component, reason);
}

} // namespace

AcceptedFrameStoreMapProjection::AcceptedFrameStoreMapProjection(
    AcceptedFrameStore& store,
    SurfaceMap& map,
    AcceptedFrameProjection projection,
    SurfaceMapIntegrationAttribution attribution)
    : store_(store)
    , map_(map)
    , projection_(projection)
    , attribution_(attribution)
{
}

TrackingResult<SurfaceMapUpdateResult>
AcceptedFrameStoreMapProjection::catchUp(const std::atomic_bool* cancelled)
{
    const auto start = std::chrono::steady_clock::now();
    const uint64_t committedOrdinal = store_.summary().committedOrdinal;
    SurfaceMapUpdateResult lastUpdate;
    lastUpdate.backendKind = map_.backendKind();
    lastUpdate.status = TrackingStatusCode::Ok;

    while (stats_.consumedCommitOrdinal < committedOrdinal) {
        if (cancelled && cancelled->load()) {
            stats_.catchUpSeconds += std::chrono::duration<double>(
                std::chrono::steady_clock::now() - start).count();
            return projectionFailure(TrackingStatusCode::Cancelled,
                "AcceptedFrameStoreMapProjection", "recovery replay was paused");
        }
        const uint64_t nextOrdinal = stats_.consumedCommitOrdinal + 1U;
        const auto record = store_.record(nextOrdinal);
        if (!record || !record.value.has_value() ||
            record.value->state != AcceptedFrameRecordState::Committed) {
            stats_.catchUpSeconds += std::chrono::duration<double>(
                std::chrono::steady_clock::now() - start).count();
            return projectionFailure(TrackingStatusCode::ComputeFailed,
                                     "AcceptedFrameStoreMapProjection",
                                     "projection cursor names a non-committed record");
        }

        const auto update = consumeRecord(record.value.value());
        if (!update) {
            stats_.catchUpSeconds += std::chrono::duration<double>(
                std::chrono::steady_clock::now() - start).count();
            return update;
        }
        lastUpdate = update.value;
    }

    stats_.catchUpSeconds += std::chrono::duration<double>(
        std::chrono::steady_clock::now() - start).count();
    return TrackingResult<SurfaceMapUpdateResult>::success(std::move(lastUpdate));
}

uint64_t AcceptedFrameStoreMapProjection::consumedCommitOrdinal() const noexcept
{
    return stats_.consumedCommitOrdinal;
}

const AcceptedFrameStoreProjectionStats&
AcceptedFrameStoreMapProjection::stats() const noexcept
{
    return stats_;
}

TrackingResult<SurfaceMapUpdateResult>
AcceptedFrameStoreMapProjection::consumeRecord(const AcceptedFrameRecord& record)
{
    const auto request = makeReplayRequest(record, attribution_);
    if (!request) {
        return projectionFailure(request.code,
                                 "AcceptedFrameStoreMapProjection",
                                 request.error.reason);
    }

    ++stats_.integrationAttemptCount;
    auto update = map_.integrate(request.value);
    // A tracked pose may have no usable samples for this volume. Replaying it
    // again cannot add geometry and would strand later committed records.
    const bool skippedInput = isEmptySurfaceMapInput(update);
    if (!update && !skippedInput) {
        return update;
    }
    const TrackingStatusCode cursorStatus =
        store_.markProjectionApplied(record.commitOrdinal, projection_);
    if (cursorStatus != TrackingStatusCode::Ok) {
        return projectionFailure(cursorStatus,
                                 "AcceptedFrameStoreMapProjection",
                                 "failed to advance projection cursor");
    }

    if (skippedInput) {
        ++stats_.integrationSkippedInputCount;
    } else {
        ++stats_.integrationSuccessCount;
    }
    stats_.consumedCommitOrdinal = record.commitOrdinal;
    stats_.lastConsumedFrameId = record.frameId;
    stats_.lastConsumedRecoveryEpisodeId = record.recoveryEpisodeId;
    stats_.lastConsumedPoseFingerprint = record.poseFingerprint;
    stats_.lastConsumedSequenceFingerprint = record.sequenceFingerprint;
    stats_.lastUpdateStatus = update.value.status;
    stats_.lastUpdateIntegrated = update.value.integrated;
    stats_.lastUpdateIntegratedPointCount = update.value.integratedPointCount;
    if (skippedInput) {
        return TrackingResult<SurfaceMapUpdateResult>::success(std::move(update.value));
    }
    return update;
}

SurfaceMap& AcceptedFrameStoreMapProjection::map() noexcept
{
    return map_;
}

const SurfaceMap& AcceptedFrameStoreMapProjection::map() const noexcept
{
    return map_;
}

RecoveryMapProjection::RecoveryMapProjection(AcceptedFrameStore& store,
                                             SurfaceMap& recoveryMap)
    : AcceptedFrameStoreMapProjection(
          store,
          recoveryMap,
          AcceptedFrameProjection::RecoveryMap,
          SurfaceMapIntegrationAttribution::TrackingReferenceOther)
{
}

SurfaceMapBackendKind RecoveryMapProjection::backendKind() const noexcept
{
    return map().backendKind();
}

const char* RecoveryMapProjection::name() const noexcept
{
    return "RecoveryMapProjection";
}

TrackingResult<SurfaceMapUpdateResult>
RecoveryMapProjection::integrate(const SurfaceMapIntegrationRequest&)
{
    return projectionFailure(TrackingStatusCode::InvalidInput,
                             name(),
                             "recovery projection only consumes AcceptedFrameStore");
}

TrackingResult<SurfaceMapReferenceResult>
RecoveryMapProjection::buildReference(const SurfaceMapReferenceRequest& request)
{
    const auto caughtUp = catchUp(&cancelled_);
    if (!caughtUp) {
        return withProjectionFailure<SurfaceMapReferenceResult>(
            caughtUp.code, name(), caughtUp.error.reason);
    }
    if (cancelled_.load()) {
        return withProjectionFailure<SurfaceMapReferenceResult>(
            TrackingStatusCode::Cancelled, name(), "native reference was paused");
    }
    return map().buildReference(request);
}

TrackingResult<SurfaceMapMeshResult> RecoveryMapProjection::extractMesh()
{
    const auto caughtUp = catchUp(&cancelled_);
    if (!caughtUp) {
        return withProjectionFailure<SurfaceMapMeshResult>(
            caughtUp.code, name(), caughtUp.error.reason);
    }
    if (cancelled_.load()) {
        return withProjectionFailure<SurfaceMapMeshResult>(
            TrackingStatusCode::Cancelled, name(), "recovery extraction was paused");
    }
    return map().extractMesh();
}

void RecoveryMapProjection::setCancelled(bool cancelled) noexcept
{
    cancelled_.store(cancelled);
}

const SurfaceMap& RecoveryMapProjection::projectedMap() const noexcept
{
    return map();
}

OutputFusionProjection::OutputFusionProjection(AcceptedFrameStore& store,
                                               SurfaceMap& outputMap)
    : AcceptedFrameStoreMapProjection(store,
                                      outputMap,
                                      AcceptedFrameProjection::OutputFusion,
                                      SurfaceMapIntegrationAttribution::FinalFusion)
{
}

TrackingResult<SurfaceMapMeshResult> OutputFusionProjection::extractFinalMesh()
{
    const auto caughtUp = catchUp();
    if (!caughtUp) {
        return withProjectionFailure<SurfaceMapMeshResult>(
            caughtUp.code,
            "OutputFusionProjection",
            caughtUp.error.reason);
    }
    return map().extractMesh();
}

} // namespace aidite::slam::tracking_v3
