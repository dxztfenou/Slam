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

bool isSkippableOutputFusionInput(const TrackingResult<SurfaceMapUpdateResult>& update)
{
    return update.code == TrackingStatusCode::InvalidInput &&
           update.error.reason.find(
               "legacy TSDF integration received no valid points") !=
               std::string::npos;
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
AcceptedFrameStoreMapProjection::catchUp()
{
    const auto start = std::chrono::steady_clock::now();
    const uint64_t committedOrdinal = store_.summary().committedOrdinal;
    SurfaceMapUpdateResult lastUpdate;
    lastUpdate.backendKind = map_.backendKind();
    lastUpdate.status = TrackingStatusCode::Ok;

    while (stats_.consumedCommitOrdinal < committedOrdinal) {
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
    const auto update = map_.integrate(request.value);
    if (!update) {
        if (projection_ == AcceptedFrameProjection::OutputFusion &&
            isSkippableOutputFusionInput(update)) {
            const TrackingStatusCode cursorStatus =
                store_.markProjectionApplied(record.commitOrdinal, projection_);
            if (cursorStatus != TrackingStatusCode::Ok) {
                return projectionFailure(cursorStatus,
                                         "AcceptedFrameStoreMapProjection",
                                         "failed to advance projection cursor");
            }
            stats_.consumedCommitOrdinal = record.commitOrdinal;
            stats_.lastConsumedFrameId = record.frameId;
            SurfaceMapUpdateResult skippedUpdate;
            skippedUpdate.backendKind = map_.backendKind();
            skippedUpdate.status = update.code;
            skippedUpdate.integrated = false;
            skippedUpdate.integratedPointCount = 0;
            stats_.lastConsumedRecoveryEpisodeId = record.recoveryEpisodeId;
            stats_.lastConsumedPoseFingerprint = record.poseFingerprint;
            stats_.lastConsumedSequenceFingerprint = record.sequenceFingerprint;
            stats_.lastUpdateStatus = skippedUpdate.status;
            stats_.lastUpdateIntegrated = skippedUpdate.integrated;
            stats_.lastUpdateIntegratedPointCount =
                skippedUpdate.integratedPointCount;
            return TrackingResult<SurfaceMapUpdateResult>::success(
                std::move(skippedUpdate));
        }
        return update;
    }
    const TrackingStatusCode cursorStatus =
        store_.markProjectionApplied(record.commitOrdinal, projection_);
    if (cursorStatus != TrackingStatusCode::Ok) {
        return projectionFailure(cursorStatus,
                                 "AcceptedFrameStoreMapProjection",
                                 "failed to advance projection cursor");
    }

    ++stats_.integrationSuccessCount;
    stats_.consumedCommitOrdinal = record.commitOrdinal;
    stats_.lastConsumedFrameId = record.frameId;
    stats_.lastConsumedRecoveryEpisodeId = record.recoveryEpisodeId;
    stats_.lastConsumedPoseFingerprint = record.poseFingerprint;
    stats_.lastConsumedSequenceFingerprint = record.sequenceFingerprint;
    stats_.lastUpdateStatus = update.value.status;
    stats_.lastUpdateIntegrated = update.value.integrated;
    stats_.lastUpdateIntegratedPointCount = update.value.integratedPointCount;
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
    const auto caughtUp = catchUp();
    if (!caughtUp) {
        return withProjectionFailure<SurfaceMapReferenceResult>(
            caughtUp.code, name(), caughtUp.error.reason);
    }
    return map().buildReference(request);
}

TrackingResult<SurfaceMapMeshResult> RecoveryMapProjection::extractMesh()
{
    const auto caughtUp = catchUp();
    if (!caughtUp) {
        return withProjectionFailure<SurfaceMapMeshResult>(
            caughtUp.code, name(), caughtUp.error.reason);
    }
    return map().extractMesh();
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
