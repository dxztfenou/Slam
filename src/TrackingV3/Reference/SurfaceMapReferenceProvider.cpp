#include "TrackingV3/Reference/SurfaceMapReferenceProvider.h"

namespace aidite::slam::tracking_v3 {

SurfaceMapReferenceProvider::SurfaceMapReferenceProvider(SurfaceMap& surfaceMap)
    : ownedService_(std::make_unique<CpuSurfaceMapTrackingReferenceMapService>(
          surfaceMap))
    , service_(ownedService_.get())
{
}

SurfaceMapReferenceProvider::SurfaceMapReferenceProvider(
    TrackingReferenceMapService& service)
    : service_(&service)
{
}

TrackingResult<ReferenceResult> SurfaceMapReferenceProvider::buildReference(const ReferenceRequest& request)
{
    SurfaceMapReferenceRequest mapRequest;
    mapRequest.frameId = request.frameId;
    mapRequest.frame = request.frame;
    mapRequest.predictedPose = request.predictedPose;
    mapRequest.predictedPoseValid = request.predictedPoseValid;
    mapRequest.predictedPoseSource = request.predictedPoseSource;
    mapRequest.predictedPoseConfidence = request.predictedPoseConfidence;
    mapRequest.lastAcceptedPose = request.lastAcceptedPose;
    mapRequest.lastAcceptedPoseValid = request.lastAcceptedPoseValid;
    mapRequest.lastAcceptedFrameId = request.lastAcceptedFrameId;
    mapRequest.lastAcceptedFrame = request.lastAcceptedFrame;
    mapRequest.lastAcceptedAnchorSource = request.lastAcceptedAnchorSource;
    mapRequest.acceptedStateFrameId = request.acceptedStateFrameId;
    mapRequest.referenceAnchorFrameId = request.referenceAnchorFrameId;
    mapRequest.committedAcceptedFrameId = request.committedAcceptedFrameId;
    mapRequest.guideFrameAvailable = request.guideFrameAvailable;
    mapRequest.forceUnguidedRaycast = request.forceUnguidedRaycast;
    mapRequest.allowReferenceRescue = request.allowReferenceRescue;
    mapRequest.requireNativeLegacyReference =
        request.requireNativeLegacyReference;
    mapRequest.referenceSource = request.source == ReferenceSource::None
        ? ReferenceSource::ProjectiveMapAssociation
        : request.source;

    if (service_ == nullptr) {
        auto failure = TrackingResult<ReferenceResult>::failure(
            TrackingStatusCode::InvalidInput,
            "SurfaceMapReferenceProvider",
            "tracking reference map service is missing");
        failure.value.frameId = request.frameId;
        return failure;
    }

    return service_->acquireReference(mapRequest);
}

} // namespace aidite::slam::tracking_v3
