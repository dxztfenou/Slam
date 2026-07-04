#include "TrackingV3/Reference/SurfaceMapReferenceProvider.h"

namespace aidite::slam::tracking_v3 {

SurfaceMapReferenceProvider::SurfaceMapReferenceProvider(SurfaceMap& surfaceMap)
    : surfaceMap_(surfaceMap)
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
    mapRequest.guideFrameAvailable = request.guideFrameAvailable;
    mapRequest.forceUnguidedRaycast = request.forceUnguidedRaycast;
    mapRequest.allowReferenceRescue = request.allowReferenceRescue;
    mapRequest.referenceSource = request.source == ReferenceSource::None
        ? ReferenceSource::ProjectiveMapAssociation
        : request.source;

    auto mapReference = surfaceMap_.buildReference(mapRequest);
    if (mapReference) {
        return TrackingResult<ReferenceResult>::success(mapReference.value.reference);
    }

    if (mapReference.code == TrackingStatusCode::InvalidInput) {
        ReferenceResult bootstrapReference;
        bootstrapReference.frameId = request.frameId;
        bootstrapReference.source = ReferenceSource::Cached;
        bootstrapReference.referenceView = &surfaceMap_;
        bootstrapReference.surfaceMap = &surfaceMap_;
        bootstrapReference.quality.validCount = 0;
        bootstrapReference.quality.overlap = 1.0;
        return TrackingResult<ReferenceResult>::success(bootstrapReference);
    }

    auto failure = TrackingResult<ReferenceResult>::failure(mapReference.code,
                                                            "SurfaceMapReferenceProvider",
                                                            mapReference.error.reason,
                                                            mapReference.error.legacyCode);
    failure.value = mapReference.value.reference;
    return failure;
}

} // namespace aidite::slam::tracking_v3
