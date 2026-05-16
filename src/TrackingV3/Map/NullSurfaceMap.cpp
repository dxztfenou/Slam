#include "TrackingV3/Map/NullSurfaceMap.h"

namespace aidite::slam::tracking_v3 {

SurfaceMapBackendKind NullSurfaceMap::backendKind() const noexcept
{
    return SurfaceMapBackendKind::None;
}

const char* NullSurfaceMap::name() const noexcept
{
    return "NullSurfaceMap";
}

TrackingResult<SurfaceMapUpdateResult> NullSurfaceMap::integrate(const SurfaceMapIntegrationRequest& request)
{
    SurfaceMapUpdateResult update;
    update.backendKind = SurfaceMapBackendKind::None;
    update.status = TrackingStatusCode::NotImplemented;
    update.frameId = request.frame != nullptr ? request.frame->frameId() : -1;

    auto failure = TrackingResult<SurfaceMapUpdateResult>::failure(TrackingStatusCode::NotImplemented,
                                                                   name(),
                                                                   "surface map integration is not implemented");
    failure.value = update;
    return failure;
}

TrackingResult<SurfaceMapReferenceResult> NullSurfaceMap::buildReference(const SurfaceMapReferenceRequest&)
{
    SurfaceMapReferenceResult reference;
    reference.backendKind = SurfaceMapBackendKind::None;
    reference.status = TrackingStatusCode::NotImplemented;
    reference.reference.source = ReferenceSource::None;

    auto failure = TrackingResult<SurfaceMapReferenceResult>::failure(TrackingStatusCode::NotImplemented,
                                                                      name(),
                                                                      "surface map reference is not implemented");
    failure.value = reference;
    return failure;
}

} // namespace aidite::slam::tracking_v3
