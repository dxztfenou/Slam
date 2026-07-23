#pragma once

#include "TrackingV3/Map/SurfaceMapTypes.h"
#include "TrackingV3/TrackingResult.h"

namespace aidite::slam::tracking_v3 {

class SurfaceMap {
public:
    virtual ~SurfaceMap() = default;

    virtual SurfaceMapBackendKind backendKind() const noexcept = 0;
    virtual const char* name() const noexcept = 0;
    virtual TrackingResult<SurfaceMapUpdateResult> integrate(const SurfaceMapIntegrationRequest& request) = 0;
    virtual TrackingResult<SurfaceMapReferenceResult> buildReference(const SurfaceMapReferenceRequest& request) = 0;
    virtual TrackingResult<SurfaceMapMeshResult> extractMesh()
    {
        return TrackingResult<SurfaceMapMeshResult>::failure(
            TrackingStatusCode::NotImplemented,
            name(),
            "surface map backend does not expose mesh extraction");
    }
};

} // namespace aidite::slam::tracking_v3
