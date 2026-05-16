#pragma once

#include "TrackingV3/Map/SurfaceMap.h"

namespace aidite::slam::tracking_v3 {

class NullSurfaceMap final : public SurfaceMap {
public:
    SurfaceMapBackendKind backendKind() const noexcept override;
    const char* name() const noexcept override;
    TrackingResult<SurfaceMapUpdateResult> integrate(const SurfaceMapIntegrationRequest& request) override;
    TrackingResult<SurfaceMapReferenceResult> buildReference(const SurfaceMapReferenceRequest& request) override;
};

} // namespace aidite::slam::tracking_v3
