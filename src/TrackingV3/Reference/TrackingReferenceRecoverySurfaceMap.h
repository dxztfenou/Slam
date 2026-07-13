#pragma once

#include "TrackingV3/Map/SurfaceMap.h"
#include "TrackingV3/Reference/TrackingReferenceMapService.h"

namespace aidite::slam::tracking_v3 {

class TrackingReferenceRecoverySurfaceMap final : public SurfaceMap {
public:
    explicit TrackingReferenceRecoverySurfaceMap(
        TrackingReferenceMapService& service) noexcept;

    SurfaceMapBackendKind backendKind() const noexcept override;
    const char* name() const noexcept override;

    TrackingResult<SurfaceMapUpdateResult> integrate(
        const SurfaceMapIntegrationRequest& request) override;
    TrackingResult<SurfaceMapReferenceResult> buildReference(
        const SurfaceMapReferenceRequest& request) override;
    TrackingResult<SurfaceMapMeshResult> extractMesh() override;

private:
    TrackingReferenceMapService& service_;
};

} // namespace aidite::slam::tracking_v3
