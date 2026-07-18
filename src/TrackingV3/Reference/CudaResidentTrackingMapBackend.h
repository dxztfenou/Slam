#pragma once

#include "TrackingV3/Backend/CudaTsdfSurfaceState.h"
#include "TrackingV3/Reference/TrackingResidentMapBackend.h"

namespace aidite::slam::tracking_v3 {

class CudaResidentTrackingMapBackend final : public TrackingResidentMapBackend {
public:
    explicit CudaResidentTrackingMapBackend(CudaTsdfSurfaceState& state);

    TrackingReferenceMapBackendKind backendKind() const noexcept override;
    const char* name() const noexcept override;
    bool available() const noexcept override;
    TrackingResidentMapBackendSupport support() const noexcept override;

    TrackingResult<SurfaceMapUpdateResult> integrateAcceptedFrame(
        const SurfaceMapIntegrationRequest& request) override;

    TrackingResult<ReferenceResult> acquireReference(
        const SurfaceMapReferenceRequest& request) override;

    TrackingResult<SurfaceMapMeshResult> projectOutputSurface() override;

private:
    CudaTsdfSurfaceState& state_;
};

} // namespace aidite::slam::tracking_v3
