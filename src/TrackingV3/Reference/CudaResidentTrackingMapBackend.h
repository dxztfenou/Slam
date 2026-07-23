#pragma once

#include "TrackingV3/Backend/CudaTsdfSurfaceState.h"
#include "TrackingV3/Reference/TrackingResidentMapBackend.h"

namespace aidite::slam::tracking_v3 {

class CudaResidentTrackingMapBackend final : public TrackingResidentMapBackend {
public:
    explicit CudaResidentTrackingMapBackend(
        CudaTsdfSurfaceStateOptions options = {});
    explicit CudaResidentTrackingMapBackend(CudaTsdfSurfaceState& state);
    CudaResidentTrackingMapBackend(const CudaResidentTrackingMapBackend&) = delete;
    CudaResidentTrackingMapBackend& operator=(
        const CudaResidentTrackingMapBackend&) = delete;
    CudaResidentTrackingMapBackend(CudaResidentTrackingMapBackend&&) = delete;
    CudaResidentTrackingMapBackend& operator=(
        CudaResidentTrackingMapBackend&&) = delete;

    TrackingReferenceMapBackendKind backendKind() const noexcept override;
    const char* name() const noexcept override;
    bool available() const noexcept override;
    TrackingResidentMapBackendSupport support() const noexcept override;
    CudaTsdfSurfaceState& cudaState() noexcept;
    const CudaTsdfSurfaceState& cudaState() const noexcept;

    TrackingResult<SurfaceMapUpdateResult> integrateAcceptedFrame(
        const SurfaceMapIntegrationRequest& request) override;

    TrackingResult<ReferenceResult> acquireReference(
        const SurfaceMapReferenceRequest& request) override;

    TrackingResult<SurfaceMapMeshResult> projectOutputSurface() override;

private:
    CudaTsdfSurfaceState ownedState_{};
    CudaTsdfSurfaceState* state_ = &ownedState_;
};

} // namespace aidite::slam::tracking_v3
