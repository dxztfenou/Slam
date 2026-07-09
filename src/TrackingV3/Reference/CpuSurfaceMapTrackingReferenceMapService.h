#pragma once

#include "TrackingV3/Map/SurfaceMap.h"
#include "TrackingV3/Reference/TrackingReferenceMapService.h"

namespace aidite::slam::tracking_v3 {

class CpuSurfaceMapTrackingReferenceMapService final
    : public TrackingReferenceMapService {
public:
    explicit CpuSurfaceMapTrackingReferenceMapService(SurfaceMap& surfaceMap);

    TrackingReferenceMapBackendKind backendKind() const noexcept override;
    const char* name() const noexcept override;

    TrackingResult<SurfaceMapUpdateResult> updateAcceptedFrame(
        const TrackingReferenceUpdateRequest& request) override;

    TrackingResult<ReferenceResult> acquireReference(
        const SurfaceMapReferenceRequest& request) override;

    TrackingResult<SurfaceMapMeshResult> extractFinalMesh() override;

    const TrackingReferenceServiceStats& stats() const noexcept override;

private:
    SurfaceMap& surfaceMap_;
    TrackingReferenceServiceStats stats_{};
};

} // namespace aidite::slam::tracking_v3
