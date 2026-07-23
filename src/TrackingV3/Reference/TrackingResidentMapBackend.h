#pragma once

#include "TrackingV3/Reference/TrackingReferenceMapService.h"

namespace aidite::slam::tracking_v3 {

struct TrackingResidentMapBackendSupport {
    TrackingReferenceMapBackendKind backendKind =
        TrackingReferenceMapBackendKind::CpuLegacyAdapter;
    SurfaceMapBackendKind surfaceBackendKind = SurfaceMapBackendKind::None;
    FrameResidency preferredResidency = FrameResidency::HostOnly;
    bool cpuFallbackAvailable = true;
    bool acceptedFrameIntegration = false;
    bool trackingReferenceQuery = false;
    bool guideReferenceProjection = false;
    bool outputFusionProjection = false;
};

class TrackingResidentMapBackend {
public:
    virtual ~TrackingResidentMapBackend() = default;

    virtual TrackingReferenceMapBackendKind backendKind() const noexcept = 0;
    virtual const char* name() const noexcept = 0;
    virtual bool available() const noexcept = 0;

    virtual TrackingResidentMapBackendSupport support() const noexcept
    {
        TrackingResidentMapBackendSupport result;
        result.backendKind = backendKind();
        result.acceptedFrameIntegration = available();
        result.trackingReferenceQuery = available();
        return result;
    }

    virtual TrackingResult<SurfaceMapUpdateResult> integrateAcceptedFrame(
        const SurfaceMapIntegrationRequest& request) = 0;

    virtual TrackingResult<ReferenceResult> acquireReference(
        const SurfaceMapReferenceRequest& request) = 0;

    virtual TrackingResult<SurfaceMapMeshResult> projectOutputSurface()
    {
        return TrackingResult<SurfaceMapMeshResult>::failure(
            TrackingStatusCode::NotImplemented,
            name(),
            "resident map backend does not expose output projection");
    }
};

} // namespace aidite::slam::tracking_v3
