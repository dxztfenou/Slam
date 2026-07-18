#pragma once

#include "TrackingV3/Reference/TrackingReferenceMapService.h"

namespace aidite::slam::tracking_v3 {

class TrackingResidentMapBackend {
public:
    virtual ~TrackingResidentMapBackend() = default;

    virtual TrackingReferenceMapBackendKind backendKind() const noexcept = 0;
    virtual const char* name() const noexcept = 0;
    virtual bool available() const noexcept = 0;

    virtual TrackingResult<SurfaceMapUpdateResult> integrateAcceptedFrame(
        const SurfaceMapIntegrationRequest& request) = 0;

    virtual TrackingResult<ReferenceResult> acquireReference(
        const SurfaceMapReferenceRequest& request) = 0;
};

} // namespace aidite::slam::tracking_v3
