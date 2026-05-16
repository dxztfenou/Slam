#pragma once

#include "TrackingV3/Surface/SurfaceFrame.h"
#include "TrackingV3/TrackingStatusCode.h"
#include "TrackingV3/TrackingTypes.h"

#include <cstddef>

namespace aidite::slam::tracking_v3 {

struct GpuResourceRequest {
    int frameId = -1;
    std::size_t requestedBytes = 0;
    FrameResidency requestedResidency = FrameResidency::DevicePreferred;
};

struct GpuResourceHandle {
    int frameId = -1;
    TrackingStatusCode status = TrackingStatusCode::DeviceUnavailable;
    void* devicePtr = nullptr;
    std::size_t bytes = 0;
};

struct DeviceFrameCacheRequest {
    const SurfaceFrame* frame = nullptr;
    ComputeContext context{};
};

struct DeviceFrameCacheResult {
    int frameId = -1;
    TrackingStatusCode status = TrackingStatusCode::DeviceUnavailable;
    const SurfaceFrame* frame = nullptr;
    bool cacheHit = false;
};

} // namespace aidite::slam::tracking_v3
