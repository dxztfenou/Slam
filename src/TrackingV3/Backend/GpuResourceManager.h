#pragma once

#include "TrackingV3/Backend/GpuResourceTypes.h"
#include "TrackingV3/TrackingResult.h"

namespace aidite::slam::tracking_v3 {

class GpuResourceManager {
public:
    virtual ~GpuResourceManager() = default;

    virtual TrackingResult<GpuResourceHandle> allocate(const GpuResourceRequest& request) = 0;
    virtual TrackingStatusCode release(const GpuResourceHandle& handle) = 0;
};

} // namespace aidite::slam::tracking_v3
