#pragma once

#include "TrackingV3/Backend/GpuResourceTypes.h"
#include "TrackingV3/TrackingResult.h"

namespace aidite::slam::tracking_v3 {

class DeviceFrameCache {
public:
    virtual ~DeviceFrameCache() = default;

    virtual TrackingResult<DeviceFrameCacheResult> ensureDeviceFrame(const DeviceFrameCacheRequest& request) = 0;
    virtual TrackingStatusCode releaseFrame(int frameId) = 0;
};

} // namespace aidite::slam::tracking_v3
