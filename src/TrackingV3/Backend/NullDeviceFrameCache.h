#pragma once

#include "TrackingV3/Backend/DeviceFrameCache.h"

namespace aidite::slam::tracking_v3 {

class NullDeviceFrameCache final : public DeviceFrameCache {
public:
    TrackingResult<DeviceFrameCacheResult> ensureDeviceFrame(const DeviceFrameCacheRequest& request) override;
    TrackingStatusCode releaseFrame(int frameId) override;
};

} // namespace aidite::slam::tracking_v3
