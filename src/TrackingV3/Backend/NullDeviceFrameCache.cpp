#include "TrackingV3/Backend/NullDeviceFrameCache.h"

namespace aidite::slam::tracking_v3 {

TrackingResult<DeviceFrameCacheResult> NullDeviceFrameCache::ensureDeviceFrame(const DeviceFrameCacheRequest& request)
{
    DeviceFrameCacheResult result;
    if (request.frame != nullptr) {
        result.frameId = request.frame->frameId();
    }
    result.status = TrackingStatusCode::DeviceUnavailable;
    result.frame = nullptr;
    result.cacheHit = false;

    auto failure = TrackingResult<DeviceFrameCacheResult>::failure(TrackingStatusCode::DeviceUnavailable,
                                                                   "NullDeviceFrameCache",
                                                                   "device frame cache is not connected");
    failure.value = result;
    return failure;
}

TrackingStatusCode NullDeviceFrameCache::releaseFrame(int frameId)
{
    (void)frameId;
    return TrackingStatusCode::Ok;
}

} // namespace aidite::slam::tracking_v3
