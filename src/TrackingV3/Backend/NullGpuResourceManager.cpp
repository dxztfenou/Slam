#include "TrackingV3/Backend/NullGpuResourceManager.h"

namespace aidite::slam::tracking_v3 {

TrackingResult<GpuResourceHandle> NullGpuResourceManager::allocate(const GpuResourceRequest& request)
{
    GpuResourceHandle handle;
    handle.frameId = request.frameId;
    handle.status = TrackingStatusCode::DeviceUnavailable;
    handle.devicePtr = nullptr;
    handle.bytes = 0;

    auto failure = TrackingResult<GpuResourceHandle>::failure(TrackingStatusCode::DeviceUnavailable,
                                                              "NullGpuResourceManager",
                                                              "GPU resource manager is not connected");
    failure.value = handle;
    return failure;
}

TrackingStatusCode NullGpuResourceManager::release(const GpuResourceHandle& handle)
{
    (void)handle;
    return TrackingStatusCode::Ok;
}

} // namespace aidite::slam::tracking_v3
