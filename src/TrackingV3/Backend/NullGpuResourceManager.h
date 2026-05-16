#pragma once

#include "TrackingV3/Backend/GpuResourceManager.h"

namespace aidite::slam::tracking_v3 {

class NullGpuResourceManager final : public GpuResourceManager {
public:
    TrackingResult<GpuResourceHandle> allocate(const GpuResourceRequest& request) override;
    TrackingStatusCode release(const GpuResourceHandle& handle) override;
};

} // namespace aidite::slam::tracking_v3
