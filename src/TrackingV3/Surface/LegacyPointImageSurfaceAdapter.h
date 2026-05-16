#pragma once

#include "TrackingV3/Surface/SurfaceFrame.h"

namespace aidite::slam::tracking_v3 {

struct LegacySurfaceFrameRequest {
    int frameId = -1;
    int64_t timestampNs = 0;
    int width = 0;
    int height = 0;
    const void* legacyFrame = nullptr;
};

class LegacyPointImageSurfaceAdapter {
public:
    TrackingResult<SurfaceFrame> adapt(const LegacySurfaceFrameRequest& request) const;
};

} // namespace aidite::slam::tracking_v3
