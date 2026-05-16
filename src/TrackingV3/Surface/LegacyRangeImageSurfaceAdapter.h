#pragma once

#include "TrackingV3/Surface/LegacyPointImageSurfaceAdapter.h"

namespace aidite::slam::tracking_v3 {

class LegacyRangeImageSurfaceAdapter {
public:
    TrackingResult<SurfaceFrame> adapt(const LegacySurfaceFrameRequest& request) const;
};

} // namespace aidite::slam::tracking_v3
