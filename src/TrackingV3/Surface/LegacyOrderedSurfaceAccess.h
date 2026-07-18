#pragma once

#include "TrackingV3/Surface/OrderedSurfaceAccess.h"

namespace aidite::slam::tracking_v3 {

TrackingResult<OrderedSurfaceAccess> buildLegacyPointImageOrderedSurfaceAccess(
    const void* nativePointImage,
    bool requireCamera);

} // namespace aidite::slam::tracking_v3
