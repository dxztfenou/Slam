#include "TrackingV3/Surface/RetainedSurfaceFrame.h"

namespace aidite::slam::tracking_v3 {

std::optional<RetainedSurfaceFrame> retainSurfaceFrame(
    const SurfaceFrame& source)
{
    if (!source.handle() || !source.handle()->payloadOwner()) {
        return std::nullopt;
    }

    RetainedSurfaceFrame retained;
    retained.frame = source;
    retained.storage = source.handle();
    return retained;
}

} // namespace aidite::slam::tracking_v3
