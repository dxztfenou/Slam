#pragma once

#include "TrackingV3/Surface/SurfaceFrame.h"

#include <memory>
#include <optional>

namespace aidite::slam::tracking_v3 {

struct RetainedSurfaceFrame {
    SurfaceFrame frame;
    FrameHandle storage;
};

std::optional<RetainedSurfaceFrame> retainSurfaceFrame(
    const SurfaceFrame& source);

} // namespace aidite::slam::tracking_v3
