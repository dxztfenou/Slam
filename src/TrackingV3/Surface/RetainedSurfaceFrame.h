#pragma once

#include "TrackingV3/Surface/SurfaceFrame.h"

#include <memory>
#include <optional>

namespace aidite::slam::tracking_v3 {

struct RetainedSurfaceFrame {
    SurfaceFrame frame;
    std::shared_ptr<const void> storage;
};

std::optional<RetainedSurfaceFrame> retainSurfaceFrame(
    const SurfaceFrame& source);

} // namespace aidite::slam::tracking_v3
