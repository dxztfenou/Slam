#pragma once

#include "TrackingV3/Surface/SurfaceFrame.h"
#include "TrackingV3/TrackingResult.h"

#include <optional>

namespace aidite::slam::tracking_v3 {

struct SurfaceFrameSourceOutput {
    std::optional<SurfaceFrame> frame{};
    int frameId = -1;
};

class SurfaceFrameSource {
public:
    virtual ~SurfaceFrameSource() = default;
    virtual TrackingResult<SurfaceFrameSourceOutput> nextFrame() = 0;
};

} // namespace aidite::slam::tracking_v3
