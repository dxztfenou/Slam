#pragma once

#include "TrackingV3/Surface/SurfaceFrame.h"
#include "TrackingV3/TrackingResult.h"

#include <cstdint>

namespace aidite::slam::tracking_v3 {

struct FrameIngressInput {
    int frameId = -1;
    int64_t timestampNs = 0;
    const void* surfaceSource = nullptr;
    SurfaceSourceKind sourceKind = SurfaceSourceKind::Synthetic;
    int width = 0;
    int height = 0;
    const void* sourceOwnerToken = nullptr;
};

class FrameIngressStage {
public:
    TrackingResult<SurfaceFrame> buildSurfaceFrame(const FrameIngressInput& input) const;
};

} // namespace aidite::slam::tracking_v3
