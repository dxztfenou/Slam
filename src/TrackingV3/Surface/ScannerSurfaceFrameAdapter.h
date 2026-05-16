#pragma once

#include "TrackingV3/Surface/SurfaceFrame.h"
#include "TrackingV3/TrackingResult.h"

namespace aidite::slam::tracking_v3 {

struct ScannerSurfaceFrameRequest {
    int frameId = -1;
    int64_t timestampNs = 0;
    int width = 0;
    int height = 0;
    SurfaceSourceKind sourceKind = SurfaceSourceKind::Unknown;
    const void* scannerFrame = nullptr;
    const void* ownerToken = nullptr;
};

class ScannerSurfaceFrameAdapter {
public:
    TrackingResult<SurfaceFrame> adapt(const ScannerSurfaceFrameRequest& request) const;
};

} // namespace aidite::slam::tracking_v3
