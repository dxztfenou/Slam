#pragma once

#include "TrackingV3/Quality/FrameQualityTypes.h"
#include "TrackingV3/Surface/SurfaceFrame.h"
#include "TrackingV3/TrackingStatusCode.h"
#include "TrackingV3/TrackingTypes.h"

namespace aidite::slam::tracking_v3 {

struct PreprocessInput {
    const SurfaceFrame* frame = nullptr;
    ComputeContext context{};
    bool requestFrameQuality = true;
};

struct PreprocessResult {
    int frameId = -1;
    TrackingStatusCode status = TrackingStatusCode::NotImplemented;
    FrameResidency residency = FrameResidency::HostOnly;
    bool hasMaskView = false;
    bool hasDepthView = false;
    bool hasNormalView = false;
    FrameQualityRequest qualityRequest{};
};

} // namespace aidite::slam::tracking_v3
