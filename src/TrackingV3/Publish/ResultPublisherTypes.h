#pragma once

#include "TrackingV3/TrackingStatusCode.h"
#include "TrackingV3/TrackingTypes.h"

namespace aidite::slam::tracking_v3 {

struct TrackingPublishRecord {
    int frameId = -1;
    TrackingStatusCode status = TrackingStatusCode::NotImplemented;
    TrackingDecision decision{};
    bool committed = false;
};

} // namespace aidite::slam::tracking_v3
