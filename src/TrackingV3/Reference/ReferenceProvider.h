#pragma once

#include "TrackingV3/Reference/ReferenceTypes.h"
#include "TrackingV3/TrackingResult.h"

namespace aidite::slam::tracking_v3 {

class ReferenceProvider {
public:
    virtual ~ReferenceProvider() = default;
    virtual TrackingResult<ReferenceResult> buildReference(const ReferenceRequest& request) = 0;
};

} // namespace aidite::slam::tracking_v3
