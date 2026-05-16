#pragma once

#include "TrackingV3/Init/PoseInitializerTypes.h"
#include "TrackingV3/TrackingResult.h"

namespace aidite::slam::tracking_v3 {

class PoseInitializer {
public:
    virtual ~PoseInitializer() = default;

    virtual TrackingResult<PoseInitializerResult> select(const PoseInitializerInput& input) = 0;
};

} // namespace aidite::slam::tracking_v3
