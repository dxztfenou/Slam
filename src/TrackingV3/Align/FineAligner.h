#pragma once

#include "TrackingV3/Align/AlignmentTypes.h"
#include "TrackingV3/TrackingResult.h"

namespace aidite::slam::tracking_v3 {

class FineAligner {
public:
    virtual ~FineAligner() = default;
    virtual TrackingResult<AlignmentResult> align(const AlignmentRequest& request) = 0;
};

} // namespace aidite::slam::tracking_v3
