#pragma once

#include "TrackingV3/Coarse/CoarseAlignmentTypes.h"
#include "TrackingV3/TrackingResult.h"

namespace aidite::slam::tracking_v3 {

class CoarseAligner {
public:
    virtual ~CoarseAligner() = default;

    virtual TrackingResult<CoarseAlignmentResult> align(
        const CoarseAlignmentRequest& request) = 0;

    virtual CoarseAlignerStats coarseStats() const noexcept { return {}; }
};

} // namespace aidite::slam::tracking_v3
