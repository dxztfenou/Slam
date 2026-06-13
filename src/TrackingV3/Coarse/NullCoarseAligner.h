#pragma once

#include "TrackingV3/Coarse/CoarseAligner.h"

namespace aidite::slam::tracking_v3 {

class NullCoarseAligner final : public CoarseAligner {
public:
    TrackingResult<CoarseAlignmentResult> align(
        const CoarseAlignmentRequest& request) override;
};

} // namespace aidite::slam::tracking_v3
