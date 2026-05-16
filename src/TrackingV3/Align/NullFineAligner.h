#pragma once

#include "TrackingV3/Align/FineAligner.h"

namespace aidite::slam::tracking_v3 {

class NullFineAligner final : public FineAligner {
public:
    TrackingResult<AlignmentResult> align(const AlignmentRequest& request) override;
};

} // namespace aidite::slam::tracking_v3
