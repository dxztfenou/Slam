#pragma once

#include "TrackingV3/Reference/ReferenceProvider.h"

namespace aidite::slam::tracking_v3 {

class NullReferenceProvider final : public ReferenceProvider {
public:
    TrackingResult<ReferenceResult> buildReference(const ReferenceRequest& request) override;
};

} // namespace aidite::slam::tracking_v3
