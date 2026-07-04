#pragma once

#include "TrackingV3/Recovery/ReLOCAdapter.h"

namespace aidite::slam::tracking_v3 {

class NullReLOCAdapter final : public ReLOCAdapter {
public:
    bool available() const noexcept override;
    TrackingResult<ReLOCResult> tryRecover(const ReLOCRequest& request) override;
};

} // namespace aidite::slam::tracking_v3
