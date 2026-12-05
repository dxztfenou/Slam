#pragma once

#include "TrackingV3/Recovery/ReLOCTypes.h"
#include "TrackingV3/TrackingResult.h"

namespace aidite::slam::tracking_v3 {

struct AcceptedFrameRecord;

class ReLOCAdapter {
public:
    virtual ~ReLOCAdapter() = default;

    virtual bool available() const noexcept
    {
        return true;
    }

    virtual TrackingResult<ReLOCResult> tryRecover(const ReLOCRequest& request) = 0;
    virtual void onFrameCommitted(const AcceptedFrameRecord&) {}
};

} // namespace aidite::slam::tracking_v3
