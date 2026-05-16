#pragma once

#include "TrackingV3/History/FrameHistoryTypes.h"
#include "TrackingV3/TrackingResult.h"

#include <cstddef>

namespace aidite::slam::tracking_v3 {

class FrameHistory {
public:
    virtual ~FrameHistory() = default;

    virtual TrackingStatusCode append(const TrackingFrameRecord& record) = 0;
    virtual TrackingResult<OptionalTrackingFrameRecord> lastFrame() const = 0;
    virtual std::size_t size() const noexcept = 0;
};

} // namespace aidite::slam::tracking_v3
