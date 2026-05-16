#pragma once

#include "TrackingV3/History/FrameHistory.h"

namespace aidite::slam::tracking_v3 {

class NullFrameHistory final : public FrameHistory {
public:
    TrackingStatusCode append(const TrackingFrameRecord& record) override;
    TrackingResult<OptionalTrackingFrameRecord> lastFrame() const override;
    std::size_t size() const noexcept override;
};

} // namespace aidite::slam::tracking_v3
