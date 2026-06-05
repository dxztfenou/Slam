#pragma once

#include "TrackingV3/History/FrameHistory.h"

#include <vector>

namespace aidite::slam::tracking_v3 {

class InMemoryFrameHistory final : public FrameHistory {
public:
    TrackingStatusCode append(const TrackingFrameRecord& record) override;
    TrackingResult<OptionalTrackingFrameRecord> lastFrame() const override;
    std::size_t size() const noexcept override;
    const std::vector<TrackingFrameRecord>& records() const noexcept;

private:
    std::vector<TrackingFrameRecord> records_;
};

} // namespace aidite::slam::tracking_v3
