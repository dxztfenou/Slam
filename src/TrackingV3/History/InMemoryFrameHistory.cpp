#include "TrackingV3/History/InMemoryFrameHistory.h"

namespace aidite::slam::tracking_v3 {

TrackingStatusCode InMemoryFrameHistory::append(const TrackingFrameRecord& record)
{
    records_.push_back(record);
    return TrackingStatusCode::Ok;
}

TrackingResult<OptionalTrackingFrameRecord> InMemoryFrameHistory::lastFrame() const
{
    if (records_.empty()) {
        auto failure = TrackingResult<OptionalTrackingFrameRecord>::failure(TrackingStatusCode::InvalidInput,
                                                                            "InMemoryFrameHistory",
                                                                            "frame history is empty");
        failure.value = std::nullopt;
        return failure;
    }

    return TrackingResult<OptionalTrackingFrameRecord>::success(records_.back());
}

std::size_t InMemoryFrameHistory::size() const noexcept
{
    return records_.size();
}

const std::vector<TrackingFrameRecord>& InMemoryFrameHistory::records() const noexcept
{
    return records_;
}

} // namespace aidite::slam::tracking_v3
