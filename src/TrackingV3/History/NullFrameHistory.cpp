#include "TrackingV3/History/NullFrameHistory.h"

namespace aidite::slam::tracking_v3 {

TrackingStatusCode NullFrameHistory::append(const TrackingFrameRecord& record)
{
    (void)record;
    return TrackingStatusCode::NotImplemented;
}

TrackingResult<OptionalTrackingFrameRecord> NullFrameHistory::lastFrame() const
{
    auto failure = TrackingResult<OptionalTrackingFrameRecord>::failure(TrackingStatusCode::NotImplemented,
                                                                        "NullFrameHistory",
                                                                        "frame history is not connected");
    failure.value = std::nullopt;
    return failure;
}

std::size_t NullFrameHistory::size() const noexcept
{
    return 0;
}

} // namespace aidite::slam::tracking_v3
