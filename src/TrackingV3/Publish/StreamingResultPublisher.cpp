#include "TrackingV3/Publish/StreamingResultPublisher.h"

namespace aidite::slam::tracking_v3 {

TrackingStatusCode StreamingResultPublisher::publish(
    const TrackingPublishRecord& record)
{
    (void)record;
    ++publishCount_;
    return TrackingStatusCode::Ok;
}

std::size_t StreamingResultPublisher::publishCount() const noexcept
{
    return publishCount_;
}

std::size_t StreamingResultPublisher::emittedCallbackCount() const noexcept
{
    return emittedCallbackCount_;
}

} // namespace aidite::slam::tracking_v3
