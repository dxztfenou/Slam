#include "TrackingV3/Publish/CollectingResultPublisher.h"

namespace aidite::slam::tracking_v3 {

TrackingStatusCode CollectingResultPublisher::publish(
    const TrackingPublishRecord& record)
{
    records_.push_back(record);
    ++publishCount_;
    return TrackingStatusCode::Ok;
}

std::size_t CollectingResultPublisher::publishCount() const noexcept
{
    return publishCount_;
}

std::size_t CollectingResultPublisher::emittedCallbackCount() const noexcept
{
    return emittedCallbackCount_;
}

const std::vector<TrackingPublishRecord>&
CollectingResultPublisher::records() const noexcept
{
    return records_;
}

} // namespace aidite::slam::tracking_v3
