#pragma once

#include "TrackingV3/Publish/ResultPublisherTypes.h"

namespace aidite::slam::tracking_v3 {

class ResultPublisher {
public:
    virtual ~ResultPublisher() = default;

    virtual TrackingStatusCode publish(const TrackingPublishRecord& record) = 0;
};

} // namespace aidite::slam::tracking_v3
