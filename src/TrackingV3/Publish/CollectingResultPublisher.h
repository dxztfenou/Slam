#pragma once

#include "TrackingV3/Publish/ResultPublisher.h"

#include <cstddef>
#include <vector>

namespace aidite::slam::tracking_v3 {

class CollectingResultPublisher final : public ResultPublisher {
public:
    TrackingStatusCode publish(const TrackingPublishRecord& record) override;

    std::size_t publishCount() const noexcept;
    std::size_t emittedCallbackCount() const noexcept;
    const std::vector<TrackingPublishRecord>& records() const noexcept;

private:
    std::size_t publishCount_ = 0;
    std::size_t emittedCallbackCount_ = 0;
    std::vector<TrackingPublishRecord> records_{};
};

} // namespace aidite::slam::tracking_v3
