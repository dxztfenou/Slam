#pragma once

#include "TrackingV3/Metrics/TrackingMetricsTypes.h"

namespace aidite::slam::tracking_v3 {

class TrackingMetricsSink {
public:
    virtual ~TrackingMetricsSink() = default;

    virtual TrackingStatusCode publishFrameSummary(const TrackingFrameSummary& summary) = 0;
    virtual TrackingStatusCode publishFrameSourceSummary(const TrackingFrameSourceSummary& summary) = 0;
    virtual TrackingStatusCode publishStageLog(const TrackingStageLogRecord& record) = 0;
};

} // namespace aidite::slam::tracking_v3
