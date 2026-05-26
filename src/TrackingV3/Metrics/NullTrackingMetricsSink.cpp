#include "TrackingV3/Metrics/NullTrackingMetricsSink.h"

namespace aidite::slam::tracking_v3 {

TrackingStatusCode NullTrackingMetricsSink::publishFrameSummary(const TrackingFrameSummary& summary)
{
    frameSummaries_.push_back(summary);
    ++frameSummaryCount_;
    return TrackingStatusCode::Ok;
}

TrackingStatusCode NullTrackingMetricsSink::publishFrameSourceSummary(
    const TrackingFrameSourceSummary& summary)
{
    lastFrameSourceSummary_ = summary;
    hasLastFrameSourceSummary_ = true;
    ++frameSourceSummaryCount_;
    return TrackingStatusCode::Ok;
}

TrackingStatusCode NullTrackingMetricsSink::publishStageLog(const TrackingStageLogRecord& record)
{
    (void)record;
    ++stageLogCount_;
    return TrackingStatusCode::Ok;
}

std::size_t NullTrackingMetricsSink::frameSummaryCount() const noexcept
{
    return frameSummaryCount_;
}

std::size_t NullTrackingMetricsSink::frameSourceSummaryCount() const noexcept
{
    return frameSourceSummaryCount_;
}

std::size_t NullTrackingMetricsSink::stageLogCount() const noexcept
{
    return stageLogCount_;
}

std::size_t NullTrackingMetricsSink::emittedInfoLogCount() const noexcept
{
    return emittedInfoLogCount_;
}

const std::vector<TrackingFrameSummary>& NullTrackingMetricsSink::frameSummaries() const noexcept
{
    return frameSummaries_;
}

bool NullTrackingMetricsSink::hasLastFrameSourceSummary() const noexcept
{
    return hasLastFrameSourceSummary_;
}

const TrackingFrameSourceSummary& NullTrackingMetricsSink::lastFrameSourceSummary() const noexcept
{
    return lastFrameSourceSummary_;
}

} // namespace aidite::slam::tracking_v3
