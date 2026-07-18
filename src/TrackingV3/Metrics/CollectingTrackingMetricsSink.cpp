#include "TrackingV3/Metrics/CollectingTrackingMetricsSink.h"

namespace aidite::slam::tracking_v3 {

TrackingStatusCode CollectingTrackingMetricsSink::publishFrameSummary(
    const TrackingFrameSummary& summary)
{
    frameSummaries_.push_back(summary);
    ++frameSummaryCount_;
    return TrackingStatusCode::Ok;
}

TrackingStatusCode CollectingTrackingMetricsSink::publishFrameSourceSummary(
    const TrackingFrameSourceSummary& summary)
{
    lastFrameSourceSummary_ = summary;
    hasLastFrameSourceSummary_ = true;
    ++frameSourceSummaryCount_;
    return TrackingStatusCode::Ok;
}

TrackingStatusCode CollectingTrackingMetricsSink::publishStageLog(
    const TrackingStageLogRecord& record)
{
    (void)record;
    ++stageLogCount_;
    return TrackingStatusCode::Ok;
}

std::size_t CollectingTrackingMetricsSink::frameSummaryCount() const noexcept
{
    return frameSummaryCount_;
}

std::size_t CollectingTrackingMetricsSink::frameSourceSummaryCount() const noexcept
{
    return frameSourceSummaryCount_;
}

std::size_t CollectingTrackingMetricsSink::stageLogCount() const noexcept
{
    return stageLogCount_;
}

std::size_t CollectingTrackingMetricsSink::emittedInfoLogCount() const noexcept
{
    return emittedInfoLogCount_;
}

const std::vector<TrackingFrameSummary>&
CollectingTrackingMetricsSink::frameSummaries() const noexcept
{
    return frameSummaries_;
}

bool CollectingTrackingMetricsSink::hasLastFrameSourceSummary() const noexcept
{
    return hasLastFrameSourceSummary_;
}

const TrackingFrameSourceSummary&
CollectingTrackingMetricsSink::lastFrameSourceSummary() const noexcept
{
    return lastFrameSourceSummary_;
}

} // namespace aidite::slam::tracking_v3
