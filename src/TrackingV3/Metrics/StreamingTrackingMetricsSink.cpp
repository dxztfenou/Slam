#include "TrackingV3/Metrics/StreamingTrackingMetricsSink.h"

namespace aidite::slam::tracking_v3 {

TrackingStatusCode StreamingTrackingMetricsSink::publishFrameSummary(
    const TrackingFrameSummary& summary)
{
    lastDecisionSummary_ = frameDecisionSummary(summary);
    lastDiagnosticTrace_ = frameDiagnosticTrace(summary);
    hasLastDecisionSummary_ = true;
    ++frameSummaryCount_;
    return TrackingStatusCode::Ok;
}

TrackingStatusCode StreamingTrackingMetricsSink::publishFrameSourceSummary(
    const TrackingFrameSourceSummary& summary)
{
    lastFrameSourceSummary_ = summary;
    hasLastFrameSourceSummary_ = true;
    ++frameSourceSummaryCount_;
    return TrackingStatusCode::Ok;
}

TrackingStatusCode StreamingTrackingMetricsSink::publishStageLog(
    const TrackingStageLogRecord& record)
{
    if (record.level == TrackingMetricsLogLevel::Info) {
        ++emittedInfoLogCount_;
    }
    ++stageLogCount_;
    return TrackingStatusCode::Ok;
}

std::size_t StreamingTrackingMetricsSink::frameSummaryCount() const noexcept
{
    return frameSummaryCount_;
}

std::size_t StreamingTrackingMetricsSink::frameSourceSummaryCount() const noexcept
{
    return frameSourceSummaryCount_;
}

std::size_t StreamingTrackingMetricsSink::stageLogCount() const noexcept
{
    return stageLogCount_;
}

std::size_t StreamingTrackingMetricsSink::emittedInfoLogCount() const noexcept
{
    return emittedInfoLogCount_;
}

bool StreamingTrackingMetricsSink::hasLastDecisionSummary() const noexcept
{
    return hasLastDecisionSummary_;
}

const TrackingFrameDecisionSummary&
StreamingTrackingMetricsSink::lastDecisionSummary() const noexcept
{
    return lastDecisionSummary_;
}

const TrackingFrameDiagnosticTrace&
StreamingTrackingMetricsSink::lastDiagnosticTrace() const noexcept
{
    return lastDiagnosticTrace_;
}

bool StreamingTrackingMetricsSink::hasLastFrameSourceSummary() const noexcept
{
    return hasLastFrameSourceSummary_;
}

const TrackingFrameSourceSummary&
StreamingTrackingMetricsSink::lastFrameSourceSummary() const noexcept
{
    return lastFrameSourceSummary_;
}

} // namespace aidite::slam::tracking_v3
