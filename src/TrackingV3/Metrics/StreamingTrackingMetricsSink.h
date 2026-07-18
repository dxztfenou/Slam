#pragma once

#include "TrackingV3/Metrics/TrackingMetricsSink.h"

#include <cstddef>

namespace aidite::slam::tracking_v3 {

class StreamingTrackingMetricsSink final : public TrackingMetricsSink {
public:
    TrackingStatusCode publishFrameSummary(const TrackingFrameSummary& summary) override;
    TrackingStatusCode publishFrameSourceSummary(const TrackingFrameSourceSummary& summary) override;
    TrackingStatusCode publishStageLog(const TrackingStageLogRecord& record) override;

    std::size_t frameSummaryCount() const noexcept;
    std::size_t frameSourceSummaryCount() const noexcept;
    std::size_t stageLogCount() const noexcept;
    std::size_t emittedInfoLogCount() const noexcept;

    bool hasLastDecisionSummary() const noexcept;
    const TrackingFrameDecisionSummary& lastDecisionSummary() const noexcept;
    const TrackingFrameDiagnosticTrace& lastDiagnosticTrace() const noexcept;

    bool hasLastFrameSourceSummary() const noexcept;
    const TrackingFrameSourceSummary& lastFrameSourceSummary() const noexcept;

private:
    std::size_t frameSummaryCount_ = 0;
    std::size_t frameSourceSummaryCount_ = 0;
    std::size_t stageLogCount_ = 0;
    std::size_t emittedInfoLogCount_ = 0;
    bool hasLastDecisionSummary_ = false;
    TrackingFrameDecisionSummary lastDecisionSummary_{};
    TrackingFrameDiagnosticTrace lastDiagnosticTrace_{};
    bool hasLastFrameSourceSummary_ = false;
    TrackingFrameSourceSummary lastFrameSourceSummary_{};
};

} // namespace aidite::slam::tracking_v3
