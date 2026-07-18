#pragma once

#include "TrackingV3/Metrics/StreamingTrackingMetricsSink.h"
#include "TrackingV3/Optimization/OptimizationScheduler.h"
#include "TrackingV3/Publish/StreamingResultPublisher.h"

namespace aidite::slam::tracking_v3 {

class DefaultTrackingPipelineComponents final {
public:
    DefaultTrackingPipelineComponents();
    explicit DefaultTrackingPipelineComponents(OptimizationMode mode);

    DefaultTrackingPipelineComponents(const DefaultTrackingPipelineComponents&) = delete;
    DefaultTrackingPipelineComponents& operator=(const DefaultTrackingPipelineComponents&) = delete;
    DefaultTrackingPipelineComponents(DefaultTrackingPipelineComponents&&) = delete;
    DefaultTrackingPipelineComponents& operator=(DefaultTrackingPipelineComponents&&) = delete;

    OptimizationScheduler& scheduler() noexcept;
    const OptimizationScheduler& scheduler() const noexcept;

    StreamingTrackingMetricsSink& metricsSink() noexcept;
    const StreamingTrackingMetricsSink& metricsSink() const noexcept;

    StreamingResultPublisher& publisher() noexcept;
    const StreamingResultPublisher& publisher() const noexcept;

private:
    StreamingTrackingMetricsSink metricsSink_;
    StreamingResultPublisher resultPublisher_;
    OptimizationScheduler optimizationScheduler_;
};

} // namespace aidite::slam::tracking_v3
