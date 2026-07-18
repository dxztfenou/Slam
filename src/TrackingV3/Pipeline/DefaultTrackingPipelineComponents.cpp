#include "TrackingV3/Pipeline/DefaultTrackingPipelineComponents.h"

namespace aidite::slam::tracking_v3 {

DefaultTrackingPipelineComponents::DefaultTrackingPipelineComponents()
    : DefaultTrackingPipelineComponents(OptimizationMode::Mode00)
{
}

DefaultTrackingPipelineComponents::DefaultTrackingPipelineComponents(OptimizationMode mode)
{
    (void)optimizationScheduler_.setOptimizationMode(mode);
}

OptimizationScheduler& DefaultTrackingPipelineComponents::scheduler() noexcept
{
    return optimizationScheduler_;
}

const OptimizationScheduler& DefaultTrackingPipelineComponents::scheduler() const noexcept
{
    return optimizationScheduler_;
}

StreamingTrackingMetricsSink& DefaultTrackingPipelineComponents::metricsSink() noexcept
{
    return metricsSink_;
}

const StreamingTrackingMetricsSink&
DefaultTrackingPipelineComponents::metricsSink() const noexcept
{
    return metricsSink_;
}

StreamingResultPublisher& DefaultTrackingPipelineComponents::publisher() noexcept
{
    return resultPublisher_;
}

const StreamingResultPublisher& DefaultTrackingPipelineComponents::publisher() const noexcept
{
    return resultPublisher_;
}

} // namespace aidite::slam::tracking_v3
