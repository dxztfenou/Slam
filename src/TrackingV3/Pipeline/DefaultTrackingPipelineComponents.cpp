#include "TrackingV3/Pipeline/DefaultTrackingPipelineComponents.h"

namespace aidite::slam::tracking_v3 {

DefaultTrackingPipelineComponents::DefaultTrackingPipelineComponents()
    : DefaultTrackingPipelineComponents(OptimizationMode::Mode00)
{
}

DefaultTrackingPipelineComponents::DefaultTrackingPipelineComponents(OptimizationMode mode)
    : stateCommitStage_(history_)
    , pipeline_(preprocessStage_,
                qualityEvaluator_,
                referenceProvider_,
                coarseAligner_,
                motionPrior_,
                poseInitializer_,
                fineAligner_,
                poseValidator_,
                relocAdapter_,
                stateCommitStage_,
                metricsSink_,
                resultPublisher_,
                optimizationScheduler_)
{
    (void)optimizationScheduler_.setOptimizationMode(mode);
}

TrackingPipeline& DefaultTrackingPipelineComponents::pipeline() noexcept
{
    return pipeline_;
}

const TrackingPipeline& DefaultTrackingPipelineComponents::pipeline() const noexcept
{
    return pipeline_;
}

BasicTrackingPipeline& DefaultTrackingPipelineComponents::basicPipeline() noexcept
{
    return pipeline_;
}

const BasicTrackingPipeline& DefaultTrackingPipelineComponents::basicPipeline() const noexcept
{
    return pipeline_;
}

InMemoryFrameHistory& DefaultTrackingPipelineComponents::history() noexcept
{
    return history_;
}

const InMemoryFrameHistory& DefaultTrackingPipelineComponents::history() const noexcept
{
    return history_;
}

OptimizationScheduler& DefaultTrackingPipelineComponents::scheduler() noexcept
{
    return optimizationScheduler_;
}

const OptimizationScheduler& DefaultTrackingPipelineComponents::scheduler() const noexcept
{
    return optimizationScheduler_;
}

NullTrackingMetricsSink& DefaultTrackingPipelineComponents::metricsSink() noexcept
{
    return metricsSink_;
}

const NullTrackingMetricsSink& DefaultTrackingPipelineComponents::metricsSink() const noexcept
{
    return metricsSink_;
}

NullResultPublisher& DefaultTrackingPipelineComponents::publisher() noexcept
{
    return resultPublisher_;
}

const NullResultPublisher& DefaultTrackingPipelineComponents::publisher() const noexcept
{
    return resultPublisher_;
}

} // namespace aidite::slam::tracking_v3
