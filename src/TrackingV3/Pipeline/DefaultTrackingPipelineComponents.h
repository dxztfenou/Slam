#pragma once

#include "TrackingV3/Align/NullFineAligner.h"
#include "TrackingV3/Coarse/NullCoarseAligner.h"
#include "TrackingV3/Commit/HistoryStateCommitStage.h"
#include "TrackingV3/History/InMemoryFrameHistory.h"
#include "TrackingV3/Init/NullPoseInitializer.h"
#include "TrackingV3/Metrics/NullTrackingMetricsSink.h"
#include "TrackingV3/Optimization/OptimizationScheduler.h"
#include "TrackingV3/Pipeline/BasicTrackingPipeline.h"
#include "TrackingV3/Preprocess/NullPreprocessStage.h"
#include "TrackingV3/Prior/NullMotionPriorEstimator.h"
#include "TrackingV3/Publish/NullResultPublisher.h"
#include "TrackingV3/Quality/NullFrameQualityEvaluator.h"
#include "TrackingV3/Recovery/NullReLOCAdapter.h"
#include "TrackingV3/Reference/NullReferenceProvider.h"
#include "TrackingV3/Validate/NullPoseValidator.h"

namespace aidite::slam::tracking_v3 {

class DefaultTrackingPipelineComponents final {
public:
    DefaultTrackingPipelineComponents();
    explicit DefaultTrackingPipelineComponents(OptimizationMode mode);

    DefaultTrackingPipelineComponents(const DefaultTrackingPipelineComponents&) = delete;
    DefaultTrackingPipelineComponents& operator=(const DefaultTrackingPipelineComponents&) = delete;
    DefaultTrackingPipelineComponents(DefaultTrackingPipelineComponents&&) = delete;
    DefaultTrackingPipelineComponents& operator=(DefaultTrackingPipelineComponents&&) = delete;

    TrackingPipeline& pipeline() noexcept;
    const TrackingPipeline& pipeline() const noexcept;

    BasicTrackingPipeline& basicPipeline() noexcept;
    const BasicTrackingPipeline& basicPipeline() const noexcept;

    InMemoryFrameHistory& history() noexcept;
    const InMemoryFrameHistory& history() const noexcept;

    OptimizationScheduler& scheduler() noexcept;
    const OptimizationScheduler& scheduler() const noexcept;

    NullTrackingMetricsSink& metricsSink() noexcept;
    const NullTrackingMetricsSink& metricsSink() const noexcept;

    NullResultPublisher& publisher() noexcept;
    const NullResultPublisher& publisher() const noexcept;

private:
    NullPreprocessStage preprocessStage_;
    NullFrameQualityEvaluator qualityEvaluator_;
    NullReferenceProvider referenceProvider_;
    NullCoarseAligner coarseAligner_;
    NullMotionPriorEstimator motionPrior_;
    NullPoseInitializer poseInitializer_;
    NullFineAligner fineAligner_;
    NullPoseValidator poseValidator_;
    NullReLOCAdapter relocAdapter_;
    InMemoryFrameHistory history_;
    HistoryStateCommitStage stateCommitStage_;
    NullTrackingMetricsSink metricsSink_;
    NullResultPublisher resultPublisher_;
    OptimizationScheduler optimizationScheduler_;
    BasicTrackingPipeline pipeline_;
};

} // namespace aidite::slam::tracking_v3
