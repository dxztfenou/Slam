#pragma once

#include "TrackingV3/Metrics/StreamingTrackingMetricsSink.h"
#include "TrackingV3/Pipeline/BasicTrackingPipeline.h"
#include "TrackingV3/Publish/StreamingResultPublisher.h"
#include "TrackingV3/TrackingFacade.h"

namespace aidite::slam::tracking_v3 {

// Component lifetimes stay with TrackingV3Runtime. This factory owns only the
// transition from a complete component graph to the session-owned pipeline.
struct TrackingV3SessionFactoryInput {
    PreprocessStage& preprocess;
    FrameQualityEvaluator& qualityEvaluator;
    ReferenceProvider& referenceProvider;
    CoarseAligner& coarseAligner;
    MotionPriorEstimator& motionPrior;
    PoseInitializer& poseInitializer;
    FineAligner& fineAligner;
    PoseValidator& poseValidator;
    ReLOCAdapter& relocAdapter;
    StateCommitStage* stateCommit = nullptr;
    TrackingMetricsSink& metricsSink;
    ResultPublisher& resultPublisher;
    OptimizationScheduler& optimizationScheduler;
    StreamingTrackingMetricsSink* streamingMetricsSink = nullptr;
    StreamingResultPublisher* streamingResultPublisher = nullptr;
    SurfaceMap* surfaceMap = nullptr;
    BasicTrackingPipelineOptions pipelineOptions{};
    TrackingReferenceMapService* trackingMapService = nullptr;
    SurfaceMap* recoverySurfaceMap = nullptr;
};

struct TrackingV3SessionFactoryResult {
    BasicTrackingPipeline* pipeline = nullptr;
};

class TrackingV3SessionFactory final {
public:
    static TrackingResult<TrackingV3SessionFactoryResult> createAndInstall(
        TrackingFacade& facade,
        TrackingV3SessionFactoryInput input);
};

} // namespace aidite::slam::tracking_v3
