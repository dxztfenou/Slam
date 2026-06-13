#pragma once

#include "TrackingV3/Align/FineAligner.h"
#include "TrackingV3/Coarse/CoarseAligner.h"
#include "TrackingV3/Commit/StateCommitStage.h"
#include "TrackingV3/Init/PoseInitializer.h"
#include "TrackingV3/Map/SurfaceMap.h"
#include "TrackingV3/Metrics/TrackingMetricsSink.h"
#include "TrackingV3/Optimization/OptimizationScheduler.h"
#include "TrackingV3/Pipeline/TrackingPipeline.h"
#include "TrackingV3/Preprocess/PreprocessStage.h"
#include "TrackingV3/Prior/MotionPriorEstimator.h"
#include "TrackingV3/Publish/ResultPublisher.h"
#include "TrackingV3/Quality/FrameQualityEvaluator.h"
#include "TrackingV3/Recovery/ReLOCAdapter.h"
#include "TrackingV3/Reference/ReferenceProvider.h"
#include "TrackingV3/Surface/SurfaceFrame.h"
#include "TrackingV3/Validate/PoseValidator.h"

#include <Eigen/Core>

#include <cstddef>
#include <memory>
#include <optional>

namespace aidite::slam::tracking_v3 {

struct BasicTrackingPipelineOptions {
    bool preferTsdfRaycastReference = false;
    bool retryRecoverableWithTsdfRaycastReference = false;
    bool retryRecoverableWithLegacyIcpReference = false;
    bool retryRecoverableWithParticlePrior = true;
    bool retryParticlePriorBeforeReferenceRescue = false;
    bool arbitrateAcceptedUngroundedReference = false;
    bool diagnoseLegacyIcpReferenceForRelocTrigger = false;
    bool triggerRelocOnSustainedLegacyIcpFailure = false;
    bool dropAcceptedPoseOnRelocFailure = false;
    int legacyIcpFailureRelocThreshold = 2;
    std::size_t legacyIcpFailureRelocMinValidPoints = 10000;
};

class BasicTrackingPipeline final : public TrackingPipeline {
public:
    BasicTrackingPipeline(PreprocessStage& preprocess,
                          FrameQualityEvaluator& qualityEvaluator,
                          ReferenceProvider& referenceProvider,
                          CoarseAligner& coarseAligner,
                          MotionPriorEstimator& motionPrior,
                          PoseInitializer& poseInitializer,
                          FineAligner& fineAligner,
                          PoseValidator& poseValidator,
                          ReLOCAdapter& relocAdapter,
                          StateCommitStage& stateCommit,
                          TrackingMetricsSink& metricsSink,
                          ResultPublisher& resultPublisher,
                          OptimizationScheduler& optimizationScheduler,
                          SurfaceMap* surfaceMap = nullptr,
                          BasicTrackingPipelineOptions options = {});

    TrackingResult<TrackingPipelineResult> process(const TrackingPipelineInput& input) override;
    const BasicTrackingPipelineOptions& options() const noexcept;

private:
    PreprocessStage& preprocess_;
    FrameQualityEvaluator& qualityEvaluator_;
    ReferenceProvider& referenceProvider_;
    CoarseAligner& coarseAligner_;
    MotionPriorEstimator& motionPrior_;
    PoseInitializer& poseInitializer_;
    FineAligner& fineAligner_;
    PoseValidator& poseValidator_;
    ReLOCAdapter& relocAdapter_;
    StateCommitStage& stateCommit_;
    TrackingMetricsSink& metricsSink_;
    ResultPublisher& resultPublisher_;
    OptimizationScheduler& optimizationScheduler_;
    SurfaceMap* surfaceMap_ = nullptr;
    BasicTrackingPipelineOptions options_{};
    Eigen::Matrix4f lastAcceptedPose_ = Eigen::Matrix4f::Identity();
    bool lastAcceptedPoseValid_ = false;
    int lastAcceptedFrameId_ = -1;
    MotionPriorSource lastAcceptedPriorSource_ = MotionPriorSource::None;
    ReferenceSource lastAcceptedReferenceSource_ = ReferenceSource::None;
    struct RetainedSurfaceFrame {
        SurfaceFrame frame;
        std::shared_ptr<const void> storage;
    };
    static std::optional<RetainedSurfaceFrame> retainSurfaceFrame(const SurfaceFrame& frame);

    std::optional<RetainedSurfaceFrame> lastAcceptedFrame_{};
    Eigen::Matrix4f lastReferenceAnchorPose_ = Eigen::Matrix4f::Identity();
    bool lastReferenceAnchorPoseValid_ = false;
    int lastReferenceAnchorFrameId_ = -1;
    std::optional<RetainedSurfaceFrame> lastReferenceAnchorFrame_{};
    int legacyIcpFailureCount_ = 0;
};

} // namespace aidite::slam::tracking_v3
