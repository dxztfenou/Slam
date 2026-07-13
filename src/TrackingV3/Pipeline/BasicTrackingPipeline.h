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
#include "TrackingV3/Reference/TrackingReferenceMapService.h"
#include "TrackingV3/Surface/RetainedSurfaceFrame.h"
#include "TrackingV3/Surface/SurfaceFrame.h"
#include "TrackingV3/Validate/PoseValidator.h"

#include <Eigen/Core>

#include <array>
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
    bool boundFeatureRelocToLostRecoveryEpisode = true;
    bool dropAcceptedPoseOnRelocFailure = false;
    bool deferPrimaryCoarseAlignment = false;
    bool suppressLkWhenPrimaryCoarseAlignment = false;
    bool useLightweightPriorWhenPrimaryCoarseDeferred = false;
    bool enablePrimaryCoarseArbiter = false;
    bool enableNativePrimaryInitializerArbiter = false;
    int nativePrimaryInitializerMaxConsecutiveBypassAccepted = 0;
    bool confirmLowObservableParticleAfterArbiterBypass = false;
    bool confirmAcceptedLowObservableLegacyIcpWithParticlePrior = false;
    bool reuseRetainedFrameForMotionPriorNotify = true;
    bool probeAcceptedLocalBasinWithCoarseAlignment = false;
    bool probeLowObservableLegacyIcpWithCoarseAlignment = false;
    bool enableLostRecoveryFastReject = false;
    bool enableLostRecoveryLightweightReacquisition = false;
    bool suppressLegacyIcpInLostRecoveryLightweightReacquisition = true;
    bool prioritizePendingRecoveryConfirmation = true;
    bool suppressAcceptedOrderedPrimaryPriorHypothesis = true;
    bool suppressLegacyIcpInParticlePriorRetry = true;
    bool suppressLegacyIcpInRescuePriorHypothesis = true;
    bool suppressOrderedIcpInParticlePriorRetry = false;
    bool suppressOrderedIcpInRescuePriorHypothesis = false;
    int lostRecoveryLightweightReacquisitionStride = 8;
    int lostRecoveryLightweightReacquisitionMinSuppressedFrames = 16;
    int legacyIcpFailureRelocThreshold = 2;
    std::size_t legacyIcpFailureRelocMinValidPoints = 10000;
};

struct BasicTrackingPipelineRuntimeSummary {
    int processCount = 0;
    int referenceBuildCount = 0;
    int coarseAlignCount = 0;
    int coarseDeferredCount = 0;
    int lostRecoveryEpisodeFrameCount = 0;
    int lostRecoveryEscalationAllowedCount = 0;
    int lostRecoveryEscalationSuppressedCount = 0;
    int featureRelocAttemptAllowedCount = 0;
    int featureRelocAttemptSuppressedCount = 0;
    int featureRelocAttemptDeferredCount = 0;
    int lostRecoveryLightweightSkippedCount = 0;
    int lostRecoveryLightweightReacquisitionAllowedCount = 0;
    int lostRecoveryLightweightLegacyIcpSuppressedCount = 0;
    int pendingRecoveryConfirmationPrioritizedCount = 0;
    int pendingRecoveryConfirmationShortCircuitCount = 0;
    int pendingRecoveryConfirmationFallbackToPrimaryCount = 0;
    int acceptedOrderedPrimaryPriorHypothesisSuppressedCount = 0;
    int legacyIcpRescuePriorHypothesisSuppressedCount = 0;
    int particlePriorRetryLegacyIcpSuppressedCount = 0;
    int rescuePriorHypothesisLegacyIcpSuppressedCount = 0;
    int particlePriorRetryOrderedIcpSuppressedCount = 0;
    int rescuePriorHypothesisOrderedIcpSuppressedCount = 0;
    std::array<int, 6> coarseAttemptCountByKind{};
    std::array<int, 6> coarseAttemptSuccessCountByKind{};
    std::array<int, 6> coarseAttemptFailureCountByKind{};
    std::array<double, 6> coarseAttemptSecondsByKind{};
    int primaryCoarsePriorComparisonCount = 0;
    int primaryCoarseNoComparablePriorCount = 0;
    int primaryCoarseSelectedCount = 0;
    int primaryCoarseSelectedAcceptedCount = 0;
    int primaryCoarseSelectedRejectedCount = 0;
    int primaryCoarseArbiterConsideredCount = 0;
    int primaryCoarseArbiterBypassCount = 0;
    int primaryCoarseArbiterNoComparablePriorCount = 0;
    int primaryCoarseArbiterNonCvPriorCount = 0;
    int primaryCoarseArbiterLargeStepRejectCount = 0;
    int primaryCoarseArbiterLowReferenceRejectCount = 0;
    int primaryCoarseArbiterAcceptedCount = 0;
    int primaryCoarseArbiterRecoverableCount = 0;
    int primaryCoarseArbiterDroppedCount = 0;
    int primaryCoarseArbiterBypassBefore16AcceptedCount = 0;
    int primaryCoarseArbiterBypassBefore32AcceptedCount = 0;
    int primaryCoarseArbiterBypassAfter32AcceptedCount = 0;
    int primaryCoarseArbiterPriorHypothesisSuppressedCount = 0;
    int primaryCoarseArbiterLowObservableParticlePendingCount = 0;
    int nativePrimaryInitializerConsideredCount = 0;
    int nativePrimaryInitializerBypassCount = 0;
    int nativePrimaryInitializerNoPriorCount = 0;
    int nativePrimaryInitializerLowReferenceRejectCount = 0;
    int nativePrimaryInitializerLargeUpdateRejectCount = 0;
    int nativePrimaryInitializerConsecutiveBypassRejectCount = 0;
    int nativePrimaryInitializerAcceptedCount = 0;
    int nativePrimaryInitializerRecoverableCount = 0;
    int nativePrimaryInitializerDroppedCount = 0;
    int primaryCoarseSelectedOrderedIcpUsedCount = 0;
    int primaryCoarseSelectedLegacyIcpUsedCount = 0;
    int primaryCoarseSelectedLegacyIcpFailedCount = 0;
    int primaryCoarseVsPriorWithinHalfMmOneDegCount = 0;
    int primaryCoarseVsPriorWithinOneMmTwoDegCount = 0;
    int primaryCoarseVsPriorOverTwoMmFiveDegCount = 0;
    int primaryCoarseSelectedAcceptedComparisonCount = 0;
    int primaryCoarseSelectedAcceptedWithinHalfMmOneDegCount = 0;
    int primaryCoarseSelectedAcceptedWithinOneMmTwoDegCount = 0;
    int primaryCoarseSelectedAcceptedOverTwoMmFiveDegCount = 0;
    double primaryCoarseSelectedAcceptedTranslationSumMm = 0.0;
    double primaryCoarseSelectedAcceptedTranslationMaxMm = 0.0;
    double primaryCoarseSelectedAcceptedRotationSumRad = 0.0;
    double primaryCoarseSelectedAcceptedRotationMaxRad = 0.0;
    std::array<int, 7> primaryCoarseSelectedAcceptedCloseByPriorSource{};
    std::array<int, 7> primaryCoarseSelectedAcceptedLargeByPriorSource{};
    int primaryCoarseSelectedAcceptedCloseOrderedIcpUsedCount = 0;
    int primaryCoarseSelectedAcceptedCloseLegacyIcpUsedCount = 0;
    int primaryCoarseSelectedAcceptedCloseLegacyIcpFailedCount = 0;
    int primaryCoarseSelectedAcceptedLargeOrderedIcpUsedCount = 0;
    int primaryCoarseSelectedAcceptedLargeLegacyIcpUsedCount = 0;
    int primaryCoarseSelectedAcceptedLargeLegacyIcpFailedCount = 0;
    double primaryCoarseSelectedAcceptedClosePriorConfidenceSum = 0.0;
    double primaryCoarseSelectedAcceptedLargePriorConfidenceSum = 0.0;
    double primaryCoarseSelectedAcceptedClosePriorResidualSum = 0.0;
    double primaryCoarseSelectedAcceptedLargePriorResidualSum = 0.0;
    double primaryCoarseSelectedAcceptedClosePriorStepSumMm = 0.0;
    double primaryCoarseSelectedAcceptedLargePriorStepSumMm = 0.0;
    double primaryCoarseSelectedAcceptedClosePriorStepMaxMm = 0.0;
    double primaryCoarseSelectedAcceptedLargePriorStepMaxMm = 0.0;
    double primaryCoarseSelectedAcceptedClosePriorStepRotSumRad = 0.0;
    double primaryCoarseSelectedAcceptedLargePriorStepRotSumRad = 0.0;
    double primaryCoarseSelectedAcceptedClosePriorStepRotMaxRad = 0.0;
    double primaryCoarseSelectedAcceptedLargePriorStepRotMaxRad = 0.0;
    int primaryCoarseSelectedAcceptedPriorToRefinedComparisonCount = 0;
    int primaryCoarseSelectedAcceptedPriorToRefinedWithinHalfMmOneDegCount = 0;
    int primaryCoarseSelectedAcceptedPriorToRefinedWithinOneMmTwoDegCount = 0;
    int primaryCoarseSelectedAcceptedPriorToRefinedOverTwoMmFiveDegCount = 0;
    int primaryCoarseSelectedAcceptedPriorToRefinedCloseOrderedIcpUsedCount = 0;
    int primaryCoarseSelectedAcceptedPriorToRefinedCloseLegacyIcpUsedCount = 0;
    int primaryCoarseSelectedAcceptedPriorToRefinedLargeOrderedIcpUsedCount = 0;
    int primaryCoarseSelectedAcceptedPriorToRefinedLargeLegacyIcpUsedCount = 0;
    double primaryCoarseSelectedAcceptedPriorToRefinedTranslationSumMm = 0.0;
    double primaryCoarseSelectedAcceptedPriorToRefinedTranslationMaxMm = 0.0;
    double primaryCoarseSelectedAcceptedPriorToRefinedRotationSumRad = 0.0;
    double primaryCoarseSelectedAcceptedPriorToRefinedRotationMaxRad = 0.0;
    int primaryCoarseSelectedAcceptedOrderedIcpUpdateComparisonCount = 0;
    int primaryCoarseSelectedAcceptedOrderedIcpUpdateWithinHalfMmOneDegCount = 0;
    int primaryCoarseSelectedAcceptedOrderedIcpUpdateWithinOneMmTwoDegCount = 0;
    int primaryCoarseSelectedAcceptedOrderedIcpUpdateOverTwoMmFiveDegCount = 0;
    double primaryCoarseSelectedAcceptedOrderedIcpUpdateTranslationSumMm = 0.0;
    double primaryCoarseSelectedAcceptedOrderedIcpUpdateTranslationMaxMm = 0.0;
    double primaryCoarseSelectedAcceptedOrderedIcpUpdateRotationSumRad = 0.0;
    double primaryCoarseSelectedAcceptedOrderedIcpUpdateRotationMaxRad = 0.0;
    int primaryCoarseSelectedAcceptedLegacyIcpUpdateComparisonCount = 0;
    int primaryCoarseSelectedAcceptedLegacyIcpUpdateWithinHalfMmOneDegCount = 0;
    int primaryCoarseSelectedAcceptedLegacyIcpUpdateWithinOneMmTwoDegCount = 0;
    int primaryCoarseSelectedAcceptedLegacyIcpUpdateOverTwoMmFiveDegCount = 0;
    double primaryCoarseSelectedAcceptedLegacyIcpUpdateTranslationSumMm = 0.0;
    double primaryCoarseSelectedAcceptedLegacyIcpUpdateTranslationMaxMm = 0.0;
    double primaryCoarseSelectedAcceptedLegacyIcpUpdateRotationSumRad = 0.0;
    double primaryCoarseSelectedAcceptedLegacyIcpUpdateRotationMaxRad = 0.0;
    double primaryCoarseVsPriorTranslationSumMm = 0.0;
    double primaryCoarseVsPriorTranslationMaxMm = 0.0;
    double primaryCoarseVsPriorRotationSumRad = 0.0;
    double primaryCoarseVsPriorRotationMaxRad = 0.0;
    int fineAlignCount = 0;
    int validationCount = 0;
    int mapUpdateCount = 0;
    int retainedSnapshotCount = 0;
    double totalProcessSeconds = 0.0;
    double preprocessSeconds = 0.0;
    double frameQualitySeconds = 0.0;
    double motionPriorSeconds = 0.0;
    double referenceSeconds = 0.0;
    double coarseSeconds = 0.0;
    double initializerSeconds = 0.0;
    double fineAlignSeconds = 0.0;
    double validationSeconds = 0.0;
    double relocSeconds = 0.0;
    double stateCommitSeconds = 0.0;
    double mapUpdateSeconds = 0.0;
    double retainSnapshotSeconds = 0.0;
    double motionPriorNotifySeconds = 0.0;
    double schedulerSeconds = 0.0;
    double metricsSeconds = 0.0;
    double publishSeconds = 0.0;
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
                          BasicTrackingPipelineOptions options = {},
                          TrackingReferenceMapService* trackingMapService =
                              nullptr,
                          SurfaceMap* recoverySurfaceMap = nullptr);

    TrackingResult<TrackingPipelineResult> process(const TrackingPipelineInput& input) override;
    const BasicTrackingPipelineOptions& options() const noexcept;
    const BasicTrackingPipelineRuntimeSummary& runtimeSummary() const noexcept;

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
    TrackingReferenceMapService* trackingMapService_ = nullptr;
    SurfaceMap* recoverySurfaceMap_ = nullptr;
    BasicTrackingPipelineOptions options_{};
    Eigen::Matrix4f lastAcceptedPose_ = Eigen::Matrix4f::Identity();
    bool lastAcceptedPoseValid_ = false;
    int lastAcceptedFrameId_ = -1;
    MotionPriorSource lastAcceptedPriorSource_ = MotionPriorSource::None;
    ReferenceSource lastAcceptedReferenceSource_ = ReferenceSource::None;
    std::optional<RetainedSurfaceFrame> lastAcceptedFrame_{};
    Eigen::Matrix4f lastReferenceAnchorPose_ = Eigen::Matrix4f::Identity();
    bool lastReferenceAnchorPoseValid_ = false;
    int lastReferenceAnchorFrameId_ = -1;
    std::optional<RetainedSurfaceFrame> lastReferenceAnchorFrame_{};
    int consecutivePrimaryCoarseArbiterBypassAcceptCount_ = 0;
    int acceptedFrameCount_ = 0;
    struct PendingRecoveryBranch {
        Eigen::Matrix4f pose = Eigen::Matrix4f::Identity();
        bool poseValid = false;
        int frameId = -1;
        MotionPriorSource priorSource = MotionPriorSource::None;
        ReferenceSource referenceSource = ReferenceSource::None;
        std::optional<RetainedSurfaceFrame> frame{};
    };
    std::optional<PendingRecoveryBranch> pendingRecoveryBranch_{};
    int lostRecoveryEscalationAnchorFrameId_ = -1;
    int lostRecoveryEscalationSuppressedAnchorFrameCount_ = 0;
    int lostRecoveryLightweightAnchorFrameId_ = -1;
    int lostRecoveryLightweightAnchorAttemptCount_ = 0;
    int featureRelocAttemptAnchorFrameId_ = -1;
    int featureRelocFailureAnchorFrameId_ = -1;
    int featureRelocFailureCount_ = 0;
    int legacyIcpFailureCount_ = 0;
    BasicTrackingPipelineRuntimeSummary runtimeSummary_{};
};

} // namespace aidite::slam::tracking_v3
