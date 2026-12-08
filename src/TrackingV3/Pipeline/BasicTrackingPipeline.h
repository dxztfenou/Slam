#pragma once

#include "TrackingV3/Align/FineAligner.h"
#include "TrackingV3/Coarse/CoarseAligner.h"
#include "TrackingV3/Commit/AcceptedFrameCommitCoordinator.h"
#include "TrackingV3/Commit/StateCommitStage.h"
#include "TrackingV3/Init/PoseInitializer.h"
#include "TrackingV3/Map/SurfaceMap.h"
#include "TrackingV3/Metrics/TrackingMetricsSink.h"
#include "TrackingV3/Optimization/OptimizationScheduler.h"
#include "TrackingV3/Pipeline/TrackingPipeline.h"
#include "TrackingV3/Preprocess/PreprocessStage.h"
#include "TrackingV3/Prior/MotionPriorEstimator.h"
#include "TrackingV3/Prior/KinematicTrajectoryFilter.h"
#include "TrackingV3/Reference/MatureSurfaceAnchorIndex.h"
#include "TrackingV3/Publish/ResultPublisher.h"
#include "TrackingV3/Quality/FrameQualityEvaluator.h"
#include "TrackingV3/Recovery/ReLOCAdapter.h"
#include "TrackingV3/Reference/ReferenceProvider.h"
#include "TrackingV3/Reference/TrackingReferenceMapService.h"
#include "TrackingV3/Surface/SurfaceFrame.h"
#include "TrackingV3/Validate/PoseValidator.h"
#include "TrackingV3/Workflow/AttemptExecutor.h"
#include "TrackingV3/Workflow/AttemptPlanner.h"
#include "TrackingV3/Workflow/AcceptedFramePostCommitWorkflow.h"
#include "TrackingV3/Workflow/CandidateSelector.h"
#include "TrackingV3/Workflow/InitialAttemptWorkflow.h"
#include "TrackingV3/Workflow/RecoveryAttemptWorkflow.h"
#include "TrackingV3/Workflow/RejectedFrameWorkflow.h"
#include "TrackingV3/Workflow/ReLOCRecoveryWorkflow.h"
#include "TrackingV3/Workflow/AcceptedFrameTransactionWorkflow.h"
#include "TrackingV3/Workflow/TrackingAttemptOrchestrationWorkflow.h"
#include "TrackingV3/Workflow/TrackingFramePublicationWorkflow.h"
#include "TrackingV3/Workflow/TrackingFrameSchedulerWorkflow.h"
#include "TrackingV3/Workflow/TrackingModeStateMachine.h"
#include "TrackingV3/Workflow/TrackingRecoveryTransitionWorkflow.h"
#include "TrackingV3/Workflow/TrackingReferenceRequestFactory.h"

#include <Eigen/Core>

#include <array>
#include <cstddef>
#include <functional>
#include <memory>
#include <optional>

namespace aidite::slam::tracking_v3 {

struct BasicTrackingPipelineOptions {
    bool useCudaMatureSurfaceTracking = false;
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
    bool skipLkWhenPrimaryCoarseAlignment = false;
    bool useLightweightPriorWhenPrimaryCoarseDeferred = false;
    bool usePrimaryCoarseArbiter = false;
    bool useNativePrimaryInitializerArbiter = false;
    int nativePrimaryInitializerMaxConsecutiveBypassAccepted = 0;
    bool stageLowObservableParticleAfterArbiterBypassAsPendingRecovery = false;
    bool validateAcceptedLowObservableLegacyIcpWithParticlePrior = false;
    bool reuseRetainedFrameForMotionPriorNotify = true;
    bool validateAcceptedLocalBasinWithCoarseAlignment = false;
    bool validateLowObservableLegacyIcpWithCoarseAlignment = false;
    bool useLostRecoveryFastReject = false;
    bool useLostRecoveryLightweightReacquisition = false;
    bool skipLegacyIcpInLostRecoveryLightweightReacquisition = true;
    bool prioritizePendingRecoveryConfirmation = true;
    bool skipAcceptedOrderedPrimaryPriorHypothesis = true;
    bool skipLegacyIcpInParticlePriorRetry = true;
    bool skipLegacyIcpInRescuePriorHypothesis = true;
    bool skipOrderedIcpInParticlePriorRetry = false;
    bool skipOrderedIcpInRescuePriorHypothesis = false;
    int lostRecoveryLightweightReacquisitionStride = 8;
    int lostRecoveryLightweightReacquisitionMinDeferredFrames = 16;
    int legacyIcpFailureRelocThreshold = 2;
    std::size_t legacyIcpFailureRelocMinValidPoints = 10000;
    // Optional synchronous observation of the unmodified selector decision.
    std::function<void(int,
                       const TrackingAcceptedState&,
                       const TrackingPoseAttempt&,
                       const TrackingPoseAttempt&,
                       CandidatePreference)> observeAlternatePriorComparison;
    // Only invoked by the separately compiled SlamSample replay.
    std::function<bool(int,
                       const TrackingAcceptedState&,
                       const TrackingPoseAttempt&,
                       const TrackingPoseAttempt&)> keepPrimaryForSelectionReplay;
};

struct BasicTrackingPipelineRuntimeSummary {
    int processCount = 0;
    int referenceBuildCount = 0;
    int coarseAlignCount = 0;
    int coarseDeferredCount = 0;
    int lostRecoveryEpisodeFrameCount = 0;
    int lostRecoveryEscalationAllowedCount = 0;
    int lostRecoveryEscalationDeferredCount = 0;
    int featureRelocAttemptAllowedCount = 0;
    int featureRelocAttemptSkippedCount = 0;
    int featureRelocAttemptDeferredCount = 0;
    int lostRecoveryLightweightSkippedCount = 0;
    int lostRecoveryLightweightReacquisitionAllowedCount = 0;
    int lostRecoveryLightweightLegacyIcpSkippedCount = 0;
    int pendingRecoveryConfirmationPrioritizedCount = 0;
    int pendingRecoveryConfirmationShortCircuitCount = 0;
    int pendingRecoveryConfirmationFallbackToPrimaryCount = 0;
    int acceptedOrderedPrimaryPriorHypothesisSkippedCount = 0;
    int legacyIcpRescuePriorHypothesisSkippedCount = 0;
    int particlePriorRetryLegacyIcpSkippedCount = 0;
    int rescuePriorHypothesisLegacyIcpSkippedCount = 0;
    int particlePriorRetryOrderedIcpSkippedCount = 0;
    int rescuePriorHypothesisOrderedIcpSkippedCount = 0;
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
    int primaryCoarseArbiterPriorHypothesisSkippedCount = 0;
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
                          SurfaceMap* recoverySurfaceMap = nullptr,
                          AcceptedFrameCommitCoordinator*
                              acceptedFrameCommitCoordinator = nullptr);
    BasicTrackingPipeline(PreprocessStage& preprocess,
                          FrameQualityEvaluator& qualityEvaluator,
                          ReferenceProvider& referenceProvider,
                          CoarseAligner& coarseAligner,
                          MotionPriorEstimator& motionPrior,
                          PoseInitializer& poseInitializer,
                          FineAligner& fineAligner,
                          PoseValidator& poseValidator,
                          ReLOCAdapter& relocAdapter,
                          StateCommitStage* stateCommit,
                          TrackingMetricsSink& metricsSink,
                          ResultPublisher& resultPublisher,
                          OptimizationScheduler& optimizationScheduler,
                          SurfaceMap* surfaceMap,
                          BasicTrackingPipelineOptions options,
                          TrackingReferenceMapService* trackingMapService,
                          SurfaceMap* recoverySurfaceMap,
                          AcceptedFrameCommitCoordinator*
                              acceptedFrameCommitCoordinator);

    TrackingResult<TrackingPipelineResult> process(const TrackingPipelineInput& input) override;
    const BasicTrackingPipelineOptions& options() const noexcept;
    const BasicTrackingPipelineRuntimeSummary& runtimeSummary() const noexcept;
    void updateMatureSurfacePoses(uint64_t version, const Eigen::Matrix4f& worldToTracking,
                                  const MatureSurfaceAnchorIndex::PoseTable& published);

private:
    int acceptedFrameOrdinalBeforeFrame() const noexcept;

    PreprocessStage& preprocess_;
    FrameQualityEvaluator& qualityEvaluator_;
    ReferenceProvider& referenceProvider_;
    CoarseAligner& coarseAligner_;
    MotionPriorEstimator& motionPrior_;
    PoseInitializer& poseInitializer_;
    FineAligner& fineAligner_;
    PoseValidator& poseValidator_;
    ReLOCAdapter& relocAdapter_;
    StateCommitStage* stateCommit_ = nullptr;
    TrackingMetricsSink& metricsSink_;
    ResultPublisher& resultPublisher_;
    SurfaceMap* surfaceMap_ = nullptr;
    TrackingReferenceMapService* trackingMapService_ = nullptr;
    SurfaceMap* recoverySurfaceMap_ = nullptr;
    BasicTrackingPipelineOptions options_{};
    AcceptedFrameCommitCoordinator* acceptedFrameCommitCoordinator_ = nullptr;
    TrackingModeStateMachine modeState_{};
    KinematicTrajectoryFilter kinematic_{};
    MatureSurfaceAnchorIndex matureSurface_{};
    int lastAnchorQueryFrame_ = -1;
    BasicTrackingPipelineRuntimeSummary runtimeSummary_{};
    AttemptPlanner attemptPlanner_{};
    CandidateSelector candidateSelector_{};
    TrackingReferenceRequestFactory referenceRequestFactory_{};
    AttemptExecutor attemptExecutor_;
    InitialAttemptWorkflow initialAttemptWorkflow_;
    RecoveryAttemptWorkflow recoveryAttemptWorkflow_;
    TrackingAttemptOrchestrationWorkflow attemptOrchestrationWorkflow_;
    ReLOCRecoveryWorkflow relocRecoveryWorkflow_;
    TrackingRecoveryTransitionWorkflow recoveryTransitionWorkflow_;
    TrackingFrameSchedulerWorkflow schedulerWorkflow_;
    TrackingFramePublicationWorkflow publicationWorkflow_;
    AcceptedFramePostCommitWorkflow postCommitWorkflow_;
    AcceptedFrameTransactionWorkflow transactionWorkflow_;
    RejectedFrameWorkflow rejectedFrameWorkflow_;
};

} // namespace aidite::slam::tracking_v3
