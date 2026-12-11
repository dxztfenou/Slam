#include "TrackingV3/Pipeline/BasicTrackingPipeline.h"

#include "TrackingV3/Commit/AcceptedFrameProjections.h"
#include "TrackingV3/Runtime/OnlineLoopPoseOverlay.h"
#include "Log.h"

#include <chrono>
#include <optional>

namespace aidite::slam::tracking_v3 {
namespace {

struct ScopedPipelineSeconds {
    explicit ScopedPipelineSeconds(double& targetSeconds)
        : target(targetSeconds)
        , start(std::chrono::steady_clock::now())
    {
    }

    ~ScopedPipelineSeconds()
    {
        target += std::chrono::duration<double>(
                      std::chrono::steady_clock::now() - start)
                      .count();
    }

    double& target;
    std::chrono::steady_clock::time_point start;
};

TrackingPipelineResult makeInitialResult(const TrackingPipelineInput& input, TrackingStatusCode status)
{
    TrackingPipelineResult result;
    result.status = status;
    result.completed = false;
    result.decision.type = TrackingDecisionType::Dropped;
    result.decision.reason = TrackingRiskReason::LegacyFailure;
    if (input.frame != nullptr) {
        result.frameId = input.frame->frameId();
        result.decision.frameId = input.frame->frameId();
    }
    return result;
}

void appendStageStatus(TrackingPipelineResult& result,
                       TrackingPipelineStage stage,
                       TrackingStatusCode status,
                       TrackingStatusCode& firstFailure,
                       bool blocking = true)
{
    result.stageStatuses.push_back({stage, status});
    if (blocking && isOk(firstFailure) && isFailure(status)) {
        firstFailure = status;
    }
}

TrackingAcceptedState makeAcceptedState(const AcceptedFrameRecord& record)
{
    TrackingAcceptedState state;
    state.pose = record.pose;
    state.poseValid = record.decision.poseValid;
    state.frameId = record.frameId;
    state.priorSource = record.mapRequest.priorSource;
    state.referenceSource = record.mapRequest.referenceSource;
    state.frame = record.frame;
    return state;
}

} // namespace

BasicTrackingPipeline::BasicTrackingPipeline(PreprocessStage& preprocess,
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
                                             SurfaceMap* surfaceMap,
                                             BasicTrackingPipelineOptions options,
                                             TrackingReferenceMapService*
                                                 trackingMapService,
                                             SurfaceMap* recoverySurfaceMap,
                                             AcceptedFrameCommitCoordinator*
                                                 acceptedFrameCommitCoordinator)
    : preprocess_(preprocess)
    , qualityEvaluator_(qualityEvaluator)
    , referenceProvider_(referenceProvider)
    , coarseAligner_(coarseAligner)
    , motionPrior_(motionPrior)
    , poseInitializer_(poseInitializer)
    , fineAligner_(fineAligner)
    , poseValidator_(poseValidator)
    , relocAdapter_(relocAdapter)
    , stateCommit_(&stateCommit)
    , metricsSink_(metricsSink)
    , resultPublisher_(resultPublisher)
    , surfaceMap_(surfaceMap)
    , trackingMapService_(trackingMapService)
    , recoverySurfaceMap_(recoverySurfaceMap != nullptr ? recoverySurfaceMap
                                                        : surfaceMap)
    , options_(options)
    , acceptedFrameCommitCoordinator_(acceptedFrameCommitCoordinator)
    , attemptExecutor_(referenceProvider_,
                       coarseAligner_,
                       poseInitializer_,
                       fineAligner_,
                       poseValidator_)
    , initialAttemptWorkflow_(attemptPlanner_,
                              attemptExecutor_,
                              candidateSelector_,
                              referenceRequestFactory_)
    , recoveryAttemptWorkflow_(attemptPlanner_,
                               attemptExecutor_,
                               candidateSelector_,
                               motionPrior_,
                               referenceRequestFactory_)
    , attemptOrchestrationWorkflow_(initialAttemptWorkflow_,
                                    recoveryAttemptWorkflow_,
                                    attemptExecutor_,
                                    candidateSelector_,
                                    modeState_)
    , relocRecoveryWorkflow_(relocAdapter_)
    , schedulerWorkflow_(optimizationScheduler)
    , publicationWorkflow_(metricsSink_, resultPublisher_)
    , postCommitWorkflow_(modeState_,
                          motionPrior_,
                          metricsSink_,
                          resultPublisher_,
                          schedulerWorkflow_)
    , transactionWorkflow_(acceptedFrameCommitCoordinator,
                           stateCommit_,
                           postCommitWorkflow_,
                           trackingMapService_,
                           surfaceMap_)
    , rejectedFrameWorkflow_(modeState_,
                             schedulerWorkflow_,
                             publicationWorkflow_)
{
}

BasicTrackingPipeline::BasicTrackingPipeline(
    PreprocessStage& preprocess,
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
    AcceptedFrameCommitCoordinator* acceptedFrameCommitCoordinator)
    : preprocess_(preprocess)
    , qualityEvaluator_(qualityEvaluator)
    , referenceProvider_(referenceProvider)
    , coarseAligner_(coarseAligner)
    , motionPrior_(motionPrior)
    , poseInitializer_(poseInitializer)
    , fineAligner_(fineAligner)
    , poseValidator_(poseValidator)
    , relocAdapter_(relocAdapter)
    , stateCommit_(stateCommit)
    , metricsSink_(metricsSink)
    , resultPublisher_(resultPublisher)
    , surfaceMap_(surfaceMap)
    , trackingMapService_(trackingMapService)
    , recoverySurfaceMap_(recoverySurfaceMap != nullptr ? recoverySurfaceMap
                                                        : surfaceMap)
    , options_(options)
    , acceptedFrameCommitCoordinator_(acceptedFrameCommitCoordinator)
    , attemptExecutor_(referenceProvider_,
                       coarseAligner_,
                       poseInitializer_,
                       fineAligner_,
                       poseValidator_)
    , initialAttemptWorkflow_(attemptPlanner_,
                              attemptExecutor_,
                              candidateSelector_,
                              referenceRequestFactory_)
    , recoveryAttemptWorkflow_(attemptPlanner_,
                               attemptExecutor_,
                               candidateSelector_,
                               motionPrior_,
                               referenceRequestFactory_)
    , attemptOrchestrationWorkflow_(initialAttemptWorkflow_,
                                    recoveryAttemptWorkflow_,
                                    attemptExecutor_,
                                    candidateSelector_,
                                    modeState_)
    , relocRecoveryWorkflow_(relocAdapter_)
    , schedulerWorkflow_(optimizationScheduler)
    , publicationWorkflow_(metricsSink_, resultPublisher_)
    , postCommitWorkflow_(modeState_,
                          motionPrior_,
                          metricsSink_,
                          resultPublisher_,
                          schedulerWorkflow_)
    , transactionWorkflow_(acceptedFrameCommitCoordinator,
                           stateCommit_,
                           postCommitWorkflow_,
                           trackingMapService_,
                           surfaceMap_)
    , rejectedFrameWorkflow_(modeState_,
                             schedulerWorkflow_,
                             publicationWorkflow_)
{
}

int BasicTrackingPipeline::acceptedFrameOrdinalBeforeFrame() const noexcept
{
    if (acceptedFrameCommitCoordinator_ == nullptr) {
        return 0;
    }
    const uint64_t committedOrdinal =
        acceptedFrameCommitCoordinator_->store().summary().committedOrdinal;
    return committedOrdinal > static_cast<uint64_t>(std::numeric_limits<int>::max())
        ? std::numeric_limits<int>::max()
        : static_cast<int>(committedOrdinal);
}

const BasicTrackingPipelineOptions& BasicTrackingPipeline::options() const noexcept
{
    return options_;
}

const BasicTrackingPipelineRuntimeSummary&
BasicTrackingPipeline::runtimeSummary() const noexcept
{
    return runtimeSummary_;
}

void BasicTrackingPipeline::updateMatureSurfacePoses(
    uint64_t version, const Eigen::Matrix4f& worldToTracking,
    const MatureSurfaceAnchorIndex::PoseTable& published)
{
    if (options_.useCudaMatureSurfaceTracking) {
        matureSurface_.updatePoses(version, worldToTracking, published);
    }
}

TrackingResult<TrackingPipelineResult> BasicTrackingPipeline::process(const TrackingPipelineInput& input)
{
    ScopedPipelineSeconds totalTimer(runtimeSummary_.totalProcessSeconds);
    ++runtimeSummary_.processCount;

    if (input.frame == nullptr) {
        return TrackingResult<TrackingPipelineResult>::failure(TrackingStatusCode::InvalidInput,
                                                               "BasicTrackingPipeline",
                                                               "pipeline input frame is missing");
    }

    TrackingPipelineResult result = makeInitialResult(input, TrackingStatusCode::Ok);
    TrackingStatusCode firstFailure = TrackingStatusCode::Ok;
    std::optional<AcceptedFrameRecord> lastCommittedAcceptedRecord;
    if (acceptedFrameCommitCoordinator_ != nullptr) {
        const auto lastCommitted =
            acceptedFrameCommitCoordinator_->store().lastCommitted();
        if (lastCommitted && lastCommitted.value.has_value()) {
            lastCommittedAcceptedRecord = lastCommitted.value.value();
        }
    }
    const TrackingAcceptedState committedAccepted =
        lastCommittedAcceptedRecord.has_value()
            ? makeAcceptedState(lastCommittedAcceptedRecord.value())
            : modeState_.state().accepted;
    const TrackingModeSnapshot frameMode =
        modeState_.beginFrame(input.frame->frameId(), committedAccepted);
    const bool contextLastAcceptedPoseValid = committedAccepted.poseValid;
    const int contextLastAcceptedFrameId = committedAccepted.frameId;
    const MotionPriorSource contextLastAcceptedPriorSource =
        committedAccepted.priorSource;
    const ReferenceSource contextLastAcceptedReferenceSource =
        committedAccepted.referenceSource;
    const uint64_t contextAcceptedRecoveryEpisodeId =
        lastCommittedAcceptedRecord.has_value()
            ? lastCommittedAcceptedRecord->recoveryEpisodeId
            : 0U;
    const uint64_t contextAcceptedPoseFingerprint =
        lastCommittedAcceptedRecord.has_value()
            ? lastCommittedAcceptedRecord->poseFingerprint
            : 0U;
    const uint64_t contextAcceptedSequenceFingerprint =
        lastCommittedAcceptedRecord.has_value()
            ? lastCommittedAcceptedRecord->sequenceFingerprint
            : 0U;
    const bool pendingRecoveryWasContiguous =
        frameMode.pendingRecoveryWasContiguous;
    const bool pendingRecoveryActiveAtFrameStart =
        modeState_.state().pendingRecovery.has_value();
    const int pendingRecoveryFrameIdAtFrameStart =
        pendingRecoveryActiveAtFrameStart
            ? modeState_.state().pendingRecovery->frameId
            : -1;

    PreprocessInput preprocessInput;
    preprocessInput.frame = input.frame;
    preprocessInput.context = input.context;
    preprocessInput.requestFrameQuality = true;
    auto preprocessResult = [&]() {
        ScopedPipelineSeconds timer(runtimeSummary_.preprocessSeconds);
        return preprocess_.run(preprocessInput);
    }();
    appendStageStatus(result, TrackingPipelineStage::Preprocess, preprocessResult.code, firstFailure);

    FrameQualityRequest qualityRequest = preprocessResult.value.qualityRequest;
    qualityRequest.frameId = input.frame->frameId();
    if (qualityRequest.frame == nullptr) {
        qualityRequest.frame = input.frame;
    }
    auto qualityResult = [&]() {
        ScopedPipelineSeconds timer(runtimeSummary_.frameQualitySeconds);
        return qualityEvaluator_.evaluate(qualityRequest);
    }();
    appendStageStatus(result, TrackingPipelineStage::FrameQuality, qualityResult.code, firstFailure);

    const TrackingAttemptOrchestrationPreflight orchestrationPreflight =
        attemptOrchestrationWorkflow_.prepareFrame({
            input.frame->frameId(),
            frameMode,
            options_,
            runtimeSummary_});
    if (orchestrationPreflight.rejectBeforeAttempt) {
        RejectedFrameWorkflowInput rejectedInput;
        rejectedInput.frameId = input.frame->frameId();
        rejectedInput.reason = orchestrationPreflight.rejectionReason;
        rejectedInput.summaryStatus = orchestrationPreflight.rejectionStatus;
        rejectedInput.frameQuality = qualityResult.value;
        rejectedInput.lastAcceptedPoseValid = contextLastAcceptedPoseValid;
        rejectedInput.lastAcceptedFrameId = contextLastAcceptedFrameId;
        rejectedInput.acceptedFrameOrdinalBeforeFrame =
            acceptedFrameOrdinalBeforeFrame();
        rejectedInput.lastAcceptedPriorSource =
            contextLastAcceptedPriorSource;
        rejectedInput.lastAcceptedReferenceSource =
            contextLastAcceptedReferenceSource;
        const RejectedFrameWorkflowResult rejectedResult =
            rejectedFrameWorkflow_.publishRejectedFrame(rejectedInput,
                                                        result,
                                                        firstFailure);
        runtimeSummary_.schedulerSeconds += rejectedResult.schedulerSeconds;
        runtimeSummary_.metricsSeconds += rejectedResult.metricsSeconds +
                                          rejectedResult.stageLogSeconds;
        runtimeSummary_.publishSeconds += rejectedResult.publishSeconds;

        result.status = firstFailure;
        result.completed = isOk(result.status);
        return TrackingResult<TrackingPipelineResult>::success(result);
    }

    const MotionPriorRequest priorRequest =
        TrackingAttemptOrchestrationWorkflow::makeRoutineMotionPriorRequest(
            input.frame->frameId(),
            input.frame,
            committedAccepted,
            options_,
            &orchestrationPreflight);
    auto priorResult = [&]() {
        ScopedPipelineSeconds timer(runtimeSummary_.motionPriorSeconds);
        return motionPrior_.estimate(priorRequest);
    }();
    appendStageStatus(result,
                      TrackingPipelineStage::MotionPrior,
                      priorResult.code,
                      firstFailure);

    TrackingReferenceRequestContext workflowReferenceContext;
    workflowReferenceContext.frameId = input.frame->frameId();
    workflowReferenceContext.frame = input.frame;
    workflowReferenceContext.accepted = committedAccepted;
    workflowReferenceContext.projectiveReferenceUsesAnchor =
        surfaceMap_ != nullptr;
    workflowReferenceContext.sustainedLostRecoveryNeedsDenseLegacyIcp =
        orchestrationPreflight.sustainedLostRecoveryNeedsDenseLegacyIcp;
    workflowReferenceContext.lastCommittedAcceptedRecord =
        lastCommittedAcceptedRecord.has_value()
            ? &lastCommittedAcceptedRecord.value()
            : nullptr;
    AnchorSurfaceSamples anchorSamples;
    KinematicPrediction prediction;
    MatureSurfaceAnchorIndex::Matches matureMatches;
    if (options_.useCudaMatureSurfaceTracking) {
        anchorSamples = sampleAnchorSurface(*input.frame);
        if (committedAccepted.poseValid && anchorSamples.size() > 0) {
            if (kinematic_.lastFrameId() != committedAccepted.frameId) {
                kinematic_.reset();
                const auto previous = committedAccepted.frame
                    ? sampleAnchorSurface(*committedAccepted.frame).center : anchorSamples.center;
                kinematic_.observe(committedAccepted.frameId, committedAccepted.pose, previous, 0.20, 0.35);
            } else if (kinematic_.lastPose() != committedAccepted.pose) {
                kinematic_.applyWorldCorrection(
                    onlineLoopTailCorrection(kinematic_.lastPose(), committedAccepted.pose));
            }
            prediction = kinematic_.predict(input.frame->frameId(), anchorSamples.center);
            if (prediction.continuous() && input.frame->frameId() - lastAnchorQueryFrame_ >= 2) {
                matureMatches = matureSurface_.query(input.frame->frameId(), prediction.pose, anchorSamples);
                if (!matureMatches.empty()) lastAnchorQueryFrame_ = input.frame->frameId();
            }
        }
    }
    const MatureSurfaceQuery matureQuery{anchorSamples, matureMatches, prediction.pose};
    TrackingAttemptOrchestrationOutcome orchestrationOutcome =
        attemptOrchestrationWorkflow_.execute({
        input.frame->frameId(),
        input.frame,
        priorResult.value,
        frameMode,
        committedAccepted,
        qualityResult.value,
        workflowReferenceContext,
        orchestrationPreflight,
        options_,
        runtimeSummary_,
        result,
        firstFailure,
        prediction.continuous() ? &prediction : nullptr,
        matureMatches.empty() ? nullptr : &matureQuery});
    TrackingPoseAttempt finalAttempt =
        std::move(orchestrationOutcome.selectedAttempt);
    TrackingFinalFramePrimaryAttemptPublicationTrace primaryAttemptTrace =
        orchestrationOutcome.primaryAttemptTrace;
    TrackingFrameRetryPublicationTrace retryTrace =
        orchestrationOutcome.retryTrace;
    const std::optional<ReferenceResult>& raycastReferenceForGuideUpdate =
        orchestrationOutcome.latestRaycastReference;
    const int selectedAttemptKind = orchestrationOutcome.selectedAttemptKind;
    const bool selectedAttemptWasAccepted =
        orchestrationOutcome.selectedAttemptWasAccepted;
    const bool selectedAttemptFollowsPrimaryCoarseArbiterBypass =
        orchestrationOutcome
            .selectedAttemptFollowsPrimaryCoarseArbiterBypass;
    auto referenceResult = std::move(finalAttempt.referenceResult);
    auto coarseResult = std::move(finalAttempt.coarseResult);
    auto initializerResult = std::move(finalAttempt.initializerResult);
    auto alignmentRequest = std::move(finalAttempt.alignmentRequest);
    auto alignmentResult = std::move(finalAttempt.alignmentResult);
    auto validationResult = std::move(finalAttempt.validationResult);
    const TrackingDecision preRelocDecision = validationResult.value;
    result.decision = validationResult.value;
    result.decision.frameId = input.frame->frameId();
    if (result.decision.type == TrackingDecisionType::Accepted && !result.decision.poseValid) {
        if (alignmentResult.value.poseValid) {
            result.decision.pose = alignmentResult.value.pose;
            result.decision.poseValid = true;
        } else if (initializerResult.value.poseValid) {
            result.decision.pose = initializerResult.value.pose;
            result.decision.poseValid = true;
        }
    }

    ReLOCRecoveryWorkflowOptions relocOptions;
    relocOptions.triggerRelocOnSustainedLegacyIcpFailure =
        options_.triggerRelocOnSustainedLegacyIcpFailure;
    relocOptions.legacyIcpFailureRelocMinValidPoints =
        options_.legacyIcpFailureRelocMinValidPoints;
    relocOptions.legacyIcpFailureRelocThreshold =
        options_.legacyIcpFailureRelocThreshold;
    relocOptions.boundFeatureRelocToLostRecoveryEpisode =
        options_.boundFeatureRelocToLostRecoveryEpisode;
    relocOptions.dropAcceptedPoseOnRelocFailure =
        options_.dropAcceptedPoseOnRelocFailure;
    ReLOCRecoveryWorkflowOutcome relocOutcome =
        relocRecoveryWorkflow_.execute({
            input.frame->frameId(),
            input.frame,
            recoverySurfaceMap_,
            qualityResult.value,
            relocOptions,
            committedAccepted,
            modeState_,
            result,
            firstFailure,
            runtimeSummary_,
            lastCommittedAcceptedRecord.has_value()
                ? &lastCommittedAcceptedRecord.value()
                : nullptr,
            alignmentRequest,
            alignmentResult.value});
    const int legacyIcpFailureCountForSummary =
        relocOutcome.legacyIcpFailureCount;
    const bool sustainedLegacyIcpFailureReloc =
        relocOutcome.sustainedLegacyIcpFailureReloc;
    const bool relocAttempted = relocOutcome.attempted;
    const bool relocAccepted = relocOutcome.accepted;
    const ReLOCResult& relocSummary = relocOutcome.summary;

    const bool statePromotionDeferred =
        orchestrationOutcome.deferUngroundedFallbackPriorPromotion &&
        !relocAccepted;
    if (statePromotionDeferred) {
        result.decision.type = TrackingDecisionType::RejectedRecoverable;
        result.decision.reason = TrackingRiskReason::ReferenceInsufficient;
    }
    primaryAttemptTrace.statePromotionDeferred = statePromotionDeferred;
    const bool selectedAttemptCompleted =
        referenceResult &&
        initializerResult &&
        alignmentResult &&
        validationResult;
    if (result.decision.type == TrackingDecisionType::Accepted &&
        (selectedAttemptCompleted || relocAccepted)) {
        firstFailure = TrackingStatusCode::Ok;
    }

    bool committed = false;
    StateCommitResult commitResult;
    TrackingMetrics metrics;
    metrics.frameId = input.frame->frameId();
    metrics.residual = alignmentResult.value.residual;
    metrics.overlap = alignmentResult.value.overlap;
    metrics.correspondenceCount = alignmentResult.value.correspondenceCount;
    metrics.priorSource = alignmentRequest.priorSource;
    metrics.referenceSource = alignmentRequest.referenceSource;
    metrics.riskReason = result.decision.reason;

    const TrackingRecoveryTransitionResult recoveryTransition =
        recoveryTransitionWorkflow_.classify({
            result.decision,
            initializerResult.value,
            alignmentResult.value,
            metrics,
            runtimeSummary_,
            selectedAttemptKind,
            selectedAttemptWasAccepted,
            relocAccepted,
            contextLastAcceptedPoseValid,
            contextLastAcceptedFrameId,
            pendingRecoveryWasContiguous,
            modeState_.state().pendingRecovery.has_value(),
            options_.stageLowObservableParticleAfterArbiterBypassAsPendingRecovery,
            options_.usePrimaryCoarseArbiter,
            selectedAttemptFollowsPrimaryCoarseArbiterBypass,
            primaryAttemptTrace.primaryCoarseArbiterReferenceLowObservable});
    const bool currentFrameStartsPendingRecovery =
        recoveryTransition.currentFrameStartsPendingRecovery;
    const bool currentFrameConfirmsPendingRecovery =
        recoveryTransition.currentFrameConfirmsPendingRecovery;
    primaryAttemptTrace.statePromotionDeferred =
        statePromotionDeferred || currentFrameStartsPendingRecovery;
    const int pendingRecoveryFrameIdForSummary =
        currentFrameStartsPendingRecovery ? input.frame->frameId()
                                          : pendingRecoveryFrameIdAtFrameStart;

    uint64_t acceptedCommitOrdinal = 0U;
    uint64_t acceptedTrackingMapProjectionOrdinal = 0U;
    uint64_t acceptedMotionHistoryProjectionOrdinal = 0U;
    int acceptedMapProjectionFrameId = -1;
    int acceptedMotionHistoryProjectionFrameId = -1;
    std::size_t acceptedMotionHistorySize = 0U;
    TrackingStatusCode acceptedMapProjectionStatus =
        TrackingStatusCode::NotImplemented;
    TrackingStatusCode acceptedMotionHistoryProjectionStatus =
        TrackingStatusCode::NotImplemented;
    bool acceptedMapProjectionUsesAcceptedHandle = false;
    bool acceptedInputHandleMatchesRecord = false;
    bool acceptedRecordCommitted = false;
    uint64_t acceptedRecoveryEpisodeId = 0U;
    uint64_t acceptedPoseFingerprint = 0U;
    uint64_t acceptedSequenceFingerprint = 0U;
    bool acceptedTrackingMapIntegrated = false;

    if (result.decision.type == TrackingDecisionType::Accepted) {
        const bool hadAcceptedPoseBeforeCommit =
            committedAccepted.poseValid;
        const int acceptedFrameOrdinalBeforeCommit =
            acceptedFrameOrdinalBeforeFrame();
        const AcceptedFrameTransactionResult transaction =
            transactionWorkflow_.commitAcceptedFrame({
                *input.frame,
                result.decision,
                metrics,
                qualityResult.value,
                alignmentRequest.priorSource,
                alignmentRequest.referenceSource,
                alignmentResult.value,
                relocSummary.nativeAlignment ? ReferenceResult{} : referenceResult.value,
                relocSummary.nativeAlignment ? std::nullopt : raycastReferenceForGuideUpdate,
                runtimeSummary_,
                acceptedFrameOrdinalBeforeCommit,
                hadAcceptedPoseBeforeCommit,
                currentFrameStartsPendingRecovery,
                currentFrameConfirmsPendingRecovery,
                pendingRecoveryWasContiguous,
                options_.reuseRetainedFrameForMotionPriorNotify,
                finalAttempt.primaryCoarseArbiterBypassed});

        acceptedCommitOrdinal = transaction.acceptedCommitOrdinal;
        acceptedTrackingMapProjectionOrdinal =
            transaction.acceptedTrackingMapProjectionOrdinal;
        acceptedMotionHistoryProjectionOrdinal =
            transaction.acceptedMotionHistoryProjectionOrdinal;
        acceptedMapProjectionStatus = transaction.acceptedMapProjectionStatus;
        acceptedMotionHistoryProjectionStatus =
            transaction.acceptedMotionHistoryProjectionStatus;
        acceptedMapProjectionFrameId = transaction.acceptedMapProjectionFrameId;
        acceptedMotionHistoryProjectionFrameId =
            transaction.acceptedMotionHistoryProjectionFrameId;
        acceptedMotionHistorySize = transaction.acceptedMotionHistorySize;
        acceptedMapProjectionUsesAcceptedHandle =
            transaction.acceptedMapProjectionUsesAcceptedHandle;
        acceptedRecordCommitted = transaction.acceptedRecordCommitted;
        acceptedInputHandleMatchesRecord =
            transaction.acceptedInputHandleMatchesRecord;
        acceptedRecoveryEpisodeId = transaction.acceptedRecoveryEpisodeId;
        acceptedPoseFingerprint = transaction.acceptedPoseFingerprint;
        acceptedSequenceFingerprint =
            transaction.acceptedSequenceFingerprint;
        acceptedTrackingMapIntegrated =
            transaction.acceptedTrackingMapIntegrated;
        committed = transaction.committed;
        commitResult = transaction.commitResult;
        if (committed && transaction.commit && !currentFrameStartsPendingRecovery) {
            relocAdapter_.onFrameCommitted(transaction.commit.value);
            if (options_.useCudaMatureSurfaceTracking && anchorSamples.size() > 0) {
                const auto& record = transaction.commit.value;
                const auto& fit = alignmentResult.value;
                if (fit.matureAnchorFrameId >= 0 && prediction.continuous() && !relocSummary.nativeAlignment) {
                    kinematic_.adoptAnchoredPose(record.frameId, record.pose, prediction);
                    if (fit.poseUpdateTranslationMm >= 0.4) {
                        LogInfo("TRACKING_V3_MATURE_ANCHOR frame={} anchor={} correctionMm={:.4f} overlap={:.4f} rmsMm={:.4f} rankRatio={:.6f}",
                            record.frameId, fit.matureAnchorFrameId, fit.poseUpdateTranslationMm,
                            fit.overlap, fit.residual, fit.matureAnchorRankRatio);
                    }
                } else {
                    if (relocAccepted) kinematic_.reset();
                    kinematic_.observe(record.frameId, record.pose, anchorSamples.center, fit.residual, fit.overlap);
                }
                if (transaction.acceptedTrackingMapIntegrated) {
                    matureSurface_.insert(record.frameId, record.commitOrdinal, record.pose, std::move(anchorSamples));
                }
            }
        }

        for (std::size_t i = 0; i < transaction.stageStatusCount; ++i) {
            appendStageStatus(result,
                              transaction.stageStatuses[i].stage,
                              transaction.stageStatuses[i].status,
                              firstFailure);
        }
        if (!committed && isOk(firstFailure)) {
            firstFailure = transaction.transactionStatus;
        }

        if (!committed && transaction.pendingReplayRequired) {
            if (isFailure(transaction.continuationStatus) &&
                isOk(firstFailure)) {
                firstFailure = transaction.continuationStatus;
            }
            result.status = firstFailure;
            result.completed = false;
            auto failure = TrackingResult<TrackingPipelineResult>::failure(
                result.status,
                "BasicTrackingPipeline",
                "accepted frame is degraded pending critical-projection replay");
            failure.value = result;
            return failure;
        }

        const TrackingFrameSchedulerResult schedulerResult =
            transaction.committed && transaction.commit
                ? schedulerWorkflow_.notifyFrameAccepted(transaction.commit.value,
                                                         result.decision,
                                                         metrics)
                : schedulerWorkflow_.notifyAcceptedFrameOutcome(input.frame->frameId(),
                                                                commitResult,
                                                                result.decision,
                                                                metrics,
                                                                committed);
        runtimeSummary_.schedulerSeconds += schedulerResult.seconds;
        appendStageStatus(result,
                          TrackingPipelineStage::OptimizationScheduler,
                          schedulerResult.status,
                          firstFailure);
    } else {
        const RejectedFrameWorkflowResult rejectedResult =
            rejectedFrameWorkflow_
                .recordRejectedTransition({input.frame->frameId(),
                                           pendingRecoveryWasContiguous,
                                           result.decision.reason,
                                           metrics.correspondenceCount,
                                           metrics.overlap},
                                          result,
                                          firstFailure);
        runtimeSummary_.schedulerSeconds += rejectedResult.schedulerSeconds;
    }

    const TrackingStatusCode pipelineStatus = firstFailure;
    const TrackingPostSelectedAttemptPublicationTrace postSelectedTrace{
        alignmentResult.value,
        coarseResult,
        initializerResult,
        referenceResult,
        qualityResult.value,
        finalAttempt,
        primaryAttemptTrace,
        retryTrace};
    const TrackingFramePublicationResult publicationResult =
        publicationWorkflow_.publishFinalFrameOutcome(
            {input.frame->frameId(),
             pipelineStatus,
             result.decision,
             metrics,
             relocSummary,
             postSelectedTrace,
             {preRelocDecision,
              relocOutcome.legacyIcpRelocEligible,
              legacyIcpFailureCountForSummary,
              sustainedLegacyIcpFailureReloc,
              relocAttempted,
              relocAccepted},
             {contextLastAcceptedPoseValid,
              contextLastAcceptedFrameId,
              acceptedFrameOrdinalBeforeFrame(),
              contextLastAcceptedPriorSource,
              contextLastAcceptedReferenceSource,
              frameMode.lostRecoveryAnchorFrameId,
              contextAcceptedRecoveryEpisodeId,
              contextAcceptedPoseFingerprint,
              contextAcceptedSequenceFingerprint},
              {acceptedCommitOrdinal,
               acceptedTrackingMapProjectionOrdinal,
               acceptedMotionHistoryProjectionOrdinal,
              acceptedMapProjectionFrameId,
              acceptedMotionHistoryProjectionFrameId,
              acceptedMotionHistorySize,
              acceptedMapProjectionStatus,
               acceptedMotionHistoryProjectionStatus,
               acceptedMapProjectionUsesAcceptedHandle,
               acceptedInputHandleMatchesRecord,
               acceptedRecordCommitted,
               acceptedRecoveryEpisodeId,
               acceptedPoseFingerprint,
               acceptedSequenceFingerprint,
               acceptedTrackingMapIntegrated},
              {pendingRecoveryActiveAtFrameStart,
               pendingRecoveryWasContiguous,
               pendingRecoveryFrameIdForSummary,
               currentFrameStartsPendingRecovery,
               currentFrameConfirmsPendingRecovery},
              committed},
            result,
            firstFailure);
    runtimeSummary_.metricsSeconds += publicationResult.metricsSeconds +
                                      publicationResult.stageLogSeconds;
    runtimeSummary_.publishSeconds += publicationResult.publishSeconds;

    result.status = pipelineStatus;
    result.completed = isOk(result.status);

    if (isOk(result.status)) {
        return TrackingResult<TrackingPipelineResult>::success(result);
    }

    auto failure = TrackingResult<TrackingPipelineResult>::failure(result.status,
                                                                   "BasicTrackingPipeline",
                                                                   "tracking pipeline did not complete");
    failure.value = result;
    return failure;
}

} // namespace aidite::slam::tracking_v3
