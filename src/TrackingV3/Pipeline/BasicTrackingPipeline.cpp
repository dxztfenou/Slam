#include "TrackingV3/Pipeline/BasicTrackingPipeline.h"

#include "TrackingV3/Commit/AcceptedFrameProjections.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <vector>

namespace aidite::slam::tracking_v3 {
namespace {

constexpr int kAttemptKindPrimaryReference = 0;
constexpr int kAttemptKindTsdfRetry = 1;
constexpr int kAttemptKindParticlePriorRetry = 2;
constexpr int kAttemptKindLegacyIcpReferenceRescue = 3;
constexpr int kAttemptKindAcceptedCoarseValidation = 4;
constexpr int kAttemptKindProvisionalRecoveryConfirmation = 5;
constexpr int kAttemptKindPriorHypothesisOffset = 10;
constexpr std::size_t kCoarseAttemptKindCount = 6;
constexpr std::size_t kMotionPriorSourceCount = 7;
constexpr double kLowObservableRaycastReferenceCoverageRatio = 0.0075;
constexpr int kLowObservableOrderedReferenceIcpMaxCorrespondence = 512;
constexpr double kPrimaryCoarseArbiterMaxCvStepMm = 1.0;
constexpr double kPrimaryCoarseArbiterMaxCvStepRad =
    2.0 * 3.14159265358979323846 / 180.0;

std::optional<std::size_t> coarseAttemptKindIndex(int attemptKind) noexcept
{
    switch (attemptKind) {
    case kAttemptKindPrimaryReference:
    case kAttemptKindTsdfRetry:
    case kAttemptKindParticlePriorRetry:
    case kAttemptKindLegacyIcpReferenceRescue:
    case kAttemptKindAcceptedCoarseValidation:
    case kAttemptKindProvisionalRecoveryConfirmation:
        return static_cast<std::size_t>(attemptKind);
    default:
        return std::nullopt;
    }
}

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

MotionPriorSource firstPriorSource(const MotionPriorCandidateSet& candidates)
{
    for (const auto& candidate : candidates) {
        if (candidate.source != MotionPriorSource::None) {
            return candidate.source;
        }
    }
    return MotionPriorSource::None;
}

const MotionPriorCandidate* bestUsablePriorCandidate(const MotionPriorCandidateSet& candidates)
{
    const MotionPriorCandidate* bestCandidate = nullptr;
    for (const auto& candidate : candidates) {
        if (!candidate.usable()) {
            continue;
        }
        if (bestCandidate == nullptr || candidate.confidence > bestCandidate->confidence) {
            bestCandidate = &candidate;
        }
    }
    return bestCandidate;
}

std::optional<std::size_t> motionPriorSourceIndex(
    MotionPriorSource source) noexcept
{
    const auto index = static_cast<std::size_t>(source);
    if (index < kMotionPriorSourceCount) {
        return index;
    }
    return std::nullopt;
}

bool isPrimaryCoarseReplacementPrior(MotionPriorSource source) noexcept
{
    return source == MotionPriorSource::ConstantVelocity ||
           source == MotionPriorSource::SurfaceCorrespondence ||
           source == MotionPriorSource::SurfaceCentroid;
}

const MotionPriorCandidate* bestPrimaryCoarseReplacementPrior(
    const MotionPriorCandidateSet& candidates)
{
    const MotionPriorCandidate* bestCandidate = nullptr;
    for (const auto& candidate : candidates) {
        if (!candidate.usable() ||
            !isPrimaryCoarseReplacementPrior(candidate.source)) {
            continue;
        }
        if (bestCandidate == nullptr ||
            candidate.confidence > bestCandidate->confidence) {
            bestCandidate = &candidate;
        }
    }
    return bestCandidate;
}

double poseStepTranslationMm(const Eigen::Matrix4f& from,
                             const Eigen::Matrix4f& to) noexcept
{
    return static_cast<double>(
        (to.block<3, 1>(0, 3) - from.block<3, 1>(0, 3)).norm());
}

double poseStepRotationRad(const Eigen::Matrix4f& from,
                           const Eigen::Matrix4f& to) noexcept
{
    const Eigen::Matrix3f delta =
        to.block<3, 3>(0, 0) * from.block<3, 3>(0, 0).transpose();
    const double trace = static_cast<double>(delta.trace());
    const double cosAngle = std::clamp((trace - 1.0) * 0.5, -1.0, 1.0);
    return std::acos(cosAngle);
}

bool posesNearlyEqual(const Eigen::Matrix4f& lhs,
                      const Eigen::Matrix4f& rhs) noexcept
{
    return poseStepTranslationMm(lhs, rhs) < 1.0e-4 &&
           poseStepRotationRad(lhs, rhs) < 1.0e-6;
}

TrackingResult<PoseInitializerResult> makePriorInitializerResult(
    int frameId,
    const ReferenceResult& reference,
    const MotionPriorCandidate& candidate)
{
    PoseInitializerResult result;
    result.frameId = frameId;
    result.status = TrackingStatusCode::Ok;
    result.pose = candidate.pose;
    result.poseValid = candidate.poseValid;
    result.selectedPriorSource = candidate.source;
    result.referenceSource = reference.source;
    result.confidence = candidate.confidence;
    result.residual = candidate.roughResidual;
    result.overlap = candidate.overlap;
    result.correspondenceCount = candidate.correspondenceCount;
    return TrackingResult<PoseInitializerResult>::success(result);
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
    , attemptExecutor_(referenceProvider_,
                       coarseAligner_,
                       poseInitializer_,
                       fineAligner_,
                       poseValidator_,
                       candidateSelector_)
    , initialAttemptWorkflow_(attemptPlanner_,
                              attemptExecutor_,
                              candidateSelector_,
                              referenceRequestFactory_)
    , recoveryAttemptWorkflow_(attemptPlanner_,
                               attemptExecutor_,
                               candidateSelector_,
                               motionPrior_,
                               referenceRequestFactory_)
    , relocRecoveryWorkflow_(relocAdapter_)
    , postCommitWorkflow_(modeState_,
                          motionPrior_,
                          metricsSink_,
                          resultPublisher_,
                          optimizationScheduler)
    , transactionWorkflow_(acceptedFrameCommitCoordinator,
                           stateCommit_,
                           postCommitWorkflow_,
                           trackingMapService_,
                           surfaceMap_)
    , schedulerWorkflow_(optimizationScheduler)
    , publicationWorkflow_(metricsSink_, resultPublisher_)
    , rejectedFrameWorkflow_(schedulerWorkflow_, publicationWorkflow_)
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
    , attemptExecutor_(referenceProvider_,
                       coarseAligner_,
                       poseInitializer_,
                       fineAligner_,
                       poseValidator_,
                       candidateSelector_)
    , initialAttemptWorkflow_(attemptPlanner_,
                              attemptExecutor_,
                              candidateSelector_,
                              referenceRequestFactory_)
    , recoveryAttemptWorkflow_(attemptPlanner_,
                               attemptExecutor_,
                               candidateSelector_,
                               motionPrior_,
                               referenceRequestFactory_)
    , relocRecoveryWorkflow_(relocAdapter_)
    , postCommitWorkflow_(modeState_,
                          motionPrior_,
                          metricsSink_,
                          resultPublisher_,
                          optimizationScheduler)
    , transactionWorkflow_(acceptedFrameCommitCoordinator,
                           stateCommit_,
                           postCommitWorkflow_,
                           trackingMapService_,
                           surfaceMap_)
    , schedulerWorkflow_(optimizationScheduler)
    , publicationWorkflow_(metricsSink_, resultPublisher_)
    , rejectedFrameWorkflow_(schedulerWorkflow_, publicationWorkflow_)
{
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

TrackingResult<TrackingPipelineResult> BasicTrackingPipeline::process(const TrackingPipelineInput& input)
{
    ScopedPipelineSeconds totalTimer(runtimeSummary_.totalProcessSeconds);
    ++runtimeSummary_.processCount;

    if (input.frame == nullptr) {
        auto failure = TrackingResult<TrackingPipelineResult>::failure(TrackingStatusCode::InvalidInput,
                                                                       "BasicTrackingPipeline",
                                                                       "pipeline input frame is missing");
        failure.value = makeInitialResult(input, TrackingStatusCode::InvalidInput);
        failure.value.stageStatuses.push_back({TrackingPipelineStage::Pipeline, TrackingStatusCode::InvalidInput});
        return failure;
    }

    TrackingPipelineResult result = makeInitialResult(input, TrackingStatusCode::Ok);
    TrackingStatusCode firstFailure = TrackingStatusCode::Ok;
    const TrackingModeSnapshot frameMode =
        modeState_.beginFrame(input.frame->frameId());
    const bool contextLastAcceptedPoseValid = frameMode.accepted.poseValid;
    const int contextLastAcceptedFrameId = frameMode.accepted.frameId;
    const MotionPriorSource contextLastAcceptedPriorSource =
        frameMode.accepted.priorSource;
    const ReferenceSource contextLastAcceptedReferenceSource =
        frameMode.accepted.referenceSource;
    const bool pendingRecoveryWasContiguous =
        frameMode.pendingRecoveryWasContiguous;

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

    const bool continuingLostRecoveryEpisode =
        frameMode.continuingLostRecovery;
    const int lostRecoveryEpisodeAnchorFrameId =
        frameMode.lostRecoveryAnchorFrameId;
    if (continuingLostRecoveryEpisode) {
        ++runtimeSummary_.lostRecoveryEpisodeFrameCount;
    }
    const bool lostRecoveryEscalationAlreadyUsed =
        continuingLostRecoveryEpisode &&
        modeState_.lostRecoveryEscalationAlreadyUsed(
            lostRecoveryEpisodeAnchorFrameId);
    bool lostRecoveryLightweightReacquisitionActive = false;
    if (options_.useLostRecoveryLightweightReacquisition &&
        lostRecoveryEscalationAlreadyUsed) {
        const int minDeferredFramesBeforeLightweight =
            std::max(0,
                     options_
                         .lostRecoveryLightweightReacquisitionMinDeferredFrames);
        const int stride =
            std::max(1, options_.lostRecoveryLightweightReacquisitionStride);
        const LostRecoveryLightweightCadence lightweightCadence =
            modeState_.updateLostRecoveryLightweightCadence(
                lostRecoveryEpisodeAnchorFrameId,
                minDeferredFramesBeforeLightweight,
                stride);
        if (lightweightCadence != LostRecoveryLightweightCadence::Inactive) {
            if (lightweightCadence == LostRecoveryLightweightCadence::Skipped) {
                ++runtimeSummary_.lostRecoveryLightweightSkippedCount;

                RejectedFrameWorkflowInput rejectedInput;
                rejectedInput.frameId = input.frame->frameId();
                rejectedInput.reason =
                    TrackingRiskReason::ReferenceInsufficient;
                rejectedInput.summaryStatus =
                    TrackingStatusCode::ComputeFailed;
                rejectedInput.frameQuality = qualityResult.value;
                rejectedInput.lastAcceptedPoseValid =
                    contextLastAcceptedPoseValid;
                rejectedInput.lastAcceptedFrameId =
                    contextLastAcceptedFrameId;
                rejectedInput.acceptedFrameOrdinalBeforeFrame =
                    modeState_.state().acceptedFrameCount;
                rejectedInput.lastAcceptedPriorSource =
                    contextLastAcceptedPriorSource;
                rejectedInput.lastAcceptedReferenceSource =
                    contextLastAcceptedReferenceSource;
                const RejectedFrameWorkflowResult rejectedResult =
                    rejectedFrameWorkflow_.publishRejectedFrame(
                        rejectedInput,
                        result,
                        firstFailure);
                runtimeSummary_.schedulerSeconds +=
                    rejectedResult.schedulerSeconds;
                runtimeSummary_.metricsSeconds +=
                    rejectedResult.metricsSeconds +
                    rejectedResult.stageLogSeconds;
                runtimeSummary_.publishSeconds +=
                    rejectedResult.publishSeconds;

                result.status = firstFailure;
                result.completed = isOk(result.status);
                return TrackingResult<TrackingPipelineResult>::success(result);
            }
            ++runtimeSummary_.lostRecoveryLightweightReacquisitionAllowedCount;
            lostRecoveryLightweightReacquisitionActive = true;
        }
    }
    const bool sustainedLostRecoveryNeedsDenseLegacyIcp =
        continuingLostRecoveryEpisode &&
        lostRecoveryEscalationAlreadyUsed &&
        modeState_.lostRecoveryEscalationDeferredFrameCount() >=
            std::max(options_.legacyIcpFailureRelocThreshold, 0);

    MotionPriorRequest priorRequest;
    priorRequest.frameId = input.frame->frameId();
    priorRequest.frame = input.frame;
    const bool continuousAcceptedFrameForPrior =
        modeState_.state().accepted.poseValid &&
        modeState_.state().accepted.frameId + 1 == input.frame->frameId();
    const bool routinePrimaryCoarseWillHandlePrior =
        continuousAcceptedFrameForPrior &&
        !options_.deferPrimaryCoarseAlignment &&
        options_.skipLkWhenPrimaryCoarseAlignment;
    const bool routinePrimaryCoarseWillUseLightweightPrior =
        continuousAcceptedFrameForPrior &&
        options_.deferPrimaryCoarseAlignment &&
        options_.useLightweightPriorWhenPrimaryCoarseDeferred;
    priorRequest.useLkCandidate =
        !(continuousAcceptedFrameForPrior &&
          (routinePrimaryCoarseWillHandlePrior ||
           routinePrimaryCoarseWillUseLightweightPrior));
    const bool skipRoutineParticleFallback =
        continuousAcceptedFrameForPrior &&
        (routinePrimaryCoarseWillHandlePrior ||
         routinePrimaryCoarseWillUseLightweightPrior);
    priorRequest.allowParticleFallback = true;
    priorRequest.allowLargeStepParticleFallback =
        !skipRoutineParticleFallback;
    priorRequest.allowLowConfidenceParticleFallback =
        !skipRoutineParticleFallback;
    auto priorResult = [&]() {
        ScopedPipelineSeconds timer(runtimeSummary_.motionPriorSeconds);
        return motionPrior_.estimate(priorRequest);
    }();
    appendStageStatus(result,
                      TrackingPipelineStage::MotionPrior,
                      priorResult.code,
                      firstFailure);

    using PoseAttempt = TrackingPoseAttempt;

    const auto attemptAccepted = [](const PoseAttempt& attempt) noexcept {
        return attempt.validationResult.value.type == TrackingDecisionType::Accepted &&
               attempt.validationResult.value.poseValid;
    };

    const auto attemptUsesGroundedReference = [](const PoseAttempt& attempt) noexcept {
        const ReferenceResult& reference = attempt.referenceResult.value;
        return reference.supportsLargeUpdateRecovery ||
               reference.selectedFromGuideFrame;
    };

    const auto hasOrderedReference = [](const ReferenceResult& reference) noexcept {
        return reference.orderedReferencePoseValid &&
               (reference.orderedReferenceFrame != nullptr ||
                (reference.nativeReferenceViewKind ==
                     ReferenceNativeViewKind::LegacyPointImage &&
                 reference.nativeReferenceView != nullptr));
    };

    const auto hasRaycastOrderedReference =
        [&](const ReferenceResult& reference) noexcept {
        return reference.source == ReferenceSource::TsdfRaycast &&
               hasOrderedReference(reference);
    };
    const auto attemptSelectedDirectParticlePrior =
        [&](const PoseAttempt& attempt) noexcept {
        return attempt.initializerResult &&
               !attempt.initializerResult.value.coarseAlignmentUsed &&
               attempt.initializerResult.value.selectedPriorSource ==
                   MotionPriorSource::ParticleFallback;
    };
    const auto shouldDeferUngroundedFallbackPriorPromotion =
        [&](const PoseAttempt& attempt) noexcept {
        if (!options_.arbitrateAcceptedUngroundedReference ||
            !attemptAccepted(attempt) ||
            attempt.attemptKind < kAttemptKindPriorHypothesisOffset ||
            attemptUsesGroundedReference(attempt)) {
            return false;
        }
        const ReferenceResult& reference = attempt.referenceResult.value;
        const ReferenceProvenance& provenance = reference.provenance;
        return reference.source == ReferenceSource::ProjectiveMapAssociation &&
               provenance.requestedSource == ReferenceSource::TsdfRaycast &&
               provenance.selectionKind == ReferenceSelectionKind::Fallback &&
               provenance.qualityRejected;
    };

    std::optional<ReferenceResult> raycastReferenceForGuideUpdate;

    TrackingReferenceRequestContext workflowReferenceContext;
    workflowReferenceContext.frameId = input.frame->frameId();
    workflowReferenceContext.frame = input.frame;
    workflowReferenceContext.projectiveReferenceUsesAnchor =
        surfaceMap_ != nullptr;
    workflowReferenceContext.sustainedLostRecoveryNeedsDenseLegacyIcp =
        sustainedLostRecoveryNeedsDenseLegacyIcp;
    const WorkflowAttemptExecution executeWorkflowAttempt =
        [&](TrackingResult<ReferenceResult> reference,
            const MotionPriorCandidateSet& priorCandidates,
            int attemptKind,
            bool blocking,
            bool allowLegacyIcpReferenceRescue,
            bool diagnoseLegacyIcpReferenceAlignment,
            bool allowAlternatePriorHypothesis,
            const TrackingWorkflowState& workflow) -> TrackingPoseAttempt {
        TrackingPoseAttempt attempt;
        attempt.attemptKind = attemptKind;
        attempt.referenceResult = std::move(reference);
        if (attempt.referenceResult &&
            hasRaycastOrderedReference(attempt.referenceResult.value)) {
            raycastReferenceForGuideUpdate = attempt.referenceResult.value;
        }
        const AttemptExecutionContext executionContext{
            input.frame->frameId(),
            input.frame,
            priorCandidates,
            workflow,
            qualityResult.value,
            attemptKind,
            blocking,
            allowLegacyIcpReferenceRescue,
            diagnoseLegacyIcpReferenceAlignment,
            allowAlternatePriorHypothesis,
            lostRecoveryLightweightReacquisitionActive,
            sustainedLostRecoveryNeedsDenseLegacyIcp,
            options_,
            runtimeSummary_,
            result,
            firstFailure};
        return attemptExecutor_.execute(std::move(attempt), executionContext);
    };
    InitialAttemptWorkflowContext initialWorkflowContext{
        input.frame->frameId(),
        input.frame,
        priorResult.value,
        frameMode,
        modeState_,
        qualityResult.value,
        workflowReferenceContext,
        lostRecoveryLightweightReacquisitionActive,
        sustainedLostRecoveryNeedsDenseLegacyIcp,
        options_,
        runtimeSummary_,
        result,
        firstFailure};
    InitialAttemptWorkflowOutcome initialWorkflowOutcome =
        initialAttemptWorkflow_.execute(initialWorkflowContext,
                                        executeWorkflowAttempt);
    bool primaryAttemptSkippedByPendingRecoveryConfirmation =
        initialWorkflowOutcome.primaryAttemptSkippedByPendingRecoveryConfirmation;
    PoseAttempt finalAttempt = std::move(initialWorkflowOutcome.selectedAttempt);
    const TrackingDecision primaryAttemptDecision =
        finalAttempt.validationResult.value;
    const MotionPriorSource primaryAttemptArbiterComparablePriorSource =
        finalAttempt.primaryCoarseArbiterComparablePriorSource;
    const double primaryAttemptArbiterPriorStepMm =
        finalAttempt.primaryCoarseArbiterPriorStepMm;
    const double primaryAttemptArbiterPriorStepRad =
        finalAttempt.primaryCoarseArbiterPriorStepRad;
    const double primaryAttemptArbiterReferenceCoverage =
        finalAttempt.primaryCoarseArbiterReferenceCoverage;
    const bool primaryAttemptArbiterReferenceLowObservable =
        finalAttempt.primaryCoarseArbiterReferenceLowObservable;
    const auto currentNeedsAlternativeHypothesis = [&]() noexcept {
        return finalAttempt.validationReachedRecoverableDecision ||
               (options_.arbitrateAcceptedUngroundedReference &&
                attemptAccepted(finalAttempt) &&
                !attemptUsesGroundedReference(finalAttempt));
    };
    bool tsdfRetryAttempted = false;
    bool tsdfRetryAccepted = false;
    TrackingDecision tsdfRetryDecision;

    bool particlePriorRetryAttempted = false;
    TrackingStatusCode particlePriorRetryStatus =
        TrackingStatusCode::NotImplemented;
    int particlePriorRetryLegacyCode = 0;
    std::string particlePriorRetryFailureReason;
    bool particlePriorRetryPriorAvailable = false;
    bool particlePriorRetryReferenceAvailable = false;
    bool particlePriorRetryAccepted = false;
    MotionPriorSource particlePriorRetryPriorSource = MotionPriorSource::None;
    ReferenceSource particlePriorRetryReferenceSource = ReferenceSource::None;
    TrackingDecision particlePriorRetryDecision;
    double particlePriorRetryResidual = 0.0;
    double particlePriorRetryOverlap = 0.0;
    int particlePriorRetryCorrespondenceCount = 0;

    auto maybeRunPendingRecoveryConfirmation = [&]() {
        std::optional<PoseAttempt> confirmationAttempt =
            initialAttemptWorkflow_.executePendingRecoveryConfirmation(
                initialWorkflowContext, executeWorkflowAttempt);
        if (confirmationAttempt.has_value() &&
            confirmationAttempt->validationResult.value.type ==
                TrackingDecisionType::Accepted &&
            candidateSelector_.prefers(*confirmationAttempt,
                                       finalAttempt,
                                       modeState_.state().accepted)) {
            finalAttempt = std::move(confirmationAttempt.value());
        }
    };

    const auto runRecoveryEscalationPlan = [&]() {
        RecoveryAttemptWorkflowContext recoveryContext{
            input.frame->frameId(),
            input.frame,
            priorResult.value,
            modeState_.state(),
            qualityResult.value,
            workflowReferenceContext,
            lostRecoveryLightweightReacquisitionActive,
            sustainedLostRecoveryNeedsDenseLegacyIcp,
            options_,
            runtimeSummary_,
            result,
            firstFailure};
        RecoveryAttemptWorkflowOutcome recoveryOutcome =
            recoveryAttemptWorkflow_.execute(std::move(finalAttempt),
                                             recoveryContext);
        if (recoveryOutcome.latestRaycastReference.has_value()) {
            raycastReferenceForGuideUpdate =
                recoveryOutcome.latestRaycastReference.value();
        }
        finalAttempt = std::move(recoveryOutcome.selectedAttempt);
        tsdfRetryAttempted = recoveryOutcome.telemetry.tsdfRetryAttempted;
        tsdfRetryAccepted = recoveryOutcome.telemetry.tsdfRetryAccepted;
        tsdfRetryDecision = recoveryOutcome.telemetry.tsdfRetryDecision;
        particlePriorRetryAttempted =
            recoveryOutcome.telemetry.particlePriorRetryAttempted;
        particlePriorRetryStatus =
            recoveryOutcome.telemetry.particlePriorRetryStatus;
        particlePriorRetryLegacyCode =
            recoveryOutcome.telemetry.particlePriorRetryLegacyCode;
        particlePriorRetryFailureReason =
            recoveryOutcome.telemetry.particlePriorRetryFailureReason;
        particlePriorRetryPriorAvailable =
            recoveryOutcome.telemetry.particlePriorRetryPriorAvailable;
        particlePriorRetryReferenceAvailable =
            recoveryOutcome.telemetry.particlePriorRetryReferenceAvailable;
        particlePriorRetryAccepted =
            recoveryOutcome.telemetry.particlePriorRetryAccepted;
        particlePriorRetryPriorSource =
            recoveryOutcome.telemetry.particlePriorRetryPriorSource;
        particlePriorRetryReferenceSource =
            recoveryOutcome.telemetry.particlePriorRetryReferenceSource;
        particlePriorRetryDecision =
            recoveryOutcome.telemetry.particlePriorRetryDecision;
        particlePriorRetryResidual =
            recoveryOutcome.telemetry.particlePriorRetryResidual;
        particlePriorRetryOverlap =
            recoveryOutcome.telemetry.particlePriorRetryOverlap;
        particlePriorRetryCorrespondenceCount =
            recoveryOutcome.telemetry.particlePriorRetryCorrespondenceCount;
    };

    const auto runBoundedLostRecoveryPlan = [&]() {
        if (!currentNeedsAlternativeHypothesis()) {
            return;
        }
        if (!modeState_.beginLostRecoveryEscalation(
                lostRecoveryEpisodeAnchorFrameId)) {
            ++runtimeSummary_.lostRecoveryEscalationDeferredCount;
            return;
        }
        ++runtimeSummary_.lostRecoveryEscalationAllowedCount;
        runRecoveryEscalationPlan();
    };

    initialAttemptWorkflow_.maybeRunAcceptedCoarseValidation(
        initialWorkflowContext, finalAttempt, executeWorkflowAttempt);
    if (continuingLostRecoveryEpisode) {
        runBoundedLostRecoveryPlan();
    } else {
        runRecoveryEscalationPlan();
    }
    if (!primaryAttemptSkippedByPendingRecoveryConfirmation) {
        maybeRunPendingRecoveryConfirmation();
    }

    const int selectedAttemptKind = finalAttempt.attemptKind;
    const bool selectedAttemptWasAccepted = attemptAccepted(finalAttempt);
    const bool selectedAttemptFollowsPrimaryCoarseArbiterBypass =
        modeState_.state().consecutivePrimaryCoarseArbiterBypassAcceptCount > 0;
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
            modeState_,
            result,
            firstFailure,
            runtimeSummary_,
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
        shouldDeferUngroundedFallbackPriorPromotion(finalAttempt) &&
        !relocAccepted;
    if (statePromotionDeferred) {
        result.decision.type = TrackingDecisionType::RejectedRecoverable;
        result.decision.reason = TrackingRiskReason::ReferenceInsufficient;
    }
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
            metrics,
            modeState_.state(),
            runtimeSummary_,
            selectedAttemptKind,
            selectedAttemptWasAccepted,
            relocAccepted,
            contextLastAcceptedPoseValid,
            contextLastAcceptedFrameId,
            pendingRecoveryWasContiguous,
            options_.stageLowObservableParticleAfterArbiterBypassAsPendingRecovery,
            options_.usePrimaryCoarseArbiter,
            selectedAttemptFollowsPrimaryCoarseArbiterBypass,
            primaryAttemptArbiterReferenceLowObservable});
    const bool currentFrameStartsPendingRecovery =
        recoveryTransition.currentFrameStartsPendingRecovery;
    const bool currentFrameConfirmsPendingRecovery =
        recoveryTransition.currentFrameConfirmsPendingRecovery;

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

    if (result.decision.type == TrackingDecisionType::Accepted) {
        const bool hadAcceptedPoseBeforeCommit =
            modeState_.state().accepted.poseValid;
        const int acceptedFrameCountBeforeCommit =
            modeState_.state().acceptedFrameCount;
        const AcceptedFrameTransactionResult transaction =
            transactionWorkflow_.commitAcceptedFrame({
                *input.frame,
                result.decision,
                metrics,
                qualityResult.value,
                alignmentRequest.priorSource,
                alignmentRequest.referenceSource,
                alignmentResult.value,
                referenceResult.value,
                raycastReferenceForGuideUpdate,
                runtimeSummary_,
                acceptedFrameCountBeforeCommit,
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
        committed = transaction.committed;
        commitResult = transaction.commitResult;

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

        const TrackingFrameSchedulerResult schedulerResult = committed
            ? schedulerWorkflow_.notifyFrameAccepted(commitResult.frameRecord,
                                                     result.decision,
                                                     metrics)
            : schedulerWorkflow_.notifyTrackingRisk(
                  {input.frame->frameId(),
                   TrackingRiskReason::LegacyFailure,
                   metrics.correspondenceCount,
                   metrics.overlap});
        runtimeSummary_.schedulerSeconds += schedulerResult.seconds;
        appendStageStatus(result,
                          TrackingPipelineStage::OptimizationScheduler,
                          schedulerResult.status,
                          firstFailure);
    } else {
        if (pendingRecoveryWasContiguous) {
            modeState_.abandonPendingRecovery();
        }
        modeState_.recordRejectedFrame();
        TrackingRiskEvent event;
        event.frameId = input.frame->frameId();
        event.reason = result.decision.reason;
        event.correspondenceCount = metrics.correspondenceCount;
        event.overlap = metrics.overlap;
        const TrackingFrameSchedulerResult schedulerResult =
            schedulerWorkflow_.notifyTrackingRisk(event);
        runtimeSummary_.schedulerSeconds += schedulerResult.seconds;
        appendStageStatus(result,
                          TrackingPipelineStage::OptimizationScheduler,
                          schedulerResult.status,
                          firstFailure);
    }

    const TrackingStatusCode pipelineStatus = firstFailure;
    TrackingFinalFramePublicationInput publicationInput;
    publicationInput.frameId = input.frame->frameId();
    publicationInput.pipelineStatus = pipelineStatus;
    publicationInput.decision = &result.decision;
    publicationInput.metrics = &metrics;
    publicationInput.alignment = &alignmentResult.value;
    publicationInput.reloc = &relocSummary;
    publicationInput.coarseResult = &coarseResult;
    publicationInput.initializerResult = &initializerResult;
    publicationInput.referenceResult = &referenceResult;
    publicationInput.frameQuality = &qualityResult.value;
    publicationInput.finalAttempt = &finalAttempt;
    publicationInput.preRelocDecision = preRelocDecision;
    publicationInput.legacyIcpRelocEligible =
        relocOutcome.legacyIcpRelocEligible;
    publicationInput.legacyIcpFailureCount =
        legacyIcpFailureCountForSummary;
    publicationInput.sustainedLegacyIcpFailureReloc =
        sustainedLegacyIcpFailureReloc;
    publicationInput.relocAttempted = relocAttempted;
    publicationInput.relocAccepted = relocAccepted;
    publicationInput.contextLastAcceptedPoseValid =
        contextLastAcceptedPoseValid;
    publicationInput.contextLastAcceptedFrameId =
        contextLastAcceptedFrameId;
    publicationInput.acceptedFrameOrdinalBeforeFrame =
        modeState_.state().acceptedFrameCount;
    publicationInput.contextLastAcceptedPriorSource =
        contextLastAcceptedPriorSource;
    publicationInput.contextLastAcceptedReferenceSource =
        contextLastAcceptedReferenceSource;
    publicationInput.acceptedCommitOrdinal = acceptedCommitOrdinal;
    publicationInput.acceptedTrackingMapProjectionOrdinal =
        acceptedTrackingMapProjectionOrdinal;
    publicationInput.acceptedMotionHistoryProjectionOrdinal =
        acceptedMotionHistoryProjectionOrdinal;
    publicationInput.acceptedMapProjectionFrameId =
        acceptedMapProjectionFrameId;
    publicationInput.acceptedMotionHistoryProjectionFrameId =
        acceptedMotionHistoryProjectionFrameId;
    publicationInput.acceptedMotionHistorySize = acceptedMotionHistorySize;
    publicationInput.acceptedMapProjectionStatus =
        acceptedMapProjectionStatus;
    publicationInput.acceptedMotionHistoryProjectionStatus =
        acceptedMotionHistoryProjectionStatus;
    publicationInput.acceptedMapProjectionUsesAcceptedHandle =
        acceptedMapProjectionUsesAcceptedHandle;
    publicationInput.acceptedInputHandleMatchesRecord =
        acceptedInputHandleMatchesRecord;
    publicationInput.acceptedRecordCommitted = acceptedRecordCommitted;
    publicationInput.statePromotionDeferred = statePromotionDeferred;
    publicationInput.primaryCoarseArbiterComparablePriorSource =
        primaryAttemptArbiterComparablePriorSource;
    publicationInput.primaryCoarseArbiterPriorStepMm =
        primaryAttemptArbiterPriorStepMm;
    publicationInput.primaryCoarseArbiterPriorStepRad =
        primaryAttemptArbiterPriorStepRad;
    publicationInput.primaryCoarseArbiterReferenceCoverage =
        primaryAttemptArbiterReferenceCoverage;
    publicationInput.primaryCoarseArbiterReferenceLowObservable =
        primaryAttemptArbiterReferenceLowObservable;
    publicationInput.primaryAttemptDecision = primaryAttemptDecision;
    publicationInput.retry.tsdfRetryAttempted = tsdfRetryAttempted;
    publicationInput.retry.tsdfRetryAccepted = tsdfRetryAccepted;
    publicationInput.retry.tsdfRetryDecision = tsdfRetryDecision;
    publicationInput.retry.particlePriorRetryAttempted =
        particlePriorRetryAttempted;
    publicationInput.retry.particlePriorRetryStatus =
        particlePriorRetryStatus;
    publicationInput.retry.particlePriorRetryLegacyCode =
        particlePriorRetryLegacyCode;
    publicationInput.retry.particlePriorRetryFailureReason =
        particlePriorRetryFailureReason;
    publicationInput.retry.particlePriorRetryPriorAvailable =
        particlePriorRetryPriorAvailable;
    publicationInput.retry.particlePriorRetryReferenceAvailable =
        particlePriorRetryReferenceAvailable;
    publicationInput.retry.particlePriorRetryAccepted =
        particlePriorRetryAccepted;
    publicationInput.retry.particlePriorRetryPriorSource =
        particlePriorRetryPriorSource;
    publicationInput.retry.particlePriorRetryReferenceSource =
        particlePriorRetryReferenceSource;
    publicationInput.retry.particlePriorRetryDecision =
        particlePriorRetryDecision;
    publicationInput.retry.particlePriorRetryResidual =
        particlePriorRetryResidual;
    publicationInput.retry.particlePriorRetryOverlap =
        particlePriorRetryOverlap;
    publicationInput.retry.particlePriorRetryCorrespondenceCount =
        particlePriorRetryCorrespondenceCount;
    publicationInput.committed = committed;

    const TrackingFramePublicationResult publicationResult =
        publicationWorkflow_.publishFinalFrameOutcome(publicationInput,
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
