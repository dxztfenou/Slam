#include "TrackingV3/Pipeline/BasicTrackingPipeline.h"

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
constexpr int kAttemptKindAcceptedCoarseProbe = 4;
constexpr int kAttemptKindProvisionalRecoveryConfirmation = 5;
constexpr int kAttemptKindPriorHypothesisOffset = 10;
constexpr std::size_t kCoarseAttemptKindCount = 6;
constexpr std::size_t kMotionPriorSourceCount = 7;
constexpr double kFitDominanceRatio = 1.15;
constexpr double kScoreEpsilon = 1.0e-12;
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
    case kAttemptKindAcceptedCoarseProbe:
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

bool shouldTryReloc(const TrackingDecision& decision)
{
    return decision.type == TrackingDecisionType::NeedsReloc ||
           decision.type == TrackingDecisionType::RejectedRecoverable;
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

TrackingMetricsModule moduleForStage(TrackingPipelineStage stage)
{
    switch (stage) {
    case TrackingPipelineStage::Preprocess:
    case TrackingPipelineStage::FrameQuality:
        return TrackingMetricsModule::FrameIngress;
    case TrackingPipelineStage::Reference:
        return TrackingMetricsModule::ReferenceProvider;
    case TrackingPipelineStage::CoarseAlign:
    case TrackingPipelineStage::MotionPrior:
    case TrackingPipelineStage::PoseInitializer:
        return TrackingMetricsModule::MotionPrior;
    case TrackingPipelineStage::FineAlign:
        return TrackingMetricsModule::FineAligner;
    case TrackingPipelineStage::PoseValidate:
        return TrackingMetricsModule::PoseValidator;
    case TrackingPipelineStage::ReLOC:
        return TrackingMetricsModule::ReLOCAdapter;
    case TrackingPipelineStage::StateCommit:
        return TrackingMetricsModule::StateCommitStage;
    case TrackingPipelineStage::MapUpdate:
        return TrackingMetricsModule::SurfaceMap;
    case TrackingPipelineStage::OptimizationScheduler:
        return TrackingMetricsModule::OptimizationScheduler;
    case TrackingPipelineStage::Metrics:
    case TrackingPipelineStage::ResultPublisher:
    case TrackingPipelineStage::Pipeline:
    default:
        return TrackingMetricsModule::TrackingSession;
    }
}

TrackingStageLogRecord makeStageLog(int frameId,
                                    const TrackingPipelineStageStatus& status,
                                    TrackingRiskReason reason)
{
    TrackingStageLogRecord record;
    record.module = moduleForStage(status.stage);
    record.event = TrackingMetricsEvent::StageDiagnostic;
    record.level = TrackingMetricsLogLevel::Debug;
    record.frameId = frameId;
    record.status = status.status;
    record.reason = reason;
    return record;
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
                                             SurfaceMap* recoverySurfaceMap)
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
    , optimizationScheduler_(optimizationScheduler)
    , surfaceMap_(surfaceMap)
    , trackingMapService_(trackingMapService)
    , recoverySurfaceMap_(recoverySurfaceMap != nullptr ? recoverySurfaceMap
                                                        : surfaceMap)
    , options_(options)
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
    const bool contextLastAcceptedPoseValid = lastAcceptedPoseValid_;
    const int contextLastAcceptedFrameId = lastAcceptedFrameId_;
    const MotionPriorSource contextLastAcceptedPriorSource = lastAcceptedPriorSource_;
    const ReferenceSource contextLastAcceptedReferenceSource = lastAcceptedReferenceSource_;
    const bool pendingRecoveryWasContiguous =
        pendingRecoveryBranch_.has_value() &&
        pendingRecoveryBranch_->poseValid &&
        pendingRecoveryBranch_->frameId + 1 == input.frame->frameId();
    if (pendingRecoveryBranch_.has_value() &&
        pendingRecoveryBranch_->frameId + 1 < input.frame->frameId()) {
        pendingRecoveryBranch_.reset();
    }

    struct AcceptedStateSnapshot {
        Eigen::Matrix4f pose = Eigen::Matrix4f::Identity();
        bool poseValid = false;
        int frameId = -1;
        MotionPriorSource priorSource = MotionPriorSource::None;
        ReferenceSource referenceSource = ReferenceSource::None;
        std::optional<RetainedSurfaceFrame> frame{};
    };
    const auto captureAcceptedState = [&]() {
        AcceptedStateSnapshot snapshot;
        snapshot.pose = lastAcceptedPose_;
        snapshot.poseValid = lastAcceptedPoseValid_;
        snapshot.frameId = lastAcceptedFrameId_;
        snapshot.priorSource = lastAcceptedPriorSource_;
        snapshot.referenceSource = lastAcceptedReferenceSource_;
        snapshot.frame = lastAcceptedFrame_;
        return snapshot;
    };
    const auto applyAcceptedState = [&](const AcceptedStateSnapshot& snapshot) {
        lastAcceptedPose_ = snapshot.pose;
        lastAcceptedPoseValid_ = snapshot.poseValid;
        lastAcceptedFrameId_ = snapshot.frameId;
        lastAcceptedPriorSource_ = snapshot.priorSource;
        lastAcceptedReferenceSource_ = snapshot.referenceSource;
        lastAcceptedFrame_ = snapshot.frame;
    };
    const AcceptedStateSnapshot confirmedStateAtFrameStart =
        captureAcceptedState();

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
        lastAcceptedPoseValid_ &&
        lastAcceptedFrameId_ >= 0 &&
        lastAcceptedFrameId_ + 1 < input.frame->frameId();
    const int lostRecoveryEpisodeAnchorFrameId =
        continuingLostRecoveryEpisode ? lastAcceptedFrameId_ : -1;
    if (continuingLostRecoveryEpisode) {
        ++runtimeSummary_.lostRecoveryEpisodeFrameCount;
    }
    const bool lostRecoveryEscalationAlreadyUsed =
        continuingLostRecoveryEpisode &&
        lostRecoveryEscalationAnchorFrameId_ == lostRecoveryEpisodeAnchorFrameId;
    bool lostRecoveryLightweightReacquisitionActive = false;
    if (options_.enableLostRecoveryLightweightReacquisition &&
        lostRecoveryEscalationAlreadyUsed &&
        lostRecoveryEscalationSuppressedAnchorFrameCount_ > 0) {
        const int minSuppressedFramesBeforeLightweight =
            std::max(0,
                     options_
                         .lostRecoveryLightweightReacquisitionMinSuppressedFrames);
        const bool sustainedLostRecoveryEpisode =
            lostRecoveryEscalationSuppressedAnchorFrameCount_ >=
            minSuppressedFramesBeforeLightweight;
        if (sustainedLostRecoveryEpisode) {
            if (lostRecoveryLightweightAnchorFrameId_ !=
                lostRecoveryEpisodeAnchorFrameId) {
                lostRecoveryLightweightAnchorFrameId_ =
                    lostRecoveryEpisodeAnchorFrameId;
                lostRecoveryLightweightAnchorAttemptCount_ = 0;
            }
            const int stride =
                std::max(1, options_.lostRecoveryLightweightReacquisitionStride);
            const bool runCadenceReacquisition =
                lostRecoveryLightweightAnchorAttemptCount_ % stride == 0;
            if (!runCadenceReacquisition) {
                ++lostRecoveryLightweightAnchorAttemptCount_;
                ++runtimeSummary_.lostRecoveryLightweightSkippedCount;

                result.decision.frameId = input.frame->frameId();
                result.decision.type = TrackingDecisionType::RejectedRecoverable;
                result.decision.reason =
                    TrackingRiskReason::ReferenceInsufficient;
                result.decision.poseValid = false;

            TrackingMetrics metrics;
            metrics.frameId = input.frame->frameId();
            metrics.priorSource = MotionPriorSource::None;
            metrics.referenceSource = ReferenceSource::None;
            metrics.riskReason = result.decision.reason;

            TrackingRiskEvent event;
            event.frameId = input.frame->frameId();
            event.reason = result.decision.reason;
            const TrackingStatusCode schedulerStatus = [&]() {
                ScopedPipelineSeconds timer(runtimeSummary_.schedulerSeconds);
                return optimizationScheduler_.notifyTrackingRisk(event);
            }();
            appendStageStatus(result,
                              TrackingPipelineStage::OptimizationScheduler,
                              schedulerStatus,
                              firstFailure);

            TrackingFrameSummary summary;
            summary.frameId = input.frame->frameId();
            summary.status = TrackingStatusCode::ComputeFailed;
            summary.priorSource = metrics.priorSource;
            summary.referenceSource = metrics.referenceSource;
            summary.decisionReason = result.decision.reason;
            summary.preRelocDecisionType = result.decision.type;
            summary.preRelocDecisionReason = result.decision.reason;
            summary.frameQualityStatus = qualityResult.value.status;
            summary.frameQualityReason = qualityResult.value.reason;
            summary.frameValidPointCount = qualityResult.value.validPointCount;
            summary.frameTotalPointCount = qualityResult.value.totalPointCount;
            summary.frameValidRatio = qualityResult.value.validRatio;
            summary.lastAcceptedPoseValid = contextLastAcceptedPoseValid;
            summary.lastAcceptedFrameId = contextLastAcceptedFrameId;
            summary.acceptedFrameOrdinalBeforeFrame = acceptedFrameCount_;
            summary.lastAcceptedPriorSource = contextLastAcceptedPriorSource;
            summary.lastAcceptedReferenceSource =
                contextLastAcceptedReferenceSource;
            summary.event = TrackingMetricsEvent::FrameRejected;
            const TrackingStatusCode metricsStatus = [&]() {
                ScopedPipelineSeconds timer(runtimeSummary_.metricsSeconds);
                return metricsSink_.publishFrameSummary(summary);
            }();
            appendStageStatus(result,
                              TrackingPipelineStage::Metrics,
                              metricsStatus,
                              firstFailure);

            TrackingPublishRecord publishRecord;
            publishRecord.frameId = input.frame->frameId();
            publishRecord.status = summary.status;
            publishRecord.decision = result.decision;
            publishRecord.committed = false;
            const TrackingStatusCode publishStatus = [&]() {
                ScopedPipelineSeconds timer(runtimeSummary_.publishSeconds);
                return resultPublisher_.publish(publishRecord);
            }();
            appendStageStatus(result,
                              TrackingPipelineStage::ResultPublisher,
                              publishStatus,
                              firstFailure);

            for (const auto& status : result.stageStatuses) {
                ScopedPipelineSeconds timer(runtimeSummary_.metricsSeconds);
                (void)metricsSink_.publishStageLog(
                    makeStageLog(input.frame->frameId(),
                                 status,
                                 result.decision.reason));
            }

            result.status = firstFailure;
            result.completed = isOk(result.status);
            return TrackingResult<TrackingPipelineResult>::success(result);
            }
            ++lostRecoveryLightweightAnchorAttemptCount_;
            ++runtimeSummary_.lostRecoveryLightweightReacquisitionAllowedCount;
            lostRecoveryLightweightReacquisitionActive = true;
        } else {
            ++runtimeSummary_.lostRecoveryLightweightReacquisitionAllowedCount;
            lostRecoveryLightweightReacquisitionActive = true;
        }
    }
    const bool sustainedLostRecoveryNeedsDenseLegacyIcp =
        continuingLostRecoveryEpisode &&
        lostRecoveryEscalationAlreadyUsed &&
        lostRecoveryEscalationSuppressedAnchorFrameCount_ >=
            std::max(options_.legacyIcpFailureRelocThreshold, 0);

    MotionPriorRequest priorRequest;
    priorRequest.frameId = input.frame->frameId();
    priorRequest.frame = input.frame;
    const bool continuousAcceptedFrameForPrior =
        lastAcceptedPoseValid_ &&
        lastAcceptedFrameId_ + 1 == input.frame->frameId();
    const bool routinePrimaryCoarseWillHandlePrior =
        continuousAcceptedFrameForPrior &&
        !options_.deferPrimaryCoarseAlignment &&
        options_.suppressLkWhenPrimaryCoarseAlignment;
    const bool routinePrimaryCoarseWillUseLightweightPrior =
        continuousAcceptedFrameForPrior &&
        options_.deferPrimaryCoarseAlignment &&
        options_.useLightweightPriorWhenPrimaryCoarseDeferred;
    priorRequest.enableLkCandidate =
        !(continuousAcceptedFrameForPrior &&
          (routinePrimaryCoarseWillHandlePrior ||
           routinePrimaryCoarseWillUseLightweightPrior));
    const bool suppressRoutineParticleFallback =
        continuousAcceptedFrameForPrior &&
        (routinePrimaryCoarseWillHandlePrior ||
         routinePrimaryCoarseWillUseLightweightPrior);
    priorRequest.allowParticleFallback = true;
    priorRequest.allowLargeStepParticleFallback =
        !suppressRoutineParticleFallback;
    priorRequest.allowLowConfidenceParticleFallback =
        !suppressRoutineParticleFallback;
    auto priorResult = [&]() {
        ScopedPipelineSeconds timer(runtimeSummary_.motionPriorSeconds);
        return motionPrior_.estimate(priorRequest);
    }();
    appendStageStatus(result,
                      TrackingPipelineStage::MotionPrior,
                      priorResult.code,
                      firstFailure);

    auto makeReferenceRequest =
        [&](ReferenceSource source,
            const MotionPriorCandidateSet& priorCandidates) -> ReferenceRequest {
        ReferenceRequest request;
        request.frameId = input.frame->frameId();
        request.frame = input.frame;
        request.source = source;

        const bool useLatestAcceptedForRaycast =
            source == ReferenceSource::TsdfRaycast;
        const bool useReferenceAnchor =
            surfaceMap_ != nullptr && !useLatestAcceptedForRaycast;

        if (useLatestAcceptedForRaycast) {
            request.lastAcceptedPose = lastAcceptedPose_;
            request.lastAcceptedPoseValid = lastAcceptedPoseValid_;
            request.lastAcceptedFrameId = lastAcceptedFrameId_;
            request.lastAcceptedFrame = lastAcceptedFrame_.has_value()
                ? &lastAcceptedFrame_->frame
                : nullptr;
        } else if (useReferenceAnchor) {
            request.lastAcceptedPose = lastReferenceAnchorPose_;
            request.lastAcceptedPoseValid = lastReferenceAnchorPoseValid_;
            request.lastAcceptedFrameId = lastReferenceAnchorFrameId_;
            request.lastAcceptedFrame = lastReferenceAnchorFrame_.has_value()
                ? &lastReferenceAnchorFrame_->frame
                : nullptr;
        } else {
            request.lastAcceptedPose = lastReferenceAnchorPoseValid_
                ? lastReferenceAnchorPose_
                : lastAcceptedPose_;
            request.lastAcceptedPoseValid =
                lastReferenceAnchorPoseValid_ || lastAcceptedPoseValid_;
            request.lastAcceptedFrameId = lastReferenceAnchorPoseValid_
                ? lastReferenceAnchorFrameId_
                : lastAcceptedFrameId_;
            request.lastAcceptedFrame = lastReferenceAnchorFrame_.has_value()
                ? &lastReferenceAnchorFrame_->frame
                : (lastAcceptedFrame_.has_value()
                       ? &lastAcceptedFrame_->frame
                       : nullptr);
        }
        request.guideFrameAvailable = request.lastAcceptedPoseValid;
        request.allowReferenceRescue = false;
        request.requireNativeLegacyReference =
            sustainedLostRecoveryNeedsDenseLegacyIcp &&
            source == ReferenceSource::TsdfRaycast;
        if (const auto* predicted = bestUsablePriorCandidate(priorCandidates)) {
            request.predictedPose = predicted->pose;
            request.predictedPoseValid = predicted->poseValid;
            request.predictedPoseSource = predicted->source;
            request.predictedPoseConfidence = predicted->confidence;
        }
        return request;
    };

    auto buildReferenceForSourceWithNativeRequirement =
        [&](ReferenceSource source,
            const MotionPriorCandidateSet& priorCandidates,
            bool blocking,
            bool allowReferenceRescue,
            bool requireNativeLegacyReference) -> TrackingResult<ReferenceResult> {
        ReferenceRequest requestForSource =
            makeReferenceRequest(source, priorCandidates);
        requestForSource.allowReferenceRescue =
            source != ReferenceSource::ProjectiveMapAssociation &&
            allowReferenceRescue;
        requestForSource.requireNativeLegacyReference =
            requestForSource.requireNativeLegacyReference ||
            (source == ReferenceSource::TsdfRaycast &&
             requireNativeLegacyReference);
        ++runtimeSummary_.referenceBuildCount;
        auto builtReference = [&]() {
            ScopedPipelineSeconds timer(runtimeSummary_.referenceSeconds);
            return referenceProvider_.buildReference(requestForSource);
        }();
        appendStageStatus(result,
                          TrackingPipelineStage::Reference,
                          builtReference.code,
                          firstFailure,
                          blocking);
        return builtReference;
    };
    auto buildReferenceForSource =
        [&](ReferenceSource source,
            const MotionPriorCandidateSet& priorCandidates,
            bool blocking,
            bool allowReferenceRescue) -> TrackingResult<ReferenceResult> {
        return buildReferenceForSourceWithNativeRequirement(
            source,
            priorCandidates,
            blocking,
            allowReferenceRescue,
            false);
    };

    struct PoseAttempt {
        int attemptKind = kAttemptKindPrimaryReference;
        TrackingResult<ReferenceResult> referenceResult{};
        TrackingResult<CoarseAlignmentResult> coarseResult{};
        TrackingResult<PoseInitializerResult> initializerResult{};
        AlignmentRequest alignmentRequest{};
        TrackingResult<AlignmentResult> alignmentResult{};
        TrackingResult<TrackingDecision> validationResult{};
        bool validationReachedRecoverableDecision = false;
        bool primaryCoarseArbiterBypassed = false;
        MotionPriorSource primaryCoarseArbiterComparablePriorSource =
            MotionPriorSource::None;
        double primaryCoarseArbiterPriorStepMm = 0.0;
        double primaryCoarseArbiterPriorStepRad = 0.0;
        double primaryCoarseArbiterReferenceCoverage = 0.0;
        bool primaryCoarseArbiterReferenceLowObservable = false;
        bool nativePrimaryInitializerBypassed = false;
        bool nativePrimaryInitializerRejectedLargeUpdate = false;
    };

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
    const auto attemptUsesOrderedReferenceFineIcp =
        [](const PoseAttempt& attempt) noexcept {
        return attempt.alignmentResult &&
               (attempt.alignmentResult.value.legacyIcpUsed ||
                attempt.alignmentResult.value.orderedReferenceIcpUsed);
    };
    const auto acceptedLegacyRaycastParticleAttempt =
        [&](const PoseAttempt& attempt) noexcept {
        return attemptAccepted(attempt) &&
               attempt.referenceResult.value.source == ReferenceSource::TsdfRaycast &&
               attemptUsesOrderedReferenceFineIcp(attempt) &&
               attempt.initializerResult.value.selectedPriorSource ==
                   MotionPriorSource::ParticleFallback;
    };
    const auto failedLegacyRaycastParticleAttempt =
        [&](const PoseAttempt& attempt) noexcept {
        return attempt.referenceResult.value.source == ReferenceSource::TsdfRaycast &&
               attempt.alignmentResult.value.legacyIcpAttempted &&
               attempt.alignmentResult.value.legacyIcpFailed &&
               attempt.initializerResult.value.selectedPriorSource ==
                   MotionPriorSource::ParticleFallback;
    };
    const auto attemptUsesRaycastCoarseReference =
        [&](const PoseAttempt& attempt) noexcept {
        return attemptAccepted(attempt) &&
               attempt.initializerResult &&
               attempt.initializerResult.value.coarseAlignmentUsed &&
               attempt.referenceResult.value.source == ReferenceSource::TsdfRaycast &&
               attemptUsesOrderedReferenceFineIcp(attempt);
    };
    const auto selectedPriorSource = [](const PoseAttempt& attempt) noexcept {
        return attempt.initializerResult
            ? attempt.initializerResult.value.selectedPriorSource
            : MotionPriorSource::None;
    };
    const auto raycastCoarseCanBreakFitTie =
        [&](const PoseAttempt& coarseAttempt,
            const PoseAttempt& otherAttempt) noexcept {
        return attemptUsesRaycastCoarseReference(coarseAttempt) &&
               selectedPriorSource(otherAttempt) !=
                   MotionPriorSource::ParticleFallback;
    };
    const auto attemptUsesDirectParticlePrior =
        [&](const PoseAttempt& attempt) noexcept {
        return attemptAccepted(attempt) &&
               attempt.initializerResult &&
               !attempt.initializerResult.value.coarseAlignmentUsed &&
               attempt.initializerResult.value.selectedPriorSource ==
                   MotionPriorSource::ParticleFallback;
    };
    const auto attemptSelectedDirectParticlePrior =
        [&](const PoseAttempt& attempt) noexcept {
        return attempt.initializerResult &&
               !attempt.initializerResult.value.coarseAlignmentUsed &&
               attempt.initializerResult.value.selectedPriorSource ==
                   MotionPriorSource::ParticleFallback;
    };
    const auto shouldSuppressUngroundedFallbackPriorPromotion =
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

    const auto fitScore = [&](const PoseAttempt& attempt) noexcept {
        if (!attemptAccepted(attempt)) {
            return std::numeric_limits<double>::infinity();
        }
        const AlignmentResult& alignment = attempt.alignmentResult.value;
        const double residual = std::max(alignment.residual, 0.0);
        const double corr = static_cast<double>(
            std::max(alignment.correspondenceCount, 1));
        const double overlap = std::max(alignment.overlap, 1.0e-3);
        return residual / (std::sqrt(corr) * overlap);
    };

    const auto continuityScore = [&](const PoseAttempt& attempt) noexcept {
        if (!lastAcceptedPoseValid_ || !attempt.validationResult.value.poseValid) {
            return 0.0;
        }
        const double stepTranslationMm =
            poseStepTranslationMm(lastAcceptedPose_,
                                  attempt.validationResult.value.pose);
        const double stepRotationRad =
            poseStepRotationRad(lastAcceptedPose_,
                                attempt.validationResult.value.pose);
        return std::log1p(stepTranslationMm) + stepRotationRad;
    };

    const auto candidateBeatsCurrent =
        [&](const PoseAttempt& candidate, const PoseAttempt& current) noexcept {
        if (!attemptAccepted(candidate)) {
            return false;
        }
        if (!attemptAccepted(current)) {
            return true;
        }
        const double candidateFit = fitScore(candidate);
        const double currentFit = fitScore(current);
        if (!std::isfinite(candidateFit)) {
            return false;
        }
        if (!std::isfinite(currentFit)) {
            return true;
        }
        if (candidateFit * kFitDominanceRatio + kScoreEpsilon < currentFit) {
            return true;
        }
        if (currentFit * kFitDominanceRatio + kScoreEpsilon < candidateFit) {
            return false;
        }
        const bool candidateUsesRaycastCoarse =
            attemptUsesRaycastCoarseReference(candidate);
        const bool currentUsesRaycastCoarse =
            attemptUsesRaycastCoarseReference(current);
        const bool candidateUsesDirectParticle =
            attemptUsesDirectParticlePrior(candidate);
        const bool currentUsesDirectParticle =
            attemptUsesDirectParticlePrior(current);
        if (candidateUsesDirectParticle && currentUsesRaycastCoarse &&
            candidateFit + kScoreEpsilon < currentFit) {
            return true;
        }
        if (currentUsesDirectParticle && candidateUsesRaycastCoarse &&
            currentFit + kScoreEpsilon < candidateFit) {
            return false;
        }
        const double candidateContinuity = continuityScore(candidate);
        const double currentContinuity = continuityScore(current);
        if (candidateContinuity + kScoreEpsilon < currentContinuity) {
            return true;
        }
        if (currentContinuity + kScoreEpsilon < candidateContinuity) {
            return false;
        }
        if (candidateUsesRaycastCoarse != currentUsesRaycastCoarse) {
            if (candidateUsesRaycastCoarse) {
                return candidateFit <= currentFit + kScoreEpsilon &&
                       raycastCoarseCanBreakFitTie(candidate, current);
            }
            if (currentFit <= candidateFit + kScoreEpsilon &&
                raycastCoarseCanBreakFitTie(current, candidate)) {
                return false;
            }
            return candidateFit + kScoreEpsilon < currentFit;
        }
        return candidateFit + kScoreEpsilon < currentFit;
    };

    auto runPoseAttempt =
        [&](TrackingResult<ReferenceResult> reference,
            const MotionPriorCandidateSet& priorCandidates,
            int attemptKind,
            bool blocking,
            bool allowLegacyIcpReferenceRescue = false,
            bool diagnoseLegacyIcpReferenceAlignment = false,
            bool allowAlternatePriorHypothesis = true)
            -> PoseAttempt {
        PoseAttempt attempt;
        attempt.attemptKind = attemptKind;
        attempt.referenceResult = std::move(reference);
        if (attempt.referenceResult &&
            hasRaycastOrderedReference(attempt.referenceResult.value)) {
            raycastReferenceForGuideUpdate = attempt.referenceResult.value;
        }

        const MotionPriorCandidate* predicted =
            bestUsablePriorCandidate(priorCandidates);
        const bool previousFrameAccepted =
            lastAcceptedPoseValid_ &&
            lastAcceptedFrameId_ + 1 == input.frame->frameId();
        bool primaryCoarseArbiterBypassed = false;
        bool nativePrimaryInitializerBypassed = false;
        bool nativePrimaryInitializerRejectedLargeUpdate = false;
        MotionPriorSource primaryCoarseArbiterComparablePriorSource =
            MotionPriorSource::None;
        double primaryCoarseArbiterPriorStepMm = 0.0;
        double primaryCoarseArbiterPriorStepRad = 0.0;
        double primaryCoarseArbiterReferenceCoverage = 0.0;
        bool primaryCoarseArbiterReferenceLowObservable = false;
        const auto referenceCoverageForPrimaryCoarseArbiter =
            [](const ReferenceResult& reference) noexcept {
            const ReferenceQuality& quality = reference.quality;
            if (quality.validCount <= 0 || quality.sourceValidCount <= 0) {
                return 0.0;
            }
            return static_cast<double>(quality.validCount) /
                   static_cast<double>(quality.sourceValidCount);
        };
        const auto lowObservableReferenceForPrimaryCoarseArbiter =
            [&](const ReferenceResult& reference) noexcept {
            return referenceCoverageForPrimaryCoarseArbiter(reference) <
                   kLowObservableRaycastReferenceCoverageRatio;
        };
        const auto shouldBypassPrimaryCoarseWithArbiter =
            [&]() noexcept {
            if (!options_.enablePrimaryCoarseArbiter ||
                attemptKind != kAttemptKindPrimaryReference ||
                !previousFrameAccepted ||
                !hasRaycastOrderedReference(attempt.referenceResult.value) ||
                pendingRecoveryBranch_.has_value()) {
                return false;
            }
            ++runtimeSummary_.primaryCoarseArbiterConsideredCount;
            primaryCoarseArbiterReferenceCoverage =
                referenceCoverageForPrimaryCoarseArbiter(
                    attempt.referenceResult.value);
            primaryCoarseArbiterReferenceLowObservable =
                primaryCoarseArbiterReferenceCoverage <
                kLowObservableRaycastReferenceCoverageRatio;
            const MotionPriorCandidate* comparablePrior =
                bestPrimaryCoarseReplacementPrior(priorCandidates);
            if (comparablePrior == nullptr) {
                ++runtimeSummary_.primaryCoarseArbiterNoComparablePriorCount;
                return false;
            }
            primaryCoarseArbiterComparablePriorSource =
                comparablePrior->source;
            if (comparablePrior->source != MotionPriorSource::ConstantVelocity) {
                ++runtimeSummary_.primaryCoarseArbiterNonCvPriorCount;
                return false;
            }
            const double priorStepMm =
                poseStepTranslationMm(lastAcceptedPose_,
                                      comparablePrior->pose);
            const double priorStepRad =
                poseStepRotationRad(lastAcceptedPose_,
                                    comparablePrior->pose);
            primaryCoarseArbiterPriorStepMm = priorStepMm;
            primaryCoarseArbiterPriorStepRad = priorStepRad;
            if (priorStepMm > kPrimaryCoarseArbiterMaxCvStepMm ||
                priorStepRad > kPrimaryCoarseArbiterMaxCvStepRad) {
                ++runtimeSummary_.primaryCoarseArbiterLargeStepRejectCount;
                return false;
            }
            if (primaryCoarseArbiterReferenceLowObservable) {
                ++runtimeSummary_.primaryCoarseArbiterLowReferenceRejectCount;
                return false;
            }
            ++runtimeSummary_.primaryCoarseArbiterBypassCount;
            return true;
        };
        const auto shouldBypassPrimaryCoarseWithNativeInitializer =
            [&]() noexcept {
            if (!options_.enableNativePrimaryInitializerArbiter ||
                attemptKind != kAttemptKindPrimaryReference ||
                !previousFrameAccepted ||
                !hasRaycastOrderedReference(attempt.referenceResult.value) ||
                pendingRecoveryBranch_.has_value()) {
                return false;
            }
            ++runtimeSummary_.nativePrimaryInitializerConsideredCount;
            primaryCoarseArbiterReferenceCoverage =
                referenceCoverageForPrimaryCoarseArbiter(
                    attempt.referenceResult.value);
            primaryCoarseArbiterReferenceLowObservable =
                primaryCoarseArbiterReferenceCoverage <
                kLowObservableRaycastReferenceCoverageRatio;
            if (primaryCoarseArbiterReferenceLowObservable) {
                ++runtimeSummary_
                      .nativePrimaryInitializerLowReferenceRejectCount;
                return false;
            }

            const MotionPriorCandidate* comparablePrior =
                bestPrimaryCoarseReplacementPrior(priorCandidates);
            if (comparablePrior == nullptr) {
                ++runtimeSummary_.nativePrimaryInitializerNoPriorCount;
                return false;
            }
            primaryCoarseArbiterComparablePriorSource =
                comparablePrior->source;
            const double priorStepMm =
                poseStepTranslationMm(lastAcceptedPose_,
                                      comparablePrior->pose);
            const double priorStepRad =
                poseStepRotationRad(lastAcceptedPose_,
                                    comparablePrior->pose);
            primaryCoarseArbiterPriorStepMm = priorStepMm;
            primaryCoarseArbiterPriorStepRad = priorStepRad;

            const bool largeUpdate =
                priorStepMm > kPrimaryCoarseArbiterMaxCvStepMm ||
                priorStepRad > kPrimaryCoarseArbiterMaxCvStepRad;
            if (largeUpdate) {
                nativePrimaryInitializerRejectedLargeUpdate = true;
                ++runtimeSummary_
                      .nativePrimaryInitializerLargeUpdateRejectCount;
                return false;
            }
            if (options_
                    .nativePrimaryInitializerMaxConsecutiveBypassAccepted > 0 &&
                consecutivePrimaryCoarseArbiterBypassAcceptCount_ >=
                    options_
                        .nativePrimaryInitializerMaxConsecutiveBypassAccepted) {
                ++runtimeSummary_
                      .nativePrimaryInitializerConsecutiveBypassRejectCount;
                return false;
            }

            ++runtimeSummary_.nativePrimaryInitializerBypassCount;
            return true;
        };
        const bool deferCoarseAlignment =
            options_.deferPrimaryCoarseAlignment &&
            attemptKind == kAttemptKindPrimaryReference &&
            previousFrameAccepted &&
            predicted != nullptr &&
            hasRaycastOrderedReference(attempt.referenceResult.value);

        CoarseAlignmentRequest coarseRequest;
        coarseRequest.frameId = input.frame->frameId();
        coarseRequest.frame = input.frame;
        coarseRequest.reference = attempt.referenceResult.value;
        if (predicted != nullptr) {
            coarseRequest.predictedPose = predicted->pose;
            coarseRequest.predictedPoseValid = predicted->poseValid;
            coarseRequest.predictedPoseSource = predicted->source;
        }
        coarseRequest.lastAcceptedPose = lastAcceptedPose_;
        coarseRequest.lastAcceptedPoseValid = lastAcceptedPoseValid_;
        coarseRequest.lastAcceptedFrameId = lastAcceptedFrameId_;
        if (deferCoarseAlignment) {
            ++runtimeSummary_.coarseDeferredCount;
            CoarseAlignmentResult deferredCoarse;
            deferredCoarse.frameId = input.frame->frameId();
            deferredCoarse.status = TrackingStatusCode::NotImplemented;
            attempt.coarseResult =
                TrackingResult<CoarseAlignmentResult>::success(deferredCoarse);
        } else if (shouldBypassPrimaryCoarseWithNativeInitializer()) {
            primaryCoarseArbiterBypassed = true;
            nativePrimaryInitializerBypassed = true;
            CoarseAlignmentResult bypassedCoarse;
            bypassedCoarse.frameId = input.frame->frameId();
            bypassedCoarse.status = TrackingStatusCode::NotImplemented;
            attempt.coarseResult =
                TrackingResult<CoarseAlignmentResult>::success(bypassedCoarse);
        } else if (shouldBypassPrimaryCoarseWithArbiter()) {
            primaryCoarseArbiterBypassed = true;
            CoarseAlignmentResult bypassedCoarse;
            bypassedCoarse.frameId = input.frame->frameId();
            bypassedCoarse.status = TrackingStatusCode::NotImplemented;
            attempt.coarseResult =
                TrackingResult<CoarseAlignmentResult>::success(bypassedCoarse);
        } else {
            const auto coarseKindIndex = coarseAttemptKindIndex(attemptKind);
            if (coarseKindIndex.has_value() &&
                *coarseKindIndex < kCoarseAttemptKindCount) {
                ++runtimeSummary_
                      .coarseAttemptCountByKind[*coarseKindIndex];
            }
            ++runtimeSummary_.coarseAlignCount;
            double* coarseKindSeconds = nullptr;
            if (coarseKindIndex.has_value() &&
                *coarseKindIndex < kCoarseAttemptKindCount) {
                coarseKindSeconds =
                    &runtimeSummary_
                         .coarseAttemptSecondsByKind[*coarseKindIndex];
            }
            attempt.coarseResult = [&]() {
                ScopedPipelineSeconds timer(runtimeSummary_.coarseSeconds);
                if (coarseKindSeconds != nullptr) {
                    ScopedPipelineSeconds kindTimer(*coarseKindSeconds);
                    return coarseAligner_.align(coarseRequest);
                }
                return coarseAligner_.align(coarseRequest);
            }();
            if (coarseKindIndex.has_value() &&
                *coarseKindIndex < kCoarseAttemptKindCount) {
                if (attempt.coarseResult) {
                    ++runtimeSummary_
                          .coarseAttemptSuccessCountByKind[*coarseKindIndex];
                } else {
                    ++runtimeSummary_
                          .coarseAttemptFailureCountByKind[*coarseKindIndex];
                }
            }
            appendStageStatus(result,
                              TrackingPipelineStage::CoarseAlign,
                              attempt.coarseResult.code,
                              firstFailure,
                              false);
        }

        const auto finishWithInitializer =
            [&](PoseAttempt candidateAttempt,
                TrackingResult<PoseInitializerResult> initializerResult,
                int concreteAttemptKind,
                bool stageBlocking) -> PoseAttempt {
            candidateAttempt.attemptKind = concreteAttemptKind;
            candidateAttempt.initializerResult = std::move(initializerResult);
            appendStageStatus(result,
                              TrackingPipelineStage::PoseInitializer,
                              candidateAttempt.initializerResult.code,
                              firstFailure,
                              stageBlocking);

            candidateAttempt.alignmentRequest.frameId = input.frame->frameId();
            candidateAttempt.alignmentRequest.attemptKind =
                concreteAttemptKind;
            candidateAttempt.alignmentRequest.parentAttemptKind = attemptKind;
            candidateAttempt.alignmentRequest.alternatePriorHypothesis =
                concreteAttemptKind != attemptKind;
            candidateAttempt.alignmentRequest.frame = input.frame;
            candidateAttempt.alignmentRequest.reference =
                candidateAttempt.referenceResult.value;
            candidateAttempt.alignmentRequest.initialPose =
                candidateAttempt.initializerResult.value.pose;
            candidateAttempt.alignmentRequest.initialPoseValid =
                candidateAttempt.initializerResult.value.poseValid;
            candidateAttempt.alignmentRequest.lastAcceptedPose = lastAcceptedPose_;
            candidateAttempt.alignmentRequest.lastAcceptedPoseValid =
                lastAcceptedPoseValid_;
            candidateAttempt.alignmentRequest.lastAcceptedFrameId =
                lastAcceptedFrameId_;
            candidateAttempt.alignmentRequest.lastAcceptedFrame =
                lastAcceptedFrame_.has_value() ? &lastAcceptedFrame_->frame
                                               : nullptr;
            candidateAttempt.alignmentRequest.priorSource =
                candidateAttempt.initializerResult.value.selectedPriorSource !=
                        MotionPriorSource::None
                    ? candidateAttempt.initializerResult.value.selectedPriorSource
                    : firstPriorSource(priorCandidates);
            candidateAttempt.alignmentRequest.referenceSource =
                candidateAttempt.initializerResult.value.referenceSource !=
                        ReferenceSource::None
                    ? candidateAttempt.initializerResult.value.referenceSource
                    : candidateAttempt.referenceResult.value.source;
            candidateAttempt.alignmentRequest.allowLegacyIcpReferenceRescue =
                allowLegacyIcpReferenceRescue;
            candidateAttempt.alignmentRequest.diagnoseLegacyIcpReferenceAlignment =
                diagnoseLegacyIcpReferenceAlignment;
            const bool suppressLostRecoveryLightweightLegacyIcp =
                options_
                    .suppressLegacyIcpInLostRecoveryLightweightReacquisition &&
                lostRecoveryLightweightReacquisitionActive &&
                !sustainedLostRecoveryNeedsDenseLegacyIcp;
            const bool suppressParticleRetryLegacyIcp =
                options_.suppressLegacyIcpInParticlePriorRetry &&
                concreteAttemptKind == kAttemptKindParticlePriorRetry &&
                !sustainedLostRecoveryNeedsDenseLegacyIcp;
            const bool suppressRescuePriorHypothesisLegacyIcp =
                options_.suppressLegacyIcpInRescuePriorHypothesis &&
                concreteAttemptKind >= kAttemptKindPriorHypothesisOffset &&
                attemptKind != kAttemptKindPrimaryReference;
            const bool suppressParticleRetryOrderedIcp =
                options_.suppressOrderedIcpInParticlePriorRetry &&
                concreteAttemptKind == kAttemptKindParticlePriorRetry;
            const bool suppressRescuePriorHypothesisOrderedIcp =
                options_.suppressOrderedIcpInRescuePriorHypothesis &&
                concreteAttemptKind >= kAttemptKindPriorHypothesisOffset &&
                (attemptKind == kAttemptKindParticlePriorRetry ||
                 attemptKind == kAttemptKindLegacyIcpReferenceRescue);
            candidateAttempt.alignmentRequest.suppressOrderedReferenceIcp =
                suppressParticleRetryOrderedIcp ||
                suppressRescuePriorHypothesisOrderedIcp;
            if (candidateAttempt.alignmentRequest.suppressOrderedReferenceIcp) {
                if (suppressParticleRetryOrderedIcp) {
                    ++runtimeSummary_
                          .particlePriorRetryOrderedIcpSuppressedCount;
                }
                if (suppressRescuePriorHypothesisOrderedIcp) {
                    ++runtimeSummary_
                          .rescuePriorHypothesisOrderedIcpSuppressedCount;
                }
            }
            candidateAttempt.alignmentRequest.suppressLegacyIcpReferenceAlignment =
                suppressLostRecoveryLightweightLegacyIcp ||
                suppressParticleRetryLegacyIcp ||
                suppressRescuePriorHypothesisLegacyIcp;
            if (candidateAttempt.alignmentRequest
                    .suppressLegacyIcpReferenceAlignment) {
                if (suppressLostRecoveryLightweightLegacyIcp) {
                    ++runtimeSummary_
                          .lostRecoveryLightweightLegacyIcpSuppressedCount;
                }
                if (suppressParticleRetryLegacyIcp) {
                    ++runtimeSummary_
                          .particlePriorRetryLegacyIcpSuppressedCount;
                }
                if (suppressRescuePriorHypothesisLegacyIcp) {
                    ++runtimeSummary_
                          .rescuePriorHypothesisLegacyIcpSuppressedCount;
                }
            }
            candidateAttempt.alignmentRequest.initialConfidence =
                candidateAttempt.initializerResult.value.confidence;
            candidateAttempt.alignmentRequest.initialResidual =
                candidateAttempt.initializerResult.value.residual;
            candidateAttempt.alignmentRequest.initialOverlap =
                candidateAttempt.initializerResult.value.overlap;
            candidateAttempt.alignmentRequest.initialCorrespondenceCount =
                candidateAttempt.initializerResult.value.correspondenceCount;
            candidateAttempt.alignmentRequest.initialFromCoarseAlignment =
                candidateAttempt.initializerResult.value.coarseAlignmentUsed;
            candidateAttempt.alignmentRequest.initialCoarseSource =
                candidateAttempt.initializerResult.value.coarseSource;
            candidateAttempt.alignmentRequest.initialCoarseReferenceSource =
                candidateAttempt.initializerResult.value.coarseReferenceSource;
            candidateAttempt.alignmentRequest.initialCoarseReferenceFrameId =
                candidateAttempt.initializerResult.value.coarseReferenceFrameId;
            ++runtimeSummary_.fineAlignCount;
            candidateAttempt.alignmentResult = [&]() {
                ScopedPipelineSeconds timer(runtimeSummary_.fineAlignSeconds);
                return fineAligner_.align(candidateAttempt.alignmentRequest);
            }();
            candidateAttempt.alignmentResult.value.initialFromCoarseAlignment =
                candidateAttempt.alignmentRequest.initialFromCoarseAlignment;
            candidateAttempt.alignmentResult.value.initialCoarseSource =
                candidateAttempt.alignmentRequest.initialCoarseSource;
            candidateAttempt.alignmentResult.value.initialCoarseReferenceSource =
                candidateAttempt.alignmentRequest.initialCoarseReferenceSource;
            candidateAttempt.alignmentResult.value.initialCoarseReferenceFrameId =
                candidateAttempt.alignmentRequest.initialCoarseReferenceFrameId;
            if (candidateAttempt.alignmentRequest.initialFromCoarseAlignment) {
                candidateAttempt.alignmentResult.value.initialCoarseResidual =
                    candidateAttempt.alignmentRequest.initialResidual;
                candidateAttempt.alignmentResult.value.initialCoarseCorrespondenceCount =
                    candidateAttempt.alignmentRequest.initialCorrespondenceCount;
            }
            appendStageStatus(result,
                              TrackingPipelineStage::FineAlign,
                              candidateAttempt.alignmentResult.code,
                              firstFailure,
                              stageBlocking);

            ValidationInput validationInput;
            validationInput.frameId = input.frame->frameId();
            validationInput.alignment = candidateAttempt.alignmentResult.value;
            validationInput.reference = candidateAttempt.referenceResult.value;
            validationInput.referenceQuality =
                candidateAttempt.referenceResult.value.quality;
            validationInput.priorCandidates = priorCandidates;
            validationInput.frameQuality = qualityResult.value;
            validationInput.lastAcceptedPose = lastAcceptedPose_;
            validationInput.lastAcceptedPoseValid = lastAcceptedPoseValid_;
            validationInput.lastAcceptedFrameId = lastAcceptedFrameId_;
            ++runtimeSummary_.validationCount;
            candidateAttempt.validationResult = [&]() {
                ScopedPipelineSeconds timer(runtimeSummary_.validationSeconds);
                return poseValidator_.decide(validationInput);
            }();
            candidateAttempt.validationReachedRecoverableDecision =
                candidateAttempt.validationResult.value.type ==
                    TrackingDecisionType::RejectedRecoverable ||
                candidateAttempt.validationResult.value.type ==
                    TrackingDecisionType::NeedsReloc;
            appendStageStatus(
                result,
                TrackingPipelineStage::PoseValidate,
                candidateAttempt.validationResult.code,
                firstFailure,
                stageBlocking &&
                    !candidateAttempt.validationReachedRecoverableDecision);
            return candidateAttempt;
        };

        PoseInitializerInput initializerInput;
        initializerInput.frameId = input.frame->frameId();
        initializerInput.reference = attempt.referenceResult.value;
        initializerInput.priorCandidates = priorCandidates;
        initializerInput.coarseCandidateAvailable =
            attempt.coarseResult && attempt.coarseResult.value.poseValid;
        if (initializerInput.coarseCandidateAvailable) {
            initializerInput.coarseCandidate = attempt.coarseResult.value;
        }
        initializerInput.frameQuality = qualityResult.value;

        auto selectedInitializerResult = [&]() {
            ScopedPipelineSeconds timer(runtimeSummary_.initializerSeconds);
            return poseInitializer_.select(initializerInput);
        }();
        PoseAttempt selectedAttempt =
            finishWithInitializer(std::move(attempt),
                                  std::move(selectedInitializerResult),
                                  attemptKind,
                                  blocking);

        const bool selectedAttemptUsedCoarseAlignment =
            selectedAttempt.initializerResult &&
            selectedAttempt.initializerResult.value.coarseAlignmentUsed;
        const bool suppressPriorHypothesis =
            (selectedAttemptUsedCoarseAlignment &&
             attemptAccepted(selectedAttempt)) ||
            (!selectedAttemptUsedCoarseAlignment &&
             acceptedLegacyRaycastParticleAttempt(selectedAttempt)) ||
            (!selectedAttemptUsedCoarseAlignment &&
             failedLegacyRaycastParticleAttempt(selectedAttempt));
        const bool selectedAttemptNeedsAlternativeHypothesis =
            selectedAttempt.validationReachedRecoverableDecision ||
            (options_.arbitrateAcceptedUngroundedReference &&
             attemptAccepted(selectedAttempt) &&
             !attemptUsesGroundedReference(selectedAttempt));
        const bool suppressArbiterAcceptedPriorHypothesis =
            primaryCoarseArbiterBypassed &&
            attemptKind == kAttemptKindPrimaryReference &&
            attemptAccepted(selectedAttempt);
        const bool suppressAcceptedOrderedPrimaryPriorHypothesis =
            options_.suppressAcceptedOrderedPrimaryPriorHypothesis &&
            attemptKind == kAttemptKindPrimaryReference &&
            attemptAccepted(selectedAttempt) &&
            selectedAttempt.alignmentResult &&
            selectedAttempt.alignmentResult.value.orderedReferenceIcpUsed &&
            !selectedAttempt.alignmentResult.value.legacyIcpUsed &&
            !selectedAttemptNeedsAlternativeHypothesis;
        if (suppressArbiterAcceptedPriorHypothesis) {
            ++runtimeSummary_
                  .primaryCoarseArbiterPriorHypothesisSuppressedCount;
        }
        if (suppressAcceptedOrderedPrimaryPriorHypothesis) {
            ++runtimeSummary_
                  .acceptedOrderedPrimaryPriorHypothesisSuppressedCount;
        }
        const bool suppressLegacyIcpRescuePriorHypothesis =
            attemptKind == kAttemptKindLegacyIcpReferenceRescue;
        if (suppressLegacyIcpRescuePriorHypothesis) {
            ++runtimeSummary_
                  .legacyIcpRescuePriorHypothesisSuppressedCount;
        }
        if (allowAlternatePriorHypothesis &&
            lastAcceptedPoseValid_ &&
            selectedAttempt.initializerResult &&
            selectedAttempt.initializerResult.value.poseValid &&
            !suppressPriorHypothesis &&
            !suppressArbiterAcceptedPriorHypothesis &&
            !suppressAcceptedOrderedPrimaryPriorHypothesis &&
            !suppressLegacyIcpRescuePriorHypothesis) {
            const MotionPriorCandidate* priorHypothesis = nullptr;
            for (const auto& candidate : priorCandidates) {
                if (!candidate.usable() ||
                    posesNearlyEqual(
                        candidate.pose,
                        selectedAttempt.initializerResult.value.pose)) {
                    continue;
                }
                if (candidate.trackingOnlyChain &&
                    !selectedAttemptNeedsAlternativeHypothesis) {
                    continue;
                }
                if (priorHypothesis == nullptr ||
                    candidate.confidence > priorHypothesis->confidence) {
                    priorHypothesis = &candidate;
                }
            }

            if (priorHypothesis != nullptr) {
                PoseAttempt priorAttempt;
                priorAttempt.referenceResult = selectedAttempt.referenceResult;
                priorAttempt.coarseResult = selectedAttempt.coarseResult;
                auto priorInitializer =
                    makePriorInitializerResult(input.frame->frameId(),
                                               priorAttempt.referenceResult.value,
                                               *priorHypothesis);
                priorAttempt = finishWithInitializer(
                    std::move(priorAttempt),
                    std::move(priorInitializer),
                    attemptKind + kAttemptKindPriorHypothesisOffset,
                    false);
                if (candidateBeatsCurrent(priorAttempt, selectedAttempt)) {
                    selectedAttempt = std::move(priorAttempt);
                }
            }
        }

        if (attemptKind == kAttemptKindPrimaryReference &&
            selectedAttempt.coarseResult &&
            selectedAttempt.coarseResult.value.poseValid) {
            const MotionPriorCandidate* comparablePrior =
                bestPrimaryCoarseReplacementPrior(priorCandidates);
            if (comparablePrior != nullptr) {
                ++runtimeSummary_.primaryCoarsePriorComparisonCount;
                const double coarseVsPriorTranslationMm =
                    poseStepTranslationMm(comparablePrior->pose,
                                          selectedAttempt.coarseResult.value.pose);
                const double coarseVsPriorRotationRad =
                    poseStepRotationRad(comparablePrior->pose,
                                        selectedAttempt.coarseResult.value.pose);
                runtimeSummary_.primaryCoarseVsPriorTranslationSumMm +=
                    coarseVsPriorTranslationMm;
                runtimeSummary_.primaryCoarseVsPriorRotationSumRad +=
                    coarseVsPriorRotationRad;
                runtimeSummary_.primaryCoarseVsPriorTranslationMaxMm =
                    std::max(runtimeSummary_
                                 .primaryCoarseVsPriorTranslationMaxMm,
                             coarseVsPriorTranslationMm);
                runtimeSummary_.primaryCoarseVsPriorRotationMaxRad =
                    std::max(runtimeSummary_.primaryCoarseVsPriorRotationMaxRad,
                             coarseVsPriorRotationRad);
                constexpr double kOneDegRad =
                    3.14159265358979323846 / 180.0;
                if (coarseVsPriorTranslationMm <= 0.5 &&
                    coarseVsPriorRotationRad <= kOneDegRad) {
                    ++runtimeSummary_
                          .primaryCoarseVsPriorWithinHalfMmOneDegCount;
                }
                if (coarseVsPriorTranslationMm <= 1.0 &&
                    coarseVsPriorRotationRad <= 2.0 * kOneDegRad) {
                    ++runtimeSummary_
                          .primaryCoarseVsPriorWithinOneMmTwoDegCount;
                }
                if (coarseVsPriorTranslationMm > 2.0 ||
                    coarseVsPriorRotationRad > 5.0 * kOneDegRad) {
                    ++runtimeSummary_
                          .primaryCoarseVsPriorOverTwoMmFiveDegCount;
                }
                if (selectedAttempt.initializerResult &&
                    selectedAttempt.initializerResult.value
                        .coarseAlignmentUsed &&
                    attemptAccepted(selectedAttempt)) {
                    ++runtimeSummary_
                          .primaryCoarseSelectedAcceptedComparisonCount;
                    runtimeSummary_
                        .primaryCoarseSelectedAcceptedTranslationSumMm +=
                        coarseVsPriorTranslationMm;
                    runtimeSummary_
                        .primaryCoarseSelectedAcceptedRotationSumRad +=
                        coarseVsPriorRotationRad;
                    runtimeSummary_
                        .primaryCoarseSelectedAcceptedTranslationMaxMm =
                        std::max(runtimeSummary_
                                     .primaryCoarseSelectedAcceptedTranslationMaxMm,
                                 coarseVsPriorTranslationMm);
                    runtimeSummary_
                        .primaryCoarseSelectedAcceptedRotationMaxRad =
                        std::max(runtimeSummary_
                                     .primaryCoarseSelectedAcceptedRotationMaxRad,
                                 coarseVsPriorRotationRad);
                    if (coarseVsPriorTranslationMm <= 0.5 &&
                        coarseVsPriorRotationRad <= kOneDegRad) {
                        ++runtimeSummary_
                              .primaryCoarseSelectedAcceptedWithinHalfMmOneDegCount;
                    }
                    if (coarseVsPriorTranslationMm <= 1.0 &&
                        coarseVsPriorRotationRad <= 2.0 * kOneDegRad) {
                        ++runtimeSummary_
                              .primaryCoarseSelectedAcceptedWithinOneMmTwoDegCount;
                    }
                    if (coarseVsPriorTranslationMm > 2.0 ||
                        coarseVsPriorRotationRad > 5.0 * kOneDegRad) {
                        ++runtimeSummary_
                              .primaryCoarseSelectedAcceptedOverTwoMmFiveDegCount;
                    }
                    const double priorStepMm = lastAcceptedPoseValid_
                        ? poseStepTranslationMm(lastAcceptedPose_,
                                                comparablePrior->pose)
                        : 0.0;
                    const double priorStepRotRad = lastAcceptedPoseValid_
                        ? poseStepRotationRad(lastAcceptedPose_,
                                              comparablePrior->pose)
                        : 0.0;
                    const bool closeToCoarse =
                        coarseVsPriorTranslationMm <= 1.0 &&
                        coarseVsPriorRotationRad <= 2.0 * kOneDegRad;
                    const bool farFromCoarse =
                        coarseVsPriorTranslationMm > 2.0 ||
                        coarseVsPriorRotationRad > 5.0 * kOneDegRad;
                    const auto priorIndex =
                        motionPriorSourceIndex(comparablePrior->source);
                    const AlignmentResult& selectedAlignment =
                        selectedAttempt.alignmentResult.value;
                    const auto recordIcpUpdateBucket =
                        [&](double translationMm,
                            double rotationRad,
                            int& comparisonCount,
                            int& withinHalfMmOneDegCount,
                            int& withinOneMmTwoDegCount,
                            int& overTwoMmFiveDegCount,
                            double& translationSumMm,
                            double& translationMaxMm,
                            double& rotationSumRad,
                            double& rotationMaxRad) {
                        ++comparisonCount;
                        translationSumMm += translationMm;
                        rotationSumRad += rotationRad;
                        translationMaxMm =
                            std::max(translationMaxMm, translationMm);
                        rotationMaxRad = std::max(rotationMaxRad, rotationRad);
                        if (translationMm <= 0.5 &&
                            rotationRad <= kOneDegRad) {
                            ++withinHalfMmOneDegCount;
                        }
                        if (translationMm <= 1.0 &&
                            rotationRad <= 2.0 * kOneDegRad) {
                            ++withinOneMmTwoDegCount;
                        }
                        if (translationMm > 2.0 ||
                            rotationRad > 5.0 * kOneDegRad) {
                            ++overTwoMmFiveDegCount;
                        }
                    };
                    if (selectedAlignment.orderedReferenceIcpUsed) {
                        recordIcpUpdateBucket(
                            selectedAlignment
                                .orderedReferenceIcpPoseUpdateTranslationMm,
                            selectedAlignment
                                .orderedReferenceIcpPoseUpdateRotationRad,
                            runtimeSummary_
                                .primaryCoarseSelectedAcceptedOrderedIcpUpdateComparisonCount,
                            runtimeSummary_
                                .primaryCoarseSelectedAcceptedOrderedIcpUpdateWithinHalfMmOneDegCount,
                            runtimeSummary_
                                .primaryCoarseSelectedAcceptedOrderedIcpUpdateWithinOneMmTwoDegCount,
                            runtimeSummary_
                                .primaryCoarseSelectedAcceptedOrderedIcpUpdateOverTwoMmFiveDegCount,
                            runtimeSummary_
                                .primaryCoarseSelectedAcceptedOrderedIcpUpdateTranslationSumMm,
                            runtimeSummary_
                                .primaryCoarseSelectedAcceptedOrderedIcpUpdateTranslationMaxMm,
                            runtimeSummary_
                                .primaryCoarseSelectedAcceptedOrderedIcpUpdateRotationSumRad,
                            runtimeSummary_
                                .primaryCoarseSelectedAcceptedOrderedIcpUpdateRotationMaxRad);
                    }
                    if (selectedAlignment.legacyIcpUsed) {
                        recordIcpUpdateBucket(
                            selectedAlignment.legacyIcpPoseUpdateTranslationMm,
                            selectedAlignment.legacyIcpPoseUpdateRotationRad,
                            runtimeSummary_
                                .primaryCoarseSelectedAcceptedLegacyIcpUpdateComparisonCount,
                            runtimeSummary_
                                .primaryCoarseSelectedAcceptedLegacyIcpUpdateWithinHalfMmOneDegCount,
                            runtimeSummary_
                                .primaryCoarseSelectedAcceptedLegacyIcpUpdateWithinOneMmTwoDegCount,
                            runtimeSummary_
                                .primaryCoarseSelectedAcceptedLegacyIcpUpdateOverTwoMmFiveDegCount,
                            runtimeSummary_
                                .primaryCoarseSelectedAcceptedLegacyIcpUpdateTranslationSumMm,
                            runtimeSummary_
                                .primaryCoarseSelectedAcceptedLegacyIcpUpdateTranslationMaxMm,
                            runtimeSummary_
                                .primaryCoarseSelectedAcceptedLegacyIcpUpdateRotationSumRad,
                            runtimeSummary_
                                .primaryCoarseSelectedAcceptedLegacyIcpUpdateRotationMaxRad);
                    }
                    if (selectedAttempt.validationResult.value.poseValid) {
                        const double priorToRefinedTranslationMm =
                            poseStepTranslationMm(
                                comparablePrior->pose,
                                selectedAttempt.validationResult.value.pose);
                        const double priorToRefinedRotationRad =
                            poseStepRotationRad(
                                comparablePrior->pose,
                                selectedAttempt.validationResult.value.pose);
                        ++runtimeSummary_
                              .primaryCoarseSelectedAcceptedPriorToRefinedComparisonCount;
                        runtimeSummary_
                            .primaryCoarseSelectedAcceptedPriorToRefinedTranslationSumMm +=
                            priorToRefinedTranslationMm;
                        runtimeSummary_
                            .primaryCoarseSelectedAcceptedPriorToRefinedRotationSumRad +=
                            priorToRefinedRotationRad;
                        runtimeSummary_
                            .primaryCoarseSelectedAcceptedPriorToRefinedTranslationMaxMm =
                            std::max(runtimeSummary_
                                         .primaryCoarseSelectedAcceptedPriorToRefinedTranslationMaxMm,
                                     priorToRefinedTranslationMm);
                        runtimeSummary_
                            .primaryCoarseSelectedAcceptedPriorToRefinedRotationMaxRad =
                            std::max(runtimeSummary_
                                         .primaryCoarseSelectedAcceptedPriorToRefinedRotationMaxRad,
                                     priorToRefinedRotationRad);
                        const bool refinedCloseToPrior =
                            priorToRefinedTranslationMm <= 1.0 &&
                            priorToRefinedRotationRad <= 2.0 * kOneDegRad;
                        const bool refinedFarFromPrior =
                            priorToRefinedTranslationMm > 2.0 ||
                            priorToRefinedRotationRad > 5.0 * kOneDegRad;
                        if (priorToRefinedTranslationMm <= 0.5 &&
                            priorToRefinedRotationRad <= kOneDegRad) {
                            ++runtimeSummary_
                                  .primaryCoarseSelectedAcceptedPriorToRefinedWithinHalfMmOneDegCount;
                        }
                        if (refinedCloseToPrior) {
                            ++runtimeSummary_
                                  .primaryCoarseSelectedAcceptedPriorToRefinedWithinOneMmTwoDegCount;
                            if (selectedAlignment.orderedReferenceIcpUsed) {
                                ++runtimeSummary_
                                      .primaryCoarseSelectedAcceptedPriorToRefinedCloseOrderedIcpUsedCount;
                            }
                            if (selectedAlignment.legacyIcpUsed) {
                                ++runtimeSummary_
                                      .primaryCoarseSelectedAcceptedPriorToRefinedCloseLegacyIcpUsedCount;
                            }
                        }
                        if (refinedFarFromPrior) {
                            ++runtimeSummary_
                                  .primaryCoarseSelectedAcceptedPriorToRefinedOverTwoMmFiveDegCount;
                            if (selectedAlignment.orderedReferenceIcpUsed) {
                                ++runtimeSummary_
                                      .primaryCoarseSelectedAcceptedPriorToRefinedLargeOrderedIcpUsedCount;
                            }
                            if (selectedAlignment.legacyIcpUsed) {
                                ++runtimeSummary_
                                      .primaryCoarseSelectedAcceptedPriorToRefinedLargeLegacyIcpUsedCount;
                            }
                        }
                    }
                    if (closeToCoarse) {
                        if (priorIndex.has_value()) {
                            ++runtimeSummary_
                                  .primaryCoarseSelectedAcceptedCloseByPriorSource
                                      [*priorIndex];
                        }
                        runtimeSummary_
                            .primaryCoarseSelectedAcceptedClosePriorConfidenceSum +=
                            comparablePrior->confidence;
                        runtimeSummary_
                            .primaryCoarseSelectedAcceptedClosePriorResidualSum +=
                            comparablePrior->roughResidual;
                        runtimeSummary_
                            .primaryCoarseSelectedAcceptedClosePriorStepSumMm +=
                            priorStepMm;
                        runtimeSummary_
                            .primaryCoarseSelectedAcceptedClosePriorStepMaxMm =
                            std::max(runtimeSummary_
                                         .primaryCoarseSelectedAcceptedClosePriorStepMaxMm,
                                     priorStepMm);
                        runtimeSummary_
                            .primaryCoarseSelectedAcceptedClosePriorStepRotSumRad +=
                            priorStepRotRad;
                        runtimeSummary_
                            .primaryCoarseSelectedAcceptedClosePriorStepRotMaxRad =
                            std::max(runtimeSummary_
                                         .primaryCoarseSelectedAcceptedClosePriorStepRotMaxRad,
                                     priorStepRotRad);
                        if (selectedAlignment.orderedReferenceIcpUsed) {
                            ++runtimeSummary_
                                  .primaryCoarseSelectedAcceptedCloseOrderedIcpUsedCount;
                        }
                        if (selectedAlignment.legacyIcpUsed) {
                            ++runtimeSummary_
                                  .primaryCoarseSelectedAcceptedCloseLegacyIcpUsedCount;
                        }
                        if (selectedAlignment.legacyIcpFailed) {
                            ++runtimeSummary_
                                  .primaryCoarseSelectedAcceptedCloseLegacyIcpFailedCount;
                        }
                    }
                    if (farFromCoarse) {
                        if (priorIndex.has_value()) {
                            ++runtimeSummary_
                                  .primaryCoarseSelectedAcceptedLargeByPriorSource
                                      [*priorIndex];
                        }
                        runtimeSummary_
                            .primaryCoarseSelectedAcceptedLargePriorConfidenceSum +=
                            comparablePrior->confidence;
                        runtimeSummary_
                            .primaryCoarseSelectedAcceptedLargePriorResidualSum +=
                            comparablePrior->roughResidual;
                        runtimeSummary_
                            .primaryCoarseSelectedAcceptedLargePriorStepSumMm +=
                            priorStepMm;
                        runtimeSummary_
                            .primaryCoarseSelectedAcceptedLargePriorStepMaxMm =
                            std::max(runtimeSummary_
                                         .primaryCoarseSelectedAcceptedLargePriorStepMaxMm,
                                     priorStepMm);
                        runtimeSummary_
                            .primaryCoarseSelectedAcceptedLargePriorStepRotSumRad +=
                            priorStepRotRad;
                        runtimeSummary_
                            .primaryCoarseSelectedAcceptedLargePriorStepRotMaxRad =
                            std::max(runtimeSummary_
                                         .primaryCoarseSelectedAcceptedLargePriorStepRotMaxRad,
                                     priorStepRotRad);
                        if (selectedAlignment.orderedReferenceIcpUsed) {
                            ++runtimeSummary_
                                  .primaryCoarseSelectedAcceptedLargeOrderedIcpUsedCount;
                        }
                        if (selectedAlignment.legacyIcpUsed) {
                            ++runtimeSummary_
                                  .primaryCoarseSelectedAcceptedLargeLegacyIcpUsedCount;
                        }
                        if (selectedAlignment.legacyIcpFailed) {
                            ++runtimeSummary_
                                  .primaryCoarseSelectedAcceptedLargeLegacyIcpFailedCount;
                        }
                    }
                }
            } else {
                ++runtimeSummary_.primaryCoarseNoComparablePriorCount;
            }

            if (selectedAttempt.initializerResult &&
                selectedAttempt.initializerResult.value.coarseAlignmentUsed) {
                ++runtimeSummary_.primaryCoarseSelectedCount;
                if (attemptAccepted(selectedAttempt)) {
                    ++runtimeSummary_.primaryCoarseSelectedAcceptedCount;
                } else {
                    ++runtimeSummary_.primaryCoarseSelectedRejectedCount;
                }
                if (selectedAttempt.alignmentResult.value
                        .orderedReferenceIcpUsed) {
                    ++runtimeSummary_
                          .primaryCoarseSelectedOrderedIcpUsedCount;
                }
                if (selectedAttempt.alignmentResult.value.legacyIcpUsed) {
                    ++runtimeSummary_
                          .primaryCoarseSelectedLegacyIcpUsedCount;
                }
                if (selectedAttempt.alignmentResult.value.legacyIcpFailed) {
                    ++runtimeSummary_
                          .primaryCoarseSelectedLegacyIcpFailedCount;
                }
            }
        }
        selectedAttempt.primaryCoarseArbiterBypassed =
            primaryCoarseArbiterBypassed;
        selectedAttempt.primaryCoarseArbiterComparablePriorSource =
            primaryCoarseArbiterComparablePriorSource;
        selectedAttempt.primaryCoarseArbiterPriorStepMm =
            primaryCoarseArbiterPriorStepMm;
        selectedAttempt.primaryCoarseArbiterPriorStepRad =
            primaryCoarseArbiterPriorStepRad;
        selectedAttempt.primaryCoarseArbiterReferenceCoverage =
            primaryCoarseArbiterReferenceCoverage;
        selectedAttempt.primaryCoarseArbiterReferenceLowObservable =
            primaryCoarseArbiterReferenceLowObservable;
        selectedAttempt.nativePrimaryInitializerBypassed =
            nativePrimaryInitializerBypassed;
        selectedAttempt.nativePrimaryInitializerRejectedLargeUpdate =
            nativePrimaryInitializerRejectedLargeUpdate;
        if (selectedAttempt.primaryCoarseArbiterBypassed) {
            if (attemptAccepted(selectedAttempt)) {
                ++runtimeSummary_.primaryCoarseArbiterAcceptedCount;
            } else if (selectedAttempt.validationReachedRecoverableDecision) {
                ++runtimeSummary_.primaryCoarseArbiterRecoverableCount;
            } else {
                ++runtimeSummary_.primaryCoarseArbiterDroppedCount;
            }
        }
        if (selectedAttempt.nativePrimaryInitializerBypassed) {
            if (attemptAccepted(selectedAttempt)) {
                ++runtimeSummary_.nativePrimaryInitializerAcceptedCount;
            } else if (selectedAttempt.validationReachedRecoverableDecision) {
                ++runtimeSummary_.nativePrimaryInitializerRecoverableCount;
            } else {
                ++runtimeSummary_.nativePrimaryInitializerDroppedCount;
            }
        }

        return selectedAttempt;
    };

    auto runPendingRecoveryConfirmationAttempt =
        [&]() -> std::optional<PoseAttempt> {
        if (!pendingRecoveryBranch_.has_value() ||
            !pendingRecoveryBranch_->poseValid ||
            pendingRecoveryBranch_->frameId + 1 != input.frame->frameId()) {
            return std::nullopt;
        }

        MotionPriorCandidate branchCandidate;
        branchCandidate.source =
            pendingRecoveryBranch_->priorSource != MotionPriorSource::None
                ? pendingRecoveryBranch_->priorSource
                : MotionPriorSource::ParticleFallback;
        branchCandidate.pose = pendingRecoveryBranch_->pose;
        branchCandidate.poseValid = true;
        branchCandidate.confidence = 0.95;
        branchCandidate.roughResidual = 0.0;
        branchCandidate.overlap = 0.80;
        branchCandidate.correspondenceCount = 2048;
        branchCandidate.trackingOnlyChain = true;

        MotionPriorCandidateSet branchPriorCandidates = priorResult.value;
        branchPriorCandidates.insert(branchPriorCandidates.begin(),
                                     branchCandidate);

        const AcceptedStateSnapshot restoreState = captureAcceptedState();
        AcceptedStateSnapshot provisionalState;
        provisionalState.pose = pendingRecoveryBranch_->pose;
        provisionalState.poseValid = pendingRecoveryBranch_->poseValid;
        provisionalState.frameId = pendingRecoveryBranch_->frameId;
        provisionalState.priorSource = pendingRecoveryBranch_->priorSource;
        provisionalState.referenceSource =
            pendingRecoveryBranch_->referenceSource;
        provisionalState.frame = pendingRecoveryBranch_->frame;
        applyAcceptedState(provisionalState);

        auto provisionalReference =
            buildReferenceForSource(ReferenceSource::TsdfRaycast,
                                    branchPriorCandidates,
                                    false,
                                    false);
        std::optional<PoseAttempt> confirmationAttempt;
        if (provisionalReference) {
            confirmationAttempt =
                runPoseAttempt(std::move(provisionalReference),
                               branchPriorCandidates,
                               kAttemptKindProvisionalRecoveryConfirmation,
                               false,
                               false,
                               options_.diagnoseLegacyIcpReferenceForRelocTrigger);
        }
        applyAcceptedState(restoreState);
        return confirmationAttempt;
    };

    const auto runPrimaryAttempt = [&]() {
        const ReferenceSource primaryReferenceSource =
            options_.preferTsdfRaycastReference && lastAcceptedPoseValid_
                ? ReferenceSource::TsdfRaycast
                : ReferenceSource::ProjectiveMapAssociation;

        TrackingResult<ReferenceResult> initialReferenceResult;
        if (primaryReferenceSource == ReferenceSource::TsdfRaycast) {
            initialReferenceResult =
                buildReferenceForSource(ReferenceSource::TsdfRaycast,
                                        priorResult.value,
                                        false,
                                        false);
            if (!initialReferenceResult) {
                initialReferenceResult =
                    buildReferenceForSource(
                        ReferenceSource::ProjectiveMapAssociation,
                        priorResult.value,
                        true,
                        false);
            }
        } else {
            initialReferenceResult =
                buildReferenceForSource(ReferenceSource::ProjectiveMapAssociation,
                                        priorResult.value,
                                        true,
                                        false);
        }
        return runPoseAttempt(
            std::move(initialReferenceResult),
            priorResult.value,
            kAttemptKindPrimaryReference,
            true,
            false,
            options_.diagnoseLegacyIcpReferenceForRelocTrigger);
    };

    bool primaryAttemptSkippedByPendingRecoveryConfirmation = false;
    PoseAttempt finalAttempt;
    if (options_.prioritizePendingRecoveryConfirmation &&
        pendingRecoveryWasContiguous) {
        ++runtimeSummary_.pendingRecoveryConfirmationPrioritizedCount;
        std::optional<PoseAttempt> confirmationAttempt =
            runPendingRecoveryConfirmationAttempt();
        if (confirmationAttempt.has_value() &&
            confirmationAttempt->validationResult.value.type ==
                TrackingDecisionType::Accepted) {
            ++runtimeSummary_.pendingRecoveryConfirmationShortCircuitCount;
            primaryAttemptSkippedByPendingRecoveryConfirmation = true;
            finalAttempt = std::move(confirmationAttempt.value());
        }
    }
    if (!primaryAttemptSkippedByPendingRecoveryConfirmation) {
        if (options_.prioritizePendingRecoveryConfirmation &&
            pendingRecoveryWasContiguous) {
            ++runtimeSummary_.pendingRecoveryConfirmationFallbackToPrimaryCount;
        }
        finalAttempt = runPrimaryAttempt();
    }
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
    const auto attemptAlreadyTriedTsdfRaycastReference =
        [](const PoseAttempt& attempt) noexcept {
        if (!attempt.referenceResult) {
            return false;
        }
        const ReferenceResult& reference = attempt.referenceResult.value;
        return reference.source == ReferenceSource::TsdfRaycast ||
               reference.provenance.requestedSource ==
                   ReferenceSource::TsdfRaycast;
    };
    const auto recoverableTsdfLegacyIcpNeedsNativeReference =
        [&](const PoseAttempt& attempt) noexcept {
        if (!options_.retryRecoverableWithTsdfRaycastReference ||
            !currentNeedsAlternativeHypothesis() ||
            !attempt.referenceResult) {
            return false;
        }

        const ReferenceResult& reference = attempt.referenceResult.value;
        if (reference.source != ReferenceSource::TsdfRaycast ||
            (reference.nativeReferenceViewKind ==
                 ReferenceNativeViewKind::LegacyPointImage &&
             reference.nativeReferenceView != nullptr)) {
            return false;
        }

        const AlignmentResult& alignment = attempt.alignmentResult.value;
        if (!alignment.legacyIcpAttempted ||
            !alignment.legacyIcpFailed ||
            alignment.legacyIcpUsed) {
            return false;
        }

        const int sourceValidCount =
            reference.quality.sourceValidCount > 0
                ? reference.quality.sourceValidCount
                : static_cast<int>(reference.provenance.pointCount);
        return alignment.legacyIcpFixedValidCount <= 0 ||
               (sourceValidCount > 0 &&
                alignment.legacyIcpFixedValidCount < sourceValidCount);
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

    auto maybeRunLegacyIcpReferenceRescue = [&]() {
        const bool rescueAllowed =
            options_.retryRecoverableWithLegacyIcpReference &&
            finalAttempt.validationReachedRecoverableDecision &&
            finalAttempt.referenceResult &&
            hasOrderedReference(finalAttempt.referenceResult.value) &&
            !finalAttempt.alignmentResult.value.legacyIcpUsed;
        if (!rescueAllowed) {
            return;
        }

        PoseAttempt rescueAttempt =
            runPoseAttempt(finalAttempt.referenceResult,
                           priorResult.value,
                           kAttemptKindLegacyIcpReferenceRescue,
                           false,
                           true,
                           false);
        if (rescueAttempt.validationResult.value.type ==
                TrackingDecisionType::Accepted &&
            candidateBeatsCurrent(rescueAttempt, finalAttempt)) {
            finalAttempt = std::move(rescueAttempt);
        }
    };

    const auto primaryAcceptedLocalBasinLooksUnstable =
        [&](const PoseAttempt& attempt) noexcept {
        if (!options_.probeAcceptedLocalBasinWithCoarseAlignment ||
            !options_.deferPrimaryCoarseAlignment ||
            attempt.attemptKind != kAttemptKindPrimaryReference ||
            !attemptAccepted(attempt) ||
            !attempt.referenceResult ||
            !attempt.initializerResult ||
            !attempt.alignmentResult ||
            attempt.initializerResult.value.coarseAlignmentUsed ||
            !hasRaycastOrderedReference(attempt.referenceResult.value)) {
            return false;
        }

        const AlignmentResult& alignment = attempt.alignmentResult.value;
        if (!alignment.orderedReferenceIcpUsed ||
            alignment.legacyIcpUsed ||
            alignment.initialFromCoarseAlignment) {
            return false;
        }

        return alignment.orderedReferenceIcpPoseUpdateTranslationMm >
                   alignment.orderedReferenceIcpInitialStepTranslationMm ||
               alignment.orderedReferenceIcpPoseUpdateRotationRad >
                   alignment.orderedReferenceIcpInitialStepRotationRad;
    };

    const auto primaryAcceptedLowObservableLegacyIcpNeedsCoarseProbe =
        [&](const PoseAttempt& attempt) noexcept {
        if (!options_.probeLowObservableLegacyIcpWithCoarseAlignment ||
            !options_.deferPrimaryCoarseAlignment ||
            attempt.attemptKind != kAttemptKindPrimaryReference ||
            !attemptAccepted(attempt) ||
            !attempt.referenceResult ||
            !attempt.initializerResult ||
            !attempt.alignmentResult ||
            attempt.initializerResult.value.coarseAlignmentUsed ||
            !hasRaycastOrderedReference(attempt.referenceResult.value)) {
            return false;
        }

        if (attempt.initializerResult.value.selectedPriorSource ==
            MotionPriorSource::ParticleFallback) {
            return false;
        }

        const AlignmentResult& alignment = attempt.alignmentResult.value;
        if (!alignment.legacyIcpUsed ||
            alignment.initialFromCoarseAlignment ||
            !alignment.orderedReferenceIcpAttempted ||
            alignment.orderedReferenceIcpCandidateCorrespondenceCount >=
                kLowObservableOrderedReferenceIcpMaxCorrespondence) {
            return false;
        }

        const ReferenceQuality& quality =
            attempt.referenceResult.value.quality;
        if (quality.validCount <= 0 || quality.sourceValidCount <= 0) {
            return false;
        }
        const double raycastCoverage =
            static_cast<double>(quality.validCount) /
            static_cast<double>(quality.sourceValidCount);
        return raycastCoverage <
               kLowObservableRaycastReferenceCoverageRatio;
    };

    const auto acceptedLowObservableLegacyIcpNeedsParticlePrior =
        [&](const PoseAttempt& attempt) noexcept {
        if (!attemptAccepted(attempt) ||
            !lastAcceptedPoseValid_ ||
            !attempt.referenceResult ||
            !attempt.initializerResult ||
            !attempt.alignmentResult ||
            attempt.referenceResult.value.source != ReferenceSource::TsdfRaycast ||
            attempt.initializerResult.value.selectedPriorSource ==
                MotionPriorSource::ParticleFallback) {
            return false;
        }

        const AlignmentResult& alignment = attempt.alignmentResult.value;
        return alignment.legacyIcpUsed &&
               alignment.orderedReferenceIcpAttempted &&
               alignment.orderedReferenceIcpCandidateCorrespondenceCount <=
                   kLowObservableOrderedReferenceIcpMaxCorrespondence;
    };

    auto maybeRunAcceptedCoarseProbe = [&]() {
        if (!primaryAcceptedLocalBasinLooksUnstable(finalAttempt) &&
            !primaryAcceptedLowObservableLegacyIcpNeedsCoarseProbe(finalAttempt)) {
            return;
        }
        PoseAttempt coarseProbeAttempt =
            runPoseAttempt(finalAttempt.referenceResult,
                           priorResult.value,
                           kAttemptKindAcceptedCoarseProbe,
                           false,
                           false,
                           options_.diagnoseLegacyIcpReferenceForRelocTrigger);
        if (coarseProbeAttempt.validationResult.value.type ==
                TrackingDecisionType::Accepted &&
            candidateBeatsCurrent(coarseProbeAttempt, finalAttempt)) {
            finalAttempt = std::move(coarseProbeAttempt);
        }
    };

    auto runParticlePriorAttempt = [&]() -> std::optional<PoseAttempt> {
        particlePriorRetryAttempted = true;
        MotionPriorRequest particlePriorRequest;
        particlePriorRequest.frameId = input.frame->frameId();
        particlePriorRequest.frame = input.frame;
        particlePriorRequest.enableLkCandidate = false;
        particlePriorRequest.allowParticleFallback = true;
        particlePriorRequest.allowLargeStepParticleFallback = true;
        particlePriorRequest.allowLowConfidenceParticleFallback = true;
        particlePriorRequest.forceParticleFallback = true;
        auto particlePriorResult = [&]() {
            ScopedPipelineSeconds timer(runtimeSummary_.motionPriorSeconds);
            return motionPrior_.estimate(particlePriorRequest);
        }();
        particlePriorRetryStatus = particlePriorResult.code;
        particlePriorRetryLegacyCode = particlePriorResult.error.legacyCode;
        particlePriorRetryFailureReason = particlePriorResult.error.reason;
        appendStageStatus(result,
                          TrackingPipelineStage::MotionPrior,
                          particlePriorResult.code,
                          firstFailure,
                          false);
        if (!particlePriorResult) {
            return std::nullopt;
        }
        particlePriorRetryPriorAvailable = !particlePriorResult.value.empty();
        particlePriorRetryPriorSource = firstPriorSource(particlePriorResult.value);
        const ReferenceSource particleReferenceSource =
            options_.preferTsdfRaycastReference && lastAcceptedPoseValid_
                ? ReferenceSource::TsdfRaycast
                : ReferenceSource::ProjectiveMapAssociation;
        auto particleReference =
            buildReferenceForSource(particleReferenceSource,
                                    particlePriorResult.value,
                                    false,
                                    false);
        if (!particleReference) {
            return std::nullopt;
        }
        particlePriorRetryReferenceAvailable = true;
        particlePriorRetryReferenceSource = particleReference.value.source;
        return runPoseAttempt(std::move(particleReference),
                              particlePriorResult.value,
                              kAttemptKindParticlePriorRetry,
                              false,
                              false,
                              options_.diagnoseLegacyIcpReferenceForRelocTrigger);
    };

    auto maybeRunParticlePriorRetry = [&]() {
        const bool particleRetryAllowed =
            options_.retryRecoverableWithParticlePrior &&
            (currentNeedsAlternativeHypothesis() ||
             (options_.confirmAcceptedLowObservableLegacyIcpWithParticlePrior &&
              acceptedLowObservableLegacyIcpNeedsParticlePrior(finalAttempt))) &&
            !attemptSelectedDirectParticlePrior(finalAttempt);
        if (!particleRetryAllowed) {
            return;
        }
        auto particleAttempt = runParticlePriorAttempt();
        if (particleAttempt.has_value()) {
            particlePriorRetryDecision =
                particleAttempt->validationResult.value;
            particlePriorRetryResidual =
                particleAttempt->alignmentResult.value.residual;
            particlePriorRetryOverlap =
                particleAttempt->alignmentResult.value.overlap;
            particlePriorRetryCorrespondenceCount =
                particleAttempt->alignmentResult.value.correspondenceCount;
            if (particleAttempt->validationResult.value.type ==
                    TrackingDecisionType::Accepted &&
                candidateBeatsCurrent(*particleAttempt, finalAttempt)) {
                particlePriorRetryAccepted = true;
                finalAttempt = std::move(particleAttempt.value());
            }
        }
    };

    auto maybeRunPendingRecoveryConfirmation = [&]() {
        std::optional<PoseAttempt> confirmationAttempt =
            runPendingRecoveryConfirmationAttempt();
        if (confirmationAttempt.has_value() &&
            confirmationAttempt->validationResult.value.type ==
                TrackingDecisionType::Accepted &&
            candidateBeatsCurrent(*confirmationAttempt, finalAttempt)) {
            finalAttempt = std::move(confirmationAttempt.value());
        }
    };

    auto maybeRunTsdfReferenceRetry = [&]() {
        const bool tsdfRetryAllowed =
            options_.retryRecoverableWithTsdfRaycastReference &&
            currentNeedsAlternativeHypothesis() &&
            !attemptAlreadyTriedTsdfRaycastReference(finalAttempt);
        if (!tsdfRetryAllowed) {
            return;
        }
        tsdfRetryAttempted = true;
        auto tsdfReference =
            buildReferenceForSource(ReferenceSource::TsdfRaycast,
                                    priorResult.value,
                                    false,
                                    false);
        if (tsdfReference) {
            PoseAttempt retryAttempt =
                runPoseAttempt(std::move(tsdfReference),
                               priorResult.value,
                               kAttemptKindTsdfRetry,
                               false,
                               false,
                               options_.diagnoseLegacyIcpReferenceForRelocTrigger);
            tsdfRetryDecision = retryAttempt.validationResult.value;
            if (retryAttempt.validationResult.value.type == TrackingDecisionType::Accepted &&
                candidateBeatsCurrent(retryAttempt, finalAttempt)) {
                tsdfRetryAccepted = true;
                finalAttempt = std::move(retryAttempt);
            }
        }
    };
    auto maybeRunNativeLegacyTsdfReferenceRetry = [&]() {
        if (!recoverableTsdfLegacyIcpNeedsNativeReference(finalAttempt)) {
            return;
        }

        tsdfRetryAttempted = true;
        auto nativeTsdfReference =
            buildReferenceForSourceWithNativeRequirement(
                ReferenceSource::TsdfRaycast,
                priorResult.value,
                false,
                false,
                true);
        if (!nativeTsdfReference) {
            return;
        }

        PoseAttempt retryAttempt =
            runPoseAttempt(std::move(nativeTsdfReference),
                           priorResult.value,
                           kAttemptKindTsdfRetry,
                           false,
                           false,
                           options_.diagnoseLegacyIcpReferenceForRelocTrigger);
        tsdfRetryDecision = retryAttempt.validationResult.value;
        if (retryAttempt.validationResult.value.type ==
                TrackingDecisionType::Accepted &&
            candidateBeatsCurrent(retryAttempt, finalAttempt)) {
            tsdfRetryAccepted = true;
            finalAttempt = std::move(retryAttempt);
        }
    };

    const auto runRecoveryEscalationPlan = [&]() {
        maybeRunNativeLegacyTsdfReferenceRetry();
        maybeRunLegacyIcpReferenceRescue();
        if (options_.retryParticlePriorBeforeReferenceRescue) {
            maybeRunParticlePriorRetry();
            maybeRunTsdfReferenceRetry();
        } else {
            maybeRunTsdfReferenceRetry();
            maybeRunParticlePriorRetry();
        }
    };

    const auto runBoundedLostRecoveryPlan = [&]() {
        if (!currentNeedsAlternativeHypothesis()) {
            return;
        }
        if (lostRecoveryEscalationAnchorFrameId_ ==
            lostRecoveryEpisodeAnchorFrameId) {
            ++runtimeSummary_.lostRecoveryEscalationSuppressedCount;
            ++lostRecoveryEscalationSuppressedAnchorFrameCount_;
            return;
        }
        lostRecoveryEscalationAnchorFrameId_ =
            lostRecoveryEpisodeAnchorFrameId;
        lostRecoveryEscalationSuppressedAnchorFrameCount_ = 0;
        ++runtimeSummary_.lostRecoveryEscalationAllowedCount;
        runRecoveryEscalationPlan();
    };

    maybeRunAcceptedCoarseProbe();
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
        consecutivePrimaryCoarseArbiterBypassAcceptCount_ > 0;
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

    const bool legacyIcpRelocEligible =
        options_.triggerRelocOnSustainedLegacyIcpFailure &&
        qualityResult.value.validPointCount >
            options_.legacyIcpFailureRelocMinValidPoints &&
        alignmentResult.value.legacyIcpAttempted;
    const bool legacyIcpFailedForReloc =
        legacyIcpRelocEligible &&
        alignmentResult.value.legacyIcpFailed &&
        !alignmentResult.value.legacyIcpUsed;
    if (options_.triggerRelocOnSustainedLegacyIcpFailure) {
        if (legacyIcpFailedForReloc) {
            ++legacyIcpFailureCount_;
        } else if (legacyIcpRelocEligible || result.decision.type == TrackingDecisionType::Accepted) {
            legacyIcpFailureCount_ = 0;
        }
    } else {
        legacyIcpFailureCount_ = 0;
    }

    const bool sustainedLegacyIcpFailureReloc =
        options_.triggerRelocOnSustainedLegacyIcpFailure &&
        result.decision.type == TrackingDecisionType::Accepted &&
        legacyIcpFailureCount_ >
            std::max(options_.legacyIcpFailureRelocThreshold, 0);
    const int legacyIcpFailureCountForSummary = legacyIcpFailureCount_;
    const bool acceptedBeforeReloc =
        result.decision.type == TrackingDecisionType::Accepted;
    const bool relocRequestedByDecision = shouldTryReloc(result.decision);
    const bool featureRelocRequestedByDecision =
        relocRequestedByDecision && !sustainedLegacyIcpFailureReloc;
    const int featureRelocEpisodeAnchorFrameId = lastAcceptedFrameId_;
    if (options_.boundFeatureRelocToLostRecoveryEpisode &&
        featureRelocRequestedByDecision &&
        featureRelocEpisodeAnchorFrameId >= 0) {
        if (featureRelocFailureAnchorFrameId_ !=
            featureRelocEpisodeAnchorFrameId) {
            featureRelocFailureAnchorFrameId_ =
                featureRelocEpisodeAnchorFrameId;
            featureRelocFailureCount_ = 0;
            featureRelocAttemptAnchorFrameId_ = -1;
        }
        ++featureRelocFailureCount_;
    }
    const int featureRelocFailureThreshold =
        std::max(options_.legacyIcpFailureRelocThreshold, 0);
    const bool featureRelocPassesSustainedGate =
        !options_.boundFeatureRelocToLostRecoveryEpisode ||
        !featureRelocRequestedByDecision ||
        featureRelocFailureCount_ > featureRelocFailureThreshold;
    if (featureRelocRequestedByDecision &&
        !featureRelocPassesSustainedGate &&
        relocAdapter_.available()) {
        ++runtimeSummary_.featureRelocAttemptDeferredCount;
    }
    const bool featureRelocEpisodeBoundApplies =
        options_.boundFeatureRelocToLostRecoveryEpisode &&
        featureRelocRequestedByDecision &&
        featureRelocEpisodeAnchorFrameId >= 0;
    const bool featureRelocAlreadyAttemptedForEpisode =
        featureRelocEpisodeBoundApplies &&
        featureRelocAttemptAnchorFrameId_ == featureRelocEpisodeAnchorFrameId;
    const bool rawShouldAttemptReloc =
        ((relocRequestedByDecision && featureRelocPassesSustainedGate) ||
         sustainedLegacyIcpFailureReloc) &&
        relocAdapter_.available();
    const bool shouldAttemptReloc =
        rawShouldAttemptReloc && !featureRelocAlreadyAttemptedForEpisode;
    if (rawShouldAttemptReloc) {
        if (featureRelocAlreadyAttemptedForEpisode) {
            ++runtimeSummary_.featureRelocAttemptSuppressedCount;
        } else {
            ++runtimeSummary_.featureRelocAttemptAllowedCount;
        }
    }
    TrackingRiskReason relocTriggerReason = result.decision.reason;
    if (sustainedLegacyIcpFailureReloc) {
        relocTriggerReason = TrackingRiskReason::LegacyFailure;
    }
    bool relocAttempted = false;
    bool relocAccepted = false;
    ReLOCResult relocSummary;

    if (shouldAttemptReloc) {
        relocAttempted = true;
        if (featureRelocEpisodeBoundApplies) {
            featureRelocAttemptAnchorFrameId_ =
                featureRelocEpisodeAnchorFrameId;
        }
        ReLOCRequest relocRequest;
        relocRequest.frameId = input.frame->frameId();
        relocRequest.triggerReason = relocTriggerReason;
        relocRequest.candidateLimit = 1;
        relocRequest.referenceSource = alignmentRequest.referenceSource;
        relocRequest.priorSource = alignmentRequest.priorSource;
        relocRequest.frame = input.frame;
        relocRequest.surfaceMap = recoverySurfaceMap_;
        relocRequest.lastAcceptedPose = lastAcceptedPose_;
        relocRequest.lastAcceptedPoseValid = lastAcceptedPoseValid_;
        relocRequest.rejectedPose = result.decision.poseValid
            ? result.decision.pose
            : alignmentResult.value.pose;
        relocRequest.rejectedPoseValid =
            result.decision.poseValid || alignmentResult.value.poseValid;
        relocRequest.triggeredBySustainedLegacyIcpFailure =
            sustainedLegacyIcpFailureReloc;
        relocRequest.legacyIcpFailureCount = legacyIcpFailureCountForSummary;
        relocRequest.legacyIcpRetVal = alignmentResult.value.legacyIcpRetVal;
        relocRequest.legacyIcpCandidateResidual =
            alignmentResult.value.legacyIcpCandidateResidual;
        relocRequest.legacyIcpCandidateOverlap =
            alignmentResult.value.legacyIcpCandidateOverlap;
        relocRequest.legacyIcpCandidateCorrespondenceCount =
            alignmentResult.value.legacyIcpCandidateCorrespondenceCount;
        relocRequest.legacyIcpFixedValidCount =
            alignmentResult.value.legacyIcpFixedValidCount;
        relocRequest.legacyIcpMovingValidCount =
            alignmentResult.value.legacyIcpMovingValidCount;
        auto relocResult = [&]() {
            ScopedPipelineSeconds timer(runtimeSummary_.relocSeconds);
            return relocAdapter_.tryRecover(relocRequest);
        }();
        relocSummary = relocResult.value;
        appendStageStatus(result,
                          TrackingPipelineStage::ReLOC,
                          relocResult.code,
                          firstFailure,
                          false);
        if (relocResult && relocResult.value.accepted) {
            relocAccepted = true;
            result.decision.type = TrackingDecisionType::Accepted;
            result.decision.reason = TrackingRiskReason::None;
            if (relocResult.value.poseValid) {
                result.decision.pose = relocResult.value.pose;
                result.decision.poseValid = true;
                alignmentResult.value.pose = relocResult.value.pose;
                alignmentResult.value.poseValid = true;
                alignmentRequest.priorSource = MotionPriorSource::Reloc;
            }
            if (relocResult.value.residual > 0.0) {
                alignmentResult.value.residual = relocResult.value.residual;
            }
            if (relocResult.value.overlap > 0.0) {
                alignmentResult.value.overlap = relocResult.value.overlap;
            }
            if (relocResult.value.correspondenceCount > 0) {
                alignmentResult.value.correspondenceCount =
                    relocResult.value.correspondenceCount;
            }
            legacyIcpFailureCount_ = 0;
        } else {
            const bool keepAcceptedPoseAfterRelocFailure =
                acceptedBeforeReloc &&
                sustainedLegacyIcpFailureReloc &&
                !options_.dropAcceptedPoseOnRelocFailure;
            if (!keepAcceptedPoseAfterRelocFailure) {
                result.decision.type = TrackingDecisionType::Dropped;
                result.decision.reason = TrackingRiskReason::RelocFailed;
            }
        }
    }

    const bool statePromotionSuppressed =
        shouldSuppressUngroundedFallbackPriorPromotion(finalAttempt) &&
        !relocAccepted;
    if (statePromotionSuppressed) {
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

    const int selectedAttemptBaseKind =
        selectedAttemptKind >= kAttemptKindPriorHypothesisOffset
            ? selectedAttemptKind - kAttemptKindPriorHypothesisOffset
            : selectedAttemptKind;
    const bool currentFrameBridgesMissingFrame =
        contextLastAcceptedPoseValid &&
        contextLastAcceptedFrameId >= 0 &&
        contextLastAcceptedFrameId + 1 < input.frame->frameId();
    const bool selectedAttemptUsesRecoveryPrior =
        initializerResult.value.selectedPriorSource ==
            MotionPriorSource::ParticleFallback ||
        initializerResult.value.selectedPriorSource == MotionPriorSource::Reloc ||
        metrics.priorSource == MotionPriorSource::ParticleFallback ||
        metrics.priorSource == MotionPriorSource::Reloc;
    const bool selectedAttemptIsRecoveryBranch =
        selectedAttemptBaseKind == kAttemptKindParticlePriorRetry ||
        (selectedAttemptBaseKind == kAttemptKindLegacyIcpReferenceRescue &&
         selectedAttemptUsesRecoveryPrior) ||
        (selectedAttemptBaseKind !=
             kAttemptKindProvisionalRecoveryConfirmation &&
         currentFrameBridgesMissingFrame && selectedAttemptUsesRecoveryPrior);
    const bool currentFrameStartsPendingRecovery =
        result.decision.type == TrackingDecisionType::Accepted &&
        !relocAccepted &&
        selectedAttemptWasAccepted &&
        (selectedAttemptIsRecoveryBranch ||
         (options_.confirmLowObservableParticleAfterArbiterBypass &&
          options_.enablePrimaryCoarseArbiter &&
          selectedAttemptFollowsPrimaryCoarseArbiterBypass &&
          primaryAttemptArbiterReferenceLowObservable &&
          selectedAttemptKind == kAttemptKindPrimaryReference &&
          initializerResult.value.coarseAlignmentUsed &&
           initializerResult.value.selectedPriorSource ==
               MotionPriorSource::ParticleFallback)) &&
        contextLastAcceptedPoseValid;
    if (currentFrameStartsPendingRecovery &&
        selectedAttemptKind == kAttemptKindPrimaryReference) {
        ++runtimeSummary_.primaryCoarseArbiterLowObservableParticlePendingCount;
    }
    const bool currentFrameConfirmsPendingRecovery =
        result.decision.type == TrackingDecisionType::Accepted &&
        !relocAccepted &&
        selectedAttemptWasAccepted &&
        selectedAttemptKind == kAttemptKindProvisionalRecoveryConfirmation &&
        pendingRecoveryWasContiguous &&
        pendingRecoveryBranch_.has_value();
    const auto notifyMotionPriorAccepted =
        [&](const SurfaceFrame& frame, const Eigen::Matrix4f& pose) {
        const TrackingStatusCode priorCommitStatus = [&]() {
            ScopedPipelineSeconds timer(runtimeSummary_.motionPriorNotifySeconds);
            return motionPrior_.notifyFrameAccepted(frame, pose);
        }();
        appendStageStatus(result,
                          TrackingPipelineStage::MotionPrior,
                          priorCommitStatus,
                          firstFailure);
    };
    const auto notifyMotionPriorAcceptedRetained =
        [&](const RetainedSurfaceFrame& frame, const Eigen::Matrix4f& pose) {
        const TrackingStatusCode priorCommitStatus = [&]() {
            ScopedPipelineSeconds timer(runtimeSummary_.motionPriorNotifySeconds);
            return motionPrior_.notifyFrameAccepted(frame, pose);
        }();
        appendStageStatus(result,
                          TrackingPipelineStage::MotionPrior,
                          priorCommitStatus,
                          firstFailure);
    };

        if (result.decision.type == TrackingDecisionType::Accepted) {
            const bool hadAcceptedPoseBeforeCommit = lastAcceptedPoseValid_;
            const int acceptedFrameCountBeforeCommit = acceptedFrameCount_;
            StateCommitInput commitInput;
        commitInput.frameId = input.frame->frameId();
        commitInput.decision = result.decision;
        commitInput.metrics = metrics;
        auto commit = [&]() {
            ScopedPipelineSeconds timer(runtimeSummary_.stateCommitSeconds);
            return stateCommit_.commit(commitInput);
        }();
        commitResult = commit.value;
        committed = commit && commit.value.committed;
        appendStageStatus(result, TrackingPipelineStage::StateCommit, commit.code, firstFailure);

        bool promoteReferenceAnchor =
            surfaceMap_ == nullptr && trackingMapService_ == nullptr;
        if (committed &&
            (surfaceMap_ != nullptr || trackingMapService_ != nullptr)) {
            SurfaceMapIntegrationRequest mapRequest;
            mapRequest.frame = input.frame;
            mapRequest.frameToMapPose = result.decision.pose;
            mapRequest.poseValid = result.decision.poseValid;
            mapRequest.integrationMode = currentFrameStartsPendingRecovery
                ? SurfaceMapIntegrationMode::ReferenceOnlyProvisional
                : SurfaceMapIntegrationMode::Full;
            mapRequest.frameValidPointCount = qualityResult.value.validPointCount;
            mapRequest.frameTotalPointCount = qualityResult.value.totalPointCount;
            mapRequest.frameValidRatio = qualityResult.value.validRatio;
            mapRequest.priorSource = alignmentRequest.priorSource;
            mapRequest.referenceSource = alignmentRequest.referenceSource;
            mapRequest.alignmentResidual = alignmentResult.value.residual;
            mapRequest.alignmentOverlap = alignmentResult.value.overlap;
            mapRequest.alignmentCorrespondenceCount = alignmentResult.value.correspondenceCount;
            mapRequest.alignmentIterationCount = alignmentResult.value.iterationCount;
            mapRequest.alignmentConfidence = alignmentResult.value.confidence;
            mapRequest.poseUpdateTranslationMm = alignmentResult.value.poseUpdateTranslationMm;
            mapRequest.poseUpdateRotationRad = alignmentResult.value.poseUpdateRotationRad;
            mapRequest.alignmentLargeUpdateRecovery =
                result.decision.largeUpdateRecoveryUsed;
            mapRequest.alignmentStable = alignmentResult.value.stable;
            mapRequest.selectedFromGuideFrame =
                referenceResult.value.selectedFromGuideFrame;
            const ReferenceResult* guideUpdateReference = &referenceResult.value;
            if (!hasRaycastOrderedReference(*guideUpdateReference) &&
                raycastReferenceForGuideUpdate.has_value()) {
                guideUpdateReference = &raycastReferenceForGuideUpdate.value();
            }
            mapRequest.orderedReferenceFrame =
                guideUpdateReference->orderedReferenceFrame;
            mapRequest.orderedReferencePose =
                guideUpdateReference->orderedReferencePose;
            mapRequest.orderedReferencePoseValid =
                guideUpdateReference->orderedReferencePoseValid;
            mapRequest.orderedReferenceNativeView =
                guideUpdateReference->nativeReferenceView;
            mapRequest.orderedReferenceNativeViewKind =
                guideUpdateReference->nativeReferenceViewKind;
            mapRequest.bootstrapFrame = !hadAcceptedPoseBeforeCommit &&
                                        alignmentResult.value.iterationCount == 0 &&
                                        referenceResult.value.quality.validCount == 0;
            ++runtimeSummary_.mapUpdateCount;
            auto mapUpdate = [&]() {
                ScopedPipelineSeconds timer(runtimeSummary_.mapUpdateSeconds);
                if (trackingMapService_ != nullptr) {
                    TrackingReferenceUpdateRequest updateRequest;
                    updateRequest.mapRequest = mapRequest;
                    updateRequest.poseAccepted =
                        result.decision.type == TrackingDecisionType::Accepted;
                    updateRequest.fusionEligible =
                        mapRequest.integrationMode == SurfaceMapIntegrationMode::Full;
                    updateRequest.needsReferenceNow = true;
                    updateRequest.finalMeshOnly = false;
                    return trackingMapService_->updateAcceptedFrame(
                        updateRequest);
                }
                return surfaceMap_->integrate(mapRequest);
            }();
            appendStageStatus(result, TrackingPipelineStage::MapUpdate, mapUpdate.code, firstFailure);
            promoteReferenceAnchor =
                !currentFrameStartsPendingRecovery &&
                mapUpdate &&
                mapUpdate.value.integrated;
        }

        if (committed && result.decision.poseValid) {
            if (currentFrameConfirmsPendingRecovery) {
                lastAcceptedPose_ = pendingRecoveryBranch_->pose;
                lastAcceptedPoseValid_ = pendingRecoveryBranch_->poseValid;
                lastAcceptedFrameId_ = pendingRecoveryBranch_->frameId;
                lastAcceptedPriorSource_ =
                    pendingRecoveryBranch_->priorSource;
                lastAcceptedReferenceSource_ =
                    pendingRecoveryBranch_->referenceSource;
                lastAcceptedFrame_ = pendingRecoveryBranch_->frame;
                if (options_.reuseRetainedFrameForMotionPriorNotify &&
                    pendingRecoveryBranch_->frame.has_value()) {
                    notifyMotionPriorAcceptedRetained(
                        pendingRecoveryBranch_->frame.value(),
                        pendingRecoveryBranch_->pose);
                } else if (pendingRecoveryBranch_->frame.has_value()) {
                    notifyMotionPriorAccepted(
                        pendingRecoveryBranch_->frame->frame,
                        pendingRecoveryBranch_->pose);
                }
                featureRelocAttemptAnchorFrameId_ = -1;
                featureRelocFailureAnchorFrameId_ = -1;
                featureRelocFailureCount_ = 0;
                pendingRecoveryBranch_.reset();
            }

            ++runtimeSummary_.retainedSnapshotCount;
            auto retainedCurrentFrame = [&]() {
                ScopedPipelineSeconds timer(runtimeSummary_.retainSnapshotSeconds);
                return retainSurfaceFrame(*input.frame);
            }();

            if (currentFrameStartsPendingRecovery) {
                PendingRecoveryBranch pending;
                pending.pose = result.decision.pose;
                pending.poseValid = result.decision.poseValid;
                pending.frameId = input.frame->frameId();
                pending.priorSource = metrics.priorSource;
                pending.referenceSource = metrics.referenceSource;
                pending.frame = std::move(retainedCurrentFrame);
                pendingRecoveryBranch_ = std::move(pending);
                featureRelocAttemptAnchorFrameId_ = -1;
                featureRelocFailureAnchorFrameId_ = -1;
                featureRelocFailureCount_ = 0;
            } else {
                if (pendingRecoveryWasContiguous &&
                    !currentFrameConfirmsPendingRecovery) {
                    pendingRecoveryBranch_.reset();
                }

            lastAcceptedPose_ = result.decision.pose;
            lastAcceptedPoseValid_ = true;
            lastAcceptedFrameId_ = input.frame->frameId();
            lastAcceptedPriorSource_ = metrics.priorSource;
            lastAcceptedReferenceSource_ = metrics.referenceSource;
                lastAcceptedFrame_ = std::move(retainedCurrentFrame);
                lostRecoveryEscalationAnchorFrameId_ = -1;
                lostRecoveryEscalationSuppressedAnchorFrameCount_ = 0;
                lostRecoveryLightweightAnchorFrameId_ = -1;
                lostRecoveryLightweightAnchorAttemptCount_ = 0;
                featureRelocAttemptAnchorFrameId_ = -1;
                featureRelocFailureAnchorFrameId_ = -1;
                featureRelocFailureCount_ = 0;
            if (promoteReferenceAnchor) {
                lastReferenceAnchorPose_ = result.decision.pose;
                lastReferenceAnchorPoseValid_ = true;
                lastReferenceAnchorFrameId_ = input.frame->frameId();
                lastReferenceAnchorFrame_ = lastAcceptedFrame_;
            }

                if (options_.reuseRetainedFrameForMotionPriorNotify &&
                    lastAcceptedFrame_.has_value()) {
                    notifyMotionPriorAcceptedRetained(lastAcceptedFrame_.value(),
                                                      result.decision.pose);
                } else {
                    notifyMotionPriorAccepted(*input.frame, result.decision.pose);
                }
            }
            consecutivePrimaryCoarseArbiterBypassAcceptCount_ =
                finalAttempt.primaryCoarseArbiterBypassed
                    ? consecutivePrimaryCoarseArbiterBypassAcceptCount_ + 1
                    : 0;
            if (committed) {
                ++acceptedFrameCount_;
                if (finalAttempt.primaryCoarseArbiterBypassed) {
                    if (acceptedFrameCountBeforeCommit < 16) {
                        ++runtimeSummary_
                              .primaryCoarseArbiterBypassBefore16AcceptedCount;
                    } else if (acceptedFrameCountBeforeCommit < 32) {
                        ++runtimeSummary_
                              .primaryCoarseArbiterBypassBefore32AcceptedCount;
                    } else {
                        ++runtimeSummary_
                              .primaryCoarseArbiterBypassAfter32AcceptedCount;
                    }
                }
            }
        }

        const TrackingStatusCode schedulerStatus = [&]() {
            ScopedPipelineSeconds timer(runtimeSummary_.schedulerSeconds);
            return committed
                ? optimizationScheduler_.notifyFrameAccepted(commitResult.frameRecord, result.decision, metrics)
                : optimizationScheduler_.notifyTrackingRisk({input.frame->frameId(),
                                                             TrackingRiskReason::LegacyFailure,
                                                             metrics.correspondenceCount,
                                                             metrics.overlap});
        }();
        appendStageStatus(result, TrackingPipelineStage::OptimizationScheduler, schedulerStatus, firstFailure);
    } else {
        if (pendingRecoveryWasContiguous) {
            pendingRecoveryBranch_.reset();
        }
        consecutivePrimaryCoarseArbiterBypassAcceptCount_ = 0;
        TrackingRiskEvent event;
        event.frameId = input.frame->frameId();
        event.reason = result.decision.reason;
        event.correspondenceCount = metrics.correspondenceCount;
        event.overlap = metrics.overlap;
        const TrackingStatusCode schedulerStatus = [&]() {
            ScopedPipelineSeconds timer(runtimeSummary_.schedulerSeconds);
            return optimizationScheduler_.notifyTrackingRisk(event);
        }();
        appendStageStatus(result, TrackingPipelineStage::OptimizationScheduler, schedulerStatus, firstFailure);
    }

    const TrackingStatusCode pipelineStatus = firstFailure;
    const TrackingStatusCode decisionStatus =
        result.decision.type == TrackingDecisionType::Accepted
            ? TrackingStatusCode::Ok
            : TrackingStatusCode::ComputeFailed;

    TrackingFrameSummary summary;
    summary.frameId = input.frame->frameId();
    summary.status = isOk(pipelineStatus) ? decisionStatus : pipelineStatus;
    summary.priorSource = metrics.priorSource;
    summary.referenceSource = metrics.referenceSource;
    summary.residual = metrics.residual;
    summary.overlap = metrics.overlap;
    summary.correspondenceCount = metrics.correspondenceCount;
    summary.poseUpdateTranslationMm = alignmentResult.value.poseUpdateTranslationMm;
    summary.poseUpdateRotationRad = alignmentResult.value.poseUpdateRotationRad;
    summary.alignmentConfidence = alignmentResult.value.confidence;
    summary.alignmentStable = alignmentResult.value.stable;
    summary.alignmentLargeUpdateRecoveryUsed =
        alignmentResult.value.largeUpdateRecoveryUsed;
    summary.legacyProjectiveUsed = alignmentResult.value.legacyProjectiveUsed;
    summary.legacyIcpUsed = alignmentResult.value.legacyIcpUsed;
    summary.legacyParticleReferenceUsed =
        alignmentResult.value.legacyParticleReferenceUsed;
    summary.pclGicpUsed = alignmentResult.value.pclGicpUsed;
    summary.pclGicpRecoveryUsed = alignmentResult.value.pclGicpRecoveryUsed;
    summary.pclGicpDecision =
        static_cast<int>(alignmentResult.value.pclGicpDecision);
    summary.legacyIcpRelocEligible = legacyIcpRelocEligible;
    summary.legacyIcpFailureCount = legacyIcpFailureCountForSummary;
    summary.legacyIcpRelocTriggered = sustainedLegacyIcpFailureReloc;
    summary.relocAttempted = relocAttempted;
    summary.relocAccepted = relocAccepted;
    summary.relocFailureStage = relocSummary.failureStage;
    summary.relocCandidateCount = relocSummary.candidateCount;
    summary.relocSelectedDelta = relocSummary.selectedDelta;
    summary.relocMapMeshVertexCount = relocSummary.mapMeshVertexCount;
    summary.relocMapMeshFaceCount = relocSummary.mapMeshFaceCount;
    summary.relocFrameMeshVertexCount = relocSummary.frameMeshVertexCount;
    summary.relocFrameMeshFaceCount = relocSummary.frameMeshFaceCount;
    summary.relocReferenceValidCount = relocSummary.referenceValidCount;
    summary.relocReferenceOverlap = relocSummary.referenceOverlap;
    summary.relocCoarseResidual = relocSummary.coarseResidual;
    summary.relocCoarseCorrespondenceCount =
        relocSummary.coarseCorrespondenceCount;
    summary.relocCoarsePoseValid = relocSummary.coarsePoseValid;
    summary.relocFineResidual = relocSummary.fineResidual;
    summary.relocFineOverlap = relocSummary.fineOverlap;
    summary.relocFineCorrespondenceCount =
        relocSummary.fineCorrespondenceCount;
    summary.relocFineCandidateValid = relocSummary.fineCandidateValid;
    summary.relocFineRetVal = relocSummary.fineRetVal;
    summary.coarseAttempted = coarseResult.value.attempted;
    summary.coarseUsed = initializerResult.value.coarseAlignmentUsed;
    summary.coarseSource = coarseResult.value.source;
    summary.coarseResidual = coarseResult.value.roughResidual;
    summary.coarseCorrespondenceCount =
        coarseResult.value.correspondenceCount;
    summary.coarseReferenceSource =
        initializerResult.value.coarseReferenceSource != ReferenceSource::None
            ? initializerResult.value.coarseReferenceSource
            : coarseResult.value.referenceSource;
    summary.coarseReferenceFrameId =
        initializerResult.value.coarseReferenceFrameId >= 0
            ? initializerResult.value.coarseReferenceFrameId
            : coarseResult.value.referenceFrameId;
    if (initializerResult.value.coarseAlignmentUsed) {
        summary.coarseInitialToRefinedMm =
            alignmentResult.value.poseUpdateTranslationMm;
        summary.coarseInitialToRefinedRad =
            alignmentResult.value.poseUpdateRotationRad;
    }
    summary.referenceValidCount = referenceResult.value.quality.validCount;
    summary.referenceSourceValidCount =
        referenceResult.value.quality.sourceValidCount;
    summary.referenceOverlap = referenceResult.value.quality.overlap;
    summary.referenceSupportsLargeUpdateRecovery =
        referenceResult.value.supportsLargeUpdateRecovery;
    summary.selectedFromGuideFrame =
        referenceResult.value.selectedFromGuideFrame;
    const ReferenceProvenance& referenceProvenance =
        referenceResult.value.provenance;
    summary.referenceRequestedSource = referenceProvenance.requestedSource;
    summary.referenceSelectionKind = referenceProvenance.selectionKind;
    summary.referenceProvenanceAdoptionDisabled =
        referenceProvenance.adoptionDisabled;
    summary.referenceProvenanceRiskRejected =
        referenceProvenance.riskRejected;
    summary.referenceProvenanceQualityRejected =
        referenceProvenance.qualityRejected;
    summary.referenceProvenanceContributingFrames =
        referenceProvenance.contributingFrameCount;
    summary.referenceProvenanceGroundedFrames =
        referenceProvenance.groundedFrameCount;
    summary.referenceProvenanceProvisionalFrames =
        referenceProvenance.provisionalFrameCount;
    summary.referenceProvenancePointCount = referenceProvenance.pointCount;
    summary.decisionReason = result.decision.reason;
    summary.preRelocDecisionType = preRelocDecision.type;
    summary.preRelocDecisionReason = preRelocDecision.reason;
    summary.frameQualityStatus = qualityResult.value.status;
    summary.frameQualityReason = qualityResult.value.reason;
    summary.frameValidPointCount = qualityResult.value.validPointCount;
    summary.frameTotalPointCount = qualityResult.value.totalPointCount;
    summary.frameValidRatio = qualityResult.value.validRatio;
    summary.lastAcceptedPoseValid = contextLastAcceptedPoseValid;
    summary.lastAcceptedFrameId = contextLastAcceptedFrameId;
    summary.acceptedFrameOrdinalBeforeFrame = acceptedFrameCount_;
    summary.lastAcceptedPriorSource = contextLastAcceptedPriorSource;
    summary.lastAcceptedReferenceSource = contextLastAcceptedReferenceSource;
    summary.statePromotionSuppressed = statePromotionSuppressed;
    summary.finalAttemptKind = finalAttempt.attemptKind;
    summary.primaryCoarseArbiterBypassed =
        finalAttempt.primaryCoarseArbiterBypassed;
    summary.primaryCoarseArbiterComparablePriorSource =
        primaryAttemptArbiterComparablePriorSource;
    summary.primaryCoarseArbiterPriorStepMm =
        primaryAttemptArbiterPriorStepMm;
    summary.primaryCoarseArbiterPriorStepRad =
        primaryAttemptArbiterPriorStepRad;
    summary.primaryCoarseArbiterReferenceCoverage =
        primaryAttemptArbiterReferenceCoverage;
    summary.primaryCoarseArbiterReferenceLowObservable =
        primaryAttemptArbiterReferenceLowObservable;
    summary.nativePrimaryInitializerBypassed =
        finalAttempt.nativePrimaryInitializerBypassed;
    summary.nativePrimaryInitializerRejectedLargeUpdate =
        finalAttempt.nativePrimaryInitializerRejectedLargeUpdate;
    summary.primaryAttemptDecisionType = primaryAttemptDecision.type;
    summary.primaryAttemptDecisionReason = primaryAttemptDecision.reason;
    summary.tsdfRetryAttempted = tsdfRetryAttempted;
    summary.tsdfRetryAccepted = tsdfRetryAccepted;
    summary.tsdfRetryDecisionType = tsdfRetryDecision.type;
    summary.tsdfRetryDecisionReason = tsdfRetryDecision.reason;
    summary.particlePriorRetryAttempted = particlePriorRetryAttempted;
    summary.particlePriorRetryStatus = particlePriorRetryStatus;
    summary.particlePriorRetryLegacyCode = particlePriorRetryLegacyCode;
    summary.particlePriorRetryFailureReason =
        particlePriorRetryFailureReason;
    summary.particlePriorRetryPriorAvailable = particlePriorRetryPriorAvailable;
    summary.particlePriorRetryReferenceAvailable =
        particlePriorRetryReferenceAvailable;
    summary.particlePriorRetryAccepted = particlePriorRetryAccepted;
    summary.particlePriorRetryPriorSource = particlePriorRetryPriorSource;
    summary.particlePriorRetryReferenceSource =
        particlePriorRetryReferenceSource;
    summary.particlePriorRetryDecisionType =
        particlePriorRetryDecision.type;
    summary.particlePriorRetryDecisionReason =
        particlePriorRetryDecision.reason;
    summary.particlePriorRetryResidual = particlePriorRetryResidual;
    summary.particlePriorRetryOverlap = particlePriorRetryOverlap;
    summary.particlePriorRetryCorrespondenceCount =
        particlePriorRetryCorrespondenceCount;
    summary.event = result.decision.type == TrackingDecisionType::Accepted
        ? TrackingMetricsEvent::FrameAccepted
        : TrackingMetricsEvent::FrameRejected;
    const TrackingStatusCode metricsStatus = [&]() {
        ScopedPipelineSeconds timer(runtimeSummary_.metricsSeconds);
        return metricsSink_.publishFrameSummary(summary);
    }();
    appendStageStatus(result, TrackingPipelineStage::Metrics, metricsStatus, firstFailure);

    TrackingPublishRecord publishRecord;
    publishRecord.frameId = input.frame->frameId();
    publishRecord.status = summary.status;
    publishRecord.decision = result.decision;
    publishRecord.committed = committed;
    const TrackingStatusCode publishStatus = [&]() {
        ScopedPipelineSeconds timer(runtimeSummary_.publishSeconds);
        return resultPublisher_.publish(publishRecord);
    }();
    appendStageStatus(result, TrackingPipelineStage::ResultPublisher, publishStatus, firstFailure);

    for (const auto& status : result.stageStatuses) {
        ScopedPipelineSeconds timer(runtimeSummary_.metricsSeconds);
        (void)metricsSink_.publishStageLog(makeStageLog(input.frame->frameId(), status, result.decision.reason));
    }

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
