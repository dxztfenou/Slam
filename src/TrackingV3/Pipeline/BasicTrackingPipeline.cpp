#include "TrackingV3/Pipeline/BasicTrackingPipeline.h"

namespace aidite::slam::tracking_v3 {
namespace {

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

bool shouldTryReloc(const TrackingDecision& decision)
{
    return decision.type == TrackingDecisionType::NeedsReloc ||
           decision.type == TrackingDecisionType::RejectedRecoverable;
}

TrackingMetricsModule moduleForStage(TrackingPipelineStage stage)
{
    switch (stage) {
    case TrackingPipelineStage::Preprocess:
    case TrackingPipelineStage::FrameQuality:
        return TrackingMetricsModule::FrameIngress;
    case TrackingPipelineStage::Reference:
        return TrackingMetricsModule::ReferenceProvider;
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
                                             BasicTrackingPipelineOptions options)
    : preprocess_(preprocess)
    , qualityEvaluator_(qualityEvaluator)
    , referenceProvider_(referenceProvider)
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
    , options_(options)
{
}

TrackingResult<TrackingPipelineResult> BasicTrackingPipeline::process(const TrackingPipelineInput& input)
{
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

    PreprocessInput preprocessInput;
    preprocessInput.frame = input.frame;
    preprocessInput.context = input.context;
    preprocessInput.requestFrameQuality = true;
    auto preprocessResult = preprocess_.run(preprocessInput);
    appendStageStatus(result, TrackingPipelineStage::Preprocess, preprocessResult.code, firstFailure);

    FrameQualityRequest qualityRequest = preprocessResult.value.qualityRequest;
    qualityRequest.frameId = input.frame->frameId();
    if (qualityRequest.frame == nullptr) {
        qualityRequest.frame = input.frame;
    }
    auto qualityResult = qualityEvaluator_.evaluate(qualityRequest);
    appendStageStatus(result, TrackingPipelineStage::FrameQuality, qualityResult.code, firstFailure);

    MotionPriorRequest priorRequest;
    priorRequest.frameId = input.frame->frameId();
    priorRequest.frame = input.frame;
    priorRequest.enableLkCandidate = true;
    priorRequest.allowParticleFallback = true;
    auto priorResult = motionPrior_.estimate(priorRequest);
    appendStageStatus(result, TrackingPipelineStage::MotionPrior, priorResult.code, firstFailure);

    ReferenceRequest referenceRequest;
    referenceRequest.frameId = input.frame->frameId();
    referenceRequest.frame = input.frame;
    referenceRequest.source = ReferenceSource::ProjectiveMapAssociation;
    referenceRequest.lastAcceptedPose = lastAcceptedPose_;
    referenceRequest.lastAcceptedPoseValid = lastAcceptedPoseValid_;
    referenceRequest.lastAcceptedFrameId = lastAcceptedFrameId_;
    referenceRequest.lastAcceptedFrame =
        lastAcceptedFrame_.has_value() ? &lastAcceptedFrame_.value() : nullptr;
    referenceRequest.guideFrameAvailable = lastAcceptedPoseValid_;
    if (const auto* predicted = bestUsablePriorCandidate(priorResult.value)) {
        referenceRequest.predictedPose = predicted->pose;
        referenceRequest.predictedPoseValid = predicted->poseValid;
        referenceRequest.predictedPoseSource = predicted->source;
        referenceRequest.predictedPoseConfidence = predicted->confidence;
    }
    auto buildReferenceForSource =
        [&](ReferenceSource source,
            bool blocking) -> TrackingResult<ReferenceResult> {
        ReferenceRequest requestForSource = referenceRequest;
        requestForSource.source = source;
        auto builtReference = referenceProvider_.buildReference(requestForSource);
        appendStageStatus(result,
                          TrackingPipelineStage::Reference,
                          builtReference.code,
                          firstFailure,
                          blocking);
        return builtReference;
    };

    struct PoseAttempt {
        TrackingResult<ReferenceResult> referenceResult{};
        TrackingResult<PoseInitializerResult> initializerResult{};
        AlignmentRequest alignmentRequest{};
        TrackingResult<AlignmentResult> alignmentResult{};
        TrackingResult<TrackingDecision> validationResult{};
        bool validationReachedRecoverableDecision = false;
    };

    auto runPoseAttempt =
        [&](TrackingResult<ReferenceResult> reference,
            bool blocking) -> PoseAttempt {
        PoseAttempt attempt;
        attempt.referenceResult = std::move(reference);

        PoseInitializerInput initializerInput;
        initializerInput.frameId = input.frame->frameId();
        initializerInput.reference = attempt.referenceResult.value;
        initializerInput.priorCandidates = priorResult.value;
        initializerInput.frameQuality = qualityResult.value;
        attempt.initializerResult = poseInitializer_.select(initializerInput);
        appendStageStatus(result,
                          TrackingPipelineStage::PoseInitializer,
                          attempt.initializerResult.code,
                          firstFailure,
                          blocking);

        attempt.alignmentRequest.frameId = input.frame->frameId();
        attempt.alignmentRequest.frame = input.frame;
        attempt.alignmentRequest.reference = attempt.referenceResult.value;
        attempt.alignmentRequest.initialPose = attempt.initializerResult.value.pose;
        attempt.alignmentRequest.initialPoseValid =
            attempt.initializerResult.value.poseValid;
        attempt.alignmentRequest.lastAcceptedPose = lastAcceptedPose_;
        attempt.alignmentRequest.lastAcceptedPoseValid = lastAcceptedPoseValid_;
        attempt.alignmentRequest.lastAcceptedFrame =
            lastAcceptedFrame_.has_value() ? &lastAcceptedFrame_.value() : nullptr;
        attempt.alignmentRequest.priorSource =
            attempt.initializerResult.value.selectedPriorSource != MotionPriorSource::None
                ? attempt.initializerResult.value.selectedPriorSource
                : firstPriorSource(priorResult.value);
        attempt.alignmentRequest.referenceSource =
            attempt.initializerResult.value.referenceSource != ReferenceSource::None
                ? attempt.initializerResult.value.referenceSource
                : attempt.referenceResult.value.source;
        attempt.alignmentRequest.initialConfidence =
            attempt.initializerResult.value.confidence;
        attempt.alignmentRequest.initialResidual =
            attempt.initializerResult.value.residual;
        attempt.alignmentRequest.initialOverlap =
            attempt.initializerResult.value.overlap;
        attempt.alignmentRequest.initialCorrespondenceCount =
            attempt.initializerResult.value.correspondenceCount;
        attempt.alignmentResult = fineAligner_.align(attempt.alignmentRequest);
        appendStageStatus(result,
                          TrackingPipelineStage::FineAlign,
                          attempt.alignmentResult.code,
                          firstFailure,
                          blocking);

        ValidationInput validationInput;
        validationInput.frameId = input.frame->frameId();
        validationInput.alignment = attempt.alignmentResult.value;
        validationInput.reference = attempt.referenceResult.value;
        validationInput.referenceQuality = attempt.referenceResult.value.quality;
        validationInput.priorCandidates = priorResult.value;
        validationInput.frameQuality = qualityResult.value;
        validationInput.lastAcceptedPose = lastAcceptedPose_;
        validationInput.lastAcceptedPoseValid = lastAcceptedPoseValid_;
        validationInput.lastAcceptedFrameId = lastAcceptedFrameId_;
        attempt.validationResult = poseValidator_.decide(validationInput);
        attempt.validationReachedRecoverableDecision =
            attempt.validationResult.value.type == TrackingDecisionType::RejectedRecoverable ||
            attempt.validationResult.value.type == TrackingDecisionType::NeedsReloc;
        appendStageStatus(result,
                          TrackingPipelineStage::PoseValidate,
                          attempt.validationResult.code,
                          firstFailure,
                          blocking && !attempt.validationReachedRecoverableDecision);
        return attempt;
    };

    auto initialReferenceResult =
        buildReferenceForSource(ReferenceSource::ProjectiveMapAssociation, true);
    PoseAttempt finalAttempt = runPoseAttempt(std::move(initialReferenceResult), true);

    const bool tsdfRetryAllowed =
        options_.retryRecoverableWithTsdfRaycastReference &&
        finalAttempt.validationReachedRecoverableDecision &&
        finalAttempt.referenceResult.value.source != ReferenceSource::TsdfRaycast;
    if (tsdfRetryAllowed) {
        auto tsdfReference = buildReferenceForSource(ReferenceSource::TsdfRaycast, false);
        if (tsdfReference) {
            PoseAttempt retryAttempt = runPoseAttempt(std::move(tsdfReference), false);
            if (retryAttempt.validationResult.value.type == TrackingDecisionType::Accepted) {
                finalAttempt = std::move(retryAttempt);
            }
        }
    }

    auto referenceResult = std::move(finalAttempt.referenceResult);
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

    if (shouldTryReloc(result.decision)) {
        ReLOCRequest relocRequest;
        relocRequest.frameId = input.frame->frameId();
        relocRequest.triggerReason = result.decision.reason;
        relocRequest.candidateLimit = 1;
        relocRequest.referenceSource = alignmentRequest.referenceSource;
        relocRequest.priorSource = alignmentRequest.priorSource;
        auto relocResult = relocAdapter_.tryRecover(relocRequest);
        appendStageStatus(result,
                          TrackingPipelineStage::ReLOC,
                          relocResult.code,
                          firstFailure,
                          false);
        if (relocResult && relocResult.value.accepted) {
            result.decision.type = TrackingDecisionType::Accepted;
            result.decision.reason = TrackingRiskReason::None;
        } else {
            result.decision.type = TrackingDecisionType::Dropped;
            result.decision.reason = TrackingRiskReason::RelocFailed;
        }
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

    if (result.decision.type == TrackingDecisionType::Accepted) {
        StateCommitInput commitInput;
        commitInput.frameId = input.frame->frameId();
        commitInput.decision = result.decision;
        commitInput.metrics = metrics;
        auto commit = stateCommit_.commit(commitInput);
        commitResult = commit.value;
        committed = commit && commit.value.committed;
        appendStageStatus(result, TrackingPipelineStage::StateCommit, commit.code, firstFailure);

        if (committed && result.decision.poseValid) {
            lastAcceptedPose_ = result.decision.pose;
            lastAcceptedPoseValid_ = true;
            lastAcceptedFrameId_ = input.frame->frameId();
            lastAcceptedPriorSource_ = metrics.priorSource;
            lastAcceptedReferenceSource_ = metrics.referenceSource;
            lastAcceptedFrame_ = *input.frame;

            const TrackingStatusCode priorCommitStatus =
                motionPrior_.notifyFrameAccepted(*input.frame, result.decision.pose);
            appendStageStatus(result,
                              TrackingPipelineStage::MotionPrior,
                              priorCommitStatus,
                              firstFailure);
        }

        if (committed && surfaceMap_ != nullptr) {
            SurfaceMapIntegrationRequest mapRequest;
            mapRequest.frame = input.frame;
            mapRequest.frameToMapPose = result.decision.pose;
            mapRequest.poseValid = result.decision.poseValid;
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
            mapRequest.orderedReferenceFrame =
                referenceResult.value.orderedReferenceFrame;
            mapRequest.orderedReferencePose =
                referenceResult.value.orderedReferencePose;
            mapRequest.orderedReferencePoseValid =
                referenceResult.value.orderedReferencePoseValid;
            mapRequest.bootstrapFrame = !lastAcceptedPoseValid_ &&
                                        alignmentResult.value.iterationCount == 0 &&
                                        referenceResult.value.quality.validCount == 0;
            auto mapUpdate = surfaceMap_->integrate(mapRequest);
            appendStageStatus(result, TrackingPipelineStage::MapUpdate, mapUpdate.code, firstFailure);
        }

        const TrackingStatusCode schedulerStatus =
            committed ? optimizationScheduler_.notifyFrameAccepted(commitResult.frameRecord, result.decision, metrics)
                      : optimizationScheduler_.notifyTrackingRisk({input.frame->frameId(),
                                                                   TrackingRiskReason::LegacyFailure,
                                                                   metrics.correspondenceCount,
                                                                   metrics.overlap});
        appendStageStatus(result, TrackingPipelineStage::OptimizationScheduler, schedulerStatus, firstFailure);
    } else {
        TrackingRiskEvent event;
        event.frameId = input.frame->frameId();
        event.reason = result.decision.reason;
        event.correspondenceCount = metrics.correspondenceCount;
        event.overlap = metrics.overlap;
        const TrackingStatusCode schedulerStatus = optimizationScheduler_.notifyTrackingRisk(event);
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
    summary.referenceValidCount = referenceResult.value.quality.validCount;
    summary.referenceOverlap = referenceResult.value.quality.overlap;
    summary.referenceSupportsLargeUpdateRecovery =
        referenceResult.value.supportsLargeUpdateRecovery;
    summary.selectedFromGuideFrame =
        referenceResult.value.selectedFromGuideFrame;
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
    summary.lastAcceptedPriorSource = contextLastAcceptedPriorSource;
    summary.lastAcceptedReferenceSource = contextLastAcceptedReferenceSource;
    summary.event = result.decision.type == TrackingDecisionType::Accepted
        ? TrackingMetricsEvent::FrameAccepted
        : TrackingMetricsEvent::FrameRejected;
    const TrackingStatusCode metricsStatus = metricsSink_.publishFrameSummary(summary);
    appendStageStatus(result, TrackingPipelineStage::Metrics, metricsStatus, firstFailure);

    TrackingPublishRecord publishRecord;
    publishRecord.frameId = input.frame->frameId();
    publishRecord.status = summary.status;
    publishRecord.decision = result.decision;
    publishRecord.committed = committed;
    const TrackingStatusCode publishStatus = resultPublisher_.publish(publishRecord);
    appendStageStatus(result, TrackingPipelineStage::ResultPublisher, publishStatus, firstFailure);

    for (const auto& status : result.stageStatuses) {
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
