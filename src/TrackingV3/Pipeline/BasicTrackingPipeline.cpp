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
                       TrackingStatusCode& firstFailure)
{
    result.stageStatuses.push_back({stage, status});
    if (isOk(firstFailure) && isFailure(status)) {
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
                                             SurfaceMap* surfaceMap)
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
    auto referenceResult = referenceProvider_.buildReference(referenceRequest);
    appendStageStatus(result, TrackingPipelineStage::Reference, referenceResult.code, firstFailure);

    PoseInitializerInput initializerInput;
    initializerInput.frameId = input.frame->frameId();
    initializerInput.reference = referenceResult.value;
    initializerInput.priorCandidates = priorResult.value;
    initializerInput.frameQuality = qualityResult.value;
    auto initializerResult = poseInitializer_.select(initializerInput);
    appendStageStatus(result, TrackingPipelineStage::PoseInitializer, initializerResult.code, firstFailure);

    AlignmentRequest alignmentRequest;
    alignmentRequest.frameId = input.frame->frameId();
    alignmentRequest.frame = input.frame;
    alignmentRequest.reference = referenceResult.value;
    alignmentRequest.initialPose = initializerResult.value.pose;
    alignmentRequest.initialPoseValid = initializerResult.value.poseValid;
    alignmentRequest.priorSource = initializerResult.value.selectedPriorSource != MotionPriorSource::None
        ? initializerResult.value.selectedPriorSource
        : firstPriorSource(priorResult.value);
    alignmentRequest.referenceSource = initializerResult.value.referenceSource != ReferenceSource::None
        ? initializerResult.value.referenceSource
        : referenceResult.value.source;
    alignmentRequest.initialConfidence = initializerResult.value.confidence;
    alignmentRequest.initialResidual = initializerResult.value.residual;
    alignmentRequest.initialOverlap = initializerResult.value.overlap;
    alignmentRequest.initialCorrespondenceCount = initializerResult.value.correspondenceCount;
    auto alignmentResult = fineAligner_.align(alignmentRequest);
    appendStageStatus(result, TrackingPipelineStage::FineAlign, alignmentResult.code, firstFailure);

    ValidationInput validationInput;
    validationInput.frameId = input.frame->frameId();
    validationInput.alignment = alignmentResult.value;
    validationInput.referenceQuality = referenceResult.value.quality;
    validationInput.priorCandidates = priorResult.value;
    validationInput.frameQuality = qualityResult.value;
    auto validationResult = poseValidator_.decide(validationInput);
    appendStageStatus(result, TrackingPipelineStage::PoseValidate, validationResult.code, firstFailure);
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
        appendStageStatus(result, TrackingPipelineStage::ReLOC, relocResult.code, firstFailure);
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
            lastAcceptedFrame_ = *input.frame;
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
            mapRequest.alignmentStable = alignmentResult.value.stable;
            mapRequest.bootstrapFrame = alignmentResult.value.iterationCount == 0 &&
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

    TrackingStatusCode preliminaryStatus = firstFailure;
    if (isOk(preliminaryStatus) && result.decision.type != TrackingDecisionType::Accepted) {
        preliminaryStatus = TrackingStatusCode::ComputeFailed;
    }

    TrackingFrameSummary summary;
    summary.frameId = input.frame->frameId();
    summary.status = preliminaryStatus;
    summary.priorSource = metrics.priorSource;
    summary.referenceSource = metrics.referenceSource;
    summary.residual = metrics.residual;
    summary.overlap = metrics.overlap;
    summary.correspondenceCount = metrics.correspondenceCount;
    summary.decisionReason = result.decision.reason;
    summary.event = result.decision.type == TrackingDecisionType::Accepted
        ? TrackingMetricsEvent::FrameAccepted
        : TrackingMetricsEvent::FrameRejected;
    const TrackingStatusCode metricsStatus = metricsSink_.publishFrameSummary(summary);
    appendStageStatus(result, TrackingPipelineStage::Metrics, metricsStatus, firstFailure);

    TrackingPublishRecord publishRecord;
    publishRecord.frameId = input.frame->frameId();
    publishRecord.status = isOk(firstFailure) ? preliminaryStatus : firstFailure;
    publishRecord.decision = result.decision;
    publishRecord.committed = committed;
    const TrackingStatusCode publishStatus = resultPublisher_.publish(publishRecord);
    appendStageStatus(result, TrackingPipelineStage::ResultPublisher, publishStatus, firstFailure);

    for (const auto& status : result.stageStatuses) {
        (void)metricsSink_.publishStageLog(makeStageLog(input.frame->frameId(), status, result.decision.reason));
    }

    result.status = firstFailure;
    if (isOk(result.status) && result.decision.type != TrackingDecisionType::Accepted) {
        result.status = TrackingStatusCode::ComputeFailed;
    }
    result.completed = isOk(result.status) && committed;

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
