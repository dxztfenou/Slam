#include "TrackingV3/Pipeline/BasicTrackingPipeline.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <limits>
#include <memory>
#include <vector>

namespace aidite::slam::tracking_v3 {
namespace {

constexpr int kAttemptKindPrimaryProjective = 0;
constexpr int kAttemptKindTsdfRetry = 1;
constexpr int kAttemptKindParticlePriorRetry = 2;
constexpr double kFitDominanceRatio = 1.15;
constexpr double kScoreEpsilon = 1.0e-12;

struct RetainedSurfaceTensorCopy {
    SurfaceAttributeKey key = SurfaceAttributeKey::Positions;
    SurfaceScalarType scalarType = SurfaceScalarType::Unknown;
    SurfaceTensorShape shape{};
    std::vector<unsigned char> bytes;
};

struct RetainedSurfaceFrameStorage {
    std::vector<RetainedSurfaceTensorCopy> tensors;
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

bool shouldTryReloc(const TrackingDecision& decision)
{
    return decision.type == TrackingDecisionType::NeedsReloc ||
           decision.type == TrackingDecisionType::RejectedRecoverable;
}

std::optional<SurfaceTensorShape> copyTensorShape(const SurfaceTensor& tensor)
{
    const int rank = tensor.rank();
    if (rank == 3) {
        const auto height = tensor.dim(0);
        const auto width = tensor.dim(1);
        const auto channels = tensor.dim(2);
        if (height <= 0 || width <= 0 || channels <= 0 ||
            height > std::numeric_limits<int>::max() ||
            width > std::numeric_limits<int>::max() ||
            channels > std::numeric_limits<int>::max()) {
            return std::nullopt;
        }
        return SurfaceTensorShape::image(static_cast<int>(height),
                                         static_cast<int>(width),
                                         static_cast<int>(channels));
    }
    if (rank == 2) {
        const auto count = tensor.dim(0);
        const auto channels = tensor.dim(1);
        if (count <= 0 || channels <= 0 ||
            count > std::numeric_limits<int>::max() ||
            channels > std::numeric_limits<int>::max()) {
            return std::nullopt;
        }
        return SurfaceTensorShape::packed(static_cast<int>(count),
                                          static_cast<int>(channels));
    }
    return std::nullopt;
}

bool copyTensor(SurfaceAttributeKey key,
                const SurfaceFrame& source,
                RetainedSurfaceFrameStorage& storage)
{
    auto tensorResult = source.storage().tensor(key);
    if (!tensorResult) {
        return true;
    }

    const SurfaceTensor* tensor = tensorResult.value;
    if (tensor == nullptr || !tensor->valid() || tensor->data() == nullptr ||
        isDeviceResidency(tensor->residency())) {
        return false;
    }

    const auto shape = copyTensorShape(*tensor);
    if (!shape.has_value()) {
        return false;
    }

    RetainedSurfaceTensorCopy copy;
    copy.key = tensor->key();
    copy.scalarType = tensor->scalarType();
    copy.shape = shape.value();
    copy.bytes.resize(tensor->byteSize());
    if (!copy.bytes.empty()) {
        std::memcpy(copy.bytes.data(), tensor->data(), copy.bytes.size());
    }
    storage.tensors.push_back(std::move(copy));
    return true;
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

const BasicTrackingPipelineOptions& BasicTrackingPipeline::options() const noexcept
{
    return options_;
}

std::optional<BasicTrackingPipeline::RetainedSurfaceFrame>
BasicTrackingPipeline::retainSurfaceFrame(const SurfaceFrame& source)
{
    auto storage = std::make_shared<RetainedSurfaceFrameStorage>();
    storage->tensors.reserve(7U);
    constexpr std::array<SurfaceAttributeKey, 7> keys = {
        SurfaceAttributeKey::Positions,
        SurfaceAttributeKey::Normals,
        SurfaceAttributeKey::Colors,
        SurfaceAttributeKey::Confidence,
        SurfaceAttributeKey::Labels,
        SurfaceAttributeKey::Validity,
        SurfaceAttributeKey::Uv,
    };

    for (const SurfaceAttributeKey key : keys) {
        if (!copyTensor(key, source, *storage)) {
            return std::nullopt;
        }
    }

    SurfaceFrameDescriptor descriptor;
    descriptor.frameId = source.frameId();
    descriptor.timestampNs = source.timestampNs();
    descriptor.extent = source.extent();
    descriptor.camera = source.camera();
    descriptor.residency = FrameResidency::HostOnly;
    descriptor.source = source.source();
    descriptor.source.ownerToken = storage.get();
    for (const auto& tensor : storage->tensors) {
        if (tensor.key == SurfaceAttributeKey::Positions && !tensor.bytes.empty()) {
            descriptor.source.sourceFrame = tensor.bytes.data();
            descriptor.source.legacyFrame = tensor.bytes.data();
            break;
        }
    }

    SurfaceFrame retainedFrame(descriptor);
    for (const auto& tensor : storage->tensors) {
        const TrackingStatusCode status = retainedFrame.storage().setTensor(
            SurfaceTensor::external(tensor.key,
                                    tensor.scalarType,
                                    tensor.shape,
                                    tensor.bytes.data(),
                                    FrameResidency::HostOnly));
        if (status != TrackingStatusCode::Ok) {
            return std::nullopt;
        }
    }

    RetainedSurfaceFrame retained;
    retained.frame = std::move(retainedFrame);
    retained.storage = std::move(storage);
    return retained;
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

    auto makeReferenceRequest =
        [&](const MotionPriorCandidateSet& priorCandidates) -> ReferenceRequest {
        ReferenceRequest request;
        request.frameId = input.frame->frameId();
        request.frame = input.frame;
        request.source = ReferenceSource::ProjectiveMapAssociation;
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
            : (lastAcceptedFrame_.has_value() ? &lastAcceptedFrame_->frame
                                              : nullptr);
        request.guideFrameAvailable = request.lastAcceptedPoseValid;
        request.allowReferenceRescue = false;
        if (const auto* predicted = bestUsablePriorCandidate(priorCandidates)) {
            request.predictedPose = predicted->pose;
            request.predictedPoseValid = predicted->poseValid;
            request.predictedPoseSource = predicted->source;
            request.predictedPoseConfidence = predicted->confidence;
        }
        return request;
    };

    auto buildReferenceForSource =
        [&](ReferenceSource source,
            const MotionPriorCandidateSet& priorCandidates,
            bool blocking) -> TrackingResult<ReferenceResult> {
        ReferenceRequest requestForSource = makeReferenceRequest(priorCandidates);
        requestForSource.source = source;
        requestForSource.allowReferenceRescue =
            source != ReferenceSource::ProjectiveMapAssociation;
        auto builtReference = referenceProvider_.buildReference(requestForSource);
        appendStageStatus(result,
                          TrackingPipelineStage::Reference,
                          builtReference.code,
                          firstFailure,
                          blocking);
        return builtReference;
    };

    struct PoseAttempt {
        int attemptKind = kAttemptKindPrimaryProjective;
        TrackingResult<ReferenceResult> referenceResult{};
        TrackingResult<PoseInitializerResult> initializerResult{};
        AlignmentRequest alignmentRequest{};
        TrackingResult<AlignmentResult> alignmentResult{};
        TrackingResult<TrackingDecision> validationResult{};
        bool validationReachedRecoverableDecision = false;
    };

    const auto attemptAccepted = [](const PoseAttempt& attempt) noexcept {
        return attempt.validationResult.value.type == TrackingDecisionType::Accepted &&
               attempt.validationResult.value.poseValid;
    };

    const auto attemptUsesGroundedReference = [](const PoseAttempt& attempt) noexcept {
        const ReferenceResult& reference = attempt.referenceResult.value;
        return reference.supportsLargeUpdateRecovery ||
               reference.source == ReferenceSource::TsdfRaycast ||
               reference.selectedFromGuideFrame;
    };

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
        const double candidateContinuity = continuityScore(candidate);
        const double currentContinuity = continuityScore(current);
        if (candidateContinuity + kScoreEpsilon < currentContinuity) {
            return true;
        }
        if (currentContinuity + kScoreEpsilon < candidateContinuity) {
            return false;
        }
        return candidateFit + kScoreEpsilon < currentFit;
    };

    auto runPoseAttempt =
        [&](TrackingResult<ReferenceResult> reference,
            const MotionPriorCandidateSet& priorCandidates,
            int attemptKind,
            bool blocking) -> PoseAttempt {
        PoseAttempt attempt;
        attempt.attemptKind = attemptKind;
        attempt.referenceResult = std::move(reference);

        PoseInitializerInput initializerInput;
        initializerInput.frameId = input.frame->frameId();
        initializerInput.reference = attempt.referenceResult.value;
        initializerInput.priorCandidates = priorCandidates;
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
        attempt.alignmentRequest.lastAcceptedFrameId = lastAcceptedFrameId_;
        attempt.alignmentRequest.lastAcceptedFrame =
            lastAcceptedFrame_.has_value() ? &lastAcceptedFrame_->frame : nullptr;
        attempt.alignmentRequest.priorSource =
            attempt.initializerResult.value.selectedPriorSource != MotionPriorSource::None
                ? attempt.initializerResult.value.selectedPriorSource
                : firstPriorSource(priorCandidates);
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
        validationInput.priorCandidates = priorCandidates;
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
        buildReferenceForSource(ReferenceSource::ProjectiveMapAssociation,
                                priorResult.value,
                                true);
    PoseAttempt finalAttempt =
        runPoseAttempt(std::move(initialReferenceResult),
                       priorResult.value,
                       kAttemptKindPrimaryProjective,
                       true);
    const TrackingDecision primaryAttemptDecision =
        finalAttempt.validationResult.value;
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

    auto runParticlePriorAttempt = [&]() -> std::optional<PoseAttempt> {
        particlePriorRetryAttempted = true;
        MotionPriorRequest particlePriorRequest;
        particlePriorRequest.frameId = input.frame->frameId();
        particlePriorRequest.frame = input.frame;
        particlePriorRequest.enableLkCandidate = false;
        particlePriorRequest.allowParticleFallback = true;
        particlePriorRequest.forceParticleFallback = true;
        auto particlePriorResult = motionPrior_.estimate(particlePriorRequest);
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
        auto particleReference =
            buildReferenceForSource(ReferenceSource::ProjectiveMapAssociation,
                                    particlePriorResult.value,
                                    false);
        if (!particleReference) {
            return std::nullopt;
        }
        particlePriorRetryReferenceAvailable = true;
        particlePriorRetryReferenceSource = particleReference.value.source;
        return runPoseAttempt(std::move(particleReference),
                              particlePriorResult.value,
                              kAttemptKindParticlePriorRetry,
                              false);
    };

    auto maybeRunParticlePriorRetry = [&]() {
        const bool particleRetryAllowed =
            options_.retryRecoverableWithParticlePrior &&
            currentNeedsAlternativeHypothesis();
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

    auto maybeRunTsdfReferenceRetry = [&]() {
        const bool tsdfRetryAllowed =
            options_.retryRecoverableWithTsdfRaycastReference &&
            currentNeedsAlternativeHypothesis() &&
            finalAttempt.referenceResult.value.source != ReferenceSource::TsdfRaycast;
        if (!tsdfRetryAllowed) {
            return;
        }
        tsdfRetryAttempted = true;
        auto tsdfReference =
            buildReferenceForSource(ReferenceSource::TsdfRaycast,
                                    priorResult.value,
                                    false);
        if (tsdfReference) {
            PoseAttempt retryAttempt =
                runPoseAttempt(std::move(tsdfReference),
                               priorResult.value,
                               kAttemptKindTsdfRetry,
                               false);
            tsdfRetryDecision = retryAttempt.validationResult.value;
            if (retryAttempt.validationResult.value.type == TrackingDecisionType::Accepted &&
                candidateBeatsCurrent(retryAttempt, finalAttempt)) {
                tsdfRetryAccepted = true;
                finalAttempt = std::move(retryAttempt);
            }
        }
    };

    if (options_.retryParticlePriorBeforeReferenceRescue) {
        maybeRunParticlePriorRetry();
        maybeRunTsdfReferenceRetry();
    } else {
        maybeRunTsdfReferenceRetry();
        maybeRunParticlePriorRetry();
    }

    auto referenceResult = std::move(finalAttempt.referenceResult);
    const bool finalAttemptUsesGroundedReference =
        attemptUsesGroundedReference(finalAttempt);
    const bool acceptedAfterDroppedFrame =
        contextLastAcceptedFrameId >= 0 &&
        input.frame->frameId() > contextLastAcceptedFrameId + 1;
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
        relocRequest.frame = input.frame;
        relocRequest.lastAcceptedPose = lastAcceptedPose_;
        relocRequest.lastAcceptedPoseValid = lastAcceptedPoseValid_;
        relocRequest.rejectedPose = result.decision.poseValid
            ? result.decision.pose
            : alignmentResult.value.pose;
        relocRequest.rejectedPoseValid =
            result.decision.poseValid || alignmentResult.value.poseValid;
        auto relocResult = relocAdapter_.tryRecover(relocRequest);
        appendStageStatus(result,
                          TrackingPipelineStage::ReLOC,
                          relocResult.code,
                          firstFailure,
                          false);
        if (relocResult && relocResult.value.accepted) {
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

    bool suppressStatePromotion = false;
    if (result.decision.type == TrackingDecisionType::Accepted) {
        const bool recoveryChainAccepted =
            options_.quarantineAcceptedAfterDroppedUngroundedReference &&
            surfaceMap_ != nullptr &&
            (acceptedAfterDroppedFrame || lastAcceptedWasQuarantined_) &&
            result.decision.poseValid;
        const bool referenceOnlyMapUpdate =
            recoveryChainAccepted && !finalAttemptUsesGroundedReference;
        suppressStatePromotion = referenceOnlyMapUpdate;
        const bool hadAcceptedPoseBeforeCommit = lastAcceptedPoseValid_;
        StateCommitInput commitInput;
        commitInput.frameId = input.frame->frameId();
        commitInput.decision = result.decision;
        commitInput.metrics = metrics;
        auto commit = stateCommit_.commit(commitInput);
        commitResult = commit.value;
        committed = commit && commit.value.committed;
        appendStageStatus(result, TrackingPipelineStage::StateCommit, commit.code, firstFailure);

        bool promoteReferenceAnchor = surfaceMap_ == nullptr;
        if (committed && surfaceMap_ != nullptr) {
            SurfaceMapIntegrationRequest mapRequest;
            mapRequest.frame = input.frame;
            mapRequest.frameToMapPose = result.decision.pose;
            mapRequest.poseValid = result.decision.poseValid;
            mapRequest.integrationMode =
                referenceOnlyMapUpdate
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
            mapRequest.orderedReferenceFrame =
                referenceResult.value.orderedReferenceFrame;
            mapRequest.orderedReferencePose =
                referenceResult.value.orderedReferencePose;
            mapRequest.orderedReferencePoseValid =
                referenceResult.value.orderedReferencePoseValid;
            mapRequest.bootstrapFrame = !hadAcceptedPoseBeforeCommit &&
                                        alignmentResult.value.iterationCount == 0 &&
                                        referenceResult.value.quality.validCount == 0;
            auto mapUpdate = surfaceMap_->integrate(mapRequest);
            appendStageStatus(result, TrackingPipelineStage::MapUpdate, mapUpdate.code, firstFailure);
            promoteReferenceAnchor = mapUpdate && mapUpdate.value.integrated;
            suppressStatePromotion = recoveryChainAccepted && !promoteReferenceAnchor;
        }

        if (committed && result.decision.poseValid) {
            lastAcceptedPose_ = result.decision.pose;
            lastAcceptedPoseValid_ = true;
            lastAcceptedFrameId_ = input.frame->frameId();
            lastAcceptedPriorSource_ = metrics.priorSource;
            lastAcceptedReferenceSource_ = metrics.referenceSource;
            lastAcceptedFrame_ = retainSurfaceFrame(*input.frame);
            lastAcceptedWasQuarantined_ = suppressStatePromotion;

            if (!suppressStatePromotion && promoteReferenceAnchor) {
                lastReferenceAnchorPose_ = result.decision.pose;
                lastReferenceAnchorPoseValid_ = true;
                lastReferenceAnchorFrameId_ = input.frame->frameId();
                lastReferenceAnchorFrame_ = lastAcceptedFrame_;
            }

            const TrackingStatusCode priorCommitStatus =
                motionPrior_.notifyFrameAccepted(*input.frame, result.decision.pose);
            appendStageStatus(result,
                              TrackingPipelineStage::MotionPrior,
                              priorCommitStatus,
                              firstFailure);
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
    summary.statePromotionSuppressed =
        options_.quarantineAcceptedAfterDroppedUngroundedReference &&
        suppressStatePromotion;
    summary.finalAttemptKind = finalAttempt.attemptKind;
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
