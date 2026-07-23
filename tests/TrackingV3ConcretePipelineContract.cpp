#include "TrackingV3RejectingComponents.h"
#include "TrackingV3ConcretePipelineContract.h"

#include "TrackingV3/Align/PriorPoseFineAligner.h"
#include "TrackingV3/Backend/ComputeBackend.h"
#include "TrackingV3/Commit/HistoryStateCommitStage.h"
#include "TrackingV3/History/InMemoryFrameHistory.h"
#include "TrackingV3/Init/HighestConfidencePoseInitializer.h"
#include "TrackingV3/Map/PointCloudSurfaceMap.h"
#include "TrackingV3/Map/SurfaceMap.h"
#include "TrackingV3/Map/TrackingFusionSurfaceMap.h"
#include "TrackingV3/Metrics/CollectingTrackingMetricsSink.h"
#include "TrackingV3/Optimization/OptimizationScheduler.h"
#include "TrackingV3/Pipeline/BasicTrackingPipeline.h"
#include "TrackingV3/Pose/SequentialSurfacePoseProvider.h"
#include "TrackingV3/Preprocess/PassThroughPreprocessStage.h"
#include "TrackingV3/Prior/SequentialMotionPriorEstimator.h"
#include "TrackingV3/Publish/CollectingResultPublisher.h"
#include "TrackingV3/Quality/StaticFrameQualityEvaluator.h"
#include "TrackingV3/Reference/SurfaceMapReferenceProvider.h"
#include "TrackingV3/Surface/SurfaceFrame.h"
#include "TrackingV3/Surface/SurfaceTensor.h"
#include "TrackingV3/TrackingFacade.h"
#include "TrackingV3/Validate/SurfacePoseValidator.h"

#ifdef NDEBUG
#undef NDEBUG
#endif
#include <cassert>
#include <cmath>
#include <cstddef>
#include <memory>
#include <vector>

namespace aidite::slam::tracking_v3::tests {
namespace {

bool hasStageStatus(const std::vector<TrackingPipelineStageStatus>& statuses,
                    TrackingPipelineStage stage,
                    TrackingStatusCode status)
{
    for (const auto& entry : statuses) {
        if (entry.stage == stage && entry.status == status) {
            return true;
        }
    }
    return false;
}


struct TestOrderedSurfaceFrame {
    std::vector<float> positions;
    std::vector<float> normals;
    std::vector<unsigned char> colors;
    std::vector<unsigned char> validity;
    SurfaceFrame frame;
};


class HistoryCheckingSurfaceMap final : public SurfaceMap {
public:
    explicit HistoryCheckingSurfaceMap(FrameHistory& history)
        : history_(history)
    {
    }

    SurfaceMapBackendKind backendKind() const noexcept override
    {
        return SurfaceMapBackendKind::PointCloud;
    }

    const char* name() const noexcept override
    {
        return "HistoryCheckingSurfaceMap";
    }

    TrackingResult<SurfaceMapUpdateResult> integrate(
        const SurfaceMapIntegrationRequest& request) override
    {
        ++integrateCount;
        historyEmptyDuringIntegrate = history_.size() == 0U;
        if (failIntegration) {
            return TrackingResult<SurfaceMapUpdateResult>::failure(
                TrackingStatusCode::ComputeFailed,
                "HistoryCheckingSurfaceMap",
                "injected map integration failure");
        }

        SurfaceMapUpdateResult result;
        result.backendKind = backendKind();
        result.status = TrackingStatusCode::Ok;
        result.frameId = request.frame != nullptr ? request.frame->frameId() : -1;
        result.integrated = true;
        return TrackingResult<SurfaceMapUpdateResult>::success(result);
    }

    TrackingResult<SurfaceMapReferenceResult> buildReference(
        const SurfaceMapReferenceRequest&) override
    {
        return TrackingResult<SurfaceMapReferenceResult>::failure(
            TrackingStatusCode::NotImplemented,
            "HistoryCheckingSurfaceMap",
            "test map is projection-only");
    }

    bool failIntegration = false;
    bool historyEmptyDuringIntegrate = false;
    int integrateCount = 0;

private:
    FrameHistory& history_;
};

class ScriptedIntegrationSurfaceMap final : public SurfaceMap {
public:
    SurfaceMapBackendKind backendKind() const noexcept override
    {
        return SurfaceMapBackendKind::PointCloud;
    }

    const char* name() const noexcept override
    {
        return "ScriptedIntegrationSurfaceMap";
    }

    TrackingResult<SurfaceMapUpdateResult> integrate(
        const SurfaceMapIntegrationRequest& request) override
    {
        const std::size_t index = integratedFrameIds.size();
        integratedFrameIds.push_back(
            request.frame != nullptr ? request.frame->frameId() : -1);
        SurfaceMapUpdateResult result;
        result.backendKind = backendKind();
        result.status = TrackingStatusCode::Ok;
        result.frameId = integratedFrameIds.back();
        result.integrated =
            index >= integrationResults.size() ? true : integrationResults[index];
        result.integratedPointCount = request.frameValidPointCount;
        result.totalPointCount = request.frameTotalPointCount;
        return TrackingResult<SurfaceMapUpdateResult>::success(result);
    }

    TrackingResult<SurfaceMapReferenceResult> buildReference(
        const SurfaceMapReferenceRequest& request) override
    {
        SurfaceMapReferenceResult result;
        result.backendKind = backendKind();
        result.status = TrackingStatusCode::Ok;
        result.reference.frameId = request.frameId;
        result.reference.source = request.referenceSource;
        result.reference.quality.validCount = 128;
        result.reference.quality.overlap = 0.82;
        return TrackingResult<SurfaceMapReferenceResult>::success(result);
    }

    std::vector<bool> integrationResults;
    std::vector<int> integratedFrameIds;
};


bool syntheticFeatureAt(int u, int v)
{
    return ((u % 12) <= 3 && (v % 12) <= 3) ||
           ((u % 17) == 4 && (v % 13) <= 4);
}

Eigen::Vector3f syntheticWorldPointAt(int u, int v)
{
    return Eigen::Vector3f(static_cast<float>(u) * 0.45F,
                           static_cast<float>(v) * 0.45F,
                           24.0F + static_cast<float>((u * 3 + v * 5) % 11) * 0.04F);
}

void buildShiftedLkSurfaceFrame(TestOrderedSurfaceFrame& target,
                                int frameId,
                                int width,
                                int height,
                                int imageShiftX,
                                const Eigen::Vector3f& currentToPreviousTranslation)
{
    target.positions.assign(static_cast<std::size_t>(width) *
                                static_cast<std::size_t>(height) * 3U,
                            0.0F);
    target.normals.assign(static_cast<std::size_t>(width) *
                              static_cast<std::size_t>(height) * 3U,
                          0.0F);
    target.colors.assign(static_cast<std::size_t>(width) *
                             static_cast<std::size_t>(height) * 3U,
                         0U);
    target.validity.assign(static_cast<std::size_t>(width) *
                               static_cast<std::size_t>(height),
                           0U);

    for (int v = 0; v < height; ++v) {
        for (int u = 0; u < width; ++u) {
            const int sourceU = u - imageShiftX;
            const bool valid = sourceU >= 0 && sourceU < width;
            const std::size_t pointBase =
                (static_cast<std::size_t>(v) * static_cast<std::size_t>(width) +
                 static_cast<std::size_t>(u)) *
                3U;
            const std::size_t scalarIndex =
                static_cast<std::size_t>(v) * static_cast<std::size_t>(width) +
                static_cast<std::size_t>(u);
            if (!valid) {
                continue;
            }

            const Eigen::Vector3f worldPoint = syntheticWorldPointAt(sourceU, v);
            const Eigen::Vector3f framePoint = worldPoint - currentToPreviousTranslation;
            target.positions[pointBase] = framePoint.x();
            target.positions[pointBase + 1U] = framePoint.y();
            target.positions[pointBase + 2U] = framePoint.z();
            target.normals[pointBase] = 0.0F;
            target.normals[pointBase + 1U] = 0.0F;
            target.normals[pointBase + 2U] = 1.0F;
            target.validity[scalarIndex] = 1U;

            const unsigned char value = syntheticFeatureAt(sourceU, v) ? 245U : 25U;
            target.colors[pointBase] = value;
            target.colors[pointBase + 1U] = value;
            target.colors[pointBase + 2U] = value;
        }
    }

    SurfaceFrameDescriptor descriptor;
    descriptor.frameId = frameId;
    descriptor.extent.width = width;
    descriptor.extent.height = height;
    descriptor.extent.packedCount = width * height;
    descriptor.residency = FrameResidency::HostOnly;
    descriptor.source.kind = SurfaceSourceKind::Synthetic;
    target.frame = SurfaceFrame(
        descriptor,
        std::shared_ptr<const void>(&target, [](const void*) noexcept {}));
    (void)target.frame.storage().setTensor(SurfaceTensor::external(
        SurfaceAttributeKey::Positions,
        SurfaceScalarType::Float32,
        SurfaceTensorShape::image(height, width, 3),
        target.positions.data(),
        FrameResidency::HostOnly));
    (void)target.frame.storage().setTensor(SurfaceTensor::external(
        SurfaceAttributeKey::Normals,
        SurfaceScalarType::Float32,
        SurfaceTensorShape::image(height, width, 3),
        target.normals.data(),
        FrameResidency::HostOnly));
    (void)target.frame.storage().setTensor(SurfaceTensor::external(
        SurfaceAttributeKey::Colors,
        SurfaceScalarType::UInt8,
        SurfaceTensorShape::image(height, width, 3),
        target.colors.data(),
        FrameResidency::HostOnly));
    (void)target.frame.storage().setTensor(SurfaceTensor::external(
        SurfaceAttributeKey::Validity,
        SurfaceScalarType::UInt8,
        SurfaceTensorShape::image(height, width, 1),
        target.validity.data(),
        FrameResidency::HostOnly));
    assert(target.frame.captureStorage(
               std::shared_ptr<const void>(&target, [](const void*) noexcept {})) ==
           TrackingStatusCode::Ok);
}


class AcceptingPreprocessStage final : public PreprocessStage {
public:
    TrackingResult<PreprocessResult> run(const PreprocessInput& input) override
    {
        PreprocessResult result;
        if (input.frame == nullptr) {
            return TrackingResult<PreprocessResult>::failure(TrackingStatusCode::InvalidInput,
                                                             "AcceptingPreprocessStage",
                                                             "missing frame");
        }
        result.frameId = input.frame->frameId();
        result.status = TrackingStatusCode::Ok;
        result.residency = input.frame->residency();
        result.qualityRequest.frameId = input.frame->frameId();
        result.qualityRequest.frame = input.frame;
        result.qualityRequest.requireCpuView = true;
        result.qualityRequest.requireDepth = true;
        return TrackingResult<PreprocessResult>::success(result);
    }
};


class AcceptingFrameQualityEvaluator final : public FrameQualityEvaluator {
public:
    TrackingResult<FrameQuality> evaluate(const FrameQualityRequest& request) override
    {
        FrameQuality quality;
        quality.frameId = request.frameId;
        quality.status = TrackingStatusCode::Ok;
        quality.reason = FrameQualityReason::None;
        quality.validPointCount = validPointCount;
        quality.totalPointCount = totalPointCount;
        quality.validRatio = totalPointCount > 0U
            ? static_cast<double>(validPointCount) /
                  static_cast<double>(totalPointCount)
            : 0.0;
        quality.depthCoverage = quality.validRatio;
        return TrackingResult<FrameQuality>::success(quality);
    }

    std::size_t validPointCount = 4096U;
    std::size_t totalPointCount = 4096U;
};


class AcceptingReferenceProvider final : public ReferenceProvider {
public:
    TrackingResult<ReferenceResult> buildReference(const ReferenceRequest& request) override
    {
        requests.push_back(request);
        if (failTsdfRaycast && request.source == ReferenceSource::TsdfRaycast) {
            return TrackingResult<ReferenceResult>::failure(
                TrackingStatusCode::ComputeFailed,
                "AcceptingReferenceProvider",
                "injected TSDF reference failure");
        }
        ReferenceResult result;
        result.frameId = request.frameId;
        result.source = ReferenceSource::TsdfRaycast;
        result.quality.validCount = 128;
        result.quality.overlap = 0.82;
        result.supportsLargeUpdateRecovery = supportsLargeUpdateRecovery;
        return TrackingResult<ReferenceResult>::success(result);
    }

    std::vector<ReferenceRequest> requests;
    bool supportsLargeUpdateRecovery = false;
    bool failTsdfRaycast = false;
};


class AcceptingMotionPriorEstimator final : public MotionPriorEstimator {
public:
    TrackingResult<MotionPriorCandidateSet> estimate(const MotionPriorRequest& request) override
    {
        forceParticleRequests.push_back(request.forceParticleFallback);
        MotionPriorCandidate candidate;
        candidate.source = request.forceParticleFallback ? MotionPriorSource::ParticleFallback
                                                         : MotionPriorSource::Lk;
        candidate.pose = Eigen::Matrix4f::Identity();
        candidate.pose(0, 3) = request.forceParticleFallback ? 4.25F : 3.25F;
        candidate.poseValid = true;
        candidate.confidence = 0.9;
        candidate.inlierRatio = 0.8;
        return TrackingResult<MotionPriorCandidateSet>::success({candidate});
    }

    TrackingStatusCode notifyFrameAccepted(const SurfaceFrame& frame,
                                           const Eigen::Matrix4f& frameToMapPose) override
    {
        acceptedFrameIds.push_back(frame.frameId());
        acceptedPoseX.push_back(frameToMapPose(0, 3));
        return TrackingStatusCode::Ok;
    }

    std::vector<bool> forceParticleRequests;
    std::vector<int> acceptedFrameIds;
    std::vector<float> acceptedPoseX;
};


class AcceptingPoseInitializer final : public PoseInitializer {
public:
    TrackingResult<PoseInitializerResult> select(const PoseInitializerInput& input) override
    {
        PoseInitializerResult result;
        result.frameId = input.frameId;
        result.status = TrackingStatusCode::Ok;
        result.pose = input.priorCandidates.empty() ? Eigen::Matrix4f::Identity()
                                                    : input.priorCandidates.front().pose;
        result.poseValid = true;
        result.selectedPriorSource = MotionPriorSource::Lk;
        result.referenceSource = input.reference.source;
        result.confidence = 0.85;
        return TrackingResult<PoseInitializerResult>::success(result);
    }
};


class AcceptingFineAligner final : public FineAligner {
public:
    TrackingResult<AlignmentResult> align(const AlignmentRequest& request) override
    {
        requests.push_back(request);
        AlignmentResult result;
        result.frameId = request.frameId;
        result.status = TrackingStatusCode::Ok;
        result.pose = request.initialPose;
        result.poseValid = request.initialPoseValid;
        result.residual = 0.12;
        result.overlap = 0.82;
        result.correspondenceCount = 128;
        result.iterationCount = 4;
        result.stable = true;
        return TrackingResult<AlignmentResult>::success(result);
    }

    std::vector<AlignmentRequest> requests;
};


class GroundedLargeUpdateFineAligner final : public FineAligner {
public:
    TrackingResult<AlignmentResult> align(const AlignmentRequest& request) override
    {
        ++callCount_;
        AlignmentResult result;
        result.frameId = request.frameId;
        result.status = TrackingStatusCode::Ok;
        result.pose = Eigen::Matrix4f::Identity();
        result.poseValid = true;
        result.residual = 0.20;
        result.overlap = 0.80;
        result.correspondenceCount = 128;
        result.iterationCount = 4;
        result.confidence = 0.85;
        result.stable = true;
        result.legacyProjectiveUsed = true;
        if (callCount_ > 1) {
            result.pose(0, 3) = 6.0F;
            result.poseUpdateTranslationMm = 9.0;
            result.poseUpdateRotationRad = 0.02;
        }
        return TrackingResult<AlignmentResult>::success(result);
    }

private:
    int callCount_ = 0;
};


class AcceptingPoseValidator final : public PoseValidator {
public:
    TrackingResult<TrackingDecision> decide(const ValidationInput& input) override
    {
        TrackingDecision decision;
        decision.frameId = input.frameId;
        decision.type = TrackingDecisionType::Accepted;
        decision.reason = TrackingRiskReason::None;
        decision.pose = input.alignment.pose;
        decision.poseValid = input.alignment.poseValid;
        return TrackingResult<TrackingDecision>::success(decision);
    }
};


} // namespace

void runTrackingV3ConcretePipelineContract()
{
    ComputeContext context;
    ContractRejectingCoarseAligner rejectingCoarseAligner;

    const Eigen::Vector3f currentToPreviousTranslation(2.0F, 0.0F, 0.0F);
    SequentialSurfacePoseProviderOptions poseOptions;
    poseOptions.minCorrespondences = 8;
    poseOptions.maxLkFeatures = 300;
    poseOptions.maxForwardBackwardErrorPx = 2.5;
    TestOrderedSurfaceFrame pipelineFrame0;
    TestOrderedSurfaceFrame pipelineFrame1;
    buildShiftedLkSurfaceFrame(pipelineFrame0,
                               301,
                               48,
                               48,
                               0,
                               Eigen::Vector3f::Zero());
    buildShiftedLkSurfaceFrame(pipelineFrame1,
                               302,
                               48,
                               48,
                               2,
                               currentToPreviousTranslation);
    PassThroughPreprocessStage concretePreprocess;
    StaticFrameQualityEvaluator concreteQuality;
    PointCloudSurfaceMap concreteMap;
    SurfaceMapReferenceProvider concreteReference(concreteMap);
    SequentialSurfacePoseProvider concretePoseProvider(poseOptions);
    SequentialMotionPriorEstimator concretePrior(concretePoseProvider);
    HighestConfidencePoseInitializer concreteInitializer;
    PriorPoseFineAlignerOptions concreteAlignerOptions;
    concreteAlignerOptions.fallbackToPointToPoint = true;
    PriorPoseFineAligner concreteAligner(concreteAlignerOptions);
    SurfacePoseValidator concreteValidator;
    ContractRejectingReLOCAdapter concreteReloc;
    InMemoryFrameHistory concreteHistory;
    HistoryStateCommitStage concreteCommit(concreteHistory);
    CollectingTrackingMetricsSink concreteMetrics;
    CollectingResultPublisher concretePublisher;
    OptimizationScheduler concreteScheduler;
    BasicTrackingPipeline concretePipeline(concretePreprocess,
                                           concreteQuality,
                                           concreteReference,
                                           rejectingCoarseAligner,
                                           concretePrior,
                                           concreteInitializer,
                                           concreteAligner,
                                           concreteValidator,
                                           concreteReloc,
                                           concreteCommit,
                                           concreteMetrics,
                                           concretePublisher,
                                           concreteScheduler,
                                           &concreteMap);
    TrackingPipelineInput missingConcreteInput;
    missingConcreteInput.context = context;
    const auto missingConcreteFrame = concretePipeline.process(missingConcreteInput);
    assert(!missingConcreteFrame);
    assert(missingConcreteFrame.code == TrackingStatusCode::InvalidInput);
    assert(missingConcreteFrame.error.module == "BasicTrackingPipeline");
    assert(missingConcreteFrame.error.reason == "pipeline input frame is missing");
    assert(concreteHistory.size() == 0U);
    assert(concreteMap.integratedFrameCount() == 0U);
    assert(concreteScheduler.eventCount() == 0U);
    assert(concreteMetrics.frameSummaryCount() == 0U);
    assert(concretePublisher.publishCount() == 0U);
    TrackingPipelineInput concreteInput;
    concreteInput.frame = &pipelineFrame0.frame;
    concreteInput.context = context;
    auto concreteFirstFrame = concretePipeline.process(concreteInput);
    assert(concreteFirstFrame);
    assert(concreteFirstFrame.value.completed);
    assert(concreteHistory.size() == 1);
    assert(concreteMap.integratedFrameCount() == 1);
    assert(hasStageStatus(concreteFirstFrame.value.stageStatuses,
                          TrackingPipelineStage::MapUpdate,
                          TrackingStatusCode::Ok));
    concreteInput.frame = &pipelineFrame1.frame;
    auto concreteSecondFrame = concretePipeline.process(concreteInput);
    assert(concreteSecondFrame);
    assert(concreteSecondFrame.value.completed);
    assert(concreteHistory.size() == 2);
    assert(concreteMap.integratedFrameCount() == 2);
    assert(concreteScheduler.eventCount() == 2);
    assert(concreteMetrics.frameSummaryCount() == 2);
    assert(concretePublisher.publishCount() == 2);
    assert(concreteSecondFrame.value.decision.poseValid);
    assert(std::abs(concreteSecondFrame.value.decision.pose(0, 3) -
                    currentToPreviousTranslation.x()) < 0.35F);
    assert(concreteAligner.summary().alignmentCount == 2);
    assert(concreteAligner.summary().bootstrapCount == 1);
    assert(concreteAligner.summary().refinedCount == 1);

    AcceptingPreprocessStage transactionalPreprocess;
    AcceptingFrameQualityEvaluator transactionalQuality;
    AcceptingReferenceProvider transactionalReference;
    AcceptingMotionPriorEstimator transactionalPrior;
    AcceptingPoseInitializer transactionalInitializer;
    AcceptingFineAligner transactionalAligner;
    AcceptingPoseValidator transactionalValidator;
    ContractRejectingReLOCAdapter transactionalReloc;
    InMemoryFrameHistory transactionalHistory;
    HistoryStateCommitStage transactionalStateCommit(transactionalHistory);
    CollectingTrackingMetricsSink transactionalMetrics;
    CollectingResultPublisher transactionalPublisher;
    OptimizationScheduler transactionalScheduler;
    HistoryCheckingSurfaceMap transactionalMap(transactionalHistory);
    TrackingFacade transactionalFacade;
    auto transactionalPipeline = std::make_unique<BasicTrackingPipeline>(
        transactionalPreprocess,
        transactionalQuality,
        transactionalReference,
        rejectingCoarseAligner,
        transactionalPrior,
        transactionalInitializer,
        transactionalAligner,
        transactionalValidator,
        transactionalReloc,
        transactionalStateCommit,
        transactionalMetrics,
        transactionalPublisher,
        transactionalScheduler,
        &transactionalMap,
        BasicTrackingPipelineOptions{},
        nullptr,
        nullptr,
        &transactionalFacade.acceptedFrameCommitCoordinator());
    assert(transactionalFacade.installPipeline(std::move(transactionalPipeline)) ==
           TrackingStatusCode::Ok);
    assert(transactionalFacade.init() == TrackingStatusCode::Ok);
    assert(transactionalFacade.start() == TrackingStatusCode::Ok);
    TrackingPipelineInput transactionalInput;
    transactionalInput.frame = &pipelineFrame0.frame;
    transactionalInput.context = context;
    const auto transactionalFirstFrame = transactionalFacade.processFrame(
        *transactionalInput.frame, transactionalInput.context);
    assert(transactionalFirstFrame);
    assert(transactionalMap.historyEmptyDuringIntegrate);
    assert(transactionalHistory.size() == 0U);
    assert(transactionalFacade.acceptedFrames().summary().committedOrdinal == 1U);
    assert(transactionalScheduler.eventCount() == 1U);
    assert(transactionalScheduler.events().back().type == OptimizationEventType::FrameAccepted);
    assert(transactionalPublisher.publishCount() == 1U);
    assert(transactionalMetrics.frameSummaryCount() == 1U);
    const TrackingFrameSummary& transactionalAcceptedSummary =
        transactionalMetrics.frameSummaries().back();
    assert(transactionalAcceptedSummary.acceptedCommitOrdinal == 1U);
    assert(transactionalAcceptedSummary.acceptedTrackingMapProjectionOrdinal == 1U);
    assert(transactionalAcceptedSummary.acceptedMotionHistoryProjectionOrdinal == 1U);
    assert(transactionalAcceptedSummary.acceptedMapProjectionFrameId ==
           pipelineFrame0.frame.frameId());
    assert(transactionalAcceptedSummary.acceptedMotionHistoryProjectionFrameId ==
           pipelineFrame0.frame.frameId());
    assert(transactionalAcceptedSummary.acceptedMotionHistorySize == 1U);
    assert(transactionalAcceptedSummary.acceptedMapProjectionStatus ==
           TrackingStatusCode::Ok);
    assert(transactionalAcceptedSummary.acceptedMotionHistoryProjectionStatus ==
           TrackingStatusCode::Ok);
    assert(transactionalAcceptedSummary.acceptedMapProjectionUsesAcceptedHandle);
    assert(transactionalAcceptedSummary.acceptedRecordCommitted);

    transactionalMap.failIntegration = true;
    transactionalInput.frame = &pipelineFrame1.frame;
    const auto transactionalFailedFrame = transactionalFacade.processFrame(
        *transactionalInput.frame, transactionalInput.context);
    assert(!transactionalFailedFrame);
    assert(transactionalHistory.size() == 0U);
    assert(transactionalFacade.lifecycleState() == ScanLifecycleState::Degraded);
    assert(transactionalFacade.acceptedFrames().summary().committedOrdinal == 1U);
    assert(transactionalFacade.acceptedFrames().summary().degradedCount == 1U);
    assert(transactionalFacade.acceptedFrameCommitCoordinator().hasPendingCommit());
    assert(transactionalFacade.acceptedFrameCommitCoordinator().pendingCommitOrdinal() == 2U);
    assert(transactionalScheduler.eventCount() == 1U);
    assert(transactionalPublisher.publishCount() == 1U);
    assert(transactionalFailedFrame.value.decision.type == TrackingDecisionType::Accepted);
    assert(transactionalMetrics.frameSummaryCount() == 1U);

    transactionalMap.failIntegration = false;
    assert(transactionalFacade.replayDegradedAcceptedFrame() == TrackingStatusCode::Ok);
    assert(transactionalFacade.lifecycleState() == ScanLifecycleState::Running);
    assert(!transactionalFacade.acceptedFrameCommitCoordinator().hasPendingCommit());
    assert(transactionalFacade.acceptedFrames().summary().committedOrdinal == 2U);
    assert(transactionalScheduler.eventCount() == 2U);
    assert(transactionalScheduler.events().back().type == OptimizationEventType::FrameAccepted);
    assert(transactionalPublisher.publishCount() == 2U);
    assert(transactionalMetrics.frameSummaryCount() == 2U);
    const TrackingFrameSummary& transactionalReplayedSummary =
        transactionalMetrics.frameSummaries().back();
    assert(transactionalReplayedSummary.acceptedCommitOrdinal == 2U);
    assert(transactionalReplayedSummary.acceptedTrackingMapProjectionOrdinal == 2U);
    assert(transactionalReplayedSummary.acceptedMotionHistoryProjectionOrdinal == 2U);
    assert(transactionalReplayedSummary.acceptedMapProjectionFrameId ==
           pipelineFrame1.frame.frameId());
    assert(transactionalReplayedSummary.acceptedMotionHistoryProjectionFrameId ==
           pipelineFrame1.frame.frameId());
    assert(transactionalReplayedSummary.acceptedMotionHistorySize == 2U);
    assert(transactionalReplayedSummary.acceptedMapProjectionStatus ==
           TrackingStatusCode::Ok);
    assert(transactionalReplayedSummary.acceptedMotionHistoryProjectionStatus ==
           TrackingStatusCode::Ok);
    assert(transactionalReplayedSummary.acceptedMapProjectionUsesAcceptedHandle);
    assert(transactionalReplayedSummary.acceptedRecordCommitted);

    TestOrderedSurfaceFrame recoveryFrame0;
    TestOrderedSurfaceFrame recoveryFrame1;
    buildShiftedLkSurfaceFrame(recoveryFrame0,
                               303,
                               48,
                               48,
                               0,
                               Eigen::Vector3f::Zero());
    buildShiftedLkSurfaceFrame(recoveryFrame1,
                               304,
                               48,
                               48,
                               0,
                               Eigen::Vector3f::Zero());
    AcceptingReferenceProvider recoveryReference;
    recoveryReference.supportsLargeUpdateRecovery = true;
    AcceptingMotionPriorEstimator recoveryPrior;
    AcceptingPoseInitializer recoveryInitializer;
    GroundedLargeUpdateFineAligner recoveryAligner;
    SurfacePoseValidatorOptions recoveryValidatorOptions;
    recoveryValidatorOptions.minConfidence = 0.10;
    recoveryValidatorOptions.minOverlap = 0.20;
    recoveryValidatorOptions.minCorrespondenceCount = 8;
    recoveryValidatorOptions.maxResidualMm = 1.0;
    recoveryValidatorOptions.maxPoseUpdateTranslationMm = 4.0;
    recoveryValidatorOptions.maxUngroundedReferencePoseUpdateTranslationMm = 2.5;
    recoveryValidatorOptions.maxUngroundedReferencePoseUpdateRotationRad = 0.20;
    recoveryValidatorOptions.maxGroundedReferencePoseUpdateTranslationMm = 16.0;
    recoveryValidatorOptions.maxGroundedReferencePoseUpdateRotationRad = 0.50;
    SurfacePoseValidator recoveryValidator(recoveryValidatorOptions);
    PointCloudSurfaceMap recoveryReferenceMap;
    PointCloudSurfaceMap recoveryFusionBackend;
    FusionEligibilityOptions recoveryFusionOptions;
    recoveryFusionOptions.minValidPointCount = 0U;
    recoveryFusionOptions.minCorrespondenceCount = 8;
    recoveryFusionOptions.minOverlap = 0.20;
    recoveryFusionOptions.maxResidualMm = 1.0;
    recoveryFusionOptions.maxPoseUpdateTranslationMm = 4.0;
    recoveryFusionOptions.maxPoseUpdateRotationRad = 0.20;
    recoveryFusionOptions.allowLargePoseUpdateRecovery = true;
    recoveryFusionOptions.maxLargePoseUpdateRecoveryStepFromLastFusionMm = 16.0;
    TrackingFusionSurfaceMap recoverySurfaceMap(recoveryReferenceMap,
                                                recoveryFusionBackend,
                                                recoveryFusionOptions);
    BasicTrackingPipeline recoveryPipeline(concretePreprocess,
                                           concreteQuality,
                                           recoveryReference,
                                           rejectingCoarseAligner,
                                           recoveryPrior,
                                           recoveryInitializer,
                                           recoveryAligner,
                                           recoveryValidator,
                                           concreteReloc,
                                           concreteCommit,
                                           concreteMetrics,
                                           concretePublisher,
                                           concreteScheduler,
                                           &recoverySurfaceMap);
    TrackingPipelineInput recoveryInput;
    recoveryInput.context = context;
    recoveryInput.frame = &recoveryFrame0.frame;
    auto recoveryFirstFrame = recoveryPipeline.process(recoveryInput);
    assert(recoveryFirstFrame);
    assert(recoveryFirstFrame.value.decision.type == TrackingDecisionType::Accepted);
    assert(recoverySurfaceMap.fusionEligibilitySummary().eligibleCount == 1);
    assert(recoveryFusionBackend.integratedFrameCount() == 1);
    recoveryInput.frame = &recoveryFrame1.frame;
    auto recoverySecondFrame = recoveryPipeline.process(recoveryInput);
    assert(recoverySecondFrame);
    assert(recoverySecondFrame.value.decision.type == TrackingDecisionType::Accepted);
    assert(recoverySecondFrame.value.decision.largeUpdateRecoveryUsed);
    assert(recoverySurfaceMap.fusionEligibilitySummary().largePoseUpdateRecoveryCount == 1);
    assert(recoverySurfaceMap.fusionEligibilitySummary().skippedCount == 0);
    assert(recoveryFusionBackend.integratedFrameCount() == 2);

}

} // namespace aidite::slam::tracking_v3::tests
