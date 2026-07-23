#include "TrackingV3RejectingComponents.h"
#include "TrackingV3RejectingComponentContract.h"

#include "TrackingV3/Commit/StateCommitStage.h"
#include "TrackingV3/FrameIngressStage.h"
#include "TrackingV3/Metrics/CollectingTrackingMetricsSink.h"
#include "TrackingV3/Optimization/OptimizationScheduler.h"
#include "TrackingV3/Pipeline/BasicTrackingPipeline.h"
#include "TrackingV3/Preprocess/PassThroughPreprocessStage.h"
#include "TrackingV3/Pose/SurfacePoseProvider.h"
#include "TrackingV3/Source/FrameSourceDiagnostics.h"
#include "TrackingV3/TrackingFacade.h"
#include "TrackingV3/Publish/CollectingResultPublisher.h"

#ifdef NDEBUG
#undef NDEBUG
#endif
#include <cassert>
#include <vector>

namespace aidite::slam::tracking_v3::tests {
namespace {

FrameSourceDiagnostics makeRejectingContractFrameSourceDiagnostics()
{
    FrameSourceDiagnostics diagnostics;
    diagnostics.recordFrame(SurfaceSourceKind::Synthetic);
    diagnostics.recordFrame(SurfaceSourceKind::SurfaceTensor);
    diagnostics.recordFrame(SurfaceSourceKind::LegacyPointImage);
    diagnostics.recordExhausted();
    diagnostics.recordFailure();
    return diagnostics;
}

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

class ContractRejectingSurfacePoseProvider final : public SurfacePoseProvider {
public:
    TrackingResult<SurfacePoseResult> estimate(const SurfacePoseRequest&) override
    {
        return TrackingResult<SurfacePoseResult>::failure(
            TrackingStatusCode::InvalidInput,
            "ContractRejectingSurfacePoseProvider",
            "surface pose provider intentionally rejects estimate");
    }

    const char* modeName() const noexcept override
    {
        return "contractRejectingSurfacePoseProvider";
    }
};

StateCommitResult makeContractRejectingCommitResult(
    const StateCommitInput& input,
    TrackingStatusCode status,
    StateCommitLogEvent event,
    StateCommitLogLevel level)
{
    StateCommitResult result;
    result.frameId = input.frameId;
    result.status = status;
    result.committed = false;
    result.frameRecord.frameId = input.frameId;
    result.frameRecord.poseValid = false;
    result.historyEvent.frameId = input.frameId;
    result.historyEvent.decisionType = input.decision.type;
    result.historyEvent.reason = input.decision.reason;
    result.historyEvent.historyUpdated = false;
    result.log.frameId = input.frameId;
    result.log.decisionType = input.decision.type;
    result.log.reason = input.decision.reason;
    result.log.status = status;
    result.log.event = event;
    result.log.level = level;
    return result;
}

class ContractRejectingStateCommitStage final : public StateCommitStage {
public:
    TrackingResult<StateCommitResult> commit(const StateCommitInput& input) override
    {
        if (input.decision.type != TrackingDecisionType::Accepted) {
            auto failure = TrackingResult<StateCommitResult>::failure(
                TrackingStatusCode::InvalidInput,
                "ContractRejectingStateCommitStage",
                "rejecting component contract requires an accepted decision before commit");
            failure.value = makeContractRejectingCommitResult(
                input,
                TrackingStatusCode::InvalidInput,
                StateCommitLogEvent::CommitRejected,
                StateCommitLogLevel::Warn);
            return failure;
        }

        auto failure = TrackingResult<StateCommitResult>::failure(
            TrackingStatusCode::NotImplemented,
            "ContractRejectingStateCommitStage",
            "rejecting component contract intentionally has no state commit stage");
        failure.value = makeContractRejectingCommitResult(
            input,
            TrackingStatusCode::NotImplemented,
            StateCommitLogEvent::CommitSkipped,
            StateCommitLogLevel::Info);
        return failure;
    }
};

} // namespace

void runTrackingV3RejectingComponentContract()
{
    ReLOCRequest relocRequest;
    relocRequest.frameId = 31;
    relocRequest.triggerReason = TrackingRiskReason::LowOverlap;
    relocRequest.candidateLimit = 1;
    relocRequest.referenceSource = ReferenceSource::TsdfRaycast;
    relocRequest.priorSource = MotionPriorSource::ParticleFallback;

    ReLOCResult emptyRelocResult;
    assert(!emptyRelocResult.accepted);
    assert(emptyRelocResult.status == TrackingStatusCode::NotImplemented);
    assert(emptyRelocResult.selectedCandidateSource ==
           ReLOCCandidateSource::None);
    assert(emptyRelocResult.log.event == ReLOCLogEvent::RecoveryRejected);
    assert(emptyRelocResult.log.level == ReLOCLogLevel::Info);
    assert(emptyRelocResult.log.selectedCandidateSource ==
           ReLOCCandidateSource::None);

    ContractRejectingReLOCAdapter rejectingRelocAdapter;
    assert(!rejectingRelocAdapter.available());
    auto relocResult = rejectingRelocAdapter.tryRecover(relocRequest);
    assert(!relocResult);
    assert(relocResult.code == TrackingStatusCode::NotImplemented);
    assert(relocResult.error.module == "ContractRejectingReLOCAdapter");
    assert(relocResult.value.frameId == 31);
    assert(relocResult.value.status == TrackingStatusCode::NotImplemented);
    assert(relocResult.value.log.frameId == 31);
    assert(relocResult.value.log.event == ReLOCLogEvent::RecoveryRejected);
    assert(relocResult.value.log.triggerReason == TrackingRiskReason::LowOverlap);
    assert(relocResult.value.log.candidateCount == 0);

    TrackingDecision decision;
    decision.type = TrackingDecisionType::Accepted;
    decision.reason = TrackingRiskReason::None;

    TrackingMetrics metrics;
    metrics.frameId = 7;
    metrics.priorSource = MotionPriorSource::ParticleFallback;
    metrics.referenceSource = ReferenceSource::TsdfRaycast;
    metrics.riskReason = TrackingRiskReason::LowOverlap;

    StateCommitInput commitInput;
    commitInput.frameId = 31;
    commitInput.decision = decision;
    commitInput.decision.frameId = 31;
    commitInput.decision.pose = Eigen::Matrix4f::Identity();
    commitInput.decision.poseValid = true;
    commitInput.metrics = metrics;

    ContractRejectingStateCommitStage rejectingCommitStage;
    auto commitResult = rejectingCommitStage.commit(commitInput);
    assert(!commitResult);
    assert(commitResult.code == TrackingStatusCode::NotImplemented);
    assert(commitResult.error.module == "ContractRejectingStateCommitStage");
    assert(commitResult.value.frameId == 31);
    assert(!commitResult.value.committed);
    assert(commitResult.value.frameRecord.frameId == 31);
    assert(!commitResult.value.frameRecord.poseValid);
    assert(commitResult.value.historyEvent.frameId == 31);
    assert(!commitResult.value.historyEvent.historyUpdated);
    assert(commitResult.value.log.frameId == 31);
    assert(commitResult.value.log.event == StateCommitLogEvent::CommitSkipped);
    assert(commitResult.value.log.level == StateCommitLogLevel::Info);
    assert(commitResult.value.log.status == TrackingStatusCode::NotImplemented);

    StateCommitInput droppedCommitInput = commitInput;
    droppedCommitInput.decision.type = TrackingDecisionType::Dropped;
    auto droppedCommitResult = rejectingCommitStage.commit(droppedCommitInput);
    assert(!droppedCommitResult);
    assert(droppedCommitResult.code == TrackingStatusCode::InvalidInput);
    assert(droppedCommitResult.value.log.event == StateCommitLogEvent::CommitRejected);
    assert(droppedCommitResult.value.log.level == StateCommitLogLevel::Warn);

    FrameQualityRequest qualityRequest;
    qualityRequest.frameId = 31;
    qualityRequest.requireCpuView = true;

    ContractRejectingFrameQualityEvaluator rejectingQualityEvaluator;
    auto frameQualityResult = rejectingQualityEvaluator.evaluate(qualityRequest);
    assert(!frameQualityResult);
    assert(frameQualityResult.code == TrackingStatusCode::NotImplemented);
    assert(frameQualityResult.error.module == "ContractRejectingFrameQualityEvaluator");
    assert(frameQualityResult.value.frameId == 31);
    assert(frameQualityResult.value.status == TrackingStatusCode::NotImplemented);
    assert(frameQualityResult.value.reason == FrameQualityReason::NotEvaluated);
    assert(!frameQualityResult.value.usable());

    int cpuToken = 0;
    int sourceToken = 0;
    FrameIngressInput ingressInput;
    ingressInput.frameId = 31;
    ingressInput.timestampNs = 1234567;
    ingressInput.surfaceSource = &cpuToken;
    ingressInput.sourceKind = SurfaceSourceKind::Synthetic;
    ingressInput.width = 320;
    ingressInput.height = 240;
    ingressInput.sourceOwnerToken = &sourceToken;

    FrameIngressStage ingress;
    auto ingressResult = ingress.buildSurfaceFrame(ingressInput);
    assert(ingressResult);

    ComputeContext context;
    PreprocessInput preprocessInput;
    preprocessInput.frame = &ingressResult.value;
    preprocessInput.context = context;
    preprocessInput.requestFrameQuality = true;

    ContractRejectingPreprocessStage rejectingPreprocessStage;
    auto preprocessResult = rejectingPreprocessStage.run(preprocessInput);
    assert(!preprocessResult);
    assert(preprocessResult.code == TrackingStatusCode::NotImplemented);
    assert(preprocessResult.error.module == "ContractRejectingPreprocessStage");
    assert(preprocessResult.value.frameId == 31);
    assert(preprocessResult.value.status == TrackingStatusCode::NotImplemented);
    assert(preprocessResult.value.residency == FrameResidency::HostOnly);
    assert(preprocessResult.value.qualityRequest.frameId == 31);
    assert(preprocessResult.value.qualityRequest.requireCpuView);
    assert(!preprocessResult.value.hasMaskView);
    assert(!preprocessResult.value.hasDepthView);
    assert(!preprocessResult.value.hasNormalView);

    PreprocessInput missingFramePreprocessInput;
    auto missingFramePreprocessResult = rejectingPreprocessStage.run(missingFramePreprocessInput);
    assert(!missingFramePreprocessResult);
    assert(missingFramePreprocessResult.code == TrackingStatusCode::InvalidInput);

    PassThroughPreprocessStage passThroughPreprocessStage;
    auto passThroughMissingFrame = passThroughPreprocessStage.run(missingFramePreprocessInput);
    assert(!passThroughMissingFrame);
    assert(passThroughMissingFrame.code == TrackingStatusCode::InvalidInput);
    assert(passThroughMissingFrame.error.module == "PassThroughPreprocessStage");
    assert(passThroughMissingFrame.value.status == TrackingStatusCode::NotImplemented);
    assert(passThroughMissingFrame.value.frameId == -1);

    ContractRejectingSurfacePoseProvider rejectingSurfacePoseProvider;
    auto rejectingSurfacePoseCandidates =
        rejectingSurfacePoseProvider.estimateCandidates({});
    assert(!rejectingSurfacePoseCandidates);
    assert(rejectingSurfacePoseCandidates.code == TrackingStatusCode::InvalidInput);
    assert(rejectingSurfacePoseCandidates.error.module ==
           "ContractRejectingSurfacePoseProvider");
    assert(rejectingSurfacePoseCandidates.value.empty());

    ReferenceRequest referenceRequest;
    referenceRequest.frameId = 31;
    referenceRequest.predictedPoseValid = true;
    referenceRequest.source = ReferenceSource::TsdfRaycast;

    ReferenceQuality defaultReferenceQuality;
    assert(!defaultReferenceQuality.usable());

    ContractRejectingReferenceProvider rejectingReferenceProvider;
    auto referenceResult = rejectingReferenceProvider.buildReference(referenceRequest);
    assert(!referenceResult);
    assert(referenceResult.code == TrackingStatusCode::NotImplemented);
    assert(referenceResult.error.module == "ContractRejectingReferenceProvider");

    MotionPriorCandidate lkPriorCandidate;
    lkPriorCandidate.source = MotionPriorSource::Lk;
    lkPriorCandidate.poseValid = true;
    lkPriorCandidate.confidence = 0.75;
    lkPriorCandidate.inlierRatio = 0.5;
    assert(lkPriorCandidate.usable());

    MotionPriorRequest priorRequest;
    priorRequest.frameId = 31;
    priorRequest.allowParticleFallback = true;
    priorRequest.useLkCandidate = true;

    ContractRejectingMotionPriorEstimator rejectingPrior;
    auto priorResult = rejectingPrior.estimate(priorRequest);
    assert(!priorResult);
    assert(priorResult.code == TrackingStatusCode::NotImplemented);
    assert(priorResult.error.module == "ContractRejectingMotionPriorEstimator");
    assert(priorResult.value.empty());

    AlignmentRequest alignmentRequest;
    alignmentRequest.frameId = 31;
    alignmentRequest.priorSource = MotionPriorSource::Lk;
    alignmentRequest.referenceSource = ReferenceSource::TsdfRaycast;

    AlignmentResult defaultAlignmentResult;
    assert(!defaultAlignmentResult.stable);
    assert(defaultAlignmentResult.status == TrackingStatusCode::NotImplemented);

    ContractRejectingFineAligner rejectingAligner;
    auto alignResult = rejectingAligner.align(alignmentRequest);
    assert(!alignResult);
    assert(alignResult.code == TrackingStatusCode::NotImplemented);
    assert(alignResult.error.module == "ContractRejectingFineAligner");

    CoarseAlignmentRequest coarseRequest;
    coarseRequest.frameId = 15;
    ContractRejectingCoarseAligner rejectingCoarseAligner;
    auto coarseResult = rejectingCoarseAligner.align(coarseRequest);
    assert(!coarseResult);
    assert(coarseResult.code == TrackingStatusCode::NotImplemented);
    assert(coarseResult.value.frameId == 15);
    assert(coarseResult.error.module == "ContractRejectingCoarseAligner");

    ValidationInput validationInput;
    validationInput.frameId = 31;
    validationInput.alignment = defaultAlignmentResult;
    validationInput.referenceQuality = defaultReferenceQuality;
    validationInput.priorCandidates.push_back(lkPriorCandidate);

    ContractRejectingPoseValidator rejectingValidator;
    auto validationResult = rejectingValidator.decide(validationInput);
    assert(!validationResult);
    assert(validationResult.code == TrackingStatusCode::NotImplemented);
    assert(validationResult.error.module == "ContractRejectingPoseValidator");
    assert(validationResult.value.frameId == 31);
    assert(validationResult.value.type == TrackingDecisionType::Dropped);
    assert(validationResult.value.reason == TrackingRiskReason::LegacyFailure);

    ReferenceQuality referenceQuality;
    referenceQuality.validCount = 1024;
    referenceQuality.overlap = 0.8;

    ReferenceResult initializerReference;
    initializerReference.frameId = 31;
    initializerReference.source = ReferenceSource::TsdfRaycast;
    initializerReference.quality = referenceQuality;

    MotionPriorCandidate priorCandidate;
    priorCandidate.source = MotionPriorSource::ParticleFallback;
    priorCandidate.poseValid = true;
    priorCandidate.confidence = 0.75;

    FrameQuality initializerFrameQuality;
    initializerFrameQuality.frameId = 31;
    initializerFrameQuality.status = TrackingStatusCode::NotImplemented;
    initializerFrameQuality.reason = FrameQualityReason::NotEvaluated;

    PoseInitializerInput initializerInput;
    initializerInput.frameId = 31;
    initializerInput.reference = initializerReference;
    initializerInput.priorCandidates.push_back(priorCandidate);
    initializerInput.frameQuality = initializerFrameQuality;

    ContractRejectingPoseInitializer rejectingPoseInitializer;
    auto initializerResult = rejectingPoseInitializer.select(initializerInput);
    assert(!initializerResult);
    assert(initializerResult.code == TrackingStatusCode::NotImplemented);
    assert(initializerResult.error.module == "ContractRejectingPoseInitializer");
    assert(initializerResult.value.frameId == 31);
    assert(initializerResult.value.status == TrackingStatusCode::NotImplemented);
    assert(!initializerResult.value.poseValid);
    assert(initializerResult.value.selectedPriorSource == MotionPriorSource::None);
    assert(initializerResult.value.referenceSource == ReferenceSource::TsdfRaycast);

    TrackingPipelineInput pipelineInput;
    pipelineInput.frame = &ingressResult.value;
    pipelineInput.context = context;

    ContractRejectingPreprocessStage rejectingPipelinePreprocess;
    ContractRejectingFrameQualityEvaluator rejectingPipelineQuality;
    ContractRejectingReferenceProvider rejectingPipelineReference;
    ContractRejectingCoarseAligner rejectingPipelineCoarse;
    ContractRejectingMotionPriorEstimator rejectingPipelinePrior;
    ContractRejectingPoseInitializer rejectingPipelineInitializer;
    ContractRejectingFineAligner rejectingPipelineAligner;
    ContractRejectingPoseValidator rejectingPipelineValidator;
    ContractRejectingReLOCAdapter rejectingPipelineReloc;
    ContractRejectingStateCommitStage rejectingPipelineCommit;
    CollectingTrackingMetricsSink rejectingPipelineMetrics;
    CollectingResultPublisher rejectingPipelinePublisher;
    OptimizationScheduler rejectingPipelineScheduler;

    BasicTrackingPipeline rejectingPipeline(rejectingPipelinePreprocess,
                                            rejectingPipelineQuality,
                                            rejectingPipelineReference,
                                            rejectingPipelineCoarse,
                                            rejectingPipelinePrior,
                                            rejectingPipelineInitializer,
                                            rejectingPipelineAligner,
                                            rejectingPipelineValidator,
                                            rejectingPipelineReloc,
                                            rejectingPipelineCommit,
                                            rejectingPipelineMetrics,
                                            rejectingPipelinePublisher,
                                            rejectingPipelineScheduler);
    auto rejectingResult = rejectingPipeline.process(pipelineInput);
    assert(!rejectingResult);
    assert(rejectingResult.code == TrackingStatusCode::NotImplemented);
    assert(rejectingResult.error.module == "BasicTrackingPipeline");
    assert(rejectingResult.value.frameId == 31);
    assert(!rejectingResult.value.completed);
    assert(rejectingResult.value.decision.type == TrackingDecisionType::Dropped);
    assert(hasStageStatus(rejectingResult.value.stageStatuses,
                          TrackingPipelineStage::Preprocess,
                          TrackingStatusCode::NotImplemented));
    assert(hasStageStatus(rejectingResult.value.stageStatuses,
                          TrackingPipelineStage::FrameQuality,
                          TrackingStatusCode::NotImplemented));
    assert(hasStageStatus(rejectingResult.value.stageStatuses,
                          TrackingPipelineStage::Reference,
                          TrackingStatusCode::NotImplemented));
    assert(hasStageStatus(rejectingResult.value.stageStatuses,
                          TrackingPipelineStage::MotionPrior,
                          TrackingStatusCode::NotImplemented));
    assert(hasStageStatus(rejectingResult.value.stageStatuses,
                          TrackingPipelineStage::PoseInitializer,
                          TrackingStatusCode::NotImplemented));
    assert(hasStageStatus(rejectingResult.value.stageStatuses,
                          TrackingPipelineStage::FineAlign,
                          TrackingStatusCode::NotImplemented));
    assert(hasStageStatus(rejectingResult.value.stageStatuses,
                          TrackingPipelineStage::PoseValidate,
                          TrackingStatusCode::NotImplemented));
    assert(hasStageStatus(rejectingResult.value.stageStatuses,
                          TrackingPipelineStage::OptimizationScheduler,
                          TrackingStatusCode::Ok));
    assert(hasStageStatus(rejectingResult.value.stageStatuses,
                          TrackingPipelineStage::Metrics,
                          TrackingStatusCode::Ok));
    assert(hasStageStatus(rejectingResult.value.stageStatuses,
                          TrackingPipelineStage::ResultPublisher,
                          TrackingStatusCode::Ok));
    assert(rejectingPipelineScheduler.eventCount() == 1);
    assert(rejectingPipelineScheduler.events().back().type == OptimizationEventType::TrackingRisk);
    assert(rejectingPipelineScheduler.events().back().frameId == 31);
    assert(rejectingPipelineMetrics.frameSummaryCount() == 1);
    assert(rejectingPipelineMetrics.stageLogCount() == rejectingResult.value.stageStatuses.size());
    assert(rejectingPipelinePublisher.publishCount() == 1);
    assert(rejectingPipelinePublisher.emittedCallbackCount() == 0);

    const auto diagnostics = makeRejectingContractFrameSourceDiagnostics();
    TrackingFacade summaryFacade;
    StreamingTrackingMetricsSink summaryMetrics;
    StreamingResultPublisher summaryPublisher;
    OptimizationScheduler summaryScheduler;
    assert(summaryFacade.installSessionServices(summaryMetrics,
                                                summaryPublisher,
                                                summaryScheduler,
                                                &summaryMetrics,
                                                &summaryPublisher) == TrackingStatusCode::Ok);
    assert(summaryFacade.publishFrameSourceSummary(diagnostics) == TrackingStatusCode::Ok);
    const auto summaryFacadeSnapshot = summaryFacade.snapshotSummary();
    assert(summaryFacadeSnapshot.lifecycleState == ScanLifecycleState::Idle);
    assert(summaryFacadeSnapshot.frameSourceSummaryCount == 1);
    assert(summaryMetrics.hasLastFrameSourceSummary());
    assert(summaryMetrics.lastFrameSourceSummary().diagnostics.frameCount == 3);
    assert(summaryMetrics.lastFrameSourceSummary().diagnostics.surfaceTensorCount == 1);
}

} // namespace aidite::slam::tracking_v3::tests
