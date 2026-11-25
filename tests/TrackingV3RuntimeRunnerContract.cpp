#include "TrackingV3RuntimeRunnerContract.h"

#include "TrackingV3/FrameIngressStage.h"
#include "TrackingV3/Metrics/CollectingTrackingMetricsSink.h"
#include "TrackingV3/Pipeline/TrackingPipeline.h"
#include "TrackingV3/Runner/TrackingV3ContractRunner.h"
#include "TrackingV3/Runner/TrackingV3ContractRunnerCli.h"
#include "TrackingV3/Runtime/SourceDrivenTrackingRuntime.h"
#include "TrackingV3/Runtime/TrackingV3ComponentGraph.h"
#include "TrackingV3/Source/ScannerSurfaceFrameSource.h"
#include "TrackingV3/Source/SyntheticSurfaceFrameSource.h"
#include "TrackingV3/Surface/ScannerSurfaceFrameAdapter.h"
#include "TrackingV3/Surface/SparseFrameInput.h"
#include "TrackingV3/TrackingFacade.h"
#include "TrackingV3/TrackingSession.h"

#ifdef NDEBUG
#undef NDEBUG
#endif
#include <algorithm>
#include <cassert>
#include <iostream>
#include <memory>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

namespace aidite::slam::tracking_v3::tests {
namespace {

TrackingPipelineResult makeContractTestPipelineResult(const TrackingPipelineInput& input,
                                                      TrackingStatusCode status)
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
    result.stageStatuses.push_back({TrackingPipelineStage::Pipeline, status});
    return result;
}

class ContractTestRejectingPipeline final : public TrackingPipeline {
public:
    TrackingResult<TrackingPipelineResult> process(const TrackingPipelineInput& input) override
    {
        if (input.frame == nullptr) {
            auto failure = TrackingResult<TrackingPipelineResult>::failure(
                TrackingStatusCode::InvalidInput,
                "ContractTestRejectingPipeline",
                "test pipeline input frame is missing");
            failure.value = makeContractTestPipelineResult(input, TrackingStatusCode::InvalidInput);
            return failure;
        }

        auto failure = TrackingResult<TrackingPipelineResult>::failure(
            TrackingStatusCode::NotImplemented,
            "ContractTestRejectingPipeline",
            "test installs an explicit rejecting pipeline");
        failure.value = makeContractTestPipelineResult(input, TrackingStatusCode::NotImplemented);
        return failure;
    }
};

class ContractTestPayloadFreeInvalidInputPipeline final : public TrackingPipeline {
public:
    TrackingResult<TrackingPipelineResult> process(const TrackingPipelineInput&) override
    {
        return TrackingResult<TrackingPipelineResult>::failure(
            TrackingStatusCode::InvalidInput,
            "ContractTestPayloadFreeInvalidInputPipeline",
            "test pipeline rejects without an in-band result payload");
    }
};

class ContractTestRecoverableInvalidInputPipeline final : public TrackingPipeline {
public:
    TrackingResult<TrackingPipelineResult> process(const TrackingPipelineInput& input) override
    {
        auto failure = TrackingResult<TrackingPipelineResult>::failure(
            TrackingStatusCode::InvalidInput,
            "ContractTestRecoverableInvalidInputPipeline",
            "test pipeline reports an in-band recoverable rejected frame");
        failure.value = makeContractTestPipelineResult(input, TrackingStatusCode::InvalidInput);
        failure.value.decision.type = TrackingDecisionType::RejectedRecoverable;
        failure.value.decision.reason = TrackingRiskReason::LowCorrespondence;
        return failure;
    }
};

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

// Analytic fixture with known camera motion. No pose is supplied to tracking.
class MovingPackedFixture final : public SurfaceFrameSource {
public:
    TrackingResult<SurfaceFrameSourceOutput> nextFrame() override
    {
        using Result = TrackingResult<SurfaceFrameSourceOutput>;
        if (index_ == 2) {
            return Result::success({});
        }
        const Eigen::Vector3f cameraPosition = static_cast<float>(index_) * cameraStep();
        std::vector<SparsePoint> points;
        for (int iy = 0; iy < 10; ++iy) {
            for (int ix = 0; ix < 14; ++ix) {
                const auto x = static_cast<float>(ix);
                const auto y = static_cast<float>(iy);
                const float px = (x - 6.5F) * 1.35F + 0.012F * x * y - cameraPosition.x();
                const float py = (y - 4.5F) * 1.42F + 0.009F * x * x - cameraPosition.y();
                const float pz = 101.0F + 0.019F * x * x + 0.025F * y * y + 0.007F * x * y - cameraPosition.z();
                points.push_back({px, py, pz, 212.0F + 2000.0F * px / pz,
                                  200.0F + 2000.0F * py / pz,
                                  static_cast<uint32_t>(2 + (ix % 4))});
            }
        }
        const int id = 11 + index_++;
        const SparseFrameInput input{points.data(), points.size(), id,
                                     static_cast<uint64_t>(1000 + id), "synthetic-packed-motion", false};
        auto built = buildSparseSurfaceFrame(input);
        assert(built && built.value.stats.retainedPoints == points.size());
        return Result::success({std::move(built.value.frame), id});
    }

    static Eigen::Vector3f cameraStep() { return {0.24F, -0.11F, 0.17F}; }

private:
    int index_ = 0;
};

void runMovingPackedFixtureContract()
{
    TrackingFacade facade;
    TrackingV3ComponentGraphOptions options;
    assert(!options.fineAlignerOptions.fallbackToPointToPoint);
    TrackingV3ComponentGraph graph(facade, options);
    CollectingTrackingMetricsSink metrics;
    StreamingResultPublisher publisher;
    OptimizationScheduler scheduler;
    assert(graph.install(facade, metrics, publisher, scheduler, nullptr, &publisher));
    assert(facade.setOptimizationMode(OptimizationMode::Mode00) == TrackingStatusCode::Ok);
    MovingPackedFixture source;
    const auto result = SourceDrivenTrackingRuntime{}.run(facade, source, graph.sessionComputeContext());
    assert(result && result.value.sourceDiagnostics.frameCount == 2U);
    const auto records = facade.acceptedFrames().committedRecords();
    std::cout << "Synthetic packed motion: committed=" << records.size() << std::endl;
    assert(records.size() == 2U);
    assert(records[0].frameId == 11 && records[0].mapRequest.bootstrapFrame);
    const auto& tracked = records[1];
    assert(tracked.frameId == 12 && tracked.commitOrdinal == 2U && !tracked.mapRequest.bootstrapFrame);
    assert(tracked.frame.source().burstId == 1012U && tracked.frame.extent().packedCount == 140);
    assert(!tracked.frame.storage().hasTensor(SurfaceAttributeKey::Normals));
    assert(tracked.metrics.referenceSource == ReferenceSource::ProjectiveMapAssociation);
    assert(tracked.metrics.correspondenceCount >= options.poseValidatorOptions.minCorrespondenceCount);
    const float translationError = (tracked.pose.block<3, 1>(0, 3) - MovingPackedFixture::cameraStep()).norm();
    assert(translationError < 0.01F);
    assert((tracked.pose.block<3, 3>(0, 0) - Eigen::Matrix3f::Identity()).norm() < 0.001F);
    assert(graph.pointMap().integratedFrameCount() == 2);
    const auto& diagnostics = graph.fineAligner().frameDiagnostics();
    assert(std::any_of(diagnostics.begin(), diagnostics.end(), [&](const auto& d) {
        return d.frameId == tracked.frameId && d.iterationCount > 0 &&
            d.pointToPointFallbackUsed && !d.pointToPlaneUsed;
    }));
    std::cout << "Synthetic packed motion: sourceId=" << tracked.frameId
              << " correspondenceCount=" << tracked.metrics.correspondenceCount
              << " translationErrorMm=" << translationError << '\n';
}

} // namespace

void runTrackingV3RuntimeRunnerContract()
{
    runMovingPackedFixtureContract();
    ComputeContext context;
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

    TrackingSession pipelineSession;
    auto missingSessionPipelineResult = pipelineSession.processFrame(ingressInput, context);
    assert(!missingSessionPipelineResult);
    assert(missingSessionPipelineResult.code == TrackingStatusCode::InvalidInput);
    assert(pipelineSession.processedFrameCount() == 0);
    assert(!pipelineSession.hasPipeline());
    assert(pipelineSession.installPipeline(std::make_unique<ContractTestRejectingPipeline>()) ==
           TrackingStatusCode::Ok);
    assert(pipelineSession.hasPipeline());
    auto sessionPipelineResult = pipelineSession.processFrame(ingressInput, context);
    assert(!sessionPipelineResult);
    assert(sessionPipelineResult.code == TrackingStatusCode::NotImplemented);
    assert(sessionPipelineResult.value.frameId == 31);
    assert(sessionPipelineResult.value.status == TrackingStatusCode::NotImplemented);
    assert(pipelineSession.processedFrameCount() == 1);
    assert(pipelineSession.lastFrameId() == 31);

    auto invalidIngressInput = ingressInput;
    invalidIngressInput.width = 0;
    auto invalidIngressResult = pipelineSession.processFrame(invalidIngressInput, context);
    assert(!invalidIngressResult);
    assert(invalidIngressResult.code == TrackingStatusCode::InvalidInput);
    assert(invalidIngressResult.error.module == "TrackingSession");
    assert(pipelineSession.processedFrameCount() == 1);
    assert(pipelineSession.lastFrameId() == 31);

    TrackingFacade frameFacade;
    StreamingTrackingMetricsSink frameMetrics;
    StreamingResultPublisher framePublisher;
    OptimizationScheduler frameScheduler;
    assert(frameFacade.installSessionServices(frameMetrics,
                                              framePublisher,
                                              frameScheduler,
                                              &frameMetrics,
                                              &framePublisher) == TrackingStatusCode::Ok);
    assert(frameFacade.installPipeline(std::make_unique<ContractTestRejectingPipeline>()) ==
           TrackingStatusCode::Ok);
    auto idleFacadeFrameResult = frameFacade.processFrame(ingressInput, context);
    assert(!idleFacadeFrameResult);
    assert(idleFacadeFrameResult.code == TrackingStatusCode::InvalidInput);
    assert(idleFacadeFrameResult.error.module == "TrackingFacade");
    assert(!frameFacade.canAcceptFrameInput());
    assert(frameFacade.session().processedFrameCount() == 0);

    assert(frameFacade.init() == TrackingStatusCode::Ok);
    assert(frameFacade.setOptimizationMode(OptimizationMode::Mode11) == TrackingStatusCode::Ok);
    assert(frameScheduler.mode() == OptimizationMode::Mode11);
    assert(frameFacade.start() == TrackingStatusCode::Ok);
    assert(frameFacade.canAcceptFrameInput());
    auto facadeFrameResult = frameFacade.processFrame(ingressInput, context);
    assert(!facadeFrameResult);
    assert(facadeFrameResult.code == TrackingStatusCode::NotImplemented);
    assert(facadeFrameResult.value.frameId == 31);
    assert(frameFacade.lifecycleState() == ScanLifecycleState::Running);
    assert(frameFacade.session().processedFrameCount() == 1);
    assert(frameFacade.session().lastFrameId() == 31);

    assert(!facadeFrameResult.value.completed);
    assert(hasStageStatus(facadeFrameResult.value.stageStatuses,
                          TrackingPipelineStage::Pipeline,
                          TrackingStatusCode::NotImplemented));
    assert(frameScheduler.eventCount() == 0);
    assert(frameMetrics.frameSummaryCount() == 0);
    assert(frameMetrics.frameSourceSummaryCount() == 0);
    assert(framePublisher.publishCount() == 0);
    assert(frameFacade.session().processedFrameCount() == 1);
    assert(frameFacade.session().lastFrameId() == 31);
    const auto frameFacadeSnapshot = frameFacade.snapshotSummary();
    assert(frameFacadeSnapshot.lifecycleState == ScanLifecycleState::Running);
    assert(frameFacadeSnapshot.optimizationMode == OptimizationMode::Mode11);
    assert(frameFacadeSnapshot.acceptingInput);
    assert(frameFacadeSnapshot.processedFrameCount == 1);
    assert(frameFacadeSnapshot.lastFrameId == 31);
    assert(frameFacadeSnapshot.frameSummaryCount == 0);
    assert(frameFacadeSnapshot.frameSourceSummaryCount == 0);

    SyntheticSurfaceFrameSource facadeSurfaceSource({{301, 301000000, 11, 7}});
    auto facadeSourceFrame = facadeSurfaceSource.nextFrame();
    assert(facadeSourceFrame);
    assert(facadeSourceFrame.value.frame.has_value());
    assert(facadeSourceFrame.value.frameId == 301);

    TrackingFacade idleSurfaceFacade;
    auto idleSurfaceFacadeFrameResult =
        idleSurfaceFacade.processFrame(*facadeSourceFrame.value.frame, context);
    assert(!idleSurfaceFacadeFrameResult);
    assert(idleSurfaceFacadeFrameResult.code == TrackingStatusCode::InvalidInput);
    assert(idleSurfaceFacadeFrameResult.error.module == "TrackingFacade");
    assert(!idleSurfaceFacade.canAcceptFrameInput());
    assert(idleSurfaceFacade.session().processedFrameCount() == 0);

    TrackingFacade surfaceFacade;
    StreamingTrackingMetricsSink surfaceMetrics;
    StreamingResultPublisher surfacePublisher;
    OptimizationScheduler surfaceScheduler;
    assert(surfaceFacade.installSessionServices(surfaceMetrics,
                                                surfacePublisher,
                                                surfaceScheduler,
                                                &surfaceMetrics,
                                                &surfacePublisher) == TrackingStatusCode::Ok);
    assert(surfaceFacade.installPipeline(std::make_unique<ContractTestRejectingPipeline>()) ==
           TrackingStatusCode::Ok);
    assert(surfaceFacade.init() == TrackingStatusCode::Ok);
    assert(surfaceFacade.start() == TrackingStatusCode::Ok);
    auto surfaceFacadeFrameResult = surfaceFacade.processFrame(*facadeSourceFrame.value.frame, context);
    assert(!surfaceFacadeFrameResult);
    assert(surfaceFacadeFrameResult.code == TrackingStatusCode::NotImplemented);
    assert(surfaceFacadeFrameResult.value.frameId == 301);
    assert(surfaceFacade.session().processedFrameCount() == 1);
    assert(surfaceFacade.session().lastFrameId() == 301);
    assert(surfaceFacade.stop() == TrackingStatusCode::Ok);
    assert(!surfaceFacade.canAcceptFrameInput());
    assert(surfaceFacade.session().cancelCount() == 1);
    const auto surfaceFacadeSnapshot = surfaceFacade.snapshotSummary();
    assert(surfaceFacadeSnapshot.lifecycleState == ScanLifecycleState::Idle);
    assert(surfaceFacadeSnapshot.processedFrameCount == 1);
    assert(surfaceFacadeSnapshot.lastFrameId == 301);
    assert(surfaceFacadeSnapshot.frameSourceSummaryCount == 0);

    TrackingFacade runtimeFacade;
    StreamingTrackingMetricsSink runtimeMetrics;
    StreamingResultPublisher runtimePublisher;
    OptimizationScheduler runtimeScheduler;
    assert(runtimeFacade.installSessionServices(runtimeMetrics,
                                                runtimePublisher,
                                                runtimeScheduler,
                                                &runtimeMetrics,
                                                &runtimePublisher) == TrackingStatusCode::Ok);
    assert(runtimeFacade.setOptimizationMode(OptimizationMode::Mode10) == TrackingStatusCode::Ok);
    assert(runtimeFacade.installPipeline(std::make_unique<ContractTestRejectingPipeline>()) ==
           TrackingStatusCode::Ok);
    SyntheticSurfaceFrameSource runtimeSource({{401, 401000000, 8, 6},
                                               {402, 402000000, 9, 7}});
    SourceDrivenTrackingRuntime runtime;
    auto runtimeRunResult = runtime.run(runtimeFacade, runtimeSource, context);
    assert(runtimeRunResult);
    assert(runtimeRunResult.value.initStatus == TrackingStatusCode::Ok);
    assert(runtimeRunResult.value.startStatus == TrackingStatusCode::Ok);
    assert(runtimeRunResult.value.frameStatus == TrackingStatusCode::NotImplemented);
    assert(runtimeRunResult.value.stopStatus == TrackingStatusCode::Ok);
    assert(runtimeRunResult.value.frameId == 402);
    assert(runtimeRunResult.value.sourceDiagnostics.frameCount == 2);
    assert(runtimeRunResult.value.sourceDiagnostics.exhaustedCount == 1);
    assert(runtimeRunResult.value.sourceDiagnostics.syntheticCount == 2);
    assert(runtimeRunResult.value.facadeSummary.optimizationMode == OptimizationMode::Mode10);
    assert(runtimeRunResult.value.facadeSummary.processedFrameCount == 2);
    assert(runtimeRunResult.value.facadeSummary.lastFrameId == 402);
    assert(runtimeRunResult.value.facadeSummary.schedulerEventCount == 1);
    assert(runtimeRunResult.value.facadeSummary.trackingRiskEventCount == 0);
    assert(runtimeRunResult.value.facadeSummary.stopEventCount == 1);
    assert(runtimeRunResult.value.facadeSummary.cancelCount == 1);
    assert(runtimeRunResult.value.facadeSummary.frameSummaryCount == 0);
    assert(runtimeRunResult.value.facadeSummary.frameSourceSummaryCount == 1);
    assert(runtimeRunResult.value.facadeSummary.publishCount == 0);
    assert(runtimeFacade.lifecycleState() == ScanLifecycleState::Idle);

    TrackingFacade recoverableInvalidRuntimeFacade;
    StreamingTrackingMetricsSink recoverableInvalidRuntimeMetrics;
    StreamingResultPublisher recoverableInvalidRuntimePublisher;
    OptimizationScheduler recoverableInvalidRuntimeScheduler;
    assert(recoverableInvalidRuntimeFacade.installSessionServices(
               recoverableInvalidRuntimeMetrics,
               recoverableInvalidRuntimePublisher,
               recoverableInvalidRuntimeScheduler,
               &recoverableInvalidRuntimeMetrics,
               &recoverableInvalidRuntimePublisher) == TrackingStatusCode::Ok);
    assert(recoverableInvalidRuntimeFacade.installPipeline(
               std::make_unique<ContractTestRecoverableInvalidInputPipeline>()) ==
           TrackingStatusCode::Ok);
    SyntheticSurfaceFrameSource recoverableInvalidRuntimeSource({{431, 431000000, 8, 6},
                                                                 {432, 432000000, 9, 7}});
    auto recoverableInvalidRuntimeResult =
        runtime.run(recoverableInvalidRuntimeFacade, recoverableInvalidRuntimeSource, context);
    assert(recoverableInvalidRuntimeResult);
    assert(recoverableInvalidRuntimeResult.value.frameStatus ==
           TrackingStatusCode::InvalidInput);
    assert(!recoverableInvalidRuntimeResult.value.frameCompleted);
    assert(recoverableInvalidRuntimeResult.value.frameId == 432);
    assert(recoverableInvalidRuntimeResult.value.sourceDiagnostics.frameCount == 2);
    assert(recoverableInvalidRuntimeResult.value.sourceDiagnostics.failureCount == 0);
    assert(recoverableInvalidRuntimeFacade.lifecycleState() == ScanLifecycleState::Idle);
    assert(recoverableInvalidRuntimeFacade.session().processedFrameCount() == 2);

    TrackingFacade payloadFreeInvalidRuntimeFacade;
    StreamingTrackingMetricsSink payloadFreeInvalidRuntimeMetrics;
    StreamingResultPublisher payloadFreeInvalidRuntimePublisher;
    OptimizationScheduler payloadFreeInvalidRuntimeScheduler;
    assert(payloadFreeInvalidRuntimeFacade.installSessionServices(payloadFreeInvalidRuntimeMetrics,
                                                                  payloadFreeInvalidRuntimePublisher,
                                                                  payloadFreeInvalidRuntimeScheduler,
                                                                  &payloadFreeInvalidRuntimeMetrics,
                                                                  &payloadFreeInvalidRuntimePublisher) ==
           TrackingStatusCode::Ok);
    assert(payloadFreeInvalidRuntimeFacade.installPipeline(
               std::make_unique<ContractTestPayloadFreeInvalidInputPipeline>()) ==
           TrackingStatusCode::Ok);
    SyntheticSurfaceFrameSource payloadFreeInvalidRuntimeSource({{451, 451000000, 8, 6}});
    auto payloadFreeInvalidRuntimeResult =
        runtime.run(payloadFreeInvalidRuntimeFacade, payloadFreeInvalidRuntimeSource, context);
    assert(!payloadFreeInvalidRuntimeResult);
    assert(payloadFreeInvalidRuntimeResult.code == TrackingStatusCode::InvalidInput);
    assert(payloadFreeInvalidRuntimeResult.error.module == "SourceDrivenTrackingRuntime");
    assert(payloadFreeInvalidRuntimeResult.error.reason ==
           "test pipeline rejects without an in-band result payload");
    assert(payloadFreeInvalidRuntimeFacade.lifecycleState() == ScanLifecycleState::Idle);
    assert(payloadFreeInvalidRuntimeFacade.session().processedFrameCount() == 1);
    assert(payloadFreeInvalidRuntimeFacade.session().lastFrameId() == 451);
    assert(payloadFreeInvalidRuntimeMetrics.frameSourceSummaryCount() == 1);

    TrackingV3ContractRunner sequenceRunner(OptimizationMode::Mode01);
    std::vector<TrackingV3ContractFrameSpec> contractSequence;
    contractSequence.push_back({101, 101000000, 8, 6});
    contractSequence.push_back({102, 102000000, 9, 7});
    contractSequence.push_back({103, 103000000, 10, 8});

    auto contractSequenceResult = sequenceRunner.runSequence(contractSequence, context);
    assert(contractSequenceResult);
    assert(contractSequenceResult.value.initStatus == TrackingStatusCode::Ok);
    assert(contractSequenceResult.value.startStatus == TrackingStatusCode::Ok);
    assert(contractSequenceResult.value.frameStatus == TrackingStatusCode::NotImplemented);
    assert(contractSequenceResult.value.stopStatus == TrackingStatusCode::Ok);
    assert(!contractSequenceResult.value.frameCompleted);
    assert(contractSequenceResult.value.frameId == 103);
    assert(contractSequenceResult.value.processedFrameCount == 3);
    assert(contractSequenceResult.value.lastFrameId == 103);
    assert(contractSequenceResult.value.optimizationMode == OptimizationMode::Mode01);
    assert(contractSequenceResult.value.historySize == 0);
    assert(contractSequenceResult.value.sourceDiagnostics.frameCount == 3);
    assert(contractSequenceResult.value.sourceDiagnostics.exhaustedCount == 1);
    assert(contractSequenceResult.value.sourceDiagnostics.failureCount == 0);
    assert(contractSequenceResult.value.sourceDiagnostics.syntheticCount == 3);
    assert(contractSequenceResult.value.sourceDiagnostics.legacyPointCount == 0);
    assert(contractSequenceResult.value.sourceDiagnostics.legacyRangeCount == 0);
    assert(contractSequenceResult.value.sourceDiagnostics.countFor(SurfaceSourceKind::Synthetic) == 3);
    assert(contractSequenceResult.value.schedulerEventCount == 1);
    assert(contractSequenceResult.value.trackingRiskEventCount == 0);
    assert(contractSequenceResult.value.frameAcceptedEventCount == 0);
    assert(contractSequenceResult.value.stopEventCount == 1);
    assert(contractSequenceResult.value.frameSummaryCount == 0);
    assert(contractSequenceResult.value.frameSourceSummaryCount == 1);
    assert(contractSequenceResult.value.publishCount == 0);
    assert(sequenceRunner.facade().lifecycleState() == ScanLifecycleState::Idle);

    TrackingV3ContractRunner emptySequenceRunner;
    std::vector<TrackingV3ContractFrameSpec> emptyContractSequence;
    auto emptyContractSequenceResult = emptySequenceRunner.runSequence(emptyContractSequence, context);
    assert(!emptyContractSequenceResult);
    assert(emptyContractSequenceResult.code == TrackingStatusCode::InvalidInput);
    assert(emptyContractSequenceResult.error.module == "SourceDrivenTrackingRuntime");
    assert(!emptyContractSequenceResult.error.reason.empty());
    assert(emptySequenceRunner.facade().lifecycleState() == ScanLifecycleState::Idle);

    TrackingV3ContractRunner invalidSequenceRunner;
    std::vector<TrackingV3ContractFrameSpec> invalidContractSequence;
    invalidContractSequence.push_back({201, 201000000, 8, 6});
    invalidContractSequence.push_back({202, 202000000, 0, 6});
    auto invalidContractSequenceResult = invalidSequenceRunner.runSequence(invalidContractSequence, context);
    assert(!invalidContractSequenceResult);
    assert(invalidContractSequenceResult.code == TrackingStatusCode::InvalidInput);
    assert(invalidContractSequenceResult.error.module == "SourceDrivenTrackingRuntime");
    assert(!invalidContractSequenceResult.error.reason.empty());
    assert(invalidSequenceRunner.facade().lifecycleState() == ScanLifecycleState::Idle);

    SyntheticSurfaceFrameSource contractSource({{301, 301000000, 8, 6},
                                                {302, 302000000, 9, 7}});
    TrackingV3ContractRunner sourceRunner(OptimizationMode::Mode10);
    auto sourceRunResult = sourceRunner.run(contractSource, context);
    assert(sourceRunResult);
    assert(sourceRunResult.value.frameId == 302);
    assert(sourceRunResult.value.processedFrameCount == 2);
    assert(sourceRunResult.value.lastFrameId == 302);
    assert(sourceRunResult.value.sourceDiagnostics.frameCount == 2);
    assert(sourceRunResult.value.sourceDiagnostics.exhaustedCount == 1);
    assert(sourceRunResult.value.sourceDiagnostics.failureCount == 0);
    assert(sourceRunResult.value.sourceDiagnostics.syntheticCount == 2);
    assert(sourceRunResult.value.sourceDiagnostics.legacyPointCount == 0);
    assert(sourceRunResult.value.sourceDiagnostics.legacyRangeCount == 0);
    assert(sourceRunResult.value.schedulerEventCount == 1);
    assert(sourceRunResult.value.trackingRiskEventCount == 0);
    assert(sourceRunResult.value.stopEventCount == 1);
    assert(sourceRunResult.value.frameSourceSummaryCount == 1);
    assert(sourceRunner.facade().lifecycleState() == ScanLifecycleState::Idle);

    auto exhaustedContractSource = contractSource.nextFrame();
    assert(exhaustedContractSource);
    assert(!exhaustedContractSource.value.frame.has_value());

    int scannerPointToken = 0;
    int scannerRangeToken = 0;
    int scannerOwnerToken = 0;
    ScannerSurfaceFrameAdapter scannerSurfaceAdapter;
    ScannerSurfaceFrameRequest scannerPointRequest;
    scannerPointRequest.frameId = 92;
    scannerPointRequest.timestampNs = 92000000;
    scannerPointRequest.width = 5;
    scannerPointRequest.height = 6;
    scannerPointRequest.sourceKind = SurfaceSourceKind::LegacyPointImage;
    scannerPointRequest.scannerFrame = &scannerPointToken;
    scannerPointRequest.ownerToken = &scannerOwnerToken;
    auto scannerPointSurface = scannerSurfaceAdapter.adapt(scannerPointRequest);
    assert(scannerPointSurface);
    assert(scannerPointSurface.value.frameId() == 92);
    assert(scannerPointSurface.value.extent().width == 5);
    assert(scannerPointSurface.value.extent().height == 6);
    assert(scannerPointSurface.value.source().kind == SurfaceSourceKind::LegacyPointImage);
    assert(scannerPointSurface.value.source().sourceFrame == &scannerPointToken);
    assert(scannerPointSurface.value.source().legacyFrame == &scannerPointToken);
    assert(scannerPointSurface.value.source().ownerToken == &scannerOwnerToken);

    ScannerSurfaceFrameRequest scannerRangeRequest = scannerPointRequest;
    scannerRangeRequest.frameId = 93;
    scannerRangeRequest.sourceKind = SurfaceSourceKind::LegacyRangeImage;
    scannerRangeRequest.scannerFrame = &scannerRangeToken;
    auto scannerRangeSurface = scannerSurfaceAdapter.adapt(scannerRangeRequest);
    assert(scannerRangeSurface);
    assert(scannerRangeSurface.value.frameId() == 93);
    assert(scannerRangeSurface.value.source().kind == SurfaceSourceKind::LegacyRangeImage);
    assert(scannerRangeSurface.value.source().sourceFrame == &scannerRangeToken);
    assert(scannerRangeSurface.value.source().legacyFrame == &scannerRangeToken);
    assert(scannerRangeSurface.value.source().ownerToken == &scannerOwnerToken);

    ScannerSurfaceFrameSource scannerSource({scannerPointRequest, scannerRangeRequest});
    auto scannerSourceFirst = scannerSource.nextFrame();
    assert(scannerSourceFirst);
    assert(scannerSourceFirst.value.frame.has_value());
    assert(scannerSourceFirst.value.frameId == 92);
    assert(scannerSourceFirst.value.frame->source().kind == SurfaceSourceKind::LegacyPointImage);
    assert(scannerSourceFirst.value.frame->source().ownerToken == &scannerOwnerToken);
    auto scannerSourceSecond = scannerSource.nextFrame();
    assert(scannerSourceSecond);
    assert(scannerSourceSecond.value.frame.has_value());
    assert(scannerSourceSecond.value.frameId == 93);
    assert(scannerSourceSecond.value.frame->source().kind == SurfaceSourceKind::LegacyRangeImage);
    auto scannerSourceDone = scannerSource.nextFrame();
    assert(scannerSourceDone);
    assert(!scannerSourceDone.value.frame.has_value());

    ScannerSurfaceFrameSource scannerRunSource({scannerPointRequest, scannerRangeRequest});
    TrackingV3ContractRunner scannerSourceRunner(OptimizationMode::Mode11);
    auto scannerSourceRun = scannerSourceRunner.run(scannerRunSource, context);
    assert(scannerSourceRun);
    assert(scannerSourceRun.value.sourceDiagnostics.frameCount == 2);
    assert(scannerSourceRun.value.sourceDiagnostics.exhaustedCount == 1);
    assert(scannerSourceRun.value.sourceDiagnostics.failureCount == 0);
    assert(scannerSourceRun.value.sourceDiagnostics.syntheticCount == 0);
    assert(scannerSourceRun.value.sourceDiagnostics.legacyPointCount == 1);
    assert(scannerSourceRun.value.sourceDiagnostics.legacyRangeCount == 1);
    assert(scannerSourceRun.value.sourceDiagnostics.countFor(SurfaceSourceKind::LegacyPointImage) == 1);
    assert(scannerSourceRun.value.sourceDiagnostics.countFor(SurfaceSourceKind::LegacyRangeImage) == 1);
    assert(scannerSourceRun.value.processedFrameCount == 2);
    assert(scannerSourceRun.value.lastFrameId == 93);
    assert(scannerSourceRun.value.frameSourceSummaryCount == 1);

    scannerRangeRequest.sourceKind = SurfaceSourceKind::Synthetic;
    auto scannerSyntheticSurface = scannerSurfaceAdapter.adapt(scannerRangeRequest);
    assert(!scannerSyntheticSurface);
    assert(scannerSyntheticSurface.code == TrackingStatusCode::InvalidInput);

    ScannerSurfaceFrameSource invalidScannerSource({scannerRangeRequest});
    auto invalidScannerSourceFrame = invalidScannerSource.nextFrame();
    assert(!invalidScannerSourceFrame);
    assert(invalidScannerSourceFrame.code == TrackingStatusCode::InvalidInput);
    assert(invalidScannerSourceFrame.value.frameId == 93);

    ScannerSurfaceFrameSource invalidScannerRunSource({scannerRangeRequest});
    TrackingV3ContractRunner invalidScannerRunner;
    auto invalidScannerRun = invalidScannerRunner.run(invalidScannerRunSource, context);
    assert(!invalidScannerRun);
    assert(invalidScannerRun.code == TrackingStatusCode::InvalidInput);
    assert(invalidScannerRun.error.module == "SourceDrivenTrackingRuntime");
    assert(!invalidScannerRun.error.reason.empty());
    assert(invalidScannerRunner.facade().lifecycleState() == ScanLifecycleState::Idle);

    const char* contractCliArgs[] = {
        "TrackingV3ContractRunner",
        "--frame-id",
        "86",
        "--timestamp-ns",
        "86000000",
        "--width",
        "18",
        "--height",
        "10",
        "--mode",
        "11",
    };
    std::ostringstream contractCliOut;
    std::ostringstream contractCliErr;
    const int contractCliExit =
        runTrackingV3ContractRunnerCli(static_cast<int>(sizeof(contractCliArgs) / sizeof(contractCliArgs[0])),
                                       contractCliArgs,
                                       contractCliOut,
                                       contractCliErr);
    const std::string contractCliOutput = contractCliOut.str();
    assert(contractCliExit == 0);
    assert(contractCliErr.str().empty());
    assert(contractCliOutput.find("TrackingV3ContractRunner") != std::string::npos);
    assert(contractCliOutput.find("frameId=105") != std::string::npos);
    assert(contractCliOutput.find("mode=11") != std::string::npos);
    assert(contractCliOutput.find("frameStatus=-8") != std::string::npos);
    assert(contractCliOutput.find("processedFrames=20") != std::string::npos);
    assert(contractCliOutput.find("lastFrameId=105") != std::string::npos);
    assert(contractCliOutput.find("sourceFrames=20") != std::string::npos);
    assert(contractCliOutput.find("sourceExhausted=1") != std::string::npos);
    assert(contractCliOutput.find("sourceFailures=0") != std::string::npos);
    assert(contractCliOutput.find("sourceSynthetic=20") != std::string::npos);
    assert(contractCliOutput.find("sourceLegacyPoint=0") != std::string::npos);
    assert(contractCliOutput.find("sourceLegacyRange=0") != std::string::npos);
    assert(contractCliOutput.find("events=1") != std::string::npos);
    assert(contractCliOutput.find("trackingRiskEvents=0") != std::string::npos);
    assert(contractCliOutput.find("stopEvents=1") != std::string::npos);
    assert(contractCliOutput.find("acceptedEvents=0") != std::string::npos);
    assert(contractCliOutput.find("frameSummaries=0") != std::string::npos);
    assert(contractCliOutput.find("sourceSummaries=1") != std::string::npos);
    assert(contractCliOutput.find("publishes=0") != std::string::npos);
    assert(contractCliOutput.find("realData=false") != std::string::npos);
    assert(contractCliOutput.find("legacyAlgorithm=false") != std::string::npos);

    const char* contractSequenceCliArgs[] = {
        "TrackingV3ContractRunner",
        "--frame-id",
        "120",
        "--timestamp-ns",
        "120000000",
        "--width",
        "12",
        "--height",
        "9",
        "--frames",
        "3",
        "--mode",
        "10",
    };
    std::ostringstream contractSequenceCliOut;
    std::ostringstream contractSequenceCliErr;
    const int contractSequenceCliExit = runTrackingV3ContractRunnerCli(
        static_cast<int>(sizeof(contractSequenceCliArgs) / sizeof(contractSequenceCliArgs[0])),
        contractSequenceCliArgs,
        contractSequenceCliOut,
        contractSequenceCliErr);
    const std::string contractSequenceCliOutput = contractSequenceCliOut.str();
    assert(contractSequenceCliExit == 0);
    assert(contractSequenceCliErr.str().empty());
    assert(contractSequenceCliOutput.find("frameId=122") != std::string::npos);
    assert(contractSequenceCliOutput.find("mode=10") != std::string::npos);
    assert(contractSequenceCliOutput.find("processedFrames=3") != std::string::npos);
    assert(contractSequenceCliOutput.find("lastFrameId=122") != std::string::npos);
    assert(contractSequenceCliOutput.find("sourceFrames=3") != std::string::npos);
    assert(contractSequenceCliOutput.find("sourceExhausted=1") != std::string::npos);
    assert(contractSequenceCliOutput.find("sourceSynthetic=3") != std::string::npos);
    assert(contractSequenceCliOutput.find("events=1") != std::string::npos);
    assert(contractSequenceCliOutput.find("trackingRiskEvents=0") != std::string::npos);
    assert(contractSequenceCliOutput.find("stopEvents=1") != std::string::npos);
    assert(contractSequenceCliOutput.find("frameSummaries=0") != std::string::npos);
    assert(contractSequenceCliOutput.find("sourceSummaries=1") != std::string::npos);
    assert(contractSequenceCliOutput.find("publishes=0") != std::string::npos);
    assert(contractSequenceCliOutput.find("realData=false") != std::string::npos);
    assert(contractSequenceCliOutput.find("legacyAlgorithm=false") != std::string::npos);
}

} // namespace aidite::slam::tracking_v3::tests
