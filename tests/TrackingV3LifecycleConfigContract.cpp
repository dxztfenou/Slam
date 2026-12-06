#include "TrackingV3RejectingComponents.h"
#include "TrackingV3LifecycleConfigContract.h"

#include "TrackingV3/FrameIngressStage.h"
#include "TrackingV3/Lifecycle/ScanLifecycleStateMachine.h"
#include "TrackingV3/Metrics/CollectingTrackingMetricsSink.h"
#include "TrackingV3/Optimization/OptimizationScheduler.h"
#include "TrackingV3/Pipeline/DefaultTrackingPipelineComponents.h"
#include "TrackingV3/Publish/CollectingResultPublisher.h"
#include "TrackingV3/Runtime/TrackingV3ComponentGraph.h"
#include "TrackingV3/Runtime/TrackingV3Config.h"
#include "TrackingV3/Runtime/TrackingV3SessionFactory.h"
#include "TrackingV3/TrackingFacade.h"
#include "TrackingV3/TrackingTypes.h"

#ifdef NDEBUG
#undef NDEBUG
#endif
#include <cassert>

namespace aidite::slam::tracking_v3::tests {

void runTrackingV3LifecycleConfigContract()
{
    OptimizationScheduler scheduler;
    assert(scheduler.mode() == OptimizationMode::Mode00);
    assert(scheduler.eventCount() == 0);

    TrackingFrameRecord frameRecord;
    frameRecord.frameId = 11;
    frameRecord.poseValid = true;

    TrackingDecision decision;
    decision.type = TrackingDecisionType::Accepted;
    decision.frameId = frameRecord.frameId;
    decision.reason = TrackingRiskReason::None;

    TrackingMetrics metrics;
    metrics.frameId = frameRecord.frameId;
    metrics.priorSource = MotionPriorSource::ParticleFallback;
    metrics.referenceSource = ReferenceSource::TsdfRaycast;
    metrics.riskReason = TrackingRiskReason::None;

    auto acceptedStatus = scheduler.notifyFrameAccepted(frameRecord, decision, metrics);
    assert(acceptedStatus == TrackingStatusCode::Ok);
    assert(scheduler.eventCount() == 1);
    assert(scheduler.events().back().type == OptimizationEventType::FrameAccepted);
    assert(scheduler.events().back().frameId == 11);
    assert(scheduler.events().back().mode == OptimizationMode::Mode00);

    auto setModeStatus = scheduler.setOptimizationMode(OptimizationMode::Mode11);
    assert(setModeStatus == TrackingStatusCode::Ok);
    assert(scheduler.mode() == OptimizationMode::Mode11);

    TrackingRiskEvent risk;
    risk.frameId = 12;
    risk.reason = TrackingRiskReason::LowOverlap;
    auto riskStatus = scheduler.notifyTrackingRisk(risk);
    assert(riskStatus == TrackingStatusCode::Ok);
    assert(scheduler.events().back().type == OptimizationEventType::TrackingRisk);
    assert(scheduler.events().back().mode == OptimizationMode::Mode11);
    assert(scheduler.events().back().riskReason == TrackingRiskReason::LowOverlap);

    assert(scheduler.notifyFinishRequested() == TrackingStatusCode::Ok);
    assert(scheduler.events().back().type == OptimizationEventType::FinishRequested);
    assert(scheduler.events().back().mode == OptimizationMode::Mode11);

    auto request = scheduler.pollRequest();
    assert(request);
    assert(request.value.has_value());
    assert(request.value->kind == OptimizationRequestKind::BatchEnd);
    assert(request.value->mode == OptimizationMode::Mode11);
    auto emptyRequest = scheduler.pollRequest();
    assert(emptyRequest);
    assert(!emptyRequest.value.has_value());

    assert(scheduler.notifyStopRequested() == TrackingStatusCode::Ok);
    assert(scheduler.events().back().type == OptimizationEventType::StopRequested);
    assert(scheduler.events().back().mode == OptimizationMode::Mode11);
    assert(scheduler.eventCount() == 4);

    ScanLifecycleStateMachine lifecycle;
    assert(lifecycle.state() == ScanLifecycleState::Idle);
    assert(lifecycle.transitionCount() == 0);
    assert(lifecycle.pause() == TrackingStatusCode::InvalidInput);
    assert(lifecycle.state() == ScanLifecycleState::Idle);

    assert(lifecycle.init() == TrackingStatusCode::Ok);
    assert(lifecycle.state() == ScanLifecycleState::Ready);
    assert(lifecycle.start() == TrackingStatusCode::Ok);
    assert(lifecycle.state() == ScanLifecycleState::Running);

    assert(lifecycle.start() == TrackingStatusCode::Ok);
    assert(lifecycle.state() == ScanLifecycleState::Running);

    assert(lifecycle.degrade() == TrackingStatusCode::Ok);
    assert(lifecycle.state() == ScanLifecycleState::Degraded);
    assert(lifecycle.start() == TrackingStatusCode::InvalidInput);
    assert(lifecycle.replay() == TrackingStatusCode::Ok);
    assert(lifecycle.state() == ScanLifecycleState::Running);

    assert(lifecycle.pause() == TrackingStatusCode::Ok);
    assert(lifecycle.state() == ScanLifecycleState::Paused);
    assert(lifecycle.finish(3000) == TrackingStatusCode::Ok);
    assert(lifecycle.state() == ScanLifecycleState::Paused);
    assert(lifecycle.lastFinishTimeoutMs() == 3000);
    assert(lifecycle.start() == TrackingStatusCode::Ok);
    assert(lifecycle.state() == ScanLifecycleState::Running);

    assert(lifecycle.finish(5000) == TrackingStatusCode::Ok);
    assert(lifecycle.state() == ScanLifecycleState::Running);
    assert(lifecycle.lastFinishTimeoutMs() == 5000);

    assert(lifecycle.stop() == TrackingStatusCode::Ok);
    assert(lifecycle.state() == ScanLifecycleState::Idle);
    assert(lifecycle.transitions().back().event == ScanLifecycleEvent::Stop);

    DefaultTrackingPipelineComponents defaultComponents;
    assert(defaultComponents.scheduler().mode() == OptimizationMode::Mode00);
    assert(defaultComponents.scheduler().eventCount() == 0);
    assert(defaultComponents.metricsSink().frameSummaryCount() == 0);
    assert(!defaultComponents.metricsSink().hasLastDecisionSummary());
    assert(defaultComponents.publisher().publishCount() == 0);

    assert(defaultComponents.scheduler().eventCount() == 0);
    assert(defaultComponents.metricsSink().frameSummaryCount() == 0);
    assert(defaultComponents.publisher().publishCount() == 0);

    DefaultTrackingPipelineComponents modeComponents(OptimizationMode::Mode11);
    assert(modeComponents.scheduler().mode() == OptimizationMode::Mode11);
    assert(modeComponents.scheduler().eventCount() == 0);

    const auto cpuSessionContext =
        TrackingV3ComponentGraph::makeSessionComputeContext(false);
    assert(cpuSessionContext.requestedResidency == FrameResidency::HostOnly);
    assert(cpuSessionContext.preferredBackend == ComputeBackendKind::Cpu);
    assert(cpuSessionContext.allowCpuFallback);
    const auto gpuSessionContext =
        TrackingV3ComponentGraph::makeSessionComputeContext(true);
    assert(gpuSessionContext.requestedResidency == FrameResidency::DevicePreferred);
    assert(gpuSessionContext.preferredBackend == ComputeBackendKind::Cuda);
    assert(!gpuSessionContext.allowCpuFallback);
    const auto outputProjectionCapability =
        TrackingV3ComponentGraph::makeOutputFusionProjectionCapability();
    assert(outputProjectionCapability.backendKind ==
           SurfaceMapBackendKind::LegacyOctreeTsdf);
    assert(!outputProjectionCapability.residentOutputFusionProjection);

    TrackingFacade factoryFacade;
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

    ComputeContext context;
    ContractRejectingPreprocessStage factoryPreprocess;
    ContractRejectingFrameQualityEvaluator factoryQuality;
    ContractRejectingReferenceProvider factoryReference;
    ContractRejectingCoarseAligner factoryCoarse;
    ContractRejectingMotionPriorEstimator factoryPrior;
    ContractRejectingPoseInitializer factoryInitializer;
    ContractRejectingFineAligner factoryAligner;
    ContractRejectingPoseValidator factoryValidator;
    ContractRejectingReLOCAdapter factoryReloc;
    CollectingTrackingMetricsSink factoryMetrics;
    CollectingResultPublisher factoryPublisher;
    OptimizationScheduler factoryScheduler;
    const auto factoryInstallResult = TrackingV3SessionFactory::createAndInstall(
        factoryFacade,
        {factoryPreprocess,
         factoryQuality,
         factoryReference,
         factoryCoarse,
         factoryPrior,
         factoryInitializer,
         factoryAligner,
         factoryValidator,
         factoryReloc,
         nullptr,
         factoryMetrics,
         factoryPublisher,
         factoryScheduler});
    assert(factoryInstallResult);
    assert(factoryInstallResult.value.pipeline != nullptr);
    assert(factoryFacade.session().hasPipeline());
    assert(factoryFacade.init() == TrackingStatusCode::Ok);
    assert(factoryFacade.start() == TrackingStatusCode::Ok);
    const auto factoryFrameResult = factoryFacade.processFrame(ingressInput, context);
    assert(!factoryFrameResult);
    assert(factoryFrameResult.code == TrackingStatusCode::NotImplemented);
    assert(factoryFacade.session().processedFrameCount() == 1);
    assert(factoryFacade.stop() == TrackingStatusCode::Ok);

    const auto emptyTrackingV3Config = TrackingV3ConfigLoader::load("");
    assert(emptyTrackingV3Config);
    assert(!emptyTrackingV3Config.value.usesSlamInterface());
    assert(emptyTrackingV3Config.value.optimizationMode() ==
           OptimizationMode::Mode00);
    assert(!emptyTrackingV3Config.value.digest().empty());
    assert(emptyTrackingV3Config.value
               .fusionEligibilityOptions()
               .bypassFusionMapGateForInsufficientPoints);

    const auto interfaceTrackingV3Config = TrackingV3ConfigLoader::load(
        R"({"trackingV3":{"slamInterfaceBackend":"v3"}})");
    assert(interfaceTrackingV3Config);
    assert(interfaceTrackingV3Config.value.usesSlamInterface());
    assert(interfaceTrackingV3Config.value.trackingV3() != nullptr);

    const auto batchOptimizationConfig = TrackingV3ConfigLoader::load(
        R"({"trackingV3":{"globalOptimization":{"mode":"batchEnd"}}})");
    assert(batchOptimizationConfig);
    assert(batchOptimizationConfig.value.optimizationMode() ==
           OptimizationMode::Mode01);
    const auto continuousOptimizationConfig = TrackingV3ConfigLoader::load(
        R"({"trackingV3":{"globalOptimization":{"mode":"continuous"}}})");
    assert(continuousOptimizationConfig);
    assert(continuousOptimizationConfig.value.optimizationMode() ==
           OptimizationMode::Mode10);
    const auto fullOptimizationConfig = TrackingV3ConfigLoader::load(
        R"({"trackingV3":{"globalOptimization":{"mode":"continuousAndBatchEnd"}}})");
    assert(fullOptimizationConfig);
    assert(fullOptimizationConfig.value.optimizationMode() ==
           OptimizationMode::Mode11);

    const auto onlineOnly = TrackingV3ConfigLoader::load(
        R"({"trackingV3":{"globalOptimization":{"mode":"onlineAuto"}}})");
    assert(onlineOnly);
    assert(onlineOnly.value.optimizationMode() == OptimizationMode::Mode10);
    assert(onlineOnly.value.onlineLoopOptions().enabled);
    assert(!onlineOnly.value.onlineLoopOptions().finalizeBatchEnd);
    const auto& defaults = onlineOnly.value.onlineLoopOptions();
    assert(defaults.enablePostRelocTrigger && defaults.enableDriftBudgetTrigger && defaults.enableIdleOpportunisticTrigger);
    assert(defaults.postRelocStableFrames == 8U && defaults.driftBudgetFrames == 80U);
    assert(defaults.driftBudgetPathMm == 80.0 && defaults.driftBudgetRotationDeg == 90.0);
    assert(defaults.idleConsecutiveFrames == 15U &&
           defaults.idleMaxStepTranslationMm == 0.3 && defaults.idleMaxStepRotationDeg == 0.5);
    assert(!batchOptimizationConfig.value.onlineLoopOptions().enabled);

    const auto onlineWithFinalization = TrackingV3ConfigLoader::load(
        R"({"trackingV3":{"globalOptimization":{"mode":"onlineAutoWithBatchEnd","framesPerSubmap":12,"online":{"minLoopFrameGap":50,"coalesceWindowMs":200,"minPreSurfaceErrorMm":0.8,"maxPostSurfaceErrorMm":1.2,"enablePostRelocTrigger":false,"postRelocStableFrames":10,"enableDriftBudgetTrigger":false,"driftBudgetFrames":40,"driftBudgetPathMm":60.5,"driftBudgetRotationDeg":100.5,"enableIdleOpportunisticTrigger":false,"idleConsecutiveFrames":20,"idleMaxStepTranslationMm":0.4,"idleMaxStepRotationDeg":0.6},"batchEnd":{"enableFinalTsdfRefusion":false},"visualization":{"enableOptimizationEvents":false}}}})");
    assert(onlineWithFinalization);
    const auto& online = onlineWithFinalization.value.onlineLoopOptions();
    assert(onlineWithFinalization.value.optimizationMode() == OptimizationMode::Mode11);
    assert(online.enabled && online.finalizeBatchEnd && !online.enableFinalTsdfRefusion);
    assert(online.framesPerSubmap == 12U && online.minLoopFrameGap == 50);
    assert(online.coalesceWindowMs == 200 && online.minLoopSurfaceErrorMm == 0.8);
    assert(online.maxPostSurfaceErrorMm == 0.5);
    assert(!online.enableOptimizationEvents);
    assert(!online.enablePostRelocTrigger && online.postRelocStableFrames == 10U);
    assert(!online.enableDriftBudgetTrigger && online.driftBudgetFrames == 40U &&
           online.driftBudgetPathMm == 60.5 && online.driftBudgetRotationDeg == 100.5);
    assert(!online.enableIdleOpportunisticTrigger && online.idleConsecutiveFrames == 20U &&
           online.idleMaxStepTranslationMm == 0.4 && online.idleMaxStepRotationDeg == 0.6);

    const auto referenceTrackingV3Config = TrackingV3ConfigLoader::load(
        R"({"trackingV3":{"reference":{"selectTsdfRaycastReference":true,"maxAsyncFusionMapQueueSize":0}}})");
    assert(referenceTrackingV3Config);
    assert(referenceTrackingV3Config.value.referenceOptions().selectTsdfRaycastReference);
    assert(referenceTrackingV3Config.value.referenceOptions().maxAsyncFusionMapQueueSize == 1);

    const auto sharedComponentConfig = TrackingV3ConfigLoader::load(
        R"({"track":{"icpIterNum":19},"common":{"sampleRata":4},"trackingV3":{"fallbackPolicy":"legacyRaycastParticleReferenceRescue","reference":{"useMapProjectiveReferenceCandidate":false},"motionPrior":{"useLegacyParticleFallback":false,"largeLkStepParticleFallbackThresholdMm":1.25,"useTrackingOnlyPriorChain":false,"useDiagnosticLkCandidate":true,"useDiagnosticLkCandidateForPrior":true},"fineAligner":{"maxSourcePoints":1234,"useOrderedReferenceIcp":true,"legacyIcpCodeNum":2,"legacyParticleReferencePointSampleCount":4321},"pipeline":{"preferTsdfRaycastReference":false,"nativePrimaryInitializerMaxConsecutiveBypassAccepted":5},"poseValidator":{"minLargeStepCorrespondenceCount":321,"maxStaleAcceptedPoseStepFromLastAcceptedTranslationMm":4.5}}})");
    assert(sharedComponentConfig);
    assert(sharedComponentConfig.value.fallbackPolicy() ==
           TrackingV3FallbackPolicy::LegacyRaycastParticleReferenceRescue);
    assert(!sharedComponentConfig.value.componentGraphDigest().empty());
    assert(sharedComponentConfig.value.referenceOptions().useMapProjectiveReferenceCandidate);
    assert(!sharedComponentConfig.value.motionPriorOptions().useLegacyParticleFallback);
    assert(sharedComponentConfig.value.motionPriorOptions()
               .largeLkStepParticleFallbackThresholdMm == 1.25);
    assert(!sharedComponentConfig.value.motionPriorOptions().useTrackingOnlyPriorChain);
    assert(sharedComponentConfig.value.usesDiagnosticLkMotionPrior());
    assert(!sharedComponentConfig.value.diagnosticLkMotionPriorOptions().diagnosticOnly);
    assert(sharedComponentConfig.value.fineAlignerOptions().maxIterations == 19);
    assert(sharedComponentConfig.value.fineAlignerOptions().maxSourcePoints == 1234);
    assert(sharedComponentConfig.value.fineAlignerOptions().legacyIcpCodeNum == 2);
    assert(sharedComponentConfig.value.fineAlignerOptions()
               .legacyParticleReferencePointSampleCount == 4321);
    assert(sharedComponentConfig.value.pipelineOptions().preferTsdfRaycastReference);
    assert(sharedComponentConfig.value.pipelineOptions()
               .nativePrimaryInitializerMaxConsecutiveBypassAccepted == 5);
    assert(sharedComponentConfig.value.poseValidatorOptions()
               .minLargeStepCorrespondenceCount == 321);
    assert(sharedComponentConfig.value.poseValidatorOptions()
                .maxStaleAcceptedPoseStepFromLastAcceptedTranslationMm == 4.5);

    const auto sharedHostPolicyConfig = TrackingV3ConfigLoader::load(
        R"({"common":{"frameIslandRange":5,"frameIslandDist":0.45,"frameIslandThre":123,"sampleRata":3,"leftUpCoor":[-1.0,2.0],"camPar":{"fx":101.0,"fy":102.0,"cx":51.0,"cy":52.0}},"fusion":{"treeDepth":14,"pointDis":0.35,"viewBox":[1.0,90.0]},"track":{"disUniform":0.6,"frameConsistencyQueueSize":1,"frameConsistencyCorrDistance":2.5,"useFrameConsistencyFilter":false},"trackingV3":{"legacyOctreeTsdf":{"minRaycastReferenceValidCount":0,"raycastGuideDistanceVoxels":4.5,"codeNum":0,"useRaycastReferenceMapQuality":false,"useCudaOrderedReferenceQuality":true,"useCudaTsdfIntegrationPrepass":true,"useSpaceContributionStats":false},"cudaTsdfSurfaceState":{"useCudaTsdfSurfaceState":true,"useResidentReferenceOutput":true,"allowResidentReferenceAsPrimaryTsdf":true,"useOccupancyFirstHitRaycast":false,"requestedDevice":2,"voxelSizeMm":0.25,"truncationDistanceMm":0.1,"gridDimX":-1,"gridDimY":8,"gridDimZ":16,"minResidentReferenceValidCount":0,"residentReferenceSubsample":0}}})");
    assert(sharedHostPolicyConfig);
    assert(sharedHostPolicyConfig.value.islandFilterOptions().neighborhoodRadius == 5);
    assert(sharedHostPolicyConfig.value.islandFilterOptions().distanceThresholdMm == 0.45F);
    assert(sharedHostPolicyConfig.value.islandFilterOptions().minComponentSize == 123);
    assert(sharedHostPolicyConfig.value.legacyOctreeOptions().treeDepth == 14);
    assert(sharedHostPolicyConfig.value.legacyOctreeOptions().sampleX == 3);
    assert(sharedHostPolicyConfig.value.legacyOctreeOptions().sampleY == 3);
    assert(sharedHostPolicyConfig.value.legacyOctreeOptions().consistencyQueueSize == 2);
    assert(!sharedHostPolicyConfig.value.legacyOctreeOptions().useFrameConsistencyFilter);
    assert(sharedHostPolicyConfig.value.legacyOctreeOptions().minRaycastReferenceValidCount == 1);
    assert(sharedHostPolicyConfig.value.legacyOctreeOptions().codeNum == 1);
    assert(!sharedHostPolicyConfig.value.legacyOctreeOptions().useRaycastReferenceMapQuality);
    assert(sharedHostPolicyConfig.value.legacyOctreeOptions().useCudaOrderedReferenceQuality);
    assert(sharedHostPolicyConfig.value.legacyOctreeOptions().useCudaTsdfIntegrationPrepass);
    assert(!sharedHostPolicyConfig.value.legacyOctreeOptions().useSpaceContributionStats);
    assert(sharedHostPolicyConfig.value.cudaTsdfSurfaceStateOptions().useCudaTsdfSurfaceState);
    assert(sharedHostPolicyConfig.value.cudaTsdfSurfaceStateOptions().requestedDevice == 2);
    assert(sharedHostPolicyConfig.value.cudaTsdfSurfaceStateOptions().truncationDistanceMm == 0.25F);
    assert(sharedHostPolicyConfig.value.cudaTsdfSurfaceStateOptions().gridDimX == 0);
    assert(sharedHostPolicyConfig.value.cudaTsdfSurfaceStateOptions().gridDimY == 8);
    assert(sharedHostPolicyConfig.value.cudaTsdfSurfaceStateOptions().minResidentReferenceValidCount == 1);
    assert(sharedHostPolicyConfig.value.cudaTsdfSurfaceStateOptions().residentReferenceSubsample == 1);

    const auto sequentialOnlyComponentConfig = TrackingV3ConfigLoader::load(
        R"({"trackingV3":{"fallbackPolicy":"legacyRaycastParticleReferenceRescue","motionPrior":{"useDiagnosticLkCandidate":false}}})");
    assert(sequentialOnlyComponentConfig);
    assert(!sequentialOnlyComponentConfig.value.usesDiagnosticLkMotionPrior());
    assert(sharedComponentConfig.value.componentGraphDigest() !=
           sequentialOnlyComponentConfig.value.componentGraphDigest());

    const auto legacyTrackingV3Config = TrackingV3ConfigLoader::load(
        R"({"trackingV3":{"slamInterfaceBackend":"v3"},"slamInterface":{"trackingBackend":"legacy"}})");
    assert(legacyTrackingV3Config);
    assert(!legacyTrackingV3Config.value.usesSlamInterface());
    assert(legacyTrackingV3Config.value.digest() != interfaceTrackingV3Config.value.digest());

    const auto invalidTrackingV3Config = TrackingV3ConfigLoader::load("{");
    assert(!invalidTrackingV3Config);
    assert(invalidTrackingV3Config.code == TrackingStatusCode::InvalidInput);

    TrackingFacade facade;
    StreamingTrackingMetricsSink facadeMetrics;
    StreamingResultPublisher facadePublisher;
    OptimizationScheduler facadeScheduler;
    assert(facade.installSessionServices(facadeMetrics,
                                          facadePublisher,
                                          facadeScheduler,
                                          &facadeMetrics,
                                          &facadePublisher) == TrackingStatusCode::Ok);
    assert(facade.lifecycleState() == ScanLifecycleState::Idle);
    assert(facade.optimizationMode() == OptimizationMode::Mode00);

    assert(facade.init() == TrackingStatusCode::Ok);
    assert(facade.lifecycleState() == ScanLifecycleState::Ready);
    assert(facade.start() == TrackingStatusCode::Ok);
    assert(facade.lifecycleState() == ScanLifecycleState::Running);
    assert(facade.canAcceptFrameInput());

    assert(facade.setOptimizationMode(OptimizationMode::Mode01) == TrackingStatusCode::Ok);
    assert(facade.pause() == TrackingStatusCode::Ok);
    assert(facade.lifecycleState() == ScanLifecycleState::Paused);
    assert(!facade.canAcceptFrameInput());
    assert(facade.optimizationMode() == OptimizationMode::Mode01);
    assert(facade.finish(3000) == TrackingStatusCode::Ok);
    assert(facade.lifecycleState() == ScanLifecycleState::Paused);
    assert(!facade.canAcceptFrameInput());
    assert(!facade.session().acceptsInput());
    assert(facade.session().lastFinishTimeoutMs() == 3000);
    assert(facade.session().drainCount() == 1);
    assert(facade.session().flushCount() == 1);
    const auto finishSnapshot = facade.snapshotSummary();
    assert(!finishSnapshot.acceptingInput);
    assert(finishSnapshot.lastFinishTimeoutMs == 3000);
    assert(finishSnapshot.drainCount == 1);
    assert(finishSnapshot.flushCount == 1);
    assert(facade.scheduler() == &facadeScheduler);
    assert(facadeScheduler.events().back().type == OptimizationEventType::FinishRequested);
    assert(facadeScheduler.events().back().mode == OptimizationMode::Mode01);
    auto facadeRequest = facadeScheduler.pollRequest();
    assert(facadeRequest);
    assert(facadeRequest.value.has_value());
    assert(facadeRequest.value->kind == OptimizationRequestKind::BatchEnd);
    assert(facadeRequest.value->mode == OptimizationMode::Mode01);

    OptimizationRequest manualOptimizationRequest;
    manualOptimizationRequest.kind = OptimizationRequestKind::Continuous;
    manualOptimizationRequest.mode = OptimizationMode::Mode01;
    manualOptimizationRequest.frameId = 41;
    assert(scheduler.markOptimizationStarted(manualOptimizationRequest) == TrackingStatusCode::Ok);
    assert(scheduler.events().back().type == OptimizationEventType::OptimizationStarted);
    assert(scheduler.events().back().frameId == 41);

    OptimizationResult manualOptimizationResult;
    manualOptimizationResult.kind = OptimizationRequestKind::Continuous;
    manualOptimizationResult.mode = OptimizationMode::Mode01;
    manualOptimizationResult.frameId = 41;
    manualOptimizationResult.status = TrackingStatusCode::Ok;
    assert(scheduler.markOptimizationFinished(manualOptimizationResult) == TrackingStatusCode::Ok);
    assert(scheduler.events().back().type == OptimizationEventType::OptimizationFinished);
    assert(scheduler.events().back().frameId == 41);
    auto requestAfterManualEvents = scheduler.pollRequest();
    assert(requestAfterManualEvents);
    assert(!requestAfterManualEvents.value.has_value());

    assert(facade.start() == TrackingStatusCode::Ok);
    assert(facade.lifecycleState() == ScanLifecycleState::Running);
    assert(facade.canAcceptFrameInput());
    assert(facade.stop() == TrackingStatusCode::Ok);
    assert(facade.lifecycleState() == ScanLifecycleState::Idle);
    assert(!facade.canAcceptFrameInput());
    assert(facade.session().cancelCount() == 1);
    const auto stopSnapshot = facade.snapshotSummary();
    assert(stopSnapshot.lifecycleState == ScanLifecycleState::Idle);
    assert(!stopSnapshot.acceptingInput);
    assert(stopSnapshot.cancelCount == 1);
    assert(facadeScheduler.events().back().type == OptimizationEventType::StopRequested);
}

} // namespace aidite::slam::tracking_v3::tests
