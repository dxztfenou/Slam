#include "TrackingV3/Runtime/TrackingV3ComponentGraph.h"

#include "CommonParameter.h"

#include <utility>

namespace aidite::slam::tracking_v3 {
namespace {

SurfaceCameraModel cameraModelFromCommon(const CommonParameter& common)
{
    const CameraInParam& camera = common.get_camPar();
    SurfaceCameraModel model;
    model.fx = camera.get_fx();
    model.fy = camera.get_fy();
    model.cx = camera.get_cx();
    model.cy = camera.get_cy();
    model.valid = model.fx > 0.0 && model.fy > 0.0;
    return model;
}

} // namespace

TrackingV3ComponentGraph::TrackingV3ComponentGraph(
    TrackingFacade& facade,
    TrackingV3ComponentGraphOptions options)
    : options_(std::move(options))
    , legacyOctreeMap_(options_.legacyOctreeOptions)
    , trackingReferenceOctreeMap_(makeTrackingReferenceOctreeOptions(options_))
    , nativeReferenceRecoveryOctreeMap_(makeTrackingReferenceOctreeOptions(options_))
    , cudaResidentMapBackend_(options_.cudaTsdfSurfaceStateOptions)
    , cudaStartupStatus_(cudaResidentMapBackend_.cudaState().ensureAllocated())
    , gpuSessionSelected_(isOk(cudaStartupStatus_))
    , surfaceMap_(pointMap_,
                  legacyOctreeMap_,
                  trackingReferenceOctreeMap_,
                  options_.fusionEligibilityOptions,
                  options_.referenceOptions)
    , trackingReferenceServiceOptions_(
          makeTrackingReferenceServiceOptions(options_, gpuSessionSelected_))
    , recoveryMapProjection_(facade.acceptedFrames(),
                             nativeReferenceRecoveryOctreeMap_)
    , outputFusionProjection_(facade.acceptedFrames(), legacyOctreeMap_)
    , trackingReferenceService_(pointMap_,
                                trackingReferenceOctreeMap_,
                                options_.fusionEligibilityOptions,
                                trackingReferenceServiceOptions_,
                                gpuSessionSelected_
                                    ? &cudaResidentMapBackend_
                                    : nullptr,
                                &recoveryMapProjection_)
    , referenceProvider_(trackingReferenceService_)
    , poseProvider_(options_.poseProviderOptions)
    , motionPrior_(poseProvider_)
    , diagnosticLkMotionPrior_(options_.diagnosticLkMotionPriorOptions)
    , diagnosticMotionPrior_(motionPrior_, diagnosticLkMotionPrior_)
    , coarseAligner_(options_.coarseAlignerOptions)
    , fineAligner_(options_.fineAlignerOptions, &cudaResidentMapBackend_.cudaState())
    , poseValidator_(options_.poseValidatorOptions)
    , relocAdapterOptions_([&] {
          auto reloc = makeLegacyFeatureReLOCAdapterOptions(
              options_.coarseAlignerOptions, options_.fineAlignerOptions,
              options_.legacyOctreeOptions);
          reloc.pauseCancellable = options_.pauseCancellableReloc;
          reloc.featureBudgetMs = options_.relocFeatureBudgetMs;
          return reloc;
      }())
    , relocAdapter_(relocAdapterOptions_)
{
    if (gpuSessionSelected_) {
        surfaceMap_.setResidentMapBackend(&cudaResidentMapBackend_);
    }
    activeMotionPrior_ = options_.useDiagnosticLkMotionPrior
        ? static_cast<MotionPriorEstimator*>(&diagnosticMotionPrior_)
        : static_cast<MotionPriorEstimator*>(&motionPrior_);
    if (options_.fcgfRelocOptions) {
        fcgfRelocAdapter_ = std::make_unique<FcgfReLOCAdapter>(
            *options_.fcgfRelocOptions, pointMap_, options_.poseValidatorOptions, relocAdapter_);
    }
    activeCoarseAligner_ = &coarseAligner_;
    if (options_.gpuCoarseAlignerOptions.mode != CoarseAlignerMode::LegacyParticle &&
        gpuSessionSelected_) {
        gpuCoarseAligner_ = std::make_unique<GpuCoarseAligner>(options_.gpuCoarseAlignerOptions);
        gpuCoarseAligner_->warmUp();
        activeCoarseAligner_ = gpuCoarseAligner_.get();
    }
}

TrackingV3ComponentGraphOptions TrackingV3ComponentGraph::makeOptions(
    const CommonParameter& common,
    const TrackingV3Config& config)
{
    auto legacyOctreeOptions = config.legacyOctreeOptions();
    legacyOctreeOptions.fallbackCamera = cameraModelFromCommon(common);
    return makeOptions(config, legacyOctreeOptions);
}

TrackingV3ComponentGraphOptions TrackingV3ComponentGraph::makeOptions(
    const TrackingV3Config& config,
    LegacyOctreeTsdfBackendOptions legacyOctreeOptions)
{
    TrackingV3ComponentGraphOptions options;
    options.legacyOctreeOptions = std::move(legacyOctreeOptions);
    options.fusionEligibilityOptions = config.fusionEligibilityOptions();
    options.referenceOptions = config.referenceOptions();
    options.poseProviderOptions = config.motionPriorOptions();
    options.diagnosticLkMotionPriorOptions =
        config.diagnosticLkMotionPriorOptions();
    options.useDiagnosticLkMotionPrior = config.usesDiagnosticLkMotionPrior();
    options.fineAlignerOptions = config.fineAlignerOptions();
    options.coarseAlignerOptions =
        makeCoarseAlignerOptions(options.fineAlignerOptions);
    options.gpuCoarseAlignerOptions = config.gpuCoarseAlignerOptions();
    options.poseValidatorOptions = config.poseValidatorOptions();
    options.pipelineOptions = config.pipelineOptions();
    options.pipelineOptions.useCudaMatureSurfaceTracking =
        options.fineAlignerOptions.useCudaColoredDirectTsdf;
    options.cudaTsdfSurfaceStateOptions = config.cudaTsdfSurfaceStateOptions();
    options.cudaTsdfSurfaceStateOptions.useColoredDirectReference =
        options.fineAlignerOptions.useCudaColoredDirectTsdf;
    options.fcgfRelocOptions = config.fcgfRelocOptions();
    if (const auto* v3 = config.trackingV3()) {
        const auto reloc = v3->find("reloc");
        if (reloc != v3->end() && reloc->is_object()) {
            const auto cancellable = reloc->find("pauseCancellable");
            const auto budget = reloc->find("featureBudgetMs");
            if (cancellable != reloc->end() && cancellable->is_boolean())
                options.pauseCancellableReloc = cancellable->get<bool>();
            if (budget != reloc->end() && budget->is_number_integer()) {
                const auto value = budget->get<int64_t>();
                if (value > 0 && value <= 60000)
                    options.relocFeatureBudgetMs = static_cast<int>(value);
            }
        }
    }
    return options;
}

ComputeContext TrackingV3ComponentGraph::makeSessionComputeContext(
    bool gpuSessionSelected) noexcept
{
    ComputeContext context;
    if (gpuSessionSelected) {
        context.requestedResidency = FrameResidency::DevicePreferred;
        context.preferredBackend = ComputeBackendKind::Cuda;
        context.allowCpuFallback = false;
    }
    return context;
}

TrackingV3OutputFusionProjectionCapability
TrackingV3ComponentGraph::makeOutputFusionProjectionCapability() noexcept
{
    TrackingV3OutputFusionProjectionCapability capability;
    capability.backendKind = SurfaceMapBackendKind::LegacyOctreeTsdf;
    capability.residentOutputFusionProjection = false;
    return capability;
}

TrackingResult<TrackingV3SessionFactoryResult> TrackingV3ComponentGraph::install(
    TrackingFacade& facade,
    TrackingMetricsSink& metricsSink,
    ResultPublisher& resultPublisher,
    OptimizationScheduler& optimizationScheduler,
    StreamingTrackingMetricsSink* streamingMetricsSink,
    StreamingResultPublisher* streamingResultPublisher,
    MotionPriorEstimator* motionPriorOverride)
{
    const auto result = TrackingV3SessionFactory::createAndInstall(
        facade,
        {preprocessStage_,
         qualityEvaluator_,
         referenceProvider_,
         coarseAligner(),
         motionPriorOverride != nullptr ? *motionPriorOverride : *activeMotionPrior_,
         poseInitializer_,
         fineAligner_,
         poseValidator_,
         fcgfRelocAdapter_ ? static_cast<ReLOCAdapter&>(*fcgfRelocAdapter_) : relocAdapter_,
         nullptr,
         metricsSink,
         resultPublisher,
         optimizationScheduler,
         streamingMetricsSink,
         streamingResultPublisher,
         &surfaceMap_,
         options_.pipelineOptions,
         &trackingReferenceService_,
         &recoveryMapProjection_});
    if (result) {
        pipeline_ = result.value.pipeline;
    }
    return result;
}

const TrackingV3ComponentGraphOptions&
TrackingV3ComponentGraph::options() const noexcept
{
    return options_;
}

TrackingStatusCode TrackingV3ComponentGraph::cudaStartupStatus() const noexcept
{
    return cudaStartupStatus_;
}

bool TrackingV3ComponentGraph::gpuSessionSelected() const noexcept
{
    return gpuSessionSelected_;
}

void TrackingV3ComponentGraph::cancelRecovery() noexcept
{
    if (options_.pauseCancellableReloc) {
        recoveryMapProjection_.setCancelled(true);
        relocAdapter_.cancel();
        if (fcgfRelocAdapter_) fcgfRelocAdapter_->setCancelled(true);
    }
}

void TrackingV3ComponentGraph::resumeRecovery() noexcept
{
    recoveryMapProjection_.setCancelled(false);
    relocAdapter_.resume();
    if (fcgfRelocAdapter_) fcgfRelocAdapter_->setCancelled(false);
}

bool TrackingV3ComponentGraph::cudaRequested() const noexcept
{
    return options_.cudaTsdfSurfaceStateOptions.useCudaTsdfSurfaceState;
}

bool TrackingV3ComponentGraph::startupCpuFallback() const noexcept
{
    return cudaRequested() && !gpuSessionSelected_ &&
        (cudaStartupStatus_ == TrackingStatusCode::DeviceUnavailable ||
         cudaStartupStatus_ == TrackingStatusCode::DeviceMemory);
}

bool TrackingV3ComponentGraph::validCudaConfiguration() const noexcept
{
    return !cudaRequested() || gpuSessionSelected_ || startupCpuFallback();
}

const char* TrackingV3ComponentGraph::cudaFallbackReason() const noexcept
{
    if (gpuSessionSelected_) {
        return "none";
    }
    return cudaRequested() ? "cuda_startup_unavailable" : "cuda_disabled";
}

ComputeContext TrackingV3ComponentGraph::sessionComputeContext() const noexcept
{
    return makeSessionComputeContext(gpuSessionSelected_);
}

TrackingV3OutputFusionProjectionCapability
TrackingV3ComponentGraph::outputFusionProjectionCapability() const noexcept
{
    return makeOutputFusionProjectionCapability();
}

bool TrackingV3ComponentGraph::usesTrackingReferenceMapForFinalMeshOutput()
    const noexcept
{
    return options_.referenceOptions.useDedicatedTrackingReferenceTsdfMap &&
           (options_.referenceOptions.useTrackingReferenceMapForFinalMesh ||
            (options_.referenceOptions.deferFinalFusionVolumeAfterTrackingReferenceReady &&
             options_.referenceOptions.useTrackingReferenceMapForDeferredFinalMesh));
}

TrackingResult<SurfaceMapMeshResult>
TrackingV3ComponentGraph::extractFinalMesh(
    bool allowOutputProjectionReplayFallback)
{
    const auto drainStatus = trackingReferenceService_.drainTrackingMap();
    if (isFailure(drainStatus)) {
        return TrackingResult<SurfaceMapMeshResult>::failure(
            drainStatus, "TrackingV3ComponentGraph", "CPU octree projection did not complete");
    }
    if (usesTrackingReferenceMapForFinalMeshOutput() &&
        trackingReferenceService_.stats().trackingMapUpdateSuccessCount > 0) {
        auto mesh = trackingReferenceOctreeMap_.extractMesh();
        if (mesh && !mesh.value.vertices.empty() &&
            !mesh.value.faces.empty()) {
            return mesh;
        }
        if (!allowOutputProjectionReplayFallback) {
            return mesh;
        }
    }

    if (!allowOutputProjectionReplayFallback) {
        return TrackingResult<SurfaceMapMeshResult>::failure(
            TrackingStatusCode::InvalidInput,
            "TrackingV3ComponentGraph",
            "maintained final mesh is unavailable");
    }
    return outputFusionProjection_.extractFinalMesh();
}

PointCloudSurfaceMap& TrackingV3ComponentGraph::pointMap() noexcept
{
    return pointMap_;
}

const PointCloudSurfaceMap& TrackingV3ComponentGraph::pointMap() const noexcept
{
    return pointMap_;
}

LegacyOctreeTsdfBackend& TrackingV3ComponentGraph::legacyOctreeMap() noexcept
{
    return legacyOctreeMap_;
}

const LegacyOctreeTsdfBackend&
TrackingV3ComponentGraph::legacyOctreeMap() const noexcept
{
    return legacyOctreeMap_;
}

LegacyOctreeTsdfBackend&
TrackingV3ComponentGraph::trackingReferenceOctreeMap() noexcept
{
    return trackingReferenceOctreeMap_;
}

const LegacyOctreeTsdfBackend&
TrackingV3ComponentGraph::trackingReferenceOctreeMap() const noexcept
{
    return trackingReferenceOctreeMap_;
}

CudaTsdfSurfaceState& TrackingV3ComponentGraph::cudaTsdfState() noexcept
{
    return cudaResidentMapBackend_.cudaState();
}

const CudaTsdfSurfaceState&
TrackingV3ComponentGraph::cudaTsdfState() const noexcept
{
    return cudaResidentMapBackend_.cudaState();
}

TrackingFusionSurfaceMap& TrackingV3ComponentGraph::surfaceMap() noexcept
{
    return surfaceMap_;
}

const TrackingFusionSurfaceMap&
TrackingV3ComponentGraph::surfaceMap() const noexcept
{
    return surfaceMap_;
}

TrackingReferenceSurfaceMapService&
TrackingV3ComponentGraph::trackingReferenceService() noexcept
{
    return trackingReferenceService_;
}

const TrackingReferenceSurfaceMapService&
TrackingV3ComponentGraph::trackingReferenceService() const noexcept
{
    return trackingReferenceService_;
}

SequentialSurfacePoseProvider& TrackingV3ComponentGraph::poseProvider() noexcept
{
    return poseProvider_;
}

const SequentialSurfacePoseProvider&
TrackingV3ComponentGraph::poseProvider() const noexcept
{
    return poseProvider_;
}

LkMotionPriorEstimator&
TrackingV3ComponentGraph::diagnosticLkMotionPrior() noexcept
{
    return diagnosticLkMotionPrior_;
}

const LkMotionPriorEstimator&
TrackingV3ComponentGraph::diagnosticLkMotionPrior() const noexcept
{
    return diagnosticLkMotionPrior_;
}

CoarseAligner&
TrackingV3ComponentGraph::coarseAligner() noexcept
{
    if (activeCoarseAligner_ != nullptr) {
        return *activeCoarseAligner_;
    }
    return coarseAligner_;
}

const CoarseAligner&
TrackingV3ComponentGraph::coarseAligner() const noexcept
{
    if (activeCoarseAligner_ != nullptr) {
        return *activeCoarseAligner_;
    }
    return coarseAligner_;
}

LegacyRaycastParticleCoarseAligner&
TrackingV3ComponentGraph::legacyCoarseAligner() noexcept
{
    return coarseAligner_;
}

const LegacyRaycastParticleCoarseAligner&
TrackingV3ComponentGraph::legacyCoarseAligner() const noexcept
{
    return coarseAligner_;
}

const char*
TrackingV3ComponentGraph::activeCoarseAlignerModeName() const noexcept
{
    return gpuCoarseAligner_ != nullptr && activeCoarseAligner_ == gpuCoarseAligner_.get()
        ? gpuCoarseAligner_->modeName()
        : "legacyParticle";
}

PriorPoseFineAligner& TrackingV3ComponentGraph::fineAligner() noexcept
{
    return fineAligner_;
}

const PriorPoseFineAligner&
TrackingV3ComponentGraph::fineAligner() const noexcept
{
    return fineAligner_;
}

SurfacePoseValidator& TrackingV3ComponentGraph::poseValidator() noexcept
{
    return poseValidator_;
}

const SurfacePoseValidator&
TrackingV3ComponentGraph::poseValidator() const noexcept
{
    return poseValidator_;
}

RecoveryMapProjection& TrackingV3ComponentGraph::recoveryMapProjection() noexcept
{
    return recoveryMapProjection_;
}

const RecoveryMapProjection&
TrackingV3ComponentGraph::recoveryMapProjection() const noexcept
{
    return recoveryMapProjection_;
}

OutputFusionProjection&
TrackingV3ComponentGraph::outputFusionProjection() noexcept
{
    return outputFusionProjection_;
}

const OutputFusionProjection&
TrackingV3ComponentGraph::outputFusionProjection() const noexcept
{
    return outputFusionProjection_;
}

BasicTrackingPipeline* TrackingV3ComponentGraph::pipeline() noexcept
{
    return pipeline_;
}

const BasicTrackingPipeline* TrackingV3ComponentGraph::pipeline() const noexcept
{
    return pipeline_;
}

const TrackingReferenceSurfaceMapServiceOptions&
TrackingV3ComponentGraph::trackingReferenceServiceOptions() const noexcept
{
    return trackingReferenceServiceOptions_;
}

const LegacyFeatureReLOCAdapterOptions&
TrackingV3ComponentGraph::relocAdapterOptions() const noexcept
{
    return relocAdapterOptions_;
}

TrackingReferenceSurfaceMapServiceOptions
TrackingV3ComponentGraph::makeTrackingReferenceServiceOptions(
    const TrackingV3ComponentGraphOptions& options,
    bool gpuSessionSelected)
{
    TrackingReferenceSurfaceMapServiceOptions serviceOptions;
    serviceOptions.pointMapUpdateFollowsTrackingMap =
        options.referenceOptions.pointMapUpdateFollowsFusionMap;
    serviceOptions.updatePointMapInHotPath =
        options.referenceOptions.useMapProjectiveReferenceCandidate;
    serviceOptions.allowPointMapReferenceFallback =
        options.referenceOptions.useMapProjectiveReferenceCandidate;
    serviceOptions.preferResidentCudaReference =
        gpuSessionSelected &&
        options.cudaTsdfSurfaceStateOptions.useResidentReferenceOutput;
    serviceOptions.allowResidentCudaReferenceAsPrimaryTsdf =
        gpuSessionSelected &&
        options.cudaTsdfSurfaceStateOptions.useResidentReferenceOutput &&
        options.cudaTsdfSurfaceStateOptions.allowResidentReferenceAsPrimaryTsdf;
    serviceOptions.updateTrackingMapForFinalMesh =
        options.referenceOptions.useDedicatedTrackingReferenceTsdfMap &&
        (options.referenceOptions.useTrackingReferenceMapForFinalMesh ||
         (options.referenceOptions.deferFinalFusionVolumeAfterTrackingReferenceReady &&
          options.referenceOptions.useTrackingReferenceMapForDeferredFinalMesh));
    serviceOptions.updateTrackingMapInHotPath =
        !serviceOptions.allowResidentCudaReferenceAsPrimaryTsdf ||
        serviceOptions.updateTrackingMapForFinalMesh;
    serviceOptions.asyncTrackingReferenceOctree =
        options.referenceOptions.asyncTrackingReferenceOctree &&
        !options.legacyOctreeOptions.useCudaTsdfIntegrationPrepass;
    return serviceOptions;
}

LegacyOctreeTsdfBackendOptions
TrackingV3ComponentGraph::makeTrackingReferenceOctreeOptions(
    const TrackingV3ComponentGraphOptions& options)
{
    auto octreeOptions = options.legacyOctreeOptions;
    octreeOptions.useFrameConsistencyFilter =
        options.referenceOptions.useTrackingReferenceTsdfConsistencyFilter;
    octreeOptions.useRaycastReferenceMapQuality = false;
    return octreeOptions;
}

LegacyRaycastParticleCoarseAlignerOptions
TrackingV3ComponentGraph::makeCoarseAlignerOptions(
    const PriorPoseFineAlignerOptions& fineAlignerOptions)
{
    LegacyRaycastParticleCoarseAlignerOptions options;
    options.pointSampleCount =
        fineAlignerOptions.legacyParticleReferencePointSampleCount;
    options.interDistanceMm =
        fineAlignerOptions.legacyParticleReferenceInterDistanceMm;
    options.interNum = fineAlignerOptions.legacyParticleReferenceInterNum;
    options.codeNum = fineAlignerOptions.legacyParticleReferenceCodeNum;
    options.corrRatio = fineAlignerOptions.legacyParticleReferenceCorrRatio;
    options.corrDeleteRatio =
        fineAlignerOptions.legacyParticleReferenceCorrDeleteRatio;
    options.sampleX = fineAlignerOptions.legacyParticleReferenceSampleX;
    options.sampleY = fineAlignerOptions.legacyParticleReferenceSampleY;
    options.residualConfidenceScaleMm =
        fineAlignerOptions.legacyParticleReferenceMaxResidualMm;
    options.usePredictedPoseSearchCenter =
        fineAlignerOptions.legacyParticleReferenceUsePredictedPoseSearchCenter;
    options.allowParticleFallbackPredictedPoseSearchCenter =
        fineAlignerOptions
            .legacyParticleReferenceAllowParticleFallbackPredictedPoseSearchCenter;
    options.allowNonContiguousParticleFallbackPredictedPoseSearchCenter =
        fineAlignerOptions
            .legacyParticleReferenceAllowNonContiguousParticleFallbackPredictedPoseSearchCenter;
    return options;
}

} // namespace aidite::slam::tracking_v3
