#pragma once

#include "TrackingV3/Align/PriorPoseFineAligner.h"
#include "TrackingV3/Coarse/GpuCoarseAligners.h"
#include "TrackingV3/Coarse/LegacyRaycastParticleCoarseAligner.h"
#include "TrackingV3/Commit/AcceptedFrameMapProjections.h"
#include "TrackingV3/Init/HighestConfidencePoseInitializer.h"
#include "TrackingV3/Map/LegacyOctreeTsdfBackend.h"
#include "TrackingV3/Map/PointCloudSurfaceMap.h"
#include "TrackingV3/Map/TrackingFusionSurfaceMap.h"
#include "TrackingV3/Metrics/StreamingTrackingMetricsSink.h"
#include "TrackingV3/Optimization/OptimizationScheduler.h"
#include "TrackingV3/Pipeline/BasicTrackingPipeline.h"
#include "TrackingV3/Pose/SequentialSurfacePoseProvider.h"
#include "TrackingV3/Preprocess/PassThroughPreprocessStage.h"
#include "TrackingV3/Prior/DiagnosticMotionPriorEstimator.h"
#include "TrackingV3/Prior/LkMotionPriorEstimator.h"
#include "TrackingV3/Prior/SequentialMotionPriorEstimator.h"
#include "TrackingV3/Publish/StreamingResultPublisher.h"
#include "TrackingV3/Quality/StaticFrameQualityEvaluator.h"
#include "TrackingV3/Recovery/LegacyFeatureReLOCAdapter.h"
#include "TrackingV3/Recovery/FcgfReLOCAdapter.h"
#include "TrackingV3/Reference/CudaResidentTrackingMapBackend.h"
#include "TrackingV3/Reference/SurfaceMapReferenceProvider.h"
#include "TrackingV3/Reference/TrackingReferenceSurfaceMapService.h"
#include "TrackingV3/Runtime/TrackingV3Config.h"
#include "TrackingV3/Runtime/TrackingV3SessionFactory.h"
#include "TrackingV3/TrackingFacade.h"
#include "TrackingV3/Validate/SurfacePoseValidator.h"

class CommonParameter;

namespace aidite::slam::tracking_v3 {

struct TrackingV3ComponentGraphOptions {
    LegacyOctreeTsdfBackendOptions legacyOctreeOptions{};
    FusionEligibilityOptions fusionEligibilityOptions{};
    TrackingFusionReferenceOptions referenceOptions{};
    SequentialSurfacePoseProviderOptions poseProviderOptions{};
    LkMotionPriorEstimatorOptions diagnosticLkMotionPriorOptions{};
    bool useDiagnosticLkMotionPrior = false;
    PriorPoseFineAlignerOptions fineAlignerOptions{};
    LegacyRaycastParticleCoarseAlignerOptions coarseAlignerOptions{};
    GpuCoarseAlignerOptions gpuCoarseAlignerOptions{};
    SurfacePoseValidatorOptions poseValidatorOptions{};
    BasicTrackingPipelineOptions pipelineOptions{};
    CudaTsdfSurfaceStateOptions cudaTsdfSurfaceStateOptions{};
    bool pauseCancellableReloc = false;
    int relocFeatureBudgetMs = 0;
    std::optional<FcgfOptions> fcgfRelocOptions;
};

struct TrackingV3OutputFusionProjectionCapability {
    SurfaceMapBackendKind backendKind = SurfaceMapBackendKind::None;
    bool residentOutputFusionProjection = false;
};

class TrackingV3ComponentGraph final {
public:
    TrackingV3ComponentGraph(TrackingFacade& facade,
                             TrackingV3ComponentGraphOptions options);

    TrackingV3ComponentGraph(const TrackingV3ComponentGraph&) = delete;
    TrackingV3ComponentGraph& operator=(const TrackingV3ComponentGraph&) = delete;

    static TrackingV3ComponentGraphOptions makeOptions(
        const CommonParameter& common,
        const TrackingV3Config& config);
    static TrackingV3ComponentGraphOptions makeOptions(
        const TrackingV3Config& config,
        LegacyOctreeTsdfBackendOptions legacyOctreeOptions);
    static ComputeContext makeSessionComputeContext(
        bool gpuSessionSelected) noexcept;
    static TrackingV3OutputFusionProjectionCapability
    makeOutputFusionProjectionCapability() noexcept;

    TrackingResult<TrackingV3SessionFactoryResult> install(
        TrackingFacade& facade,
        TrackingMetricsSink& metricsSink,
        ResultPublisher& resultPublisher,
        OptimizationScheduler& optimizationScheduler,
        StreamingTrackingMetricsSink* streamingMetricsSink = nullptr,
        StreamingResultPublisher* streamingResultPublisher = nullptr,
        MotionPriorEstimator* motionPriorOverride = nullptr);

    // The optional override is caller-owned for the installed session.
    MotionPriorEstimator& defaultMotionPrior() noexcept { return *activeMotionPrior_; }

    const TrackingV3ComponentGraphOptions& options() const noexcept;
    TrackingStatusCode cudaStartupStatus() const noexcept;
    bool gpuSessionSelected() const noexcept;
    void cancelRecovery() noexcept;
    void resumeRecovery() noexcept;
    bool cudaRequested() const noexcept;
    bool startupCpuFallback() const noexcept;
    bool validCudaConfiguration() const noexcept;
    const char* cudaFallbackReason() const noexcept;
    ComputeContext sessionComputeContext() const noexcept;
    TrackingV3OutputFusionProjectionCapability
    outputFusionProjectionCapability() const noexcept;

    PointCloudSurfaceMap& pointMap() noexcept;
    const PointCloudSurfaceMap& pointMap() const noexcept;
    LegacyOctreeTsdfBackend& legacyOctreeMap() noexcept;
    const LegacyOctreeTsdfBackend& legacyOctreeMap() const noexcept;
    LegacyOctreeTsdfBackend& trackingReferenceOctreeMap() noexcept;
    const LegacyOctreeTsdfBackend& trackingReferenceOctreeMap() const noexcept;
    CudaTsdfSurfaceState& cudaTsdfState() noexcept;
    const CudaTsdfSurfaceState& cudaTsdfState() const noexcept;
    TrackingFusionSurfaceMap& surfaceMap() noexcept;
    const TrackingFusionSurfaceMap& surfaceMap() const noexcept;
    TrackingReferenceSurfaceMapService& trackingReferenceService() noexcept;
    const TrackingReferenceSurfaceMapService& trackingReferenceService() const noexcept;
    SequentialSurfacePoseProvider& poseProvider() noexcept;
    const SequentialSurfacePoseProvider& poseProvider() const noexcept;
    LkMotionPriorEstimator& diagnosticLkMotionPrior() noexcept;
    const LkMotionPriorEstimator& diagnosticLkMotionPrior() const noexcept;
    CoarseAligner& coarseAligner() noexcept;
    const CoarseAligner& coarseAligner() const noexcept;
    LegacyRaycastParticleCoarseAligner& legacyCoarseAligner() noexcept;
    const LegacyRaycastParticleCoarseAligner& legacyCoarseAligner() const noexcept;
    const char* activeCoarseAlignerModeName() const noexcept;
    PriorPoseFineAligner& fineAligner() noexcept;
    const PriorPoseFineAligner& fineAligner() const noexcept;
    SurfacePoseValidator& poseValidator() noexcept;
    const SurfacePoseValidator& poseValidator() const noexcept;
    RecoveryMapProjection& recoveryMapProjection() noexcept;
    const RecoveryMapProjection& recoveryMapProjection() const noexcept;
    OutputFusionProjection& outputFusionProjection() noexcept;
    const OutputFusionProjection& outputFusionProjection() const noexcept;
    BasicTrackingPipeline* pipeline() noexcept;
    const BasicTrackingPipeline* pipeline() const noexcept;
    const TrackingReferenceSurfaceMapServiceOptions&
    trackingReferenceServiceOptions() const noexcept;
    const LegacyFeatureReLOCAdapterOptions& relocAdapterOptions() const noexcept;
    TrackingResult<SurfaceMapMeshResult> extractFinalMesh(
        bool allowOutputProjectionReplayFallback = true);

private:
    bool usesTrackingReferenceMapForFinalMeshOutput() const noexcept;
    static TrackingReferenceSurfaceMapServiceOptions
    makeTrackingReferenceServiceOptions(
        const TrackingV3ComponentGraphOptions& options,
        bool gpuSessionSelected);
    static LegacyOctreeTsdfBackendOptions makeTrackingReferenceOctreeOptions(
        const TrackingV3ComponentGraphOptions& options);
    static LegacyRaycastParticleCoarseAlignerOptions makeCoarseAlignerOptions(
        const PriorPoseFineAlignerOptions& fineAlignerOptions);

    TrackingV3ComponentGraphOptions options_{};
    PointCloudSurfaceMap pointMap_;
    LegacyOctreeTsdfBackend legacyOctreeMap_;
    LegacyOctreeTsdfBackend trackingReferenceOctreeMap_;
    LegacyOctreeTsdfBackend nativeReferenceRecoveryOctreeMap_;
    CudaResidentTrackingMapBackend cudaResidentMapBackend_;
    TrackingStatusCode cudaStartupStatus_ = TrackingStatusCode::DeviceUnavailable;
    bool gpuSessionSelected_ = false;
    TrackingFusionSurfaceMap surfaceMap_;
    TrackingReferenceSurfaceMapServiceOptions trackingReferenceServiceOptions_{};
    RecoveryMapProjection recoveryMapProjection_;
    OutputFusionProjection outputFusionProjection_;
    TrackingReferenceSurfaceMapService trackingReferenceService_;
    PassThroughPreprocessStage preprocessStage_;
    StaticFrameQualityEvaluator qualityEvaluator_;
    SurfaceMapReferenceProvider referenceProvider_;
    SequentialSurfacePoseProvider poseProvider_;
    SequentialMotionPriorEstimator motionPrior_;
    LkMotionPriorEstimator diagnosticLkMotionPrior_;
    DiagnosticMotionPriorEstimator diagnosticMotionPrior_;
    MotionPriorEstimator* activeMotionPrior_ = nullptr;
    HighestConfidencePoseInitializer poseInitializer_;
    LegacyRaycastParticleCoarseAligner coarseAligner_;
    std::unique_ptr<GpuCoarseAligner> gpuCoarseAligner_;
    CoarseAligner* activeCoarseAligner_ = nullptr;
    PriorPoseFineAligner fineAligner_;
    SurfacePoseValidator poseValidator_;
    LegacyFeatureReLOCAdapterOptions relocAdapterOptions_{};
    LegacyFeatureReLOCAdapter relocAdapter_;
    std::unique_ptr<FcgfReLOCAdapter> fcgfRelocAdapter_;
    BasicTrackingPipeline* pipeline_ = nullptr;
};

} // namespace aidite::slam::tracking_v3
