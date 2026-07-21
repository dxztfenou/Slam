#pragma once

#include "TrackingV3/Align/PriorPoseFineAligner.h"
#include "TrackingV3/Coarse/LegacyRaycastParticleCoarseAligner.h"
#include "TrackingV3/Commit/AcceptedFrameMapProjections.h"
#include "TrackingV3/Init/HighestConfidencePoseInitializer.h"
#include "TrackingV3/Map/LegacyOctreeTsdfBackend.h"
#include "TrackingV3/Map/PointCloudSurfaceMap.h"
#include "TrackingV3/Map/SurfaceMapTypes.h"
#include "TrackingV3/Map/TrackingFusionSurfaceMap.h"
#include "TrackingV3/Pipeline/BasicTrackingPipeline.h"
#include "TrackingV3/Pose/SequentialSurfacePoseProvider.h"
#include "TrackingV3/Preprocess/PassThroughPreprocessStage.h"
#include "TrackingV3/Preprocess/SurfaceFrameIslandFilter.h"
#include "TrackingV3/Prior/DiagnosticMotionPriorEstimator.h"
#include "TrackingV3/Prior/LkMotionPriorEstimator.h"
#include "TrackingV3/Prior/SequentialMotionPriorEstimator.h"
#include "TrackingV3/Quality/StaticFrameQualityEvaluator.h"
#include "TrackingV3/Recovery/LegacyFeatureReLOCAdapter.h"
#include "TrackingV3/Reference/CudaResidentTrackingMapBackend.h"
#include "TrackingV3/Reference/SurfaceMapReferenceProvider.h"
#include "TrackingV3/Reference/TrackingReferenceSurfaceMapService.h"
#include "TrackingV3/Runtime/TrackingV3Config.h"
#include "TrackingV3/TrackingFacade.h"
#include "TrackingV3/Validate/SurfacePoseValidator.h"

#include <Eigen/Core>

#include <cstddef>
#include <mutex>
#include <tuple>
#include <vector>

class CommonParameter;

namespace cv {
class Mat;
}

namespace aidite::slam::tracking_v3 {

class SurfaceFrame;

struct TrackingV3RealtimeMeshOptions {
    bool enabled = true;
    int intervalAcceptedFrames = 5;
    int minIntegratedFrames = 1;
    int snapshotChunkId = 0;
};

using TrackingV3RuntimeMeshData =
    std::tuple<std::vector<Eigen::Vector3f>,
               std::vector<Eigen::Vector3f>,
               std::vector<Eigen::Vector3f>,
               std::vector<Eigen::Vector3i>>;

class TrackingV3Runtime {
public:
    struct FinishResult {
        TrackingStatusCode status = TrackingStatusCode::InvalidInput;
        PointCloudSurfaceMapSnapshot snapshot{};
        std::size_t processed = 0;
        std::size_t accepted = 0;
        std::size_t rejected = 0;
        int mapFrames = 0;
        std::size_t mapVertices = 0;
    };

    struct StopResult {
        TrackingStatusCode status = TrackingStatusCode::InvalidInput;
        std::size_t processed = 0;
        std::size_t accepted = 0;
        std::size_t rejected = 0;
        int mapFrames = 0;
        std::size_t mapVertices = 0;
    };

    struct FrameProcessingResult {
        bool interfaceReturnValue = true;
        bool accepted = false;
        bool invokeTrackingCallback = false;
        bool logFrameResult = false;

        TrackingStatusCode resultCode = TrackingStatusCode::NotImplemented;
        TrackingStatusCode pipelineStatus = TrackingStatusCode::NotImplemented;
        bool completed = false;
        int decisionReason = static_cast<int>(TrackingRiskReason::None);
        int preRelocDecisionType =
            static_cast<int>(TrackingDecisionType::Dropped);
        int preRelocDecisionReason =
            static_cast<int>(TrackingRiskReason::None);
        int priorSource = static_cast<int>(MotionPriorSource::None);
        int referenceSource = static_cast<int>(ReferenceSource::None);
        double alignmentResidual = 0.0;
        double alignmentOverlap = 0.0;
        int alignmentCorrespondenceCount = 0;
        double poseUpdateTranslationMm = 0.0;
        double poseUpdateRotationRad = 0.0;
        double alignmentConfidence = 0.0;
        bool alignmentStable = false;
        bool alignmentLargeUpdateRecoveryUsed = false;
        bool legacyProjectiveUsed = false;
        bool legacyIcpUsed = false;
        bool legacyParticleReferenceUsed = false;
        bool pclGicpUsed = false;
        bool pclGicpRecoveryUsed = false;
        int pclGicpDecision = 0;
        bool legacyIcpRelocEligible = false;
        int legacyIcpFailureCount = 0;
        bool legacyIcpRelocTriggered = false;
        bool relocAttempted = false;
        bool relocAccepted = false;
        bool coarseAttempted = false;
        bool coarseUsed = false;
        int coarseSource = 0;
        double coarseResidual = 0.0;
        int coarseCorrespondenceCount = 0;
        int coarseReferenceSource = 0;
        int coarseReferenceFrameId = -1;
        double coarseInitialToRefinedMm = 0.0;
        double coarseInitialToRefinedRad = 0.0;
        int referenceValidCount = 0;
        double referenceOverlap = 0.0;
        bool referenceSupportsLargeUpdateRecovery = false;
        bool selectedFromGuideFrame = false;
        std::size_t frameValidPointCount = 0;
        double frameValidRatio = 0.0;
        int lastAcceptedFrameId = -1;
        int mapFrames = 0;
        std::size_t mapVertices = 0;

        Eigen::Matrix4f realtimePose = Eigen::Matrix4f::Identity();
        bool realtimeMeshAttempted = false;
        TrackingStatusCode realtimeMeshStatus =
            TrackingStatusCode::NotImplemented;
        int realtimeMeshIntegratedFrames = 0;
        std::size_t realtimeMeshVertices = 0;
        std::size_t realtimeMeshFaces = 0;
        bool hasRealtimeMeshSnapshot = false;
        int realtimeMeshSnapshotChunkId = 0;
        SurfaceMapMeshResult realtimeMesh{};
    };

    TrackingV3Runtime(const CommonParameter& common,
                      const TrackingV3Config& config);

    bool start(const CommonParameter* common);
    TrackingStatusCode pause();
    FinishResult finish(int timeoutMs);
    StopResult stop();
    bool isPaused();
    TrackingStatusCode setOptimizationMode(OptimizationMode mode);
    FrameProcessingResult processInterfaceMats(cv::Mat& imgDepth,
                                               cv::Mat& imgColor,
                                               cv::Mat& imgNorm,
                                               cv::Mat& imgMask,
                                               int frameId,
                                               const CommonParameter& common);
    PointCloudSurfaceMapSnapshot pointCloudSnapshot();
    bool getResumePose(Eigen::Matrix4f& pose);
    bool getFusionData(TrackingV3RuntimeMeshData& outData, bool isMesh);
    bool snapshotMeshCacheForSave(TrackingV3RuntimeMeshData& meshData,
                                  Eigen::Matrix4f& resumePose);
    void restoreLoadedMeshCache(TrackingV3RuntimeMeshData meshData,
                                const Eigen::Matrix4f& resumePose);

private:
    bool canAcceptFrameInput(int frameId);
    FrameProcessingResult recordRejectedInputFrame(int frameId);
    FrameProcessingResult processInterfaceFrame(const SurfaceFrame& surfaceFrame);

    std::mutex mutex;
    TrackingFacade facade;
    PointCloudSurfaceMap pointMap;
    LegacyOctreeTsdfBackend legacyOctreeMap;
    LegacyOctreeTsdfBackend trackingReferenceOctreeMap;
    LegacyOctreeTsdfBackend nativeReferenceRecoveryOctreeMap;
    CudaTsdfSurfaceState cudaTsdfState;
    TrackingStatusCode cudaStartupStatus = TrackingStatusCode::DeviceUnavailable;
    bool gpuSessionSelected = false;
    CudaResidentTrackingMapBackend cudaResidentMapBackend;
    TrackingFusionSurfaceMap surfaceMap;
    TrackingReferenceSurfaceMapServiceOptions trackingReferenceServiceOptions;
    RecoveryMapProjection recoveryMapProjection;
    OutputFusionProjection outputFusionProjection;
    TrackingReferenceSurfaceMapService trackingReferenceService;
    PassThroughPreprocessStage preprocessStage;
    StaticFrameQualityEvaluator qualityEvaluator;
    SurfaceMapReferenceProvider referenceProvider;
    SequentialSurfacePoseProviderOptions poseProviderOptions;
    SequentialSurfacePoseProvider poseProvider;
    SequentialMotionPriorEstimator motionPrior;
    LkMotionPriorEstimator diagnosticLkMotionPrior;
    DiagnosticMotionPriorEstimator diagnosticMotionPrior;
    MotionPriorEstimator* activeMotionPrior = nullptr;
    HighestConfidencePoseInitializer poseInitializer;
    PriorPoseFineAlignerOptions fineAlignerOptions;
    LegacyRaycastParticleCoarseAlignerOptions coarseAlignerOptions;
    LegacyRaycastParticleCoarseAligner coarseAligner;
    PriorPoseFineAligner fineAligner;
    SurfacePoseValidator poseValidator;
    LegacyFeatureReLOCAdapterOptions relocAdapterOptions;
    LegacyFeatureReLOCAdapter relocAdapter;
    BasicTrackingPipeline* pipeline = nullptr;
    ComputeContext context;
    SurfaceFrameIslandFilterOptions islandFilterOptions;
    TrackingV3RealtimeMeshOptions realtimeMeshOptions;
    TrackingV3RuntimeMeshData loadedMeshCache;
    Eigen::Matrix4f lastAcceptedPose = Eigen::Matrix4f::Identity();
    Eigen::Matrix4f loadedResumePose = Eigen::Matrix4f::Identity();
    bool hasLastAcceptedPose = false;
    bool hasLoadedMeshCache = false;
    bool hasLoadedResumePose = false;
    std::size_t processedFrameCount = 0;
    std::size_t acceptedFrameCount = 0;
    std::size_t rejectedFrameCount = 0;

    static TrackingFusionReferenceOptions MakeReferenceOptions(
        const TrackingV3Config& config);
    static TrackingReferenceSurfaceMapServiceOptions
    MakeTrackingReferenceServiceOptions(const TrackingV3Config& config,
                                        bool gpuSessionSelected);
    static LegacyOctreeTsdfBackendOptions MakeTrackingReferenceOctreeOptions(
        const CommonParameter& common,
        const TrackingV3Config& config);
    static SequentialSurfacePoseProviderOptions MakePoseProviderOptions(
        const TrackingV3Config& config);
    static PriorPoseFineAlignerOptions MakeFineAlignerOptions(
        const TrackingV3Config& config);
    static LegacyRaycastParticleCoarseAlignerOptions MakeCoarseAlignerOptions(
        const PriorPoseFineAlignerOptions& fineAlignerOptions);
    static BasicTrackingPipelineOptions MakePipelineOptions(
        const TrackingV3Config& config);
};

} // namespace aidite::slam::tracking_v3
