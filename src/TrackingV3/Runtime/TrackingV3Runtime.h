#pragma once

#include "TrackingV3/Map/PointCloudSurfaceMap.h"
#include "TrackingV3/Map/SurfaceMapTypes.h"
#include "TrackingV3/Metrics/StreamingTrackingMetricsSink.h"
#include "TrackingV3/Optimization/OptimizationScheduler.h"
#include "TrackingV3/Pipeline/BasicTrackingPipeline.h"
#include "TrackingV3/Preprocess/SurfaceFrameIslandFilter.h"
#include "TrackingV3/Publish/StreamingResultPublisher.h"
#include "TrackingV3/Runtime/TrackingV3ComponentGraph.h"
#include "TrackingV3/Runtime/TrackingV3Config.h"
#include "TrackingV3/Runtime/TrackingV3OnlineLoop.h"
#include "TrackingV3/TrackingFacade.h"

#include <Eigen/Core>

#include <cstddef>
#include <atomic>
#include <memory>
#include <mutex>
#include <optional>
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
    bool incremental = false;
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
        TrackingFacadeSummary facadeSummary{};
        PointCloudSurfaceMapSnapshot snapshot{};
        std::size_t processed = 0;
        std::size_t accepted = 0;
        std::size_t rejected = 0;
        int mapFrames = 0;
        std::size_t mapVertices = 0;
    };

    struct StopResult {
        TrackingStatusCode status = TrackingStatusCode::InvalidInput;
        TrackingFacadeSummary facadeSummary{};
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
        int lostRecoveryEpisodeAnchorFrameId = -1;
        uint64_t contextAcceptedRecoveryEpisodeId = 0U;
        uint64_t contextAcceptedPoseFingerprint = 0U;
        uint64_t contextAcceptedSequenceFingerprint = 0U;
        uint64_t acceptedRecoveryEpisodeId = 0U;
        uint64_t acceptedPoseFingerprint = 0U;
        uint64_t acceptedSequenceFingerprint = 0U;
        uint64_t acceptedCommitOrdinal = 0U;
        uint64_t acceptedTrackingMapProjectionOrdinal = 0U;
        uint64_t acceptedMotionHistoryProjectionOrdinal = 0U;
        bool acceptedTrackingMapIntegrated = false;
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
    void setRealtimeMeshCallback(SurfaceMeshCallback callback);
    void setFramePointCloudCallback(mastercontrol::FramePointCloudCallbackPtr callback);
    void setOptimizationVisualCallback(mastercontrol::OptimizationVisualCallbackPtr callback);
    void copyOnlineLoopCallbacksTo(TrackingV3Runtime& target) const;
    bool snapshotRealtimeChunks(SurfaceMeshChunks& chunks, Eigen::Matrix4f& pose);
    TrackingStatusCode setOptimizationMode(OptimizationMode mode);
    TrackingStatusCode requestGlobalOptimization();
    bool runBatchEndOptimizationShadow();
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
    bool runBatchEndLoopClosureLocked();

    std::mutex mutex;
    std::atomic_bool inputPauseRequested{false};
    std::atomic<std::int64_t> inputAssemblyNs{0};
    std::atomic<std::int64_t> inputIslandFilterNs{0};
    TrackingFacade facade;
    StreamingTrackingMetricsSink metricsSink;
    StreamingResultPublisher resultPublisher;
    OptimizationScheduler optimizationScheduler;
    TrackingV3ComponentGraph componentGraph;
    BasicTrackingPipeline* pipeline = nullptr;
    ComputeContext context;
    SurfaceFrameIslandFilterOptions islandFilterOptions;
    TrackingV3RealtimeMeshOptions realtimeMeshOptions;
    std::optional<FcgfOptions> fcgfRevisitOptions;
    OnlineLoopOptions onlineLoopOptions;
    bool logFrontendFrames = false;
    bool incrementalRealtimeMesh = false;
    TrackingV3RuntimeMeshData loadedMeshCache;
    std::optional<SurfaceMapMeshResult> batchEndRefusedMesh;
    std::optional<Eigen::Matrix4f> batchEndResumePose;
    uint64_t lastBatchEndOptimizedOrdinal = 0;
    Eigen::Matrix4f lastAcceptedPose = Eigen::Matrix4f::Identity();
    Eigen::Matrix4f loadedResumePose = Eigen::Matrix4f::Identity();
    bool hasLastAcceptedPose = false;
    int lastAcceptedFrameId = -1;
    bool hasLoadedMeshCache = false;
    bool hasLoadedResumePose = false;
    std::size_t processedFrameCount = 0;
    std::size_t acceptedFrameCount = 0;
    std::size_t rejectedFrameCount = 0;
    std::unique_ptr<TrackingV3OnlineLoop> onlineLoop;
};

} // namespace aidite::slam::tracking_v3
