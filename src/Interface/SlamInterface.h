#pragma once
/**********************************************************************
 * 文件名: SlamInterface.h
 * 功能:   新版牙科SLAM接口层
 *         封装 FusionAlgoManagerTeeth + 各 Worker，提供外部统一调用
 *
 * 备注:
 *   - 新版基于 Worker 架构 (AddFrame / FusionTrack / PoseFusion / RealtimeRegist)
 *   - namespace mastercontrol 中 typedef 与回调接口为兼容旧版本而保留
 *   - 使用前向声明，仅暴露公开接口
 **********************************************************************/

#ifdef SLAMDLL_EXPORTS
#define SLAMDLL_API __declspec(dllexport)
#else
#define SLAMDLL_API __declspec(dllimport)
#endif

#include <cstdint>
#include <memory>
#include <string>
#include <map>
#include <functional>
#include <vector>
#include <opencv2/core.hpp>
#include <Eigen/Dense>
#include <OpenMesh/Core/Mesh/TriMesh_ArrayKernelT.hh>

// ===== 前向声明 =====
class FusionAlgoManagerTeeth;
class AddFrameWorker;
template<typename T> class SlamBuffer;
struct ScanData;
struct CommonParameter;

namespace aidite::slam::tracking_v3 {
class TrackingV3Runtime;
}

// ===== 公开接口和兼容旧版本的定义 =====
namespace mastercontrol
{
    typedef std::pair<std::shared_ptr<cv::Mat>, std::shared_ptr<cv::Mat>> PairMat;
    typedef OpenMesh::TriMesh_ArrayKernelT<> AdtMesh;

    typedef std::function<void(std::vector<Eigen::Vector3f>&,
        std::vector<Eigen::Vector3f>&,
        Eigen::Matrix4f&)> PointCloudCallBackPtr;

    typedef std::function<void(AdtMesh& mesh,
        Eigen::Matrix4f&)> MarchingCubeMeshCallBack;

    typedef std::function<void(std::map<int, AdtMesh>& mesh,
        Eigen::Matrix4f&)> MarchingCubeChunkMeshCallBack;

    typedef std::function<void(bool tracking)> TrackingStatusCallBack;

    //0顶点  1颜色  2顶点法向  3面片索引
    using	MeshData = std::tuple<std::vector<Eigen::Vector3f>, std::vector<Eigen::Vector3f>, std::vector<Eigen::Vector3f>, std::vector<Eigen::Vector3i>>;
    using   ScanChunkMesh = std::map<int, MeshData>;
    using   MCChunkColorMeshCallBack = std::function<void(ScanChunkMesh& mesh, Eigen::Matrix4f&,int)>;
    constexpr int kMcChunkFullSyncFrameId = -2;

    //0 depth 1 normal 2 color
    using   MatTuple = std::tuple<std::shared_ptr<cv::Mat>, std::shared_ptr<cv::Mat>, std::shared_ptr<cv::Mat>,int>;
    using   GlobalOptimizationPointCloudCallbackPtr = std::function<void(std::vector<Eigen::Vector3f>& vertices, std::vector<Eigen::Vector3f>& normals)>;

    using   GlobalOptimizationFrameRtCallbackPtr = std::function<void(std::vector<int>& frameIds, std::vector<Eigen::Matrix4f>& frameRts)>;

    struct FramePointCloudEvent {
        std::uint64_t sessionEpoch = 0;
        std::uint64_t globalVersion = 0;
        std::uint64_t commitOrdinal = 0;
        int frameId = -1;
        Eigen::Matrix4f worldPose = Eigen::Matrix4f::Identity();
        std::vector<Eigen::Vector3f> pointsCam;
        std::vector<Eigen::Vector3f> normalsCam; // Empty if unavailable.
        std::vector<Eigen::Vector3f> colorsRgb;  // Empty if unavailable; otherwise RGB in [0, 1].
        bool isRecoveryFrame = false;
    };

    struct LoopEdgeVisual {
        int anchorFrameId = -1;
        int currentFrameId = -1;
        Eigen::Vector3f anchorCentroidWorld = Eigen::Vector3f::Zero();
        Eigen::Vector3f currentCentroidWorld = Eigen::Vector3f::Zero();
        float preSurfaceErrorMm = 0.0f;
        float postSurfaceErrorMm = 0.0f;
    };

    struct FrameOptimizationDelta {
        std::uint64_t commitOrdinal = 0;
        int frameId = -1;
        Eigen::Matrix4f oldPose = Eigen::Matrix4f::Identity();
        Eigen::Matrix4f newPose = Eigen::Matrix4f::Identity();
        float surfaceDeltaMm = 0.0f;
        float normalizedOrderRank = 0.0f;
        float normalizedWaveRank = 0.0f;
    };

    struct OptimizationVisualEvent {
        std::uint64_t sessionEpoch = 0;
        std::uint64_t oldGlobalVersion = 0;
        std::uint64_t newGlobalVersion = 0;
        std::uint64_t snapshotCommitOrdinal = 0;
        std::string triggerReason;
        std::vector<LoopEdgeVisual> loopEdges;
        std::vector<FrameOptimizationDelta> frameUpdates;
        float preMaxSurfaceErrMm = 0.0f;
        float postMaxSurfaceErrMm = 0.0f;
        float solverTimeMs = 0.0f;
    };

    using FramePointCloudCallbackPtr = std::function<void(const FramePointCloudEvent&)>;
    using OptimizationVisualCallbackPtr = std::function<void(const OptimizationVisualEvent&)>;

}

/**********************************************************************
    * @class SlamInterface
    * @brief 统一对外接口（DLL导出），兼容旧版与新版
    * @note 所有内部实现通过前向声明隐藏，仅暴露公开方法
    *       外部项目无法访问内部头文件或数据结构
    **********************************************************************/
class SLAMDLL_API SlamInterface
{
public:
    SlamInterface();
    ~SlamInterface();

    // ===== 系统生命周期 =====
    bool Init(const std::string& jsonConfig = "", bool print = false);
    bool Start();
    bool Pause();
    bool Finish(int timeout_ms = -1);
    bool Stop();
    bool GlobalOptimization();

    // Runs one batchEnd diagnostic solve on a paused Tracking V3 graph.
    // May take time; call on a worker. Does not change poses, fusion or callbacks.
    bool RunBatchEndOptimizationShadow();
    bool IsPaused();
    static constexpr int kDefaultFficpSimpleRate = 4;
    static constexpr double kDefaultFficpMaxDistance = 10.0;
    static constexpr double kDefaultFficpDeleteThr = 5.0;
    static constexpr bool kDefaultFficpAccurateMode = true;
    static constexpr int kDefaultFficpLeastNum = 30;
    bool RunFullFrameICPWhenPaused();
    bool RunFullFrameICPWhenPaused(int simpleRate, double maxDistance, double deleteThr,
        bool accurateMode, int leastNum);

    // ===== 全局优化配置 (新方法) =====
    void SetOptimizationMode(bool useTeethScanOptDirectImpl);
    void SetTeethScanOptEngine(const std::string& engine);
    void ConfigureTeethScanOptDirectImpl(int simpleRate, double maxDistance, double centerDiffThr,
        double adjMeanDisThr, double deleteThr, bool accurateMode, int leastNum, int adjPairNumThr);
    void ConfigureTeethScanOptDirectImpl(int simpleRate, double maxDistance, double centerDiffThr,
        double angleDiffThr, double adjMeanDisThr, double deleteThr, bool accurateMode, int leastNum, int adjPairNumThr);
    void ConfigureFullFrameICP(int simpleRate, double maxDistance, double deleteThr,
        bool accurateMode, int leastNum);

    // ===== 数据输入/输出,相机参数设置 =====
    void SetCameraMatrix(cv::Mat& cameraparam);
    // Tracking V3 accepts an empty imgNorm and derives normals from ordered XYZ.
    bool InputFrameMat(cv::Mat& imgDepth, cv::Mat& imgColor, cv::Mat& imgNorm, cv::Mat& imgMask, int id); // 有AI FLAG版本
    bool InputFrameMat(cv::Mat& imgDepth, cv::Mat& imgColor, cv::Mat& imgNorm, int id); // Overload
    void OutputPointClouds(std::vector<Eigen::Vector3f>& points,
        std::vector<Eigen::Vector3f>& normals,
        std::vector<Eigen::Vector3f>& colors,
        bool isMesh = false,
        bool isFront = true);
    bool SaveMesh(const std::string& path);
    bool SaveIncrementalMesh(const std::string& path);

    // ===== 回调注册（兼容旧版本） =====
    void SetPointCloudCallback(mastercontrol::PointCloudCallBackPtr cb);
    void SetMeshCallback(mastercontrol::MarchingCubeMeshCallBack cb);
    void SetChunkMeshCallback(mastercontrol::MarchingCubeChunkMeshCallBack cb);
    void SetTrackingStatusCallback(mastercontrol::TrackingStatusCallBack cb);
    void SetChunkColorMeshCallback(mastercontrol::MCChunkColorMeshCallBack cb);
    // Invoke the callback with a complete V3 chunk snapshot before resuming input.
    // In incremental mode normal chunk callbacks run on a worker; empty
    // chunks erase the given ID and a full snapshot replaces the prior set.
    bool EmitFullChunkColorMeshSnapshot();
    void SetGlobalOptimizationPointCloudCallback(mastercontrol::GlobalOptimizationPointCloudCallbackPtr cb);
    void SetGlobalOptimizationFrameRtCallback(mastercontrol::GlobalOptimizationFrameRtCallbackPtr cb);

    // Register after Init() with the Tracking V3 backend. Registration survives ClearTsdfVolume().
    // Pass an empty callback to unsubscribe.
    // One delivery thread per session invokes both callbacks in sequence. The version change
    // is delivered before any point cloud at the new version. Copy or enqueue before returning;
    // the reference expires on return. Use sessionEpoch/globalVersion when consuming across threads.
    bool SetFramePointCloudCallback(mastercontrol::FramePointCloudCallbackPtr cb);
    bool SetOptimizationVisualCallback(mastercontrol::OptimizationVisualCallbackPtr cb);

    //主动读取前台场或者后台场SLAM数据
    bool GetFusionData(mastercontrol::MeshData& outData, bool isMesh, bool isFront);
    bool GetIncrementalFusionData(mastercontrol::MeshData& outData, bool isMesh);
    bool GetResumePose(Eigen::Matrix4f& pose);

    // 八叉树场独立序列化与内存管控。
    // Tracking V3 保留此 API 名称以兼容旧调用方，但保存/加载的是 mesh cache
    // 和 resume pose；它不恢复 V3 point-map、TSDF volume 或可继续扫描的状态。
    bool SaveTsdfVolume(const std::string& path);
    bool LoadTsdfVolume(const std::string& path);
    bool LoadTsdfVolume(const std::string& path, Eigen::Matrix4f& resumePose, bool& hasResumePose);
    bool ClearTsdfVolume();

    bool DeleteFusionData(const std::vector<Eigen::Vector3f>& vertices);

    // ===== 选择性融合兼容接口 =====
    void EnableSelectiveFusionMode(bool enable);
    void ClearDeletedRegions();
    bool IsSelectiveFusionMode();

private:
    // ===== 私有成员（前向声明） =====
    std::shared_ptr<FusionAlgoManagerTeeth> _fusionMgr;
    std::shared_ptr<AddFrameWorker> _addFrameWorker;
    SlamBuffer<ScanData>* pSlamBuffer = nullptr;
    CommonParameter* _commonParam = nullptr;
    std::unique_ptr<aidite::slam::tracking_v3::TrackingV3Runtime> _trackingV3Runtime;
    std::string _trackingV3JsonConfig;

    // ===== 旧版兼容回调 =====
    mastercontrol::PointCloudCallBackPtr _cloudCallback = nullptr;
    mastercontrol::MarchingCubeMeshCallBack _meshCallback = nullptr;
    mastercontrol::MarchingCubeChunkMeshCallBack _chunkMeshCallback = nullptr;
    mastercontrol::TrackingStatusCallBack _trackingCallback = nullptr;
    mastercontrol::MCChunkColorMeshCallBack _chunkColorMeshCallback = nullptr;
    mastercontrol::GlobalOptimizationPointCloudCallbackPtr _globalOptimizationPointCloudCallback = nullptr;
    mastercontrol::GlobalOptimizationFrameRtCallbackPtr _globalOptimizationFrameRtCallback = nullptr;

    // ===== 内部状态 =====
    bool _isRunning = false;
    bool _resumePendingAfterLoad = false;
};

