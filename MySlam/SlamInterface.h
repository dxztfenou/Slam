#pragma once
/**********************************************************************
 * 文件名: SlamInterface.h
 * 功能:   新版牙科SLAM接口层
 *         封装 FusionAlgoManagerTeeth + 各 Worker，提供外部统一调用
 *
 * 备注:
 *   - 新版基于 Worker 架构 (AddFrame / FusionTrack / PoseFusion / RealtimeRegist)
 *   - 下方 namespace mastercontrol 中 typedef 与回调接口为兼容旧版本而保留
 **********************************************************************/

#ifdef SLAMDLL_EXPORTS
#define SLAMDLL_API __declspec(dllexport)
#else
#define SLAMDLL_API __declspec(dllimport)
#endif

#include <memory>
#include <string>
#include <map>
#include <functional>
#include <vector>
#include <opencv2/core.hpp>
#include <Eigen/Dense>
#include <OpenMesh/Core/Mesh/TriMesh_ArrayKernelT.hh>

#include "FusionAlgoManagerTeeth.h"
#include "AddFrameWorker.h"
#include "FusionTrackWorker.h"
#include "PoseFusionWorker.h"
#include "realTimeRegistWorker.h"
#include "CloudWithWeight.h"
#include "ReturnDataRebuildTeeth.h"
#include "FusionDataTeeth.h"
#include "ReturnDataFusionTeeth.h"
#include "CommonParameter.h"


/**********************************************************************
    * 以下 namespace mastercontrol
    * ------------------------------------------------------------
    * 保留自老版本 SlamInterface
    * 主要用于兼容旧UI层/主控程序 //注：后续主控程序不需要调用则应该删除
    **********************************************************************/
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
}

/**********************************************************************
    * @class SlamInterface
    * @brief 统一对外接口（DLL导出），兼容旧版与新版
    **********************************************************************/
class SLAMDLL_API SlamInterface
{
public:
    SlamInterface();
    ~SlamInterface();

	// 系统初始化、暂停、开始、停止
    bool Init(const std::string& jsonConfig = "", bool print = false);
    bool Start();
    bool Pause();
    bool Stop();

    // 推入一帧数据
    bool InputFrameMat(cv::Mat& imgDepth, cv::Mat& imgColor, cv::Mat& imgNorm, int id);

    // 输出重建点云结果（点、法向、颜色）
    void OutputPointClouds(std::vector<Eigen::Vector3f>& points,
        std::vector<Eigen::Vector3f>& normals,
        std::vector<Eigen::Vector3f>& colors);

    // 保存网格
    bool SaveMesh(const std::string& path);

    // 兼容旧版本的回调注册
    void SetPointCloudCallback(mastercontrol::PointCloudCallBackPtr cb);
    void SetMeshCallback(mastercontrol::MarchingCubeMeshCallBack cb);
    void SetChunkMeshCallback(mastercontrol::MarchingCubeChunkMeshCallBack cb);
    void SetTrackingStatusCallback(mastercontrol::TrackingStatusCallBack cb);

private:
    std::shared_ptr<FusionAlgoManagerTeeth> _fusionMgr;
    std::shared_ptr<AddFrameWorker> _addFrameWorker;
    std::shared_ptr<FusionTrackWorker> _fusionTrackWorker;
    std::shared_ptr<PoseFusionWorker> _poseFusionWorker;
    std::shared_ptr<RealtimeRegistWorker> _realTimeWorker;
    SlamBuffer<ScanData>* pSlamBuffer = nullptr; 

    // 旧版兼容回调
    mastercontrol::PointCloudCallBackPtr _cloudCallback = nullptr;
    mastercontrol::MarchingCubeMeshCallBack _meshCallback = nullptr;
    mastercontrol::MarchingCubeChunkMeshCallBack _chunkMeshCallback = nullptr;
    mastercontrol::TrackingStatusCallBack _trackingCallback = nullptr;

    bool _isRunning = false;

    // 保存配置参数
    CommonParameter _commonParam;
};

