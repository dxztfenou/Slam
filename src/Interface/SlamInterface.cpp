#include "SlamInterface.h"
#include <iostream>
#include <fstream>
#include <filesystem>
#include "FusionParIScan.h"
#include "ParamsJson.h"
#include "ContinuousRegistration.h"
#include "FusionAlgoManagerTeeth.h"
#include "Workers/AddFrameWorker.h"
#include "SlamBuffer.hpp"
#include "ScanData.h"
#include "CommonParameter.h"
#include "PointImage.h"
#include "CloudWithWeight.h"
#include "ReturnDataRebuildTeeth.h"
#include "FusionDataTeeth.h"
#include "ReturnDataFusionTeeth.h"
#include "Log.h"
#include <algorithm>
#include <cctype>
#include <cstdlib>
#include <sstream>

static void DefaultMapCallback(void*, PointImage*, RigidMatrix) {}

namespace {

std::string ToEnvString(double value)
{
    std::ostringstream oss;
    oss << value;
    return oss.str();
}

std::string ToEnvString(int value)
{
    return std::to_string(value);
}

void SetPairEnv(const char* name, const std::string& value)
{
    _putenv_s(name, value.c_str());
}

void ClearPairEnv(const char* name)
{
    _putenv_s(name, "");
}

std::string NormalizePreset(std::string preset)
{
    std::transform(preset.begin(), preset.end(), preset.begin(),
        [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    return preset;
}

void ClearPairStrategyEnvironment()
{
    const char* names[] = {
        "SLAM_PAIR_DISTANCE_CAP",
        "SLAM_PAIR_BAND_TOPK_POLICY",
        "SLAM_PAIR_GRAPH_PROTECT",
        "SLAM_PAIR_LONG_RANGE_RESERVE",
        "SLAM_PAIR_LONG_RANGE_THRESHOLD",
        "SLAM_PAIR_LONG_RANGE_PER_GROUP",
        "SLAM_PAIR_QUALITY_POLICY",
        "SLAM_PAIR_QUALITY_MIN_GROUP_DEGREE",
        "SLAM_PAIR_RUNTIME_QUALITY_FILTER",
        "SLAM_PAIR_RUNTIME_LOW_WEIGHT_RATIO",
        "SLAM_PAIR_RUNTIME_HIGH_ERR_RATIO",
        "SLAM_PAIR_RUNTIME_MIN_GROUP_DEGREE",
        "SLAM_PAIR_RUNTIME_MAX_GROUP_PAIRS",
        "SLAM_PAIR_RUNTIME_DOWNWEIGHT_COEF",
        "SLAM_PAIR_RUNTIME_MIN_EVIDENCE_HITS",
        "SLAM_PAIR_RUNTIME_LONG_RANGE_PROTECT_THRESHOLD",
        "SLAM_PAIR_RUNTIME_LOCAL_SUPPORT_THRESHOLD"
    };
    for (const char* name : names) {
        ClearPairEnv(name);
    }
}

void ApplyPairStrategyConfig(const PairStrategyOption& cfg)
{
    if (!cfg.configured) {
        LogInfo("PairStrategyConfig: no pairStrategy in JSON; using environment/default pair strategy.");
        return;
    }

    ClearPairStrategyEnvironment();

    bool enableDistanceCap = false;
    double distanceCap = cfg.distanceCap;
    std::string bandTopKPolicy = cfg.bandTopKPolicy;
    bool enableGraphProtect = cfg.enableGraphProtect;
    bool enableLongRangeReserve = false;
    double longRangeThreshold = cfg.longRangeThreshold;
    int longRangePerGroup = cfg.longRangePerGroup;
    std::string qualityPolicy;
    int qualityMinGroupDegree = cfg.qualityMinGroupDegree;
    std::string runtimeQualityFilter;
    double runtimeLowWeightRatio = cfg.runtimeLowWeightRatio;
    double runtimeHighErrRatio = cfg.runtimeHighErrRatio;
    int runtimeMinGroupDegree = cfg.runtimeMinGroupDegree;
    int runtimeMaxGroupPairs = cfg.runtimeMaxGroupPairs;
    double runtimeDownweightCoef = cfg.runtimeDownweightCoef;
    int runtimeMinEvidenceHits = cfg.runtimeMinEvidenceHits;
    double runtimeLongRangeProtectThreshold = cfg.runtimeLongRangeProtectThreshold;
    double runtimeLocalSupportThreshold = cfg.runtimeLocalSupportThreshold;

    const std::string preset = NormalizePreset(cfg.preset);
    if (preset.empty() || preset == "default" || preset == "no-cap" || preset == "none") {
        // Intentionally empty: clearing the env above selects the default behavior.
    } else if (preset == "cap80") {
        enableDistanceCap = true;
        distanceCap = cfg.distanceCap > 0.0 ? cfg.distanceCap : 80.0;
    } else if (preset == "bandtopk-d70") {
        bandTopKPolicy = "d70_all_d80_k5";
    } else if (preset == "quality-v1") {
        qualityPolicy = "distance_rank_v1";
        enableLongRangeReserve = true;
        longRangeThreshold = 80.0;
        longRangePerGroup = 1;
    } else if (preset == "downweight8" || preset == "quality-v1-runtime-downweight8") {
        qualityPolicy = "distance_rank_v1";
        enableLongRangeReserve = true;
        longRangeThreshold = 80.0;
        longRangePerGroup = 1;
        runtimeQualityFilter = "low_weight_high_err_downweight_v1";
        runtimeLowWeightRatio = 0.25;
        runtimeHighErrRatio = 2.0;
        runtimeMinGroupDegree = 4;
        runtimeMaxGroupPairs = 8;
        runtimeDownweightCoef = 0.35;
    } else if (preset == "stable8lr" || preset == "quality-v1-runtime-downweight-stable8-lrprotect") {
        qualityPolicy = "distance_rank_v1";
        enableLongRangeReserve = true;
        longRangeThreshold = 80.0;
        longRangePerGroup = 1;
        runtimeQualityFilter = "low_weight_high_err_downweight_longrange_aware_v1";
        runtimeLowWeightRatio = 0.25;
        runtimeHighErrRatio = 2.0;
        runtimeMinGroupDegree = 4;
        runtimeMaxGroupPairs = 8;
        runtimeDownweightCoef = 0.35;
        runtimeMinEvidenceHits = 2;
        runtimeLongRangeProtectThreshold = 80.0;
    } else if (preset != "custom") {
        LogWarn("PairStrategyConfig: unknown preset '{}'; applying explicit custom fields only.", cfg.preset);
    }

    if (cfg.enableDistanceCap) {
        enableDistanceCap = true;
        distanceCap = cfg.distanceCap;
    }
    if (!cfg.bandTopKPolicy.empty()) {
        bandTopKPolicy = cfg.bandTopKPolicy;
    }
    if (cfg.enableGraphProtect) {
        enableGraphProtect = true;
    }
    if (cfg.enableLongRangeReserve) {
        enableLongRangeReserve = true;
        longRangeThreshold = cfg.longRangeThreshold;
        longRangePerGroup = cfg.longRangePerGroup;
    }
    if (!cfg.qualityPolicy.empty()) {
        qualityPolicy = cfg.qualityPolicy;
    }
    if (!cfg.runtimeQualityFilter.empty()) {
        runtimeQualityFilter = cfg.runtimeQualityFilter;
    }

    if (enableDistanceCap) {
        SetPairEnv("SLAM_PAIR_DISTANCE_CAP", ToEnvString(distanceCap));
    }
    if (!bandTopKPolicy.empty()) {
        SetPairEnv("SLAM_PAIR_BAND_TOPK_POLICY", bandTopKPolicy);
    }
    if (enableGraphProtect) {
        SetPairEnv("SLAM_PAIR_GRAPH_PROTECT", "1");
    }
    if (enableLongRangeReserve) {
        SetPairEnv("SLAM_PAIR_LONG_RANGE_RESERVE", "1");
        SetPairEnv("SLAM_PAIR_LONG_RANGE_THRESHOLD", ToEnvString(longRangeThreshold));
        SetPairEnv("SLAM_PAIR_LONG_RANGE_PER_GROUP", ToEnvString(longRangePerGroup));
    }
    if (!qualityPolicy.empty()) {
        SetPairEnv("SLAM_PAIR_QUALITY_POLICY", qualityPolicy);
    }
    if (qualityMinGroupDegree > 0) {
        SetPairEnv("SLAM_PAIR_QUALITY_MIN_GROUP_DEGREE", ToEnvString(qualityMinGroupDegree));
    }
    if (!runtimeQualityFilter.empty()) {
        SetPairEnv("SLAM_PAIR_RUNTIME_QUALITY_FILTER", runtimeQualityFilter);
        SetPairEnv("SLAM_PAIR_RUNTIME_LOW_WEIGHT_RATIO", ToEnvString(runtimeLowWeightRatio));
        SetPairEnv("SLAM_PAIR_RUNTIME_HIGH_ERR_RATIO", ToEnvString(runtimeHighErrRatio));
        SetPairEnv("SLAM_PAIR_RUNTIME_MIN_GROUP_DEGREE", ToEnvString(runtimeMinGroupDegree));
        SetPairEnv("SLAM_PAIR_RUNTIME_MAX_GROUP_PAIRS", ToEnvString(runtimeMaxGroupPairs));
        SetPairEnv("SLAM_PAIR_RUNTIME_DOWNWEIGHT_COEF", ToEnvString(runtimeDownweightCoef));
        SetPairEnv("SLAM_PAIR_RUNTIME_MIN_EVIDENCE_HITS", ToEnvString(runtimeMinEvidenceHits));
        SetPairEnv("SLAM_PAIR_RUNTIME_LONG_RANGE_PROTECT_THRESHOLD", ToEnvString(runtimeLongRangeProtectThreshold));
        SetPairEnv("SLAM_PAIR_RUNTIME_LOCAL_SUPPORT_THRESHOLD", ToEnvString(runtimeLocalSupportThreshold));
    }

    LogInfo(
        "PairStrategyConfig: applied from JSON preset='{}', distanceCapEnabled={}, distanceCap={}, bandTopKPolicy='{}', graphProtect={}, qualityPolicy='{}', longRangeReserve={}, longRangeThreshold={}, longRangePerGroup={}, runtimeFilter='{}', runtimeMaxGroupPairs={}, runtimeMinGroupDegree={}, runtimeDownweightCoef={}",
        cfg.preset, enableDistanceCap, distanceCap, bandTopKPolicy, enableGraphProtect, qualityPolicy, enableLongRangeReserve,
        longRangeThreshold, longRangePerGroup, runtimeQualityFilter, runtimeMaxGroupPairs,
        runtimeMinGroupDegree, runtimeDownweightCoef);
}

} // namespace

SlamInterface::SlamInterface()
{
}

SlamInterface::~SlamInterface()
{
	Stop();
}

/*---------------------------------------
 * 初始化系统
 * @param jsonConfig: JSON格式的配置字符串，若为空则使用默认参数
 ---------------------------------------*/
bool SlamInterface::Init(const std::string& jsonConfig, bool print)
{
	_fusionMgr = std::make_shared<FusionAlgoManagerTeeth>();

	// 1) 先用默认值初始化参数
	FusionParameter fusionPar;    fusionPar.set_default_parameter();
	TrackParameter trackPar;      trackPar.set_default_parameter();
	CommonParameter commonPar;    commonPar.set_default_parameter();
	RealtimeRegistPar regPar;
	DeleteIslandPar deletePar = { 0, 0, 0, false }; 

	// 2) 如果提供了JSON配置，从JSON字符串加载参数并覆盖默认值 (一次性加载所有参数)
	if (!jsonConfig.empty()) {
		std::string err;
		if (!LoadAlgParamsFromString(jsonConfig, fusionPar, trackPar, commonPar, regPar, deletePar, &err)) {
			// 继续使用默认参数
			LogError("SlamInterface Init: Failed to load params from JSON: " + err);
		}
	}

    ApplyPairStrategyConfig(regPar.opt.pairStrategy);

	// 3)组装 FusionParIScan
	FusionParIScan allPar(fusionPar, trackPar, commonPar, regPar, deletePar);

	if (print) {
		// 打印当前配置参数到控制台
		LogInfo("SlamInterface Init---> Current config parameters: ");
		commonPar.Print(std::cout);
		fusionPar.Print(std::cout);
		trackPar.Print(std::cout);
	}

	// 保存 CommonParameter 供 InputFrameMat 使用
	_commonParam = new CommonParameter(commonPar);

	// 4) 初始化算法
	if (!_fusionMgr->ini(&allPar)) {
		LogError("SlamInterface Init---> manager ini() failed");
		return false;
	}
	if (!_fusionMgr->is_algorithim_initialized()) {
		LogError("SlamInterface Init---> manager ini() failed");
		return false;
	}

	LogInfo("SlamInterface---> Init success.");

	return true;
}

/*---------------------------------------
 * 开始
 ---------------------------------------*/
bool SlamInterface::Start()
{
	if (_resumePendingAfterLoad) {
		LogInfo("SlamInterface---> Start: resume pending after load, calling fusion_resume.");
		_fusionMgr->fusion_resume();
		pSlamBuffer = _fusionMgr->get_fusion_buffer();
		_isRunning = true;
		_resumePendingAfterLoad = false;
		return true;
	}

	// 如果已经在运行（即：处于启动或暂停状态），则执行恢复逻辑
	if (_isRunning) {
		LogInfo("SlamInterface---> Start called while running, resuming existing session.");
		_fusionMgr->fusion_resume();
		if (!pSlamBuffer) {
			pSlamBuffer = _fusionMgr->get_fusion_buffer();
		}
		return true;
	}

	// Register callbacks with _fusionMgr before starting
	// This allows callbacks set after Init() but before Start() to be properly registered
	_fusionMgr->set_chunk_mesh_call_back(_chunkColorMeshCallback);
	_fusionMgr->set_tracking_status_call_back(_trackingCallback);
	_fusionMgr->set_global_optimization_pointcloud_call_back(_globalOptimizationPointCloudCallback);
	_fusionMgr->set_global_optimization_framert_call_back(_globalOptimizationFrameRtCallback);


	_fusionMgr->fusion_start();
	// 获取融合缓冲区指针// 需要在 fusion_start 之后获取，因为 fusion_buffer 在 ini 过程中创建
	pSlamBuffer = _fusionMgr->get_fusion_buffer();
	
	_isRunning = true;
	LogInfo("SlamInterface---> Start: New scan session initiated.");
	return true;
}

/*---------------------------------------
 * 暂停
 ---------------------------------------*/
bool SlamInterface::Pause()
{
	_fusionMgr->fusion_pause();

	LogInfo("SlamInterface---> Pause.");
	return true;
}


bool SlamInterface::Finish(int timeout_ms)
{
	if (!_fusionMgr) return false;
	bool ret = _fusionMgr->wait_for_processing(timeout_ms);
	if (ret) {
		LogInfo("SlamInterface---> Finish: Front pipeline drained.");
	}

	// 停止扫描后，仅在完全排空缓冲区的前提下（未超时），才执行一次最终收尾同步。
	// ContinuousRegistration 模式下，这里只负责消费 pending update；
	// TeethScanOptDirectImpl 模式下，显式全局优化仍由独立接口控制。
	if (_fusionMgr) {
		if (ret) {
			LogInfo("SlamInterface---> Finish: Triggering final optimization finalization...");
			_fusionMgr->finalize_pending_optimization_update();
			LogInfo("SlamInterface---> Finish: Final optimization finalization completed.");
		} else {
			LogWarn("SlamInterface---> Finish: Front pipeline drain timed out. Skipping final optimization finalization to avoid deadlock and preserve responsiveness.");
		}
	}

	return ret;
}

/*---------------------------------------
 * 停止
 ---------------------------------------*/
bool SlamInterface::Stop()
{
	if (!_fusionMgr) return false;

	_fusionMgr->fusion_end();
	_fusionMgr->release();
	_isRunning = false;
	_resumePendingAfterLoad = false;

	// 清理 CommonParameter
	if (_commonParam) {
		delete _commonParam;
		_commonParam = nullptr;
	}

	LogInfo("SlamInterface---> Stop.");
	return true;
}

/*---------------------------------------
 * 触发全局优化
 ---------------------------------------*/
bool SlamInterface::GlobalOptimization()
{
    if (!_fusionMgr) return false;

    return _fusionMgr->global_optimization();
}

/*---------------------------------------
 * 设置全局优化模式
 * @param useTeethScanOptDirectImpl: true=DirectImpl方法, false=标志位方法
 ---------------------------------------*/
void SlamInterface::SetOptimizationMode(bool useTeethScanOptDirectImpl)
{
    if (_fusionMgr) {
        _fusionMgr->set_optimization_mode(useTeethScanOptDirectImpl);
    }
}

/*---------------------------------------
 * 配置 TeethScanOptDirectImpl 参数
 ---------------------------------------*/
void SlamInterface::ConfigureTeethScanOptDirectImpl(int simpleRate, double maxDistance, double centerDiffThr,
    double angleDiffThr, double adjMeanDisThr, double deleteThr, bool accurateMode, int leastNum, int adjPairNumThr)
{
    if (_fusionMgr) {
        _fusionMgr->configure_teeth_scan_opt_direct_impl(simpleRate, maxDistance, centerDiffThr,
            angleDiffThr, adjMeanDisThr, deleteThr, accurateMode, leastNum, adjPairNumThr);
    }
}

/*---------------------------------------
 * 单独设置相机参数
 ---------------------------------------*/
void SlamInterface::SetCameraMatrix(cv::Mat& cameraparam) {
	CameraInParam camParam;
	camParam.set_param(cameraparam.at<double>(2, 3), cameraparam.at<double>(2, 3),  // fx = fy
		-cameraparam.at<double>(0, 3), -cameraparam.at<double>(1, 3));              // c_x'，// c_y'

	_commonParam->set_cameraInparam(camParam);
	return;
}

/*---------------------------------------
 * 添加帧（帧ID：外部调用者赋值）
 ---------------------------------------*/
bool SlamInterface::InputFrameMat(cv::Mat& imgDepth, cv::Mat& imgColor, cv::Mat& imgNorm, cv::Mat& imgMask, int id)
{
	PointImage* ptImg = new PointImage();

	// 使用配置参数初始化 PointImage
	ptImg->ini(_commonParam->imageSize(0), _commonParam->imageSize(1));
	ptImg->setZero();
	ptImg->set_camPar(_commonParam->get_camPar());
	ptImg->set_leftupcoor(_commonParam->leftUpCoor);
	ptImg->set_sampleX(_commonParam->sampleRata);
	ptImg->set_sampleY(_commonParam->sampleRata);

	ptImg->enable_vFlag();
	ptImg->enable_vWeight();
	ptImg->enable_vNormal();
	ptImg->enable_vColor();

	//对应扫描帧ID
	ptImg->set_id(id);

	std::vector<Eigen::Vector3f>& vNrvs = ptImg->get_vNrvs();
	std::vector<float>& vWeights = ptImg->get_vWeights();

	const int rows = imgDepth.rows;
	const int cols = imgDepth.cols;

	const cv::Vec3f* pDepth = imgDepth.ptr<cv::Vec3f>(0);
	const cv::Vec3f* pNorm = imgNorm.ptr<cv::Vec3f>(0);
	const cv::Vec3b* pColor = imgColor.ptr<cv::Vec3b>(0);
	
	// Check if mask is valid and compatible
	bool hasMask = !imgMask.empty() && imgMask.rows == rows && imgMask.cols == cols && imgMask.type() == CV_8UC1;
	const uchar* pMask = hasMask ? imgMask.ptr<uchar>(0) : nullptr;

	for (int v = 0; v < rows; ++v)
	{
		for (int u = 0; u < cols; ++u)
		{
			const int m = v * cols + u;
			const cv::Vec3f& xyz = pDepth[m];

			// 提前跳过无效点，避免后续不必要的计算
			if (xyz[2] <= 0) {
				continue;
			}

			const cv::Vec3f& nxnynz = pNorm[m];
			ptImg->get_vCoord(m) = Eigen::Vector3f(xyz[0], xyz[1], xyz[2]);
			vNrvs[m] = Eigen::Vector3f(nxnynz[0], nxnynz[1], nxnynz[2]);
			vWeights[m] = 1.0f;

			Eigen::Vector3f color(pColor[m][2] / 255.0f, pColor[m][1] / 255.0f, pColor[m][0] / 255.0f);
			ptImg->set_vColor(m, color);

			// AI Flag Setting from Mask
			if (hasMask) {
				uchar maskVal = pMask[m];
				if (maskVal > 0) {
					// Assuming maskVal maps directly to AI Flag (1=Teeth, 2=Gum)
					ptImg->get_vFlag(m).set_ai_flag(maskVal);
				}
			}
		}
	}

	CloudWithWeight* pWCloud = new CloudWithWeight();
	pWCloud->enable_vWeight();
	pWCloud->set_vWeights(ptImg->get_vWeights());

	ptImg->delete_island(_commonParam->frameIslandRange, _commonParam->frameIslandDist, _commonParam->frameIslandThre);

	ReturnDataRebuildTeeth* pRebuildRetData = new ReturnDataRebuildTeeth();
	pRebuildRetData->set_picture_id(id);
	pRebuildRetData->set_current_frame(ptImg, pWCloud, id);

	FusionDataTeeth* pFusionData = new FusionDataTeeth();
	pFusionData->set_fusion_param(false, true, 300, 30);
	pFusionData->_frameId = id;

	std::shared_ptr<ScanData> pScanData = std::make_shared<ScanData>();
	pScanData->set_rebuild_return_data(pRebuildRetData);
	pScanData->set_fusion_data(pFusionData);
	pScanData->set_fusion_return_data(new ReturnDataFusionTeeth());

	if (pSlamBuffer) {
		// [Branch_1229:帧计数逻辑修改] 在放入缓冲区之前，增加待处理帧计数器
		FusionTrackWorker* worker = _fusionMgr->get_fusionTrackWorker_handle();
		if (worker) {
			worker->increment_pending_frames(id);
		}
		pSlamBuffer->put(pScanData);
	}

	// 旧版兼容回调
	if (_cloudCallback)
	{
		std::vector<Eigen::Vector3f> Coords, normals; //_zhou_1106 确定新版本要用的话再在前面声明并逐个赋值
		Eigen::Matrix4f pose = Eigen::Matrix4f::Identity();
		_cloudCallback(Coords, normals, pose);
	}

	return true;
}

/*---------------------------------------
 * 添加帧（兼容接口，无AI_Flag mask）
 ---------------------------------------*/
bool SlamInterface::InputFrameMat(cv::Mat& imgDepth, cv::Mat& imgColor, cv::Mat& imgNorm, int id)
{
	cv::Mat imgMask; // Empty mask
	return InputFrameMat(imgDepth, imgColor, imgNorm, imgMask, id);
}

/*---------------------------------------
 * 输出点云结果
 ---------------------------------------*/
 // 借鉴老版本接口结构
void SlamInterface::OutputPointClouds(std::vector<Eigen::Vector3f>& points,
	std::vector<Eigen::Vector3f>& normals,
	std::vector<Eigen::Vector3f>& colors,
	bool isMesh,
	bool isFront)
{
	if (!_fusionMgr) return;

	mastercontrol::MeshData meshData;
	// Retrieve fusion data (points, normals, colors)
	if (_fusionMgr->get_fusion_data(meshData, isMesh, isFront)) {
		points = std::get<0>(meshData);
		colors = std::get<1>(meshData);
		normals = std::get<2>(meshData);
	}

	return;
}

/*---------------------------------------
 * 保存 Mesh（简单保存点云为txt）
 ---------------------------------------*/
bool SlamInterface::SaveMesh(const std::string& path)
{
	std::vector<Eigen::Vector3f> pts, normals, colors;
	OutputPointClouds(pts, normals, colors);

	if (pts.empty())
		return false;

	std::ofstream out(path);
	if (!out.is_open()) return false;

	for (size_t i = 0; i < pts.size(); ++i)
	{
		Eigen::Vector3f p = pts[i];
		Eigen::Vector3f c = (i < colors.size()) ? colors[i] : Eigen::Vector3f(0.7f, 0.7f, 0.7f);
		out << p.x() << " " << p.y() << " " << p.z() << " "
			<< c.x() << " " << c.y() << " " << c.z() << "\n";
	}
	out.close();

	std::cout << "SlamInterface---> Mesh saved to " << path << std::endl;
	return true;
}

bool SlamInterface::GetResumePose(Eigen::Matrix4f& pose)
{
	if (!_fusionMgr) return false;
	return _fusionMgr->get_resume_pose(pose);
}

/*---------------------------------------
 * 回调注册
 ---------------------------------------*/
void SlamInterface::SetPointCloudCallback(mastercontrol::PointCloudCallBackPtr cb)
{
	_cloudCallback = cb;
}

void SlamInterface::SetMeshCallback(mastercontrol::MarchingCubeMeshCallBack cb)
{
	_meshCallback = cb;
}

void SlamInterface::SetChunkMeshCallback(mastercontrol::MarchingCubeChunkMeshCallBack cb)
{
	_chunkMeshCallback = cb;
}

void SlamInterface::SetTrackingStatusCallback(mastercontrol::TrackingStatusCallBack cb)
{
	_trackingCallback = cb;
}

void SlamInterface::SetChunkColorMeshCallback(mastercontrol::MCChunkColorMeshCallBack cb)
{
	_chunkColorMeshCallback = cb;
}

void SlamInterface::SetGlobalOptimizationPointCloudCallback(mastercontrol::GlobalOptimizationPointCloudCallbackPtr cb)
{
	_globalOptimizationPointCloudCallback = cb;
}

void SlamInterface::SetGlobalOptimizationFrameRtCallback(mastercontrol::GlobalOptimizationFrameRtCallbackPtr cb)
{
	_globalOptimizationFrameRtCallback = cb;
}

/*---------------------------------------
 * 主动读取前台场或者后台场SLAM数据
 * outData:输出的数据  isMesh:网格或点云  isFront:前台场或者后台场
 ---------------------------------------*/
bool SlamInterface::GetFusionData(mastercontrol::MeshData& outData, bool isMesh, bool isFront)
{
	if (!_fusionMgr) return false;

	return _fusionMgr->get_fusion_data(outData, isMesh, isFront);
}

bool SlamInterface::SaveTsdfVolume(const std::string& path)
{
	if (!_fusionMgr) return false;
	return _fusionMgr->save_tsdf_volume(path);
}

bool SlamInterface::LoadTsdfVolume(const std::string& path)
{
	if (!_fusionMgr) return false;

	const bool loadOk = _fusionMgr->load_tsdf_volume(path);
	if (!loadOk) {
		return false;
	}

	pSlamBuffer = nullptr;
	_isRunning = false;
	_resumePendingAfterLoad = true;
	LogInfo("SlamInterface---> LoadTsdfVolume: loaded TSDF and marked resume pending for next Start.");
	return true;
}

bool SlamInterface::LoadTsdfVolume(const std::string& path, Eigen::Matrix4f& resumePose, bool& hasResumePose)
{
	hasResumePose = false;
	resumePose = Eigen::Matrix4f::Identity();

	if (!LoadTsdfVolume(path))
	{
		return false;
	}

	hasResumePose = GetResumePose(resumePose);
	if (hasResumePose)
	{
		LogInfo("SlamInterface---> LoadTsdfVolume(overload): resumePoseT=({:.3f},{:.3f},{:.3f})",
			resumePose(0, 3), resumePose(1, 3), resumePose(2, 3));
	}
	else
	{
		LogWarn("SlamInterface---> LoadTsdfVolume(overload): no resume pose available.");
	}

	return true;
}

bool SlamInterface::ClearTsdfVolume()
{
	if (!_fusionMgr) return false;
	return _fusionMgr->clear_tsdf_volume();
}
