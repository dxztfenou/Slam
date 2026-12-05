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
#include "TrackingV3/Align/PriorPoseFineAligner.h"
#include "TrackingV3/Coarse/LegacyRaycastParticleCoarseAligner.h"
#include "TrackingV3/Commit/AcceptedFrameMapProjections.h"
#include "TrackingV3/Commit/HistoryStateCommitStage.h"
#include "TrackingV3/Init/HighestConfidencePoseInitializer.h"
#include "TrackingV3/Map/LegacyOctreeTsdfBackend.h"
#include "TrackingV3/Map/PointCloudSurfaceMap.h"
#include "TrackingV3/Map/TrackingFusionSurfaceMap.h"
#include "TrackingV3/Pipeline/BasicTrackingPipeline.h"
#include "TrackingV3/Pose/SequentialSurfacePoseProvider.h"
#include "TrackingV3/Preprocess/PassThroughPreprocessStage.h"
#include "TrackingV3/Preprocess/SurfaceFrameIslandFilter.h"
#include "TrackingV3/Prior/SequentialMotionPriorEstimator.h"
#include "TrackingV3/Prior/DiagnosticMotionPriorEstimator.h"
#include "TrackingV3/Prior/LkMotionPriorEstimator.h"
#include "TrackingV3/Quality/StaticFrameQualityEvaluator.h"
#include "TrackingV3/Recovery/LegacyFeatureReLOCAdapter.h"
#include "TrackingV3/Reference/CpuSurfaceMapTrackingReferenceMapService.h"
#include "TrackingV3/Reference/SurfaceMapReferenceProvider.h"
#include "TrackingV3/Reference/TrackingReferenceSurfaceMapService.h"
#include "TrackingV3/Runtime/TrackingV3Config.h"
#include "TrackingV3/Runtime/TrackingV3Runtime.h"
#include <chrono>
#include "TrackingV3/Runtime/TrackingV3SessionFactory.h"
#include "TrackingV3/Surface/SurfaceFrame.h"
#include "TrackingV3/Surface/SurfaceTensor.h"
#include "TrackingV3/TrackingFacade.h"
#include "TrackingV3/Validate/SurfacePoseValidator.h"
#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdlib>
#include <cstdint>
#include <cstddef>
#include <iomanip>
#include <memory>
#include <mutex>
#include <sstream>
#include <utility>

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

namespace tracking_v3 = aidite::slam::tracking_v3;

void NormalizeTrackingV3MeshVectors(mastercontrol::MeshData& mesh)
{
    const auto vertexCount = std::get<0>(mesh).size();
    auto& colors = std::get<1>(mesh);
    auto& normals = std::get<2>(mesh);
    if (colors.size() < vertexCount) {
        colors.resize(vertexCount, Eigen::Vector3f(0.72F, 0.72F, 0.72F));
    }
    if (normals.size() < vertexCount) {
        normals.resize(vertexCount, Eigen::Vector3f(0.0F, 0.0F, 1.0F));
    }
}

mastercontrol::MeshData BuildMeshDataFromTrackingV3Mesh(
    tracking_v3::SurfaceMapMeshResult mesh)
{
    mastercontrol::MeshData out;
    std::get<0>(out) = std::move(mesh.vertices);
    std::get<1>(out) = std::move(mesh.colors);
    std::get<2>(out) = std::move(mesh.normals);
    std::get<3>(out) = std::move(mesh.faces);
    NormalizeTrackingV3MeshVectors(out);
    return out;
}

mastercontrol::ScanChunkMesh BuildTrackingV3MeshSnapshotChunk(
    tracking_v3::SurfaceMapMeshResult mesh,
    int snapshotChunkId)
{
    mastercontrol::ScanChunkMesh chunks;
    if (mesh.vertices.empty() || mesh.faces.empty()) {
        return chunks;
    }
    chunks.emplace(snapshotChunkId,
        BuildMeshDataFromTrackingV3Mesh(std::move(mesh)));
    return chunks;
}

bool WriteTrackingV3MeshCache(const std::string& path,
    const mastercontrol::MeshData& mesh,
    const Eigen::Matrix4f& resumePose)
{
    const auto& vertices = std::get<0>(mesh);
    const auto& colors = std::get<1>(mesh);
    const auto& normals = std::get<2>(mesh);
    const auto& faces = std::get<3>(mesh);
    if (vertices.empty() || faces.empty()) {
        return false;
    }

    const std::filesystem::path filePath(path);
    if (filePath.has_parent_path()) {
        std::error_code ec;
        std::filesystem::create_directories(filePath.parent_path(), ec);
    }

    std::ofstream out(path, std::ios::out | std::ios::trunc);
    if (!out.is_open()) {
        return false;
    }

    out << "AIDITE_TRACKING_V3_MESH_CACHE 1\n";
    out << std::setprecision(9);
    out << "pose\n";
    for (int r = 0; r < 4; ++r) {
        out << resumePose(r, 0) << ' ' << resumePose(r, 1) << ' '
            << resumePose(r, 2) << ' ' << resumePose(r, 3) << '\n';
    }
    out << "counts " << vertices.size() << ' ' << colors.size() << ' '
        << normals.size() << ' ' << faces.size() << '\n';
    out << "vertices\n";
    for (const auto& v : vertices) {
        out << v.x() << ' ' << v.y() << ' ' << v.z() << '\n';
    }
    out << "colors\n";
    for (const auto& c : colors) {
        out << c.x() << ' ' << c.y() << ' ' << c.z() << '\n';
    }
    out << "normals\n";
    for (const auto& n : normals) {
        out << n.x() << ' ' << n.y() << ' ' << n.z() << '\n';
    }
    out << "faces\n";
    for (const auto& f : faces) {
        out << f.x() << ' ' << f.y() << ' ' << f.z() << '\n';
    }
    return out.good();
}

bool ReadTrackingV3MeshCache(const std::string& path,
    mastercontrol::MeshData& mesh,
    Eigen::Matrix4f& resumePose)
{
    std::get<0>(mesh).clear();
    std::get<1>(mesh).clear();
    std::get<2>(mesh).clear();
    std::get<3>(mesh).clear();
    resumePose = Eigen::Matrix4f::Identity();

    std::ifstream in(path);
    if (!in.is_open()) {
        return false;
    }

    std::string header;
    int version = 0;
    if (!(in >> header >> version) ||
        header != "AIDITE_TRACKING_V3_MESH_CACHE" ||
        version != 1) {
        return false;
    }

    std::string token;
    if (!(in >> token) || token != "pose") {
        return false;
    }
    for (int r = 0; r < 4; ++r) {
        for (int c = 0; c < 4; ++c) {
            if (!(in >> resumePose(r, c))) {
                return false;
            }
        }
    }

    std::size_t vertexCount = 0;
    std::size_t colorCount = 0;
    std::size_t normalCount = 0;
    std::size_t faceCount = 0;
    if (!(in >> token) || token != "counts" ||
        !(in >> vertexCount >> colorCount >> normalCount >> faceCount)) {
        return false;
    }

    auto& vertices = std::get<0>(mesh);
    auto& colors = std::get<1>(mesh);
    auto& normals = std::get<2>(mesh);
    auto& faces = std::get<3>(mesh);
    vertices.resize(vertexCount);
    colors.resize(colorCount);
    normals.resize(normalCount);
    faces.resize(faceCount);

    if (!(in >> token) || token != "vertices") {
        return false;
    }
    for (auto& v : vertices) {
        if (!(in >> v.x() >> v.y() >> v.z())) {
            return false;
        }
    }

    if (!(in >> token) || token != "colors") {
        return false;
    }
    for (auto& c : colors) {
        if (!(in >> c.x() >> c.y() >> c.z())) {
            return false;
        }
    }

    if (!(in >> token) || token != "normals") {
        return false;
    }
    for (auto& n : normals) {
        if (!(in >> n.x() >> n.y() >> n.z())) {
            return false;
        }
    }

    if (!(in >> token) || token != "faces") {
        return false;
    }
    for (auto& f : faces) {
        if (!(in >> f.x() >> f.y() >> f.z())) {
            return false;
        }
    }

    return in.good() || in.eof();
}

} // namespace

namespace {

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
    const auto trackingV3Config = tracking_v3::TrackingV3ConfigLoader::load(jsonConfig);
    const bool trackingV3Enabled =
        trackingV3Config && trackingV3Config.value.usesSlamInterface();
    _trackingV3Runtime.reset();
    _trackingV3JsonConfig = trackingV3Enabled ? jsonConfig : std::string{};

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

    if (_commonParam) {
        delete _commonParam;
        _commonParam = nullptr;
    }

	// 保存 CommonParameter 供 InputFrameMat 使用
	_commonParam = new CommonParameter(commonPar);

    if (trackingV3Enabled) {
        _trackingV3Runtime = std::make_unique<tracking_v3::TrackingV3Runtime>(
            commonPar, trackingV3Config.value);
        _fusionMgr.reset();
        _addFrameWorker.reset();
        pSlamBuffer = nullptr;
        _resumePendingAfterLoad = false;
        LogInfo("SLAM_INTERFACE_TRACKING_BACKEND backend=TrackingV3 stage=Init selection=JsonTrackingV3");
        LogInfo("SlamInterface---> Init success (TrackingV3 backend).");
        return true;
    }

	_fusionMgr = std::make_shared<FusionAlgoManagerTeeth>();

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
    if (_trackingV3Runtime) {
        _trackingV3Runtime->setRealtimeMeshCallback(_chunkColorMeshCallback);
        if (!_trackingV3Runtime->start(_commonParam)) {
            return false;
        }
        _resumePendingAfterLoad = false;
        return true;
    }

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
    if (_trackingV3Runtime) {
        return _trackingV3Runtime->pause() ==
            tracking_v3::TrackingStatusCode::Ok;
    }

	_fusionMgr->fusion_pause();

	LogInfo("SlamInterface---> Pause.");
	return true;
}


bool SlamInterface::Finish(int timeout_ms)
{
    if (_trackingV3Runtime) {
        const auto finishResult = _trackingV3Runtime->finish(timeout_ms);
        if (_globalOptimizationPointCloudCallback) {
            std::vector<Eigen::Vector3f> vertices =
                finishResult.snapshot.vertices;
            std::vector<Eigen::Vector3f> normals =
                finishResult.snapshot.normals;
            _globalOptimizationPointCloudCallback(vertices, normals);
        }
        return finishResult.status == tracking_v3::TrackingStatusCode::Ok;
    }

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
    if (_trackingV3Runtime) {
        (void)_trackingV3Runtime->stop();
        _resumePendingAfterLoad = false;
        if (_commonParam) {
            delete _commonParam;
            _commonParam = nullptr;
        }
        _trackingV3Runtime.reset();
        LogInfo("SlamInterface---> Stop (TrackingV3 backend).");
        return true;
    }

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
bool SlamInterface::RunBatchEndOptimizationShadow()
{
    return _trackingV3Runtime &&
        _trackingV3Runtime->runBatchEndOptimizationShadow();
}

bool SlamInterface::GlobalOptimization()
{
    if (_trackingV3Runtime) {
        const auto status = _trackingV3Runtime->requestGlobalOptimization();
        const bool queued = tracking_v3::isOk(status);
        LogInfo("SLAM_INTERFACE_TRACKING_BACKEND backend=TrackingV3 stage=GlobalOptimization status={} code={}",
            queued ? "queued" : "rejected",
            static_cast<int>(status));
        return queued;
    }

    if (!_fusionMgr) return false;

    return _fusionMgr->global_optimization();
}

bool SlamInterface::IsPaused()
{
    if (_trackingV3Runtime) {
        return _trackingV3Runtime->isPaused();
    }
    if (!_fusionMgr) return false;
    return !_fusionMgr->is_scan_running();
}

bool SlamInterface::RunFullFrameICPWhenPaused()
{
    return RunFullFrameICPWhenPaused(
        kDefaultFficpSimpleRate,
        kDefaultFficpMaxDistance,
        kDefaultFficpDeleteThr,
        kDefaultFficpAccurateMode,
        kDefaultFficpLeastNum);
}

bool SlamInterface::RunFullFrameICPWhenPaused(int simpleRate, double maxDistance, double deleteThr,
    bool accurateMode, int leastNum)
{
    (void)simpleRate;
    (void)maxDistance;
    (void)deleteThr;
    (void)accurateMode;
    (void)leastNum;
    return true;
}

/*---------------------------------------
 * 设置全局优化模式
 * @param useTeethScanOptDirectImpl: true=DirectImpl方法, false=标志位方法
 ---------------------------------------*/
void SlamInterface::SetOptimizationMode(bool useTeethScanOptDirectImpl)
{
    if (_trackingV3Runtime) {
        const auto mode = useTeethScanOptDirectImpl
            ? tracking_v3::OptimizationMode::Mode01
            : tracking_v3::OptimizationMode::Mode00;
        (void)_trackingV3Runtime->setOptimizationMode(mode);
        return;
    }

    if (_fusionMgr) {
        _fusionMgr->set_optimization_mode(useTeethScanOptDirectImpl);
    }
}

void SlamInterface::SetTeethScanOptEngine(const std::string& engine)
{
    (void)engine;
}

void SlamInterface::ConfigureTeethScanOptDirectImpl(int simpleRate, double maxDistance, double centerDiffThr,
    double adjMeanDisThr, double deleteThr, bool accurateMode, int leastNum, int adjPairNumThr)
{
    ConfigureTeethScanOptDirectImpl(simpleRate, maxDistance, centerDiffThr,
        45.0, adjMeanDisThr, deleteThr, accurateMode, leastNum, adjPairNumThr);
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

void SlamInterface::ConfigureFullFrameICP(int simpleRate, double maxDistance, double deleteThr,
    bool accurateMode, int leastNum)
{
    (void)simpleRate;
    (void)maxDistance;
    (void)deleteThr;
    (void)accurateMode;
    (void)leastNum;
}

/*---------------------------------------
 * 单独设置相机参数
 ---------------------------------------*/
void SlamInterface::SetCameraMatrix(cv::Mat& cameraparam) {
    if (!_commonParam) {
        LogWarn("SlamInterface---> SetCameraMatrix ignored before Init.");
        return;
    }
	CameraInParam camParam;
	camParam.set_param(cameraparam.at<double>(2, 3), cameraparam.at<double>(2, 3),  // fx = fy
		-cameraparam.at<double>(0, 3), -cameraparam.at<double>(1, 3));              // c_x'，// c_y'

	_commonParam->set_cameraInparam(camParam);
    if (_trackingV3Runtime) {
        LogWarn("SLAM_INTERFACE_TRACKING_BACKEND backend=TrackingV3 stage=SetCameraMatrix status=late_change_ignored_for_existing_session");
    }
	return;
}

/*---------------------------------------
 * 添加帧（帧ID：外部调用者赋值）
 ---------------------------------------*/
bool SlamInterface::InputFrameMat(cv::Mat& imgDepth, cv::Mat& imgColor, cv::Mat& imgNorm, cv::Mat& imgMask, int id)
{
    if (_trackingV3Runtime) {
        const auto inputStart = std::chrono::steady_clock::now();
        if (!_commonParam) {
            LogWarn("TRACKING_V3_INTERFACE_FRAME frameId={} status=rejected reason=not_initialized", id);
            return false;
        }

        const auto trackingCallback = _trackingCallback;
        const auto chunkColorMeshCallback = _chunkColorMeshCallback;
        auto frameResult = _trackingV3Runtime->processInterfaceMats(
            imgDepth, imgColor, imgNorm, imgMask, id, *_commonParam);

        if (frameResult.invokeTrackingCallback && trackingCallback) {
            trackingCallback(frameResult.accepted);
        }

        if (frameResult.logFrameResult) {
            const double inputToResultMs = std::chrono::duration<double, std::milli>(
                std::chrono::steady_clock::now() - inputStart).count();
            LogInfo("TRACKING_V3_INTERFACE_FRAME frameId={} resultCode={} pipelineStatus={} completed={} accepted={} reason={} residual={:.6f} overlap={:.6f} corr={} prior={} reference={} mapFrames={} mapVertices={} inputToResultMs={:.3f}",
                id,
                static_cast<int>(frameResult.resultCode),
                static_cast<int>(frameResult.pipelineStatus),
                frameResult.completed,
                frameResult.accepted,
                frameResult.decisionReason,
                frameResult.alignmentResidual,
                frameResult.alignmentOverlap,
                frameResult.alignmentCorrespondenceCount,
                frameResult.priorSource,
                frameResult.referenceSource,
                frameResult.mapFrames,
                frameResult.mapVertices,
                inputToResultMs);
            LogDebug("TRACKING_V3_INTERFACE_FRAME_TRACE frameId={} preType={} preReason={} poseStepT={:.3f} poseStepR={:.6f} conf={:.3f} stable={} largeRec={} refValid={} refOverlap={:.6f} refLarge={} guide={} legacyProj={} legacyIcp={} legacyParticle={} gicp={} gicpRec={} gicpDecision={} legacyIcpRelocEligible={} legacyIcpFailureCount={} legacyIcpRelocTriggered={} relocAttempted={} relocAccepted={} coarseAttempted={} coarseUsed={} coarseSource={} coarseResidual={:.6f} coarseCorr={} coarseReferenceSource={} coarseReferenceFrameId={} coarseInitialToRefinedMm={:.6f} coarseInitialToRefinedRad={:.6f} validPoints={} validRatio={:.6f} lastAcceptedFrameId={}",
                id,
                frameResult.preRelocDecisionType,
                frameResult.preRelocDecisionReason,
                frameResult.poseUpdateTranslationMm,
                frameResult.poseUpdateRotationRad,
                frameResult.alignmentConfidence,
                frameResult.alignmentStable,
                frameResult.alignmentLargeUpdateRecoveryUsed,
                frameResult.referenceValidCount,
                frameResult.referenceOverlap,
                frameResult.referenceSupportsLargeUpdateRecovery,
                frameResult.selectedFromGuideFrame,
                frameResult.legacyProjectiveUsed,
                frameResult.legacyIcpUsed,
                frameResult.legacyParticleReferenceUsed,
                frameResult.pclGicpUsed,
                frameResult.pclGicpRecoveryUsed,
                frameResult.pclGicpDecision,
                frameResult.legacyIcpRelocEligible,
                frameResult.legacyIcpFailureCount,
                frameResult.legacyIcpRelocTriggered,
                frameResult.relocAttempted,
                frameResult.relocAccepted,
                frameResult.coarseAttempted,
                frameResult.coarseUsed,
                frameResult.coarseSource,
                frameResult.coarseResidual,
                frameResult.coarseCorrespondenceCount,
                frameResult.coarseReferenceSource,
                frameResult.coarseReferenceFrameId,
                frameResult.coarseInitialToRefinedMm,
                frameResult.coarseInitialToRefinedRad,
                frameResult.frameValidPointCount,
                frameResult.frameValidRatio,
                frameResult.lastAcceptedFrameId);
            if (frameResult.lostRecoveryEpisodeAnchorFrameId >= 0 ||
                frameResult.relocAttempted || frameResult.relocAccepted) {
                LogInfo("TRACKING_V3_RECOVERY_STATE_FINGERPRINT frameId={} accepted={} relocAttempted={} relocAccepted={} anchorFrame={} contextEpisode={} contextPoseHash={} contextSequenceHash={} acceptedEpisode={} acceptedPoseHash={} acceptedSequenceHash={} commitOrdinal={} trackingProjectionOrdinal={} motionProjectionOrdinal={} trackingMapIntegrated={}",
                    id,
                    frameResult.accepted,
                    frameResult.relocAttempted,
                    frameResult.relocAccepted,
                    frameResult.lostRecoveryEpisodeAnchorFrameId,
                    frameResult.contextAcceptedRecoveryEpisodeId,
                    frameResult.contextAcceptedPoseFingerprint,
                    frameResult.contextAcceptedSequenceFingerprint,
                    frameResult.acceptedRecoveryEpisodeId,
                    frameResult.acceptedPoseFingerprint,
                    frameResult.acceptedSequenceFingerprint,
                    frameResult.acceptedCommitOrdinal,
                    frameResult.acceptedTrackingMapProjectionOrdinal,
                    frameResult.acceptedMotionHistoryProjectionOrdinal,
                    frameResult.acceptedTrackingMapIntegrated);
            }
        }

        if (frameResult.accepted && frameResult.realtimeMeshAttempted && chunkColorMeshCallback) {
            mastercontrol::ScanChunkMesh realtimeChunkMesh;
            if (frameResult.hasRealtimeMeshSnapshot) {
                realtimeChunkMesh = BuildTrackingV3MeshSnapshotChunk(
                    std::move(frameResult.realtimeMesh),
                    frameResult.realtimeMeshSnapshotChunkId);
            }
            if (!realtimeChunkMesh.empty()) {
                LogInfo("TRACKING_V3_INTERFACE_CHUNK_CALLBACK kind=tsdfMeshSnapshot frameId={} chunks={} vertices={} faces={} integratedFrames={}",
                    id,
                    realtimeChunkMesh.size(),
                    frameResult.realtimeMeshVertices,
                    frameResult.realtimeMeshFaces,
                    frameResult.realtimeMeshIntegratedFrames);
                chunkColorMeshCallback(realtimeChunkMesh, frameResult.realtimePose, id);
            } else {
                LogInfo("TRACKING_V3_INTERFACE_CHUNK_CALLBACK kind=tsdfMeshSnapshot frameId={} status=skipped extractStatus={} vertices={} faces={} integratedFrames={}",
                    id,
                    static_cast<int>(frameResult.realtimeMeshStatus),
                    frameResult.realtimeMeshVertices,
                    frameResult.realtimeMeshFaces,
                    frameResult.realtimeMeshIntegratedFrames);
            }
        }
        return frameResult.interfaceReturnValue;
    }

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
    if (_trackingV3Runtime) {
        (void)isMesh;
        (void)isFront;
        const auto snapshot = _trackingV3Runtime->pointCloudSnapshot();
        points = snapshot.vertices;
        colors = snapshot.colors;
        normals = snapshot.normals;
        LogInfo("TRACKING_V3_INTERFACE_OUTPUT kind=pointCloud vertices={} normals={} colors={} mapFrames={}",
            points.size(), normals.size(), colors.size(), snapshot.integratedFrameCount);
        return;
    }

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

bool SlamInterface::SaveIncrementalMesh(const std::string& path)
{
    (void)path;
    return false;
}

bool SlamInterface::GetResumePose(Eigen::Matrix4f& pose)
{
    if (_trackingV3Runtime) {
        return _trackingV3Runtime->getResumePose(pose);
    }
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
    _chunkColorMeshCallback = std::move(cb);
    if (_trackingV3Runtime) {
        _trackingV3Runtime->setRealtimeMeshCallback(_chunkColorMeshCallback);
    }
}

bool SlamInterface::EmitFullChunkColorMeshSnapshot()
{
    const auto callback = _chunkColorMeshCallback;
    if (!_trackingV3Runtime || !callback) return false;
    mastercontrol::ScanChunkMesh chunks;
    Eigen::Matrix4f pose;
    if (!_trackingV3Runtime->snapshotRealtimeChunks(chunks, pose)) return false;
    callback(chunks, pose, mastercontrol::kMcChunkFullSyncFrameId);
    return true;
}

void SlamInterface::SetGlobalOptimizationPointCloudCallback(mastercontrol::GlobalOptimizationPointCloudCallbackPtr cb)
{
	_globalOptimizationPointCloudCallback = cb;
}

void SlamInterface::SetGlobalOptimizationFrameRtCallback(mastercontrol::GlobalOptimizationFrameRtCallbackPtr cb)
{
	_globalOptimizationFrameRtCallback = cb;
}

bool SlamInterface::SetFramePointCloudCallback(mastercontrol::FramePointCloudCallbackPtr cb)
{
    if (!_trackingV3Runtime) return false;
    _trackingV3Runtime->setFramePointCloudCallback(std::move(cb));
    return true;
}

bool SlamInterface::SetOptimizationVisualCallback(mastercontrol::OptimizationVisualCallbackPtr cb)
{
    if (!_trackingV3Runtime) return false;
    _trackingV3Runtime->setOptimizationVisualCallback(std::move(cb));
    return true;
}

/*---------------------------------------
 * 主动读取前台场或者后台场SLAM数据
 * outData:输出的数据  isMesh:网格或点云  isFront:前台场或者后台场
 ---------------------------------------*/
bool SlamInterface::GetFusionData(mastercontrol::MeshData& outData, bool isMesh, bool isFront)
{
    if (_trackingV3Runtime) {
        (void)isFront;
        return _trackingV3Runtime->getFusionData(outData, isMesh);
    }

	if (!_fusionMgr) return false;

	return _fusionMgr->get_fusion_data(outData, isMesh, isFront);
}

bool SlamInterface::GetIncrementalFusionData(mastercontrol::MeshData& outData, bool isMesh)
{
    (void)isMesh;
    std::get<0>(outData).clear();
    std::get<1>(outData).clear();
    std::get<2>(outData).clear();
    std::get<3>(outData).clear();
    return true;
}

bool SlamInterface::SaveTsdfVolume(const std::string& path)
{
    if (_trackingV3Runtime) {
        mastercontrol::MeshData meshData;
        Eigen::Matrix4f resumePose = Eigen::Matrix4f::Identity();
        (void)_trackingV3Runtime->snapshotMeshCacheForSave(meshData, resumePose);

        const bool ok = WriteTrackingV3MeshCache(path, meshData, resumePose);
        LogInfo("SLAM_INTERFACE_TRACKING_BACKEND backend=TrackingV3 stage=SaveTsdfVolume status={} path={} vertices={} faces={}",
            ok ? "saved_mesh_cache" : "failed",
            path,
            std::get<0>(meshData).size(),
            std::get<3>(meshData).size());
        return ok;
    }
	if (!_fusionMgr) return false;
	return _fusionMgr->save_tsdf_volume(path);
}

bool SlamInterface::LoadTsdfVolume(const std::string& path)
{
    if (_trackingV3Runtime) {
        if (!_commonParam) {
            LogWarn("SLAM_INTERFACE_TRACKING_BACKEND backend=TrackingV3 stage=LoadTsdfVolume status=failed reason=not_initialized path={}", path);
            return false;
        }

        mastercontrol::MeshData meshData;
        Eigen::Matrix4f resumePose = Eigen::Matrix4f::Identity();
        if (!ReadTrackingV3MeshCache(path, meshData, resumePose)) {
            LogWarn("SLAM_INTERFACE_TRACKING_BACKEND backend=TrackingV3 stage=LoadTsdfVolume status=failed reason=read_mesh_cache path={}", path);
            return false;
        }
        _trackingV3Runtime->restoreLoadedMeshCache(std::move(meshData), resumePose);

        pSlamBuffer = nullptr;
        _resumePendingAfterLoad = true;
        LogInfo("SLAM_INTERFACE_TRACKING_BACKEND backend=TrackingV3 stage=LoadTsdfVolume status=loaded_mesh_cache path={}", path);
        return true;
    }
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
    if (_trackingV3Runtime) {
        if (_commonParam == nullptr) {
            return false;
        }
        const auto trackingV3Config =
            tracking_v3::TrackingV3ConfigLoader::load(_trackingV3JsonConfig);
        if (!trackingV3Config) {
            LogError("SLAM_INTERFACE_TRACKING_BACKEND backend=TrackingV3 stage=ClearTsdfVolume status=failed reason=invalid_tracking_v3_config");
            return false;
        }
        auto nextRuntime = std::make_unique<tracking_v3::TrackingV3Runtime>(
            *_commonParam, trackingV3Config.value);
        _trackingV3Runtime->copyOnlineLoopCallbacksTo(*nextRuntime);
        _trackingV3Runtime = std::move(nextRuntime);
        _resumePendingAfterLoad = false;
        LogInfo("SLAM_INTERFACE_TRACKING_BACKEND backend=TrackingV3 stage=ClearTsdfVolume status=runtime_recreated");
        return true;
    }
	if (!_fusionMgr) return false;
	return _fusionMgr->clear_tsdf_volume();
}

bool SlamInterface::DeleteFusionData(const std::vector<Eigen::Vector3f>& vertices)
{
    (void)vertices;
    return true;
}

void SlamInterface::EnableSelectiveFusionMode(bool enable)
{
    (void)enable;
}

void SlamInterface::ClearDeletedRegions()
{
}

bool SlamInterface::IsSelectiveFusionMode()
{
    return false;
}
