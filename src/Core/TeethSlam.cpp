#include "TeethSlam.h"
#include "ReLOC_utils.h"
#include "ReLOC.h"
#include "Log.h"
#include <cmath>
#include <filesystem>
#include "json.hpp"
#include "Registration/ContinuousReg/TeethScanOpt.h"  // Using as TeethScanOptDirectImpl
#include "FusionAlgoManagerTeeth.h"  // For accessing historical frames

#include <algorithm>
#include <numeric>
#include <chrono>
#include <tbb/parallel_for.h>
#include <tbb/combinable.h>
#include <tbb/blocked_range.h>
#include <tbb/partitioner.h>

#define Fusion_Track_Parallel 1

std::vector<PointImage> dTracksuccessFrame;
std::vector<PointImage> dTracksuccessRefFrame;
std::vector<PointImage> dTracksuccessFrameInCam;
std::vector<PointImage> dTrackFailedFrame;
std::vector<PointImage> dTrackFailedRefFrame;
std::vector<PointImage> dTrackFailedOfPartical;

template<typename Derived>
static std::string eigen_to_string(const Eigen::MatrixBase<Derived>& mat)
{
	Eigen::IOFormat fmt(Eigen::FullPrecision, 0, " ", "\n", "", "");
	std::ostringstream oss;
	oss << mat.format(fmt);
	return oss.str();
}

static std::string point_image_summary(const char* label, const PointImage& frame, const RigidMatrix* globalRt = nullptr)
{
	Eigen::Vector3f localMin(FLT_MAX, FLT_MAX, FLT_MAX);
	Eigen::Vector3f localMax(-FLT_MAX, -FLT_MAX, -FLT_MAX);
	Eigen::Vector3f localCentroid = Eigen::Vector3f::Zero();
	int valid = 0;
	for (int i = 0; i < frame.get_vn(); ++i)
	{
		const auto& p = frame.get_vCoord(i);
		if (fabs(p[2]) < 1e-6f || std::isnan(p[2])) {
			continue;
		}
		localMin = localMin.cwiseMin(p);
		localMax = localMax.cwiseMax(p);
		localCentroid += p;
		++valid;
	}
	if (valid > 0) {
		localCentroid /= static_cast<float>(valid);
	} else {
		localMin.setZero();
		localMax.setZero();
	}
	const auto& rt = frame.get_rt();
	Eigen::Vector3d globalCentroid = Eigen::Vector3d::Zero();
	if (valid > 0) {
		const auto& useRt = globalRt ? *globalRt : rt;
		Eigen::Vector3d localCentroidD = localCentroid.cast<double>();
		globalCentroid = useRt * localCentroidD;
	}
	return fmt::format(
		"{} valid={} localCentroid=({:.3f},{:.3f},{:.3f}) localMin=({:.3f},{:.3f},{:.3f}) localMax=({:.3f},{:.3f},{:.3f}) frameRtT=({:.3f},{:.3f},{:.3f}) globalCentroid=({:.3f},{:.3f},{:.3f})",
		label, valid,
		localCentroid[0], localCentroid[1], localCentroid[2],
		localMin[0], localMin[1], localMin[2],
		localMax[0], localMax[1], localMax[2],
		rt.get_translation()[0], rt.get_translation()[1], rt.get_translation()[2],
		globalCentroid[0], globalCentroid[1], globalCentroid[2]);
}

static void log_legacy_frame_pose(int frameId, const char* source,
	const RigidMatrix& pose, int rtRecordIndex)
{
	const auto& t = pose.get_translation();
	const auto& r = pose.get_rotation();
	LogInfo(
		"LEGACY_FRAME_POSE frameId={} rtRecordIndex={} source={} world=1 tx={:.6f} ty={:.6f} tz={:.6f} "
		"r00={:.9f} r01={:.9f} r02={:.9f} "
		"r10={:.9f} r11={:.9f} r12={:.9f} "
		"r20={:.9f} r21={:.9f} r22={:.9f} "
		"m00={:.9f} m01={:.9f} m02={:.9f} m03={:.6f} "
		"m10={:.9f} m11={:.9f} m12={:.9f} m13={:.6f} "
		"m20={:.9f} m21={:.9f} m22={:.9f} m23={:.6f} "
		"m30=0.000000000 m31=0.000000000 m32=0.000000000 m33=1.000000000",
		frameId,
		rtRecordIndex,
		source ? source : "unknown",
		t[0], t[1], t[2],
		r(0, 0), r(0, 1), r(0, 2),
		r(1, 0), r(1, 1), r(1, 2),
		r(2, 0), r(2, 1), r(2, 2),
		r(0, 0), r(0, 1), r(0, 2), t[0],
		r(1, 0), r(1, 1), r(1, 2), t[1],
		r(2, 0), r(2, 1), r(2, 2), t[2]);
}

static double percentile_sorted(std::vector<double> values, double p)
{
	if (values.empty()) {
		return 0.0;
	}
	std::sort(values.begin(), values.end());
	const double clamped = std::clamp(p, 0.0, 1.0);
	const double idx = clamped * static_cast<double>(values.size() - 1);
	const auto lo = static_cast<size_t>(std::floor(idx));
	const auto hi = static_cast<size_t>(std::ceil(idx));
	if (lo == hi) {
		return values[lo];
	}
	const double t = idx - static_cast<double>(lo);
	return values[lo] * (1.0 - t) + values[hi] * t;
}

static double safe_ratio(double num, double den)
{
	return den > 0.0 ? num / den : 0.0;
}

namespace
{
using RelocClock = std::chrono::steady_clock;

static double reloc_elapsed_ms(RelocClock::time_point start, RelocClock::time_point end)
{
	return std::chrono::duration<double, std::milli>(end - start).count();
}
} // close anonymous namespace for RelocClock

namespace
{
struct RelocTrialSpec
{
	const char* source;
	double yawDeg;
	Eigen::Vector3d transDelta;
};

RigidMatrix make_reloc_trial_pose(const RigidMatrix& base, const RelocTrialSpec& spec)
{
	RigidMatrix trial = base;
	if (std::abs(spec.yawDeg) > 1e-9)
	{
		const double angleRad = spec.yawDeg * M_PI / 180.0;
		Eigen::AngleAxisd yaw(angleRad, Eigen::Vector3d::UnitZ());
		trial.set_rotation(base.get_rotation() * yaw.toRotationMatrix());
	}
	trial.set_translation(base.get_translation() + spec.transDelta);
	regularizationRT(trial);
	return trial;
}
}

static double elapsed_ms(const std::chrono::steady_clock::time_point& start)
{
	return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
}

struct ScalarStats
{
	size_t count = 0;
	double min = 0.0;
	double avg = 0.0;
	double p50 = 0.0;
	double p95 = 0.0;
	double p99 = 0.0;
	double max = 0.0;
};

static ScalarStats make_scalar_stats(std::vector<double> values)
{
	ScalarStats stats;
	stats.count = values.size();
	if (values.empty()) {
		return stats;
	}
	stats.min = *std::min_element(values.begin(), values.end());
	stats.max = *std::max_element(values.begin(), values.end());
	stats.avg = std::accumulate(values.begin(), values.end(), 0.0) / static_cast<double>(values.size());
	stats.p50 = percentile_sorted(values, 0.50);
	stats.p95 = percentile_sorted(values, 0.95);
	stats.p99 = percentile_sorted(values, 0.99);
	return stats;
}

TeethSLAM::TeethSLAM(const CommonParameter& commPar, const TrackParameter& trackPar, const FusionParameter& fusionPar)
{
	ini(fusionPar.treeDepth, fusionPar.pointDis, commPar.get_camPar_sample(), fusionPar.fusionDataSize,
		trackPar.icpIterNum, trackPar.icpInterNumFixed, trackPar.icpDis, trackPar.icpDisFeature, trackPar.icpDisAvgThread, trackPar.icpDisAvgThreadMax,
		trackPar.icpRataRay, trackPar.icpRataRayMax, fusionPar.fusionLimitNum, fusionPar.currPointOffsetShow, fusionPar.viewBox, commPar.sampleRata,
		commPar.rawPointDis, commPar.outputPath, 0.1, trackPar.icpParticleSize, trackPar.particleTrackPtAfterSample, 3.5, fusionPar.codeNumSet, trackPar.disUniform,
		trackPar.icpDisAvgFeatureThread, trackPar.icpRataRayFeature, fusionPar.fusionLimitNumFeature, fusionPar.frequencyOfDeleteIsland,
		trackPar.minTrackPointCount, trackPar.particleCubeDistribution, trackPar.particleDis,
		trackPar.particleTrackCorrDelRate, trackPar.particleEllipsoid, trackPar.particleTrackDiagnostics,
		trackPar.relocPrecheckMode, trackPar.relocSelectedDeltaMax, trackPar.relocReferValidExtraMin, trackPar.relocTriggerFailOffset,
		trackPar.relocExternalTrialMode, trackPar.relocMultiCandidateEnable, trackPar.relocMaxCandidates,
		trackPar.relocCandidateSparseScoreEnable, trackPar.relocCandidateSparseScoreStride, trackPar.relocCandidateSparseScoreMinValid, trackPar.relocCandidateSparseScoreFallbackFull,
		trackPar.relocRaycastParallelEnable);
	set_texParams(commPar.get_texcamPar(), commPar.cam2texRT, commPar.colorImageSize, commPar.texSampleRata, fusionPar.colorFusionPar.moulageColor);
}

TeethSLAM::~TeethSLAM()
{
	log_icp_benchmark_summary();
	kill_all_thread_and_buffer();

	if (_particleTrackRough != NULL)
	{
		delete _particleTrackRough; _particleTrackRough = NULL;
	}
	if (_pIcpRough != NULL)
	{
		delete _pIcpRough; _pIcpRough = NULL;
	}
	if (_pIcpFine != NULL)
	{
		delete _pIcpFine; _pIcpFine = NULL;
	}
	if (_fusionAttach != NULL)
	{
		delete _fusionAttach; _fusionAttach = NULL;
	}
	if (_pFusionOneFrame != NULL)
	{
		delete _pFusionOneFrame; _pFusionOneFrame = NULL;
	}
	if (_teethScanOptDirectImpl != NULL)
	{
		delete _teethScanOptDirectImpl; _teethScanOptDirectImpl = NULL;
	}
}

void TeethSLAM::ini(const int treeDepth, const float pointDis, const CameraInParam& cameraInParam, const Eigen::Vector2i& fusionImageSize, const int iterNum, const int iterNumFixed, const Eigen::Vector2f& icpDis, const Eigen::Vector2f& icpDisFeature, const float disAvgThread, const float disAvgThreadMax, const Eigen::Vector2f& IcpRataRay, const float rataRayMax, const int limitNum, const float currPointOffsetShow, const Eigen::Vector2f& viewBox, const int sample, const float rawPointDis, const std::string& outputPath, const float pointBelieveThread, const float particleSize, const int particleSample, const float rayCastDis, const int codeNumSet, const float disUniform, const float icpDisAvgFeatureThreshold, const Eigen::Vector2f icpRataRayFeature, int fusionLimitNumFeature, int frequencyOfDeleteIsland,
	int minTrackPointCount, const Eigen::Vector3i& particleCubeDistribution, const Eigen::Vector3f& particleDis, float particleTrackCorrDelRate, bool particleEllipsoid, bool particleTrackDiagnostics,
int relocPrecheckMode, float relocSelectedDeltaMax, int relocReferValidExtraMin, int relocTriggerFailOffset, int relocExternalTrialMode, bool relocMultiCandidateEnable, int relocMaxCandidates,
	bool relocCandidateSparseScoreEnable, int relocCandidateSparseScoreStride, int relocCandidateSparseScoreMinValid, bool relocCandidateSparseScoreFallbackFull,
	bool relocRaycastParallelEnable)
{
	_isIniSuccess = false;
	if (treeDepth <= 0 || pointDis <= 0)
	{
		_isIniSuccess = false;
		return;
	}
	Eigen::Vector2f corrDeleteRataRough = Eigen::Vector2f(0.5, 0.5);///<粗拼接时对应点删除比例
	Eigen::Vector2f corrDeleteRataFind = Eigen::Vector2f(0.85, 0.85);///<精拼接时对应点删除比例
	bool isResidualCountAllCorr = false;///<只用对应点计算拼接残差
	_codeNumSet = codeNumSet;
	_relocPrecheckMode = std::max(0, std::min(2, relocPrecheckMode));
	_relocSelectedDeltaMax = relocSelectedDeltaMax;
	_relocReferValidExtraMin = std::max(0, relocReferValidExtraMin);
	_relocTriggerFailOffset = relocTriggerFailOffset;
	_relocExternalTrialMode = std::max(0, relocExternalTrialMode);
_relocMultiCandidateEnable = relocMultiCandidateEnable;
	_relocMaxCandidates = std::max(1, relocMaxCandidates);
	_relocCandidateSparseScoreEnable = relocCandidateSparseScoreEnable;
	_relocCandidateSparseScoreStride = std::max(1, relocCandidateSparseScoreStride);
	_relocCandidateSparseScoreMinValid = std::max(1, relocCandidateSparseScoreMinValid);
	_relocCandidateSparseScoreFallbackFull = relocCandidateSparseScoreFallbackFull;
	_relocRaycastParallelEnable = relocRaycastParallelEnable;
	if (_codeNumSet <= 0)
	{
		_codeNumSet = 1;
	}
	int codeNumHalf = std::max(_codeNumSet / 2, 1);
	_pIcpRough = new IcpBaseOnCam(iterNum, iterNumFixed, Eigen::Vector2f(icpDis(1), icpDis(1)), 0.3,
		IcpRataRay, outputPath, corrDeleteRataRough, codeNumHalf);
	///icp对点点残差删除阈值随着迭代次数严格
	_pIcpFine = new IcpBaseOnCam(iterNum, iterNumFixed, Eigen::Vector2f(/*icpDis(0)*/5, icpDis(0)), disAvgThread,
		IcpRataRay, outputPath, corrDeleteRataFind, codeNumHalf, disAvgThreadMax, rataRayMax); //ICP的并行核数降为2

	//if (!_pIcpFine->get_inisucc() || !_pIcpRough->get_inisucc())
	//{
	//	cout << "ini false because !_pIcpFine->get_inisucc() || !_pIcpRough->get_inisucc()" << endl;
	//	_isIniSuccess = false;
	//	return;
	//}

	//Vector3i particleCube = Vector3i(/*19, 19*//*13,13*/0.7, 0.7, 0.1);
	_particleTrackRough = new ParticleTrack(icpDis(1), 4, outputPath, particleSample,
		particleCubeDistribution, particleDis, IcpRataRay(0), particleTrackCorrDelRate, _codeNumSet, particleEllipsoid);
	_particleTrackRough->set_diagnostics_enabled(particleTrackDiagnostics);

	_icpDisFeature = icpDisFeature;
	_outputPath = outputPath;
	_corrDisThr = 3;///<刪除雜點時判斷是否對應點

	_deleteDisIcpThread = 0.2/*0.3*/;///<判断为杂点，在后续icp中隐藏
	_deleteDisThread = disUniform;///<判斷為雜點的阈值,并且删除的阈值

	_frequencyOfDeleteIsland = frequencyOfDeleteIsland;

	//_deleteDisThread = 0.1;

	LeafTSDFTeeth::initCubeInfoPool();
	// 增量式面片显示调用
	_volumeFirst.ini_Volume(treeDepth, pointDis, _codeNumSet/*codeNumHalf*/);
	_volumeSecond.ini_Volume(treeDepth, pointDis, _codeNumSet/*codeNumHalf*/);

	if (_pFusionOneFrame == nullptr)
		_pFusionOneFrame = new FusionTsdf<LeafTSDFTeeth>(treeDepth, pointDis, 1.5, /*5*/3, _codeNumSet, 1, 7, 20U, true);

	///<初始化前后场指针
	_volumeFront = &_volumeFirst;  _volumeFront->reset_clean();
	_volumeBehind = &_volumeSecond; _volumeBehind->reset_clean();

	_icpLimitNum = limitNum;
	_minTrackPointCount = minTrackPointCount;
	_mapPre.ini(fusionImageSize(0), fusionImageSize(1), cameraInParam, sample); 	_mapPre.enable_vNormal();

	// 增量式面片显示调用
	_fusionAttach = new FusionAttach<LeafTSDFTeeth>(/*codeNumHalf*/_codeNumSet); //光线投射，光线投射删孤岛等，并行核数将为一半
	_fusionImageSize = fusionImageSize;
	_cameraInParam = cameraInParam;
	_icpIniPosition.set_identity();
	_viewBox = viewBox;

	_normalRange = 3;
	_disThread = 7 * rawPointDis;

	_deleteVolume.clear();
	_pointBelieveThread = pointBelieveThread;
	_rayCastDis = rayCastDis;

	int frameNumForFilter = 9;
	_rawDataQueue.ini(frameNumForFilter, fusionImageSize);
	_isNoisyThreshold = 2;
	_isIniSuccess = true;
	_isDebug = 0;
	_isGrougRegSuccess = 0;
	_whyFeatureAlinFail = 0;
	_icpStableThreadholdFeature = 10;
	_isScanPlant = false;

	///<锁定区域相关功能类型
	_isLocalRange = false;
	_scanRange.clear();
	_deletePointId.clear();

	///<锁定扫描相关模式
	_isLockVolume = false;
	_lockExpandRange = 0;

	///<区域扫描相关模式
	_isRangeScan = false;
	_rangeScanRadius = 0;
	_rangeCenterCoord = Eigen::Vector3f(0, 0, 0);

	_isStaticLineScan = false;

	_limitWidth = Eigen::Vector2i(0, 0);
	_limitHeight = Eigen::Vector2i(0, 0);

	_frameROI = Eigen::Vector4i(0, 0, 0, 0);

	float objSamplingRadius = 0.5;
	float refSamplingRadius = 1.0;
	float featureRadius = 2.0;
	float pointDistance = 0.2f;
	int maxRt = 3;

	_disAvgThreadFeature = icpDisAvgFeatureThreshold;
	_icpRataFeature = icpRataRayFeature;
	_pointsNumThresholdFeature = fusionLimitNumFeature;

	_isUpdateWholeCloud = true;

	_isPause = false;
	_isClearBufferForTrack = false;
	_isSwitching = false;

	//_bufferForTrack = NULL;
	//_bufferCurrentFrame = NULL;
	_bufferForShow = NULL;
	_bufferForFusion = NULL;

	_dataForShowArray.resize(3);

	_trackThread = NULL;
	_fusionThread = NULL;
	_getShowThread = NULL;

	//_isShowCostTime = 0;
	_printfFrameWithTrackFaild = 0;
	_printfFrameWithTrackSuccess = 0;
	_printfFrameWithfeatureAlignSuccess = 0;
	_printfFrameWithFeatureFaild = 0;

	// Initialize TeethScanOptDirectImpl
	_teethScanOptDirectImpl = new TeethScanOpt();  // Using base class
	_useTeethScanOptDirectImpl = false;  // Default to ContinuousRegistration for backward compatibility
	_fusionMgr = nullptr;  // Will be set via set_fusion_manager()

	// Set default parameters for TeethScanOptDirectImpl (can be overridden via configure_teeth_scan_opt_direct_impl)
	_teethScanOptDirectImpl->set_simpleRate(5);
	_teethScanOptDirectImpl->set_maxDistance(5.0);
	_teethScanOptDirectImpl->set_center_diff_thr(90.0);
	_teethScanOptDirectImpl->set_adj_mean_dis_thr(0.5);
	_teethScanOptDirectImpl->set_delete_thr(10.0);
	_teethScanOptDirectImpl->set_mode(true);  // accurate mode
	_teethScanOptDirectImpl->set_leastNum(10);
}

void TeethSLAM::reset_fusion_and_track_param(const TrackParameter& trackPar, const FusionParameter& fusionPar)
{
	//特征拼接参数
	_disAvgThreadFeature = trackPar.icpDisAvgFeatureThread;
	_icpRataFeature = trackPar.icpRataRayFeature;
	_pointsNumThresholdFeature = fusionPar.fusionLimitNumFeature;

	if (_pIcpFine)
	{
		_pIcpFine->set_disAvgThread(trackPar.icpDisAvgThread);
		_pIcpFine->set_disAvgThreadMax(trackPar.icpDisAvgThreadMax);
	}
}

bool TeethSLAM::evaluate_initial_frame_quality(const PointImage& frame)
{
	int validNum = frame.count_vaildNum();

	// 1. 点数量检查
	const int MIN_POINTS = 50000;  // 可根据实际设备调整
	if (validNum < MIN_POINTS)
	{
		LogInfo("Initial frame rejected: too few points: {} < {}", validNum, MIN_POINTS);
		return false;
	}

	// 2. 空间覆盖检查
	Eigen::Vector3f minPt(FLT_MAX, FLT_MAX, FLT_MAX);
	Eigen::Vector3f maxPt(-FLT_MAX, -FLT_MAX, -FLT_MAX);

	for (int i = 0; i < frame.get_vn(); i++)
	{
		if (!frame.get_vWeight(i)) continue;

		const Eigen::Vector3f& p = frame.get_vCoord(i);
		minPt = minPt.cwiseMin(p);
		maxPt = maxPt.cwiseMax(p);
	}

	Eigen::Vector3f diag = maxPt - minPt;

	// 对牙齿，一个小 patch 至少要有 8~12 mm 宽 / 高
	if (diag.x() < 6.0f && diag.y() < 6.0f && diag.z() < 6.0f)
	{
		LogInfo("Initial frame rejected: area too small. diag=({}, {}, {})",
			diag.x(), diag.y(), diag.z());
		return false;
	}

	// optional：检查分布是否集中
	float bboxVol = diag.x() * diag.y() * diag.z();
	if (bboxVol < 200.0f)   // 单位 mm^3，适用于牙科数据
	{
		LogInfo("Initial frame rejected: bounding volume too small: vol={}", bboxVol);
		return false;
	}

	LogInfo("Initial frame OK: validNum={}, diag=({}, {}, {}), vol={}",
		validNum, diag.x(), diag.y(), diag.z(), bboxVol);


	return true;
}

RetVal TeethSLAM::fusion_and_track_parallel(ptrScanData inputData)
{
	//"fusion_and_track_parallel"
	// see origin

	_lockForScanState.lock();
	if (_isPause)
	{
		std::this_thread::sleep_for(std::chrono::milliseconds(5));
		//"Illegal data input because _isPause == true!!!"
		//_failCallBack(inputData);
		_lockForScanState.unlock();
		return RetVal_CANCELLED;
	}
	_lockForScanState.unlock();
	if (!inputData)
	{
		//"The inputData used to fusion is NULL!!!"
		//_failCallBack(inputData);
		LogInfo("Received nullptr (Stop Signal). Pushing to queue to terminate thread.");

		// ZhouDev1204:Push nullptr to queue to signal thread termination
		if (_trackThread) {
			_bufferCurrentFrame.PushBackEv(inputData);
		}
		return RetVal_OK;
	}
	ReturnDataRebuildTeeth* returnDataBuild = dynamic_cast<ReturnDataRebuildTeeth*>(inputData->get_rebuild_return_data());

	const PointImage* currentFrame = returnDataBuild->get_PointImage_ptr();
	if (!currentFrame)
	{
		//"The inputData current PointImage used to fusion is NULL!!!
		if (_failCallBack) _failCallBack(inputData);
		//LogInfo("The inputData current PointImage used to fusion is NULL!!!");
		return RetVal_ILLEGAL_INPUT;
	}

	const PointImage& oneFrame = *currentFrame;
	if (!oneFrame.is_enable_vNormal() || !oneFrame.is_enable_vWeight())
	{
		//"The PointImage used to fusion mush contain normal and weight attribute ."
		if (_failCallBack) _failCallBack(inputData);
		//LogInfo("The PointImage used to fusion mush contain normal and weight attribute");
		return RetVal_ILLEGAL_INPUT;
	}
	int frameValidNum = oneFrame.count_vaildNum();
	if (frameValidNum < _icpLimitNum)
	{
		//"Input PointImage validNum < limitNum :" << frameValidNum << "<" << _icpLimitNum;
		if (_failCallBack) _failCallBack(inputData);
		//LogInfo("Input PointImage validNum < limitNum");

		inputData = nullptr;
		return RetVal_ILLEGAL_INPUT;
	}

	if (!_trackThread && !evaluate_initial_frame_quality(oneFrame))
	{
		LogInfo("Initial frame quality too low!");
		if (_failCallBack) _failCallBack(inputData);
		return RetVal_ILLEGAL_INPUT;
	}
	//dTrackFailedFrame.push_back(oneFrame);

	//if (!_trackThread && !_bufferCurrentFrame)
	if (!_trackThread)
	{
		//_bufferCurrentFrame = new AdSlam::SlamBuffer<AdSlam::ScanData>();
		//开启跟踪线程，单帧跟踪
		_trackThread = new std::thread([this]()
			{
				track_and_fusion_thread_function();
			});
		//see origin
	}

	if (!_getShowThread && !_bufferForShow)
	{
		//_bufferCurrentFrame = new MTBuffer::MtBuffer<FusionparallelInputDataTeeth>();
		_bufferForShow = new MtBuffer<MiddleDataForShowFA>();

		///<开启显示线程
		_getShowThread = new std::thread([this]()
			{
				get_show_thread_function();
			});
		//see origin
	}

	FusionDataTeeth* fusionData = dynamic_cast<FusionDataTeeth*>(inputData->get_fusion_data());
	if (!_volumeFront->_pFusion->get_vaild_leaf_num() || _resumeFromLoad)
	{
		const bool resumeFirstFrame = _resumeFromLoad;
		///<第一帧默认参与融合；resume 首帧只建立参考，不直接写 TSDF
		fusionData->set_isNeed(!resumeFirstFrame);

		if (resumeFirstFrame) {
			_isResumeMode = resumeFirstFrame;
			_resumeFromLoad = false;
			// v13: 状态死亡清零，防止旧状态导致“肿瘤回归”
			_isLastFrameFuncTrackSucc = false; 
			_icpFailTime = 0;
			_stableFrameCount = 0;
			LogInfo("TeethSLAM: [v13] Deep cleanup of tracking states for Resume mode.");
		}

		PointImage currFrame = oneFrame;
		PointImage resumeReferFrame;
		bool resumeReferReady = false;

		RigidMatrix oriMat;
		if (resumeFirstFrame && _hasResumePose) {
			oriMat = _resumePose;
			LogInfo("TeethSLAM: Resume first-frame uses persisted pose anchor.");
		}
		else {
			oriMat.set_identity();
			if (resumeFirstFrame) {
				LogWarn("TeethSLAM: Resume first-frame fallback to identity (no persisted pose).");
			}
		}
		_hasResumePose = false;

		if (resumeFirstFrame) {
			// V15: 续扫模式使用 ifGuide=false 做无引导 raycast
			// 原因：V14 证明"跳过 raycast → 强制 ReLOC"无法解决 63mm 偏移问题
			// 新策略：使用 ifGuide=false 做 raycast，产生有效 referFrame，
			// 让 ICP 有机会收敛（避免 guide/viewPoint 空间不一致）
			
			const int leafNum = _volumeFront->_pFusion->get_vaild_leaf_num();
			const int fullLeafNum = get_fulljaw_leaf_num();
			const auto& t = oriMat.get_translation();
			
			// 选择 guide（虽然 ifGuide=false 时不重要，但仍需提供）
			const PointImage* resumeGuideFrame = nullptr;
			std::string resumeGuideLabel;
			if (_theLastFrame.count_vaildNum() > 0) {
				resumeGuideFrame = &_theLastFrame;
				resumeGuideLabel = "lastFrame";
			} else if (_projectGuid.count_vaildNum() > 0) {
				resumeGuideFrame = &_projectGuid;
				resumeGuideLabel = "projectGuid";
			} else {
				resumeGuideFrame = &currFrame;
				resumeGuideLabel = "currFrame";
			}
			
			LogInfo("TeethSLAM: [V15] Resume first-frame: raycast with ifGuide=false. "
				"leafNum={}, fullLeafNum={}, currValid={}, lastValid={}, projectGuidValid={}, guide={}, oriT=({:.3f},{:.3f},{:.3f})",
				leafNum, fullLeafNum, currFrame.count_vaildNum(), _theLastFrame.count_vaildNum(),
				_projectGuid.count_vaildNum(), resumeGuideLabel, t[0], t[1], t[2]);
			
			// 使用 ifGuide=false 做无引导 raycast
			resumeReferFrame = currFrame;  // 复制结构
			resumeReferFrame.setZero();
			
			RetVal rcResult = _fusionAttach->raycast_teeth(
				_volumeFront->_pFusion->get_fusion_tree(),
				*resumeGuideFrame,
				oriMat,              // viewPoint = _resumePose
				resumeReferFrame,
				false,               // ifGuide = FALSE ← V15 关键修改
				_viewBox, _normalRange, _disThread, _rayCastDis);
			
			if (rcResult == RetVal_OK) {
				const int referValid = resumeReferFrame.count_vaildNum();
				LogInfo("TeethSLAM: [V15] Resume raycast succeeded. referValid={}, guide={}", referValid, resumeGuideLabel);
				resumeReferReady = true;
			} else {
				LogWarn("TeethSLAM: [V15] Resume raycast failed (ret={}). Fallback to empty referFrame.", (int)rcResult);
				resumeReferFrame.setZero();
				resumeReferReady = true;
			}
		}

		_volumeFront->_rtRecord.reserve(3000);
		_volumeFront->_rtRecord.push_back(oriMat);
		log_legacy_frame_pose(fusionData ? fusionData->get_frameId() : 1,
			resumeFirstFrame ? "resume-initial" : "initial",
			_volumeFront->_rtRecord.back(),
			static_cast<int>(_volumeFront->_rtRecord.size()) - 1);

		//Eigen::Vector4i roi(28, 134, 19, 99);

		MiddleDataForShowFA* dataForShow = NULL;
		for (MiddleDataForShowFA& data : _dataForShowArray)
		{
			if (!data._isUse)
			{
				dataForShow = &data;
				dataForShow->_isUse = true;
				break;
			}
		}

		if (!resumeFirstFrame)
		{
			//第一帧数据的融合，同時還會計算第一幀點的重心，局部坐標係到全局坐標系的變換
			_lockForShow.lock();
			_lockForRayCast.lock();
			_lockForGetResult.lock();

			_volumeFront->_pFusion->fusion_one_frame_speckle_parallel_teeth(currFrame, oriMat, dataForShow->_changeIdTbb, 1, returnDataBuild->get_tex_image());

			_lockForGetResult.unlock();
			_lockForRayCast.unlock();
			_lockForShow.unlock();

			///<先触发显示线程
			dataForShow->ini(inputData, oriMat);

			_bufferForShow->put(dataForShow);
		}
		else
		{
			LogInfo("TeethSLAM: Resume first frame skips direct TSDF fusion; waiting for tracked next frame.");
		}

		//单帧重建中如果把可能解码错误的点设置为1，光线投射后这里将其复原
		if (oneFrame.is_enable_vFlag()) {
			for (int pointId = 0; pointId < oneFrame.get_vn(); ++pointId)
			{
				if (oneFrame.get_vFlag(pointId).Selected) {
					returnDataBuild->get_PointImage_ptr()->get_vFlag(pointId).Selected = 0;
				}
			}
		}

		_nowRawData.rawFrame = currFrame;
		//see origin
		_nowRawData.rawPos = oriMat;
		if (resumeFirstFrame) {
			const auto& rawT = _nowRawData.rawPos.get_translation();
			LogInfo("TeethSLAM: Resume display/raw pose anchorT=({:.3f},{:.3f},{:.3f})", rawT[0], rawT[1], rawT[2]);
		}
		_rawDataQueue.insert_data(_nowRawData);

		if (resumeFirstFrame) {
			_dataForTrack._referFrame = resumeReferFrame;
			_mapPre = _dataForTrack._referFrame; _mapPre.set_rt(oriMat);
			_dataForTrack._globalPos = oriMat;
			_dataForTrack._picId = _volumeFront->_rtRecord.size() - 1;
			_framePre = currFrame;
			_theLastFrame = currFrame;
			_rtToGlobalOfFramePre = oriMat;
			_projectGuid = currFrame;
			_resumePoseDebugRemaining = 0;
			_resumePoseGuardRemaining = 0;
			const auto& anchorT = oriMat.get_translation();
			LogInfo("TeethSLAM: Resume debug frame0 anchorT=({:.3f},{:.3f},{:.3f}) globalPosT=({:.3f},{:.3f},{:.3f}) prevT=({:.3f},{:.3f},{:.3f}) referValid={}",
				anchorT[0], anchorT[1], anchorT[2],
				_dataForTrack._globalPos.get_translation()[0], _dataForTrack._globalPos.get_translation()[1], _dataForTrack._globalPos.get_translation()[2],
				_rtToGlobalOfFramePre.get_translation()[0], _rtToGlobalOfFramePre.get_translation()[1], _rtToGlobalOfFramePre.get_translation()[2],
				_dataForTrack._referFrame.count_vaildNum());
			LogInfo("TeethSLAM: Resume guard enabled for {} tracked frames.", _resumePoseGuardRemaining);
		} else {
			// 正常首帧模式（无历史 TSDF）
			_mapPre = currFrame; _mapPre.disable_vColor(); _mapPre.set_rt(oriMat);
			_dataForTrack.ini(_mapPre, oriMat, 0);
			_framePre = currFrame;
			_theLastFrame = currFrame;
			_rtToGlobalOfFramePre = oriMat;
			_projectGuid = currFrame;
			_resumePoseGuardRemaining = 0;
		}
		_isUpdateWholeCloud = true;///<更新了整体点云，如果进行特征拼接需要更新整体点云

		// Completed First Frame processing inline.
		if (_successCallBack) _successCallBack(inputData);

		return RetVal_OK;
	}
	{
		//"Put Current Frame"
		//_bufferCurrentFrame->put(inputData);
		_bufferCurrentFrame.PushBackEv(inputData);
	}
	return RetVal_OK;
}

void TeethSLAM::get_register_par(std::vector<float>& registerPar)
{
	registerPar.clear();
	registerPar.push_back(_pIcpFine->get_residual());
	Eigen::Vector3f corr;
	if (_isGrougRegSuccess == 0)
	{
		corr = _pIcpRough->get_corr_par();
	}
	else
	{
		corr = _pIcpFine->get_corr_par();
	}
	registerPar.push_back(_isGrougRegSuccess);
	registerPar.push_back(corr[0]);
	registerPar.push_back(corr[1]);
	registerPar.push_back(corr[2]);
	if (_isGrougRegSuccess == 0)
	{
		registerPar.push_back(_pIcpRough->get_isStable_icp());
	}
	else
	{
		registerPar.push_back(_pIcpFine->get_isStable_icp());
	}
	registerPar.push_back(_trackCostTime);
	registerPar.push_back(_whyFeatureAlinFail);
}

void TeethSLAM::reset_code_Num(const int codeNum)
{
	//SCOPE_LOG("reset_code_Num", codeNum, "codeNum");
	_codeNumSet = codeNum;
	int codeNumHalf = std::max(_codeNumSet / 2, 1);
	if (_codeNumSet <= 0)
	{
		_codeNumSet = 1;
	}
	_pIcpRough->reset_code_Num(codeNumHalf);
	_pIcpFine->reset_code_Num(codeNumHalf);
	_particleTrackRough->reset_code_Num(_codeNumSet);

	_volumeFirst.reset_code_Num(_codeNumSet);
	_volumeSecond.reset_code_Num(_codeNumSet);
	_fusionAttach->reset_code_Num(/*codeNumHalf*/_codeNumSet);
}

void TeethSLAM::find_points_of_inconsistent_depth(PointImage& oneFrame, RigidMatrix currPos)
{
	//"find_points_of_inconsistent_depth"
	_nowRawData.rawFrame = oneFrame;
	//_nowRawData.rawFrame.find_egde_point(1, 0.3, 50);
	_nowRawData.rawPos = currPos;

	_lockForRawDataQueue.lock();
	_rawDataQueue.insert_data(_nowRawData);
	_lockForRawDataQueue.unlock();

	if (_rawDataQueue.dataIndex >= _rawDataQueue.containSize)///<只有当前已扫描帧数大于等于containSize才会开始利用帧间信息进行杂点删除
	{
		_deleteRefFrameId = _rawDataQueue.get_head_id();
		_deleteRefFrameId = _deleteRefFrameId < 0 ? _deleteRefFrameId + _rawDataQueue.containSize : _deleteRefFrameId;

		if (_deleteRefFrameId < 0 || _deleteRefFrameId >= _rawDataQueue.containSize)
		{
			//Error("_deleteRefFrameId < 0 || _deleteRefFrameId >= _frameNumForFilter");
		}
		_rawDataQueue.voteValue_ini();
		std::atomic<int> zeroTemp; zeroTemp = 0;
		_rawDataQueue.voteValue.resize(oneFrame.get_image_width() * oneFrame.get_image_height(), zeroTemp);
		auto fun = [&](const tbb::blocked_range<size_t>& br)
			{
				for (size_t frameId = br.begin(); frameId < br.end(); ++frameId)
				{
					int refFrameIndex = _deleteRefFrameId + frameId + 1;
					refFrameIndex = refFrameIndex < _rawDataQueue.containSize ? refFrameIndex : refFrameIndex - _rawDataQueue.containSize;
					if (refFrameIndex < 0 || refFrameIndex >= _rawDataQueue.containSize)
					{
						//Error("wrong thisIndex < 0 || thisIndex >= _rawDataQueue.containSize");
					}
					RawDataQueue::rawData& thisFrame = _rawDataQueue.get_one_rawdata(_deleteRefFrameId);
					RawDataQueue::rawData& refFrame = _rawDataQueue.get_one_rawdata(refFrameIndex);

					PointImage& thisData = thisFrame.rawFrame;
					const RigidMatrix& thisPos = thisFrame.rawPos;
					const PointImage& refData = refFrame.rawFrame;
					const RigidMatrix& refPos = refFrame.rawPos;
					//std::vector<std::atomic<int>>& voteValue = _rawDataQueue.get_voteValue();
					RawDataQueue::AtomicList<int>& voteValue = _rawDataQueue.get_voteValue();

					if (thisPos.get_rotation().block<3, 1>(0, 2).dot(refPos.get_rotation().block<3, 1>(0, 2)) < 0)
					{
						return;
					}

					RigidMatrix thisToRef = refPos.inverse() * thisPos; ///<把当前帧从当前坐标系变换到参考坐标系的变换
					int pointsResolution = thisData.get_vn(), thisPointId(0);
					Eigen::Vector3f thisPointInRefCorr; Eigen::Vector2f projectPixId; Eigen::Vector2i projectPixIdInt;
					const CameraInParam& thisCanPar = thisData.get_camPar();
					Eigen::Vector2f viewOffset; viewOffset(0) = thisData.get_viewRadialX(); viewOffset(1) = thisData.get_viewRadialY();
					int imageHeight = thisData.get_image_height(), imageWidth = thisData.get_image_width();
					float disTemp(0);
					Eigen::Vector3f subResult;

					for (int pointId = 0; pointId < pointsResolution; ++pointId)
					{
						Eigen::Vector3f& thisPoint = thisData.get_vCoord(pointId);
						Eigen::Vector3f& thisNormal = thisData.get_vNrv(pointId);
						if (fabs(thisPoint(2)) < 1e-6 || isnan(thisPoint(2)) || fabs(thisNormal(2)) < 1e-6 || isnan(thisNormal(2)))
						{
							continue;
						}
						thisPointInRefCorr = thisToRef * thisPoint;///<把点变换到參考點坐標係之下
						thisCanPar.point_to_image(thisPointInRefCorr, projectPixId);
						projectPixIdInt(0) = int(projectPixId(0) + 0.5 - viewOffset(0));
						projectPixIdInt(1) = int(projectPixId(1) + 0.5 - viewOffset(1));
						if (projectPixIdInt(0) < 3 || projectPixIdInt(1) < 3 || projectPixIdInt(1) >= imageHeight - 3 || projectPixIdInt(0) >= imageWidth - 3)
						{
							continue;
						}
						thisPointId = projectPixIdInt(1) * imageWidth + projectPixIdInt(0);
						const Eigen::Vector3f& refPoint = refData.get_vCoord(thisPointId);
						const Eigen::Vector3f& refNormal = refData.get_vNrv(thisPointId);

						if (fabs(refPoint(2)) < 1e-5 || fabs(refNormal(2)) < 1e-5 || isnan(refPoint(2)) || isnan(refNormal(2)) || refData.get_vFlag(thisPointId).Boundary)
						{
							continue;
						}
						subResult = thisPointInRefCorr - refPoint;
						disTemp = fabs(subResult.dot(refNormal));
						if (disTemp > _corrDisThr || disTemp < _deleteDisThread || subResult.norm() > _corrDisThr)///<如果两个对应点之间的距离过大很有可能是因为视角的问题导致对应点找错，所以距离过大的对应点不考虑
						{
							continue;
						}
						//如果當前是雜點，只把當前點刪除
						voteValue[pointId]++;
					}
				}
			};
		tbb::task_arena threadLimit(_codeNumSet / 2); //并行核数降为一半
		threadLimit.execute([&]
			{
				tbb::parallel_for(tbb::blocked_range<size_t>(0, _rawDataQueue.containSize - 1), fun, tbb::auto_partitioner());
			});

		int pointNum = oneFrame.get_vn();
		//std::vector<std::atomic<int>>&voteValue = _rawDataQueue.get_voteValue();
		RawDataQueue::AtomicList<int>& voteValue = _rawDataQueue.get_voteValue();
		for (int pointId = 0; pointId < pointNum; ++pointId)
		{
			if (voteValue[pointId] >= 1)
			{
				oneFrame.get_vCoord(pointId).setZero();
				oneFrame.get_vNrv(pointId).setZero();
			}
		}
	}
}

void TeethSLAM::reset_fusion()
{
	//SCOPE_LOG("reset_fusion");
	_mapPre.setZero();
	_currFrame.setZero();
	_oneFrameCopy.setZero();
	_projectGuid.setZero();
	_volumeFirst.reset();
	_volumeSecond.reset();
	LeafTSDFTeeth::reset_mem();
	_deleteVolume.clear();
	_rawDataQueue.reset();
	_isDebug = 0;

	///<区域扫描初始化
	close_lock_volume();
	close_scan_range_mode();
	close_range_scan();
	enable_scan_plant(false);
}

bool TeethSLAM::reset_fusion_thread()
{
	if (!kill_all_thread_and_buffer())
	{
		return false;
	}

	_dataForTrack._globalPos.set_identity();
	_dataForTrack._picId = 0;
	_dataForTrack._referFrame.setZero();
	reset_fusion();

	_isUpdateWholeCloud = true;///<更新了整体点云，如果进行特征拼接需要更新整体点云
	_isPause = false;///<reset 结束后，直接可以开始扫描
	_isSwitching = false; //结束Switch的状态
	_ChangeIdDuringSwitching.clear(); //清理残留的changeId
	return true;
}

void TeethSLAM::fusion_start()
{
	_lockForScanState.lock();
	_isPause = false;
	_lockForScanState.unlock();
}

RetVal TeethSLAM::fusion_pause()
{
	_lockForScanState.lock();
	_isPause = true;
	_lockForScanState.unlock();
	if (!_bufferForShow)
	{
		return RetVal_OK;
	}

	dTracksuccessFrame.clear(); dTracksuccessRefFrame.clear(); dTracksuccessFrameInCam.clear();
	dTrackFailedFrame.clear(); dTrackFailedRefFrame.clear(); dTrackFailedOfPartical.clear();
	return RetVal_OK;
}

RetVal TeethSLAM::check_track_is_stable(const PointImage& oneFrame, RigidMatrix& resultRt)
{
	return RetVal_OK;
}

void TeethSLAM::set_cameraInParam(const CameraInParam& camparSetIn)
{
	_cameraInParam = camparSetIn;
	_mapPre.set_camPar(camparSetIn);
	_projectGuid.set_camPar(camparSetIn);
}

int TeethSLAM::fusion_without_track_with_middleNode_parallel(const std::vector<PointImage*>& allsuccessPointImage, const std::vector<RigidMatrix>& allSuccessPos, std::vector<unsigned char*>* colorImageSet, const bool isIntergrate, const int codeNum)
{
	return 0;
}

const mastercontrol::AdtMesh& TeethSLAM::get_show_data_Mesh_with_middleNode(std::vector<float>*& istable, int& vaildNum, int& validFaces, const bool isDeleteIsland, const int numThread, std::vector<int>& changeFaceId, std::vector<int>& changeVid, int& timeCost, bool isUsevolumeFront)
{
	std::vector<int>* AIFlag = NULL;
	return get_show_data_Mesh_with_middleNode(istable, vaildNum, validFaces, isDeleteIsland, numThread, changeFaceId, changeVid, timeCost, AIFlag, isUsevolumeFront);
}

const mastercontrol::AdtMesh& TeethSLAM::get_show_data_Mesh_with_middleNode(std::vector<float>*& istable, int& vaildNum, int& validFaces, const bool isDeleteIsland,
	const int numThread, std::vector<int>& changeFaceId, std::vector<int>& changeVid, int& timeCost, std::vector<int>*& AIFlag, bool isUsevolumeFront)
{
	volumePointer volumePtr = isUsevolumeFront ? _volumeFront : _volumeBehind;
	static mastercontrol::AdtMesh dummy;
	return dummy;
}

RetVal TeethSLAM::switch_volume_only_fusion_frames(std::vector<PointImage*>& pointImageSet, const std::vector<RigidMatrix>& rt,
	const std::vector<unsigned char*>* colorImageSet, const int codeNum)
{
	LogInfo("TeethSLAM::switch_volume_only_fusion_frames: ENTER. frames={}, rt={}", pointImageSet.size(), rt.size());
	size_t pointImageSize = pointImageSet.size();
	RetVal ret = fusion_frames_in_behind_volume(pointImageSet, rt, colorImageSet, codeNum);
	if (ret != RetVal_OK)
		return ret;

	if (!_volumeBehind->_rtRecord.size())
		return RetVal_ILLEGAL_INPUT;///<如果到这一个阶段后场中的rt还是0，说明根本没有必要进行前后场切换，直接退掉就可以。

	// Luo: Todo
	//switch_volume_reset_ini_mutual_data();//清理共有的数据，次操作必须要在切换前后场指针之前执行。
	switch_volume_point();///<切换前后场指针。为快速完成切换场没有清理转为后场的场的数据，放在抽网格后完成。

	_fusionAttach->reset_code_Num(codeNum);
	_dataForTrack._referFrame.setZero();
	RetVal result = _fusionAttach->raycast_teeth(_volumeFront->_pFusion->get_fusion_tree(), _theLastFrame, _volumeFront->_rtRecord.back(),
		_dataForTrack._referFrame, true, _viewBox, _normalRange, _disThread, _rayCastDis);

	if (result == RetVal_OK)
		_dataForTrack._referFrame.to_ori_coor(); //防止_referFrame被clear导致崩溃

	_dataForTrack._globalPos = _volumeFront->_rtRecord.back();
	_dataForTrack._picId = _volumeFront->_rtRecord.size() - 1;
	_framePre = _theLastFrame;
	_rtToGlobalOfFramePre = _volumeFront->_rtRecord.back();

	_fusionAttach->reset_code_Num(_codeNumSet);
	_isSwitching = true; //跟踪线程只融合不抽取网格，先将changId暂存

	return ret;
}

void TeethSLAM::get_mesh_after_switch_volume(bool isDelIsland, mastercontrol::AdtMesh*& resultMesh, std::vector<float>*& pointWeight, int& validNum, int& validFaces, const std::vector<int>* AIFlag)
{
	return;
}

RetVal TeethSLAM::fusion_frames_in_behind_volume(const std::vector<PointImage*>& pointImageSet, const std::vector<RigidMatrix>& rt, const std::vector<unsigned char*>* colorImageSet, const int codeNum)
{
	int pointImagesSize = pointImageSet.size();
	///<在这个函数操作的时候已经默认后台场在场切换过程中被清理干净
	if (pointImagesSize != rt.size())
	{
		return RetVal_ILLEGAL_INPUT;
	}

	if (!pointImagesSize)
	{
		return RetVal_OK;
	}

	///<这里不对场进行清空操作，是因为这个函数可能会被多次调用，为了在后续暂停的时候只有尽量少的帧数据需要重新融合
	int rtSize = rt.size();
	// 执行后端资源清理与状态重置
	// 确保每次融合前清空旧的位姿记录，防止由于历史残余导致的帧计数累加和点云“增肥”
	_volumeBehind->_rtRecord.clear(); 
	_volumeBehind->_rtRecord.reserve(rtSize);
	for (int rtId = 0; rtId < rtSize; rtId++)
	{
		_volumeBehind->_rtRecord.push_back(rt[rtId]);
	}
	///<获取模型阶段
	///<融合所有的帧，更新后场。

	// 使用批量融合函数（高效版本）
	LogInfo("fusion_frames_in_behind_volume: Batch fusing {} frames into behind volume...", pointImagesSize);
	auto batchFuseStart = std::chrono::steady_clock::now();
	tbb::concurrent_vector<MiddleTree::middleTreeNode*> changeIdTbb;
	int fusedFrameCount = _volumeBehind->_pFusion->fusion_all_frames_parallel_teeth(
		pointImageSet, rt, changeIdTbb, colorImageSet);
	const double batchFuseMs = elapsed_ms(batchFuseStart);
	LogInfo("fusion_frames_in_behind_volume: Successfully fused {} / {} frames", fusedFrameCount, pointImagesSize);
	LogInfo("[PERF] component=refusion event=batch_fuse batch_fuse_ms={:.3f} fusedFrames={} inputFrames={}",
		batchFuseMs,
		fusedFrameCount,
		pointImagesSize);

	if (fusedFrameCount == 0 && pointImagesSize > 0)
	{
		LogWarn("fusion_frames_in_behind_volume: No frames were fused! Check input data.");
		return RetVal_ILLEGAL_INPUT;
	}

	_theLastFrame = *pointImageSet.back();
	return RetVal_OK;
}

RetVal TeethSLAM::ini_volume_and_fusion_all_frame(std::vector<PointImage*>& pointImageSet, const std::vector<RigidMatrix>& rt, const int codeNum, int& timeCost, std::vector<unsigned char*>* colorImageSet)
{
	auto startTime = std::chrono::steady_clock::now();
	
	//设置后场的核数
	auto resetCodeStart = std::chrono::steady_clock::now();
	_volumeBehind->reset_code_Num(codeNum);
	const double resetCodeMs = elapsed_ms(resetCodeStart);
	
	// Use topology-preserving cleanup to avoid rebuilding the whole octree.
	// This keeps the clean rebuild semantics for TSDF values while reusing
	// the existing top/middle/leaf structure accumulated during scanning.
	LogInfo("ini_volume_and_fusion_all_frame: Reset-cleaning behind volume before fusion (preserve octree topology)...");
	auto resetCleanStart = std::chrono::steady_clock::now();
	_volumeBehind->reset_clean();
	_volumeBehind->_pFusion->reset_pointsCone();
	const double resetCleanMs = elapsed_ms(resetCleanStart);
	
	// 强制同步坐标原点。坐标系原点一致是保证场切换后追踪不丢失的前提。
	// 继承前台场的 treeShift，防止后台场重建时因 get_shift 产生坐标阶跃。
	auto setShiftStart = std::chrono::steady_clock::now();
	_volumeBehind->_pFusion->set_shift(_volumeFront->_pFusion->get_treeShift());
	const double setShiftMs = elapsed_ms(setShiftStart);

	///< 在这个函数操作的时候已经默认后台场在场切换过程中被清理干净
	auto fusionCallStart = std::chrono::steady_clock::now();
	RetVal ret = fusion_frames_in_behind_volume(pointImageSet, rt, colorImageSet, codeNum);
	const double fusionCallMs = elapsed_ms(fusionCallStart);
	if (ret != RetVal_OK) {
		return ret;
	}

	///< 先获取一部分的网格，免得所有的网格获取都在暂停时进行。影响使用体验
	//这里实现一下抽网格代码块

	//恢复后场并行核数
	auto restoreCodeStart = std::chrono::steady_clock::now();
	_volumeBehind->reset_code_Num(_codeNumSet);
	const double restoreCodeMs = elapsed_ms(restoreCodeStart);
	
	auto endTime = std::chrono::steady_clock::now();
	timeCost = static_cast<int>(std::chrono::duration_cast<std::chrono::milliseconds>(endTime - startTime).count());
	LogInfo("ini_volume_and_fusion_all_frame: Completed in {} ms", timeCost);
	LogInfo(
		"[PERF] component=refusion event=loop_breakdown reset_code_ms={:.3f} reset_clean_ms={:.3f} set_shift_ms={:.3f} fusion_call_ms={:.3f} restore_code_ms={:.3f} total_ms={}",
		resetCodeMs,
		resetCleanMs,
		setShiftMs,
		fusionCallMs,
		restoreCodeMs,
		timeCost);
	
	return RetVal_OK;
}

RetVal TeethSLAM::delete_single_frame_through_distoIso(PointImage& oriData, const RigidMatrix& rtSet, const float disToIso, int sampleRate, bool isUseVolumeBehind)
{
	//待补全本函数
	int pointNum = oriData.get_vn();
	if (pointNum <= 0)
	{
		return RetVal_ILLEGAL_INPUT;
	}
	oriData.enable_vFlag();

	//<网格的曲率属性
	volumePointer volumePtr = isUseVolumeBehind ? _volumeBehind : _volumeFront;
	return RetVal_OK;
}

RetVal TeethSLAM::delete_single_frame_through_distoIso(RangeImage& oriData, const RigidMatrix& rtSet, const float disToIso, int sampleRate, bool isUseVolumeBehind)
{
	// 保持与 PointImage 版本一致的逻辑（目前为空）
	int pointNum = oriData.get_vn();
	if (pointNum <= 0)
	{
		return RetVal_ILLEGAL_INPUT;
	}
	// oriData.enable_vFlag(); // RangeImage 也有 enable_vFlag

	// volumePointer volumePtr = isUseVolumeBehind ? _volumeBehind : _volumeFront;
	return RetVal_OK;
}

void TeethSLAM::close_scan_range_mode()
{
	_isLocalRange = false;
	_scanRange.clear();
	_deletePointId.clear();
}

RetVal TeethSLAM::set_scan_range(const std::vector<float>& scanRange)
{
	if (scanRange.size() != 6)
	{
		//Error("can not run function set _scanRange() because scan_range.size() != 6");
		return RetVal_ILLEGAL_INPUT;
	}
	///< 确保 XMin<XMax YMin<YMax ZMin<ZMax
	if (scanRange[0] >= scanRange[1] || scanRange[2] >= scanRange[3] || scanRange[4] >= scanRange[5])
	{
		//Error("can not run function set _scanRange() because scanRange[0] >= scanRange[1] || scanRange[2] >= scanRange[3] || scanRange[4] >= scanRange[5]");
		return RetVal_ILLEGAL_INPUT;
	}

	/// 开启该功能前先关闭体块锁定功能
	if (is_lock_volume_mode())
	{
		//close_lock_volume();
	}

	// 需要先开启功能
	_isLocalRange = true;
	_scanRange = scanRange;
	return RetVal_OK;
}

void TeethSLAM::close_lock_volume()
{
	_isLockVolume = false;
	_lockExpandRange = 0;
	_deletePointId.clear();
	int validLeafNum = _volumeFront->_pFusion->get_fusion_tree().get_vaild_leafNum();
	auto& leafPoof = _volumeFront->_pFusion->get_fusion_tree().get_leaf().leaf;
	for (size_t leafId = 0; leafId < validLeafNum; leafId++)
	{
		leafPoof[leafId].leafData.set_isLock(0);
	}
}

RetVal TeethSLAM::set_range_scan(const float scanRadius)
{
	_isRangeScan = true;
	_rangeScanRadius = scanRadius;
	_rangeCenterCoord = Eigen::Vector3f(0, 0, 0);
	return RetVal_OK;
}

void TeethSLAM::close_range_scan()
{
	_isRangeScan = false;
	_rangeScanRadius = 0;
	_rangeCenterCoord = Eigen::Vector3f(0, 0, 0);
}

void TeethSLAM::ini_range_scan_center_coord()
{
	const auto& octree = _volumeFront->_pFusion->get_fusion_tree();
	const float voxelSize = octree.get_pointDis();

	_maxCoord = Eigen::Vector3f(FLT_MIN, FLT_MIN, FLT_MIN);
	_minCoord = Eigen::Vector3f(FLT_MAX, FLT_MAX, FLT_MAX);

	// 安全遍历：用索引 + size()
	const auto& leafNodes = octree.get_leaf().leaf;
	const int leafCount = octree.get_vaild_leafNum();   // 有效叶子数量
	for (int i = 0; i < leafCount; ++i)
	{
		const auto& leaf = leafNodes[i];
		const auto& node = leaf.leafData;
		if (node.get_scantime() <= 0)
			continue;

		// 体素中心到全局坐标
		Eigen::Vector3f center = (leaf.leafCoor.cast<float>() + Eigen::Vector3f(0.5f, 0.5f, 0.5f)) * voxelSize
			+ octree.get_treeShift().cast<float>();

		for (int j = 0; j < 3; ++j)
		{
			_maxCoord(j) = std::max(_maxCoord(j), center(j));
			_minCoord(j) = std::min(_minCoord(j), center(j));
		}
	}

	_rangeCenterCoord = (_maxCoord + _minCoord) / 2;
}

void TeethSLAM::enable_scan_plant(bool flag)
{
	_isScanPlant = flag;
	LeafTSDFTeeth::set_isNonRigid(flag);
}

RetVal TeethSLAM::raycast(const PointImage& guideFrame, const RigidMatrix& viewPoint, PointImage& resultFrame, const bool ifGuide, const bool usePCA)
{
	float avgZ(0);//guideFrame Z轴的平均深度
	if (ifGuide)
	{
		if (resultFrame.get_vn() != guideFrame.get_vn())
		{
			//LOG(info) << "resultFrame.get_vn() != guideFrame.get_vn()";
			//LOG(info) << "resultFrame.get_vn() = " << resultFrame.get_vn();
			//LOG(info) << "guideFrame.get_vn() = " << guideFrame.get_vn();
			return RetVal_ILLEGAL_INPUT;
		}
		int pointsCount(0);
		for (int pId = 0; pId < guideFrame.get_vn(); ++pId)
		{
			const Eigen::Vector3f& coord = guideFrame.get_vCoord(pId);
			if (fabs(coord(2)) < 1e-6)
				continue;
			avgZ += coord(2);
			++pointsCount;
		}
		avgZ /= pointsCount;
	}
	if (_limitWidth.isApprox(Eigen::Vector2i(0, 0)) || _limitHeight.isApprox(Eigen::Vector2i(0, 0)))
	{
		_limitWidth(0) = 0; _limitWidth(1) = guideFrame.get_image_width();
		_limitHeight(0) = 0; _limitHeight(1) = guideFrame.get_image_height();
	}
	int imageWidth = resultFrame.get_image_width();
	resultFrame.enable_vNormal();
	resultFrame.disable_vWeight(); resultFrame.enable_vWeight();
	resultFrame.disable_vFlag(); resultFrame.enable_vFlag();
	resultFrame.disable_vColor(); resultFrame.enable_vColor();//
	RigidMatrix rtLocal = viewPoint;

	auto fun = [&](const tbb::blocked_range<size_t>& r)
		{
			const Octree<LeafTSDFTeeth>& octreeObject = _volumeFront->_pFusion->get_fusion_tree();
			for (size_t pN = r.begin(); pN < r.end(); ++pN)
			{
				int volumeLimit = (1 << octreeObject.get_tree_depth()) - 2;
				//resultFrame.get_vCoord(pN).setZero(); //<raycast 没有检测到点用当前帧的点
				//以体块大小*0.5作为光线飞行的距离
				float timestep = octreeObject.get_pointDis() * 0.5;
				//该像素在相机坐标系下光线射出的方向和在Z轴方向下的单位长度
				//Eigen::Vector3frayDirect = resultFrame.get_ray_direct(pN);
				int y = pN / imageWidth; int x = pN - y * imageWidth;
				if (x<_limitWidth(0) || x>_limitWidth(1) || y<_limitHeight(0) || y>_limitHeight(1))
					continue;;///<图像有效范围以外的不进行光线投射计算
				Eigen::Vector3f rayDirect = resultFrame.get_ray_direct(x, y);
				//配合每个像素光线投射下的距离,保证大家都在一条直线上前进
				float ray = rayDirect.norm();
				//表示光线开始投射和结束投射的位置
				float timeBegin(0), timeEnd(0);
				///<光线投射光线飞行的起点
				const Eigen::Vector3f& rayStart = rtLocal.get_translation().cast<float>();
				rayDirect.normalize();
				//该像素射出的光线在全局坐标系下的方向
				Eigen::Vector3f rayDirectGlobal = rtLocal.transform_normal(rayDirect);
				if (ifGuide)
				{
					const Eigen::Vector3f& pointTemp = guideFrame.get_vCoord(pN);
					if (pointTemp(2) < 1e-5 || std::isnan(pointTemp(2)))
					{
						timeBegin = _viewBox(0) * ray;
						timeEnd = _viewBox(1) * ray;
						//_fusionAttach->get_raycast_box(timeBegin, timeEnd, rayStart, rayDirect, octreeObject);
						if (timeBegin > timeEnd)
						{
							continue;
						}
						timeEnd = avgZ + 12; //<只投射指导帧附近的点，防止投射到深度太深的数据
						//continue;
					}
					else
					{
						float Dis = pointTemp.norm();
						timeBegin = Dis - _rayCastDis * timestep;
						timeEnd = Dis + _rayCastDis * timestep;
					}
				}
				else//get_raycast_box函数暂时有不合理的地方，还没有把rayDirect（0） = 0 || rayDirect（1） = 0 || rayDirect（2） = 0 的讨论到位，使用时在某些特定情况会出风险。
				{
					timeBegin = _viewBox(0) * ray;
					timeEnd = _viewBox(1) * ray;
					//_fusionAttach->get_raycast_box(timeBegin, timeEnd, rayStart, rayDirect, octreeObject);
					if (timeBegin > timeEnd)
					{
						continue;
					}
				}
				Eigen::Vector3i beginVolume;
				//<解决相机位置较远，beginVolume就不再Volume的有效范围内的问题
				for (; timeBegin <= timeEnd; timeBegin += timestep)
				{
					octreeObject.global_to_local(rayStart + timeBegin * rayDirectGlobal, beginVolume);

					//如果查找起始点已经超出体块位置则放弃该点的计算
					if (beginVolume(0) <= 0 || beginVolume(1) <= 0 || beginVolume(2) <= 0 ||
						beginVolume(0) >= volumeLimit || beginVolume(1) >= volumeLimit ||
						beginVolume(2) >= volumeLimit)
					{
						continue;
					}
					else
						break;
				}
				float tsdf = _fusionAttach->get_tsdf_value(octreeObject, beginVolume);
				//timeBegin += timestep;
				float tsdfPre(0);

				float weight(0);

				//在空间中顺序查找，直到该光线和距离场相交得到一个点
				for (; timeBegin <= timeEnd; timeBegin += timestep)
				{
					tsdfPre = tsdf;
					octreeObject.global_to_local(rayStart + (timeBegin + timestep) * rayDirectGlobal, beginVolume);
					if (beginVolume(0) <= 0 || beginVolume(1) <= 0 || beginVolume(2) <= 0 ||
						beginVolume(0) >= volumeLimit || beginVolume(1) >= volumeLimit || beginVolume(2) >= volumeLimit)
					{
						break;
					}
					tsdf = _fusionAttach->get_tsdf_value(octreeObject, beginVolume);
					//if (tsdfPre > 0.f && tsdf < 0.f)
					if (tsdfPre * tsdf < 0.f)
					{
						//三线性插值求空间中远点tsdf值
						float weightFar(0); bool isLock = false;
						float tsdfFar = _fusionAttach->/*interpolate_trilineary*/interpolate_trilineary_teeth(octreeObject, rayStart + (timeBegin + timestep) * rayDirectGlobal, volumeLimit, weightFar, isLock);
						if (std::isnan(tsdfFar))
						{
							break;
						}
						//if (tsdfFar > 0)
						if (tsdfFar * tsdfPre > 0.f)
						{
							///<之所以原点还会是一个正数，说明远点落入了一个负数体块的影响区域内，但是在实际的场中它还处在一个正数值场位置
							float weightFarFar(0);
							float tsdfFarFar = _fusionAttach->/*interpolate_trilineary*/interpolate_trilineary_teeth(octreeObject, rayStart + (timeBegin + timestep * 2) * rayDirectGlobal, volumeLimit, weightFarFar, isLock);
							//if (std::isnan(tsdfFarFar) || tsdfFarFar > 0)
							if (std::isnan(tsdfFarFar) || tsdfFarFar * tsdfFar > 0)
							{
								break;
							}
							float iter = tsdfFar / (tsdfFar - tsdfFarFar);
							float iterValue = timeBegin + timestep + iter * timestep;
							Eigen::Vector3f temp = rayStart + rayDirectGlobal * iterValue;
							if (std::isnan(temp(0)))
							{
								//resultFrame.get_vCoord(pN).setZero();
								break;
							}
							resultFrame.set_vCoord(pN, temp);

							GET_WEIGHT(tsdfFar, weightFar, tsdfFarFar, weightFarFar);
							resultFrame.set_vWeight(pN, weight);

							break;
						}
						//三线性插值求空间中近点tsdf值
						float weightNear(0);
						float tsdfNear = _fusionAttach->/*interpolate_trilineary*/interpolate_trilineary_teeth(octreeObject, rayStart + timeBegin * rayDirectGlobal, volumeLimit, weightNear, isLock);
						if (std::isnan(tsdfNear))
						{
							break;
						}
						//if (tsdfNear < 0)
						if (tsdfNear * tsdfPre < 0)
						{
							///<之所以原点还会是一个正数，说明远点落入了一个正数体块的影响区域内，但是在实际的场中它还处在一个负数值场位置
							float weightNearNear(0);
							float tsdfNearNear = _fusionAttach->/*interpolate_trilineary*/interpolate_trilineary_teeth(octreeObject, rayStart + (timeBegin - timestep) * rayDirectGlobal, volumeLimit, weightNearNear, isLock);
							//if (std::isnan(tsdfNearNear) || tsdfNearNear < 0)
							if (std::isnan(tsdfNearNear) || tsdfNearNear * tsdfNear > 0)
							{
								break;
							}
							float iter = tsdfNearNear / (tsdfNearNear - tsdfNear);
							float iterValue = timeBegin - timestep + iter * timestep;
							Eigen::Vector3f temp = rayStart + rayDirectGlobal * iterValue;
							if (std::isnan(temp(0)))
							{
								//resultFrame.get_vCoord(pN).setZero();
								break;
							}
							resultFrame.set_vCoord(pN, temp);

							GET_WEIGHT(tsdfNear, weightNear, tsdfNearNear, weightNearNear);
							resultFrame.set_vWeight(pN, weight);

							break;
						}
						float iter = tsdfNear / (tsdfNear - tsdfFar);
						float iterValue = timeBegin + iter * timestep;
						Eigen::Vector3f temp = rayStart + rayDirectGlobal * iterValue;
						if (std::isnan(temp(0)))
						{
							//resultFrame.get_vCoord(pN).setZero();
							break;
						}
						resultFrame.set_vCoord(pN, temp);

						GET_WEIGHT(tsdfNear, weightNear, tsdfFar, weightFar);
						resultFrame.set_vWeight(pN, weight);

						break;
					}
				}
			}
		};

	tbb::task_arena threadLimit(_codeNumSet);
	threadLimit.execute([&]
		{
			tbb::parallel_for(tbb::blocked_range<size_t>(0, guideFrame.get_vn()), fun, tbb::auto_partitioner());
		});

	resultFrame.set_rt(viewPoint);

	if (usePCA)
	{
		resultFrame.update_VNrv(_normalRange, _normalRange + 1, _disThread);
	}
	else
	{
		_fusionAttach->count_normal_cross_parallel(resultFrame, _disThread);
	}

	return RetVal_OK;
}

void TeethSLAM::set_texParams(const CameraInParam& texcameraInParam, const RigidMatrix& cam2texRT, const Eigen::Vector2i& texImgSize, const int texSampleRata,
	const Eigen::Vector3f& moulageColor)
{
	//LOG(info) << "set _volumeFront texParms ";
	_volumeFront->set_pFusion_texParam(texSampleRata, cam2texRT, texcameraInParam, texImgSize, moulageColor);
	//LOG(info) << "set _volumeBehind texParms ";
	_volumeBehind->set_pFusion_texParam(texSampleRata, cam2texRT, texcameraInParam, texImgSize, moulageColor);
}

void TeethSLAM::clear_volume(bool isClearFront, bool isClearBehind)
{
	//SCOPE_LOG("clear_volume", isClearFront, "isClearFront", isClearBehind, "isClearBehind");
	if (isClearFront)
		_volumeFront->reset_clean();
	if (isClearBehind)
		_volumeBehind->reset_clean();
}

void	TeethSLAM::register_pointcloud_callback(mastercontrol::PointCloudCallBackPtr ptr, mastercontrol::MarchingCubeMeshCallBack meshPtr, mastercontrol::MarchingCubeChunkMeshCallBack chunkMeshPtr)
{
	if (_pointCloudcb == nullptr && ptr != nullptr)
		_pointCloudcb = ptr;

	if (_mcMeshcb == nullptr && meshPtr != nullptr)
		_mcMeshcb = meshPtr;

	if (_mcChunkMeshcb == nullptr && chunkMeshPtr != nullptr)
		_mcChunkMeshcb = chunkMeshPtr;
}

void	TeethSLAM::register_tracking_status_callback(mastercontrol::TrackingStatusCallBack ptr)
{
	if (_trackingStatuscb == nullptr && ptr != nullptr)
		_trackingStatuscb = ptr;
}

bool TeethSLAM::kill_all_thread_and_buffer()
{
	//if (fusion_pause() != RetVal_OK)
	//{
	//	return false;
	//}
	std::shared_ptr<ScanData> emptyPtr(NULL);
	//if (_bufferCurrentFrame) _bufferCurrentFrame->put(emptyPtr);
	_bufferCurrentFrame.PushBackEv(emptyPtr);

	//if (_bufferForFusion)
	//{
	//	auto points = _volumeFront->_cloudparashow->get_cloud().get_vCoords();
	//	auto normals = _volumeFront->_cloudparashow->get_cloud().get_vNrvs();
	//	if (_globalOptimizationPointCloudCallback) _globalOptimizationPointCloudCallback(points, normals);
	//}

	if (_trackThread)
	{
		_trackThread->join(); delete _trackThread; _trackThread = NULL;
	}
	if (_bufferForFusion) _bufferForFusion->put(NULL);
	if (_bufferForShow) _bufferForShow->put(NULL);
	if (_getShowThread)
	{
		_getShowThread->join(); delete _getShowThread; _getShowThread = NULL;
	}
	//if (_bufferCurrentFrame)
	//{
	//	delete _bufferCurrentFrame; _bufferCurrentFrame = NULL;
	//}
	if (_bufferForShow)
	{
		delete _bufferForShow; _bufferForShow = NULL;
	}
	if (_bufferForFusion)
	{
		delete _bufferForFusion; _bufferForFusion = NULL;
	}

	_realtimeMC.Clean();

	return true;
}

void	TeethSLAM::get_fulljaw_meshdata(std::tuple<std::vector<Eigen::Vector3f>, std::vector<Eigen::Vector3i>>& meshdata)
{
	_realtimeMC.GetShowDataOctreeMeshData(_volumeFront->_pFusion->get_fusion_tree(), meshdata);
}

void TeethSLAM::get_frame_meshdata(const PointImage& oneFrame, const RigidMatrix& rt, std::tuple<std::vector<Eigen::Vector3f>, std::vector<Eigen::Vector3i>>& meshdata)
{
	if (_pFusionOneFrame)
	{
		_pFusionOneFrame->reset_leaf();
		tbb::concurrent_vector<MiddleTree::middleTreeNode*> _changeIdTbb;
		_pFusionOneFrame->fusion_one_frame_speckle_parallel_teeth(oneFrame, rt, _changeIdTbb, 1);

		_realtimeMC.GetShowDataOctreeMeshData(_pFusionOneFrame->get_fusion_tree(), meshdata);
	}
}

bool TeethSLAM::get_select_pos_range(PointImage& oneFrame, const RigidMatrix& rt)
{
	if (_scanRange.size() != 6)
	{
		std::cout << "can not run function because _scanRange.size() != 6 ， please run set _scanRange first" << std::endl;
		return false;
	}
	int frameNum = oneFrame.get_vn();
	_deletePointId.clear(); _deletePointId.reserve(frameNum);
	for (int pointId = 0; pointId < frameNum; ++pointId)
	{
		Eigen::Vector3f& pointTemp = oneFrame.get_vCoord(pointId);
		if (pointTemp(2) < 1e-6)
		{
			continue;
		}
		const Eigen::Vector3f& loacalPointPosition = rt * pointTemp;
		if (loacalPointPosition(0) > _scanRange[0] && loacalPointPosition(0) < _scanRange[1] &&
			loacalPointPosition(1) > _scanRange[2] && loacalPointPosition(1) < _scanRange[3] &&
			loacalPointPosition(2) > _scanRange[4] && loacalPointPosition(2) < _scanRange[5])
		{
			//点在体块内
			continue;
		}
		else
		{
			//点在体块外
			pointTemp.setZero();
			_deletePointId.push_back(pointId);
		}
	}
	return true;
}

bool TeethSLAM::get_select_pos_volume(PointImage& oneFrame, const RigidMatrix& rt)
{
	if (!_isLockVolume)
	{
		return false;
	}
	int frameNum = oneFrame.get_vn();
	_deletePointId.clear(); _deletePointId.reserve(frameNum);
	const Eigen::Vector3f& treeShift = _volumeFront->_pFusion->get_fusion_tree().get_treeShift();///<全局坐标系到树坐标系的变换
	const float pointDis = _volumeFront->_pFusion->get_fusion_tree().get_pointDis();///<体块分辨率
	bool isCreate(0);  bool isLock;
	for (int pointId = 0; pointId < frameNum; ++pointId)
	{
		Eigen::Vector3f& pointTemp = oneFrame.get_vCoord(pointId);
		if (pointTemp(2) < 1e-6)
		{
			continue;
		}
		const Eigen::Vector3f& loacalPointPosition = rt * pointTemp - treeShift;
		const Eigen::Vector3i& volumeId = (loacalPointPosition / pointDis).cast<int>();
		LeafTSDFTeeth* np = _volumeFront->_pFusion->get_fusion_tree().get_node_without_create(volumeId);
		if (np == NULL)
		{///<如果体块无效，这个体块压根就没有被开出来，直接退出
			continue;
		}
		isLock = np->get_isLock();
		if (isLock)
		{
			///<如果这个点处于被锁定的体块中，那么这个点可以直接不参与融合了。
			pointTemp.setZero();
			_deletePointId.push_back(pointId);
		}
	}
	return true;
}
bool TeethSLAM::get_select_pos_scan_Range(PointImage& oneFrame, const RigidMatrix& rt)
{
	if (!_isRangeScan)
	{
		std::cout << "Range scan is close. _isRangeScan == false" << std::endl;
		return false;
	}
	int frameNum = oneFrame.get_vn();
	_deletePointId.clear(); _deletePointId.reserve(frameNum);
	for (int pointId = 0; pointId < frameNum; ++pointId)
	{
		Eigen::Vector3f& pointTemp = oneFrame.get_vCoord(pointId);
		if (pointTemp(2) < 1e-6 || pointTemp.hasNaN())
		{
			continue;
		}
		const Eigen::Vector3f& localPointPosition = rt * pointTemp;
		float disTemp = (localPointPosition - _rangeCenterCoord).norm();
		if (disTemp > _rangeScanRadius)
		{
			///<在扫描范围外
			pointTemp.setZero();
			_deletePointId.push_back(pointId);
		}
		else
		{
			///更新网格包围盒
			for (size_t i = 0; i < 3; ++i)
			{
				if (localPointPosition(i) > _maxCoord(i)) _maxCoord(i) = localPointPosition(i);
				if (localPointPosition(i) < _minCoord(i)) _minCoord(i) = localPointPosition(i);
			}
		}
	}
	_rangeCenterCoord = (_maxCoord + _minCoord) / 2;
	return true;
}

void TeethSLAM::delete_frame_thread(int frameId, const RigidMatrix& posRT, PointImage& frameData)
{
	if (frameId >= _rawDataQueue.dataIndex)
	{
		return;
	}
	const RawDataQueue::rawData& referenceData = _rawDataQueue.rawDataQueue[frameId];
	const PointImage& RefFrameData = referenceData.rawFrame;
	const RigidMatrix& refPos = referenceData.rawPos;
	//确保这两帧之间不会是不同方向下的测量
	if (posRT.get_rotation().block<3, 1>(0, 2).dot(refPos.get_rotation().block<3, 1>(0, 2)) < 0)
	{
		return;
	}
	RigidMatrix thisToRef = refPos.inverse() * posRT; ///<当前帧到参考帧坐标系下的变换
	int pointResolution = frameData.get_vn(), thidPointId(0);
	const CameraInParam& thisCamPar = frameData.get_camPar();
	Eigen::Vector2f viewOffset;   viewOffset(0) = frameData.get_viewRadialX(); viewOffset(1) = frameData.get_viewRadialY();
	int imageHeight = frameData.get_image_height(), imageWidth = frameData.get_image_width();
	Eigen::Vector3f thisPointInRefCorr, subResult;  Eigen::Vector2f projectPixId; Eigen::Vector2f projectPixIdInt;///<参考帧在当前帧投影的图像点，坐标以及整像素坐标
	float disTemp(0);
	for (int pointId = 0; pointId < pointResolution; ++pointId)
	{
		Eigen::Vector3f& thisPoint = frameData.get_vCoord(pointId);
		Eigen::Vector3f& thisNormal = frameData.get_vNrv(pointId);
		if (fabs(thisPoint(2)) < 1e-6 || isnan(thisPoint(2)) || fabs(thisNormal(2)) < 1e-6 || isnan(thisNormal(2)))
		{
			continue;
		}
		thisPointInRefCorr = thisToRef * thisPoint;///<把点变换到參考點坐標係之下
		thisCamPar.point_to_image(thisPointInRefCorr, projectPixId);///<當前點在參考點相機平面的投影
		projectPixIdInt(0) = int(projectPixId(0) + 0.5 - viewOffset(0));
		projectPixIdInt(1) = int(projectPixId(1) + 0.5 - viewOffset(1));
		if (projectPixIdInt(0) < 3 || projectPixIdInt(1) < 3 || projectPixIdInt(1) >= imageHeight - 3 || projectPixIdInt(0) >= imageWidth - 3)
		{
			continue;
		}
		thidPointId = projectPixIdInt(1) * imageWidth + projectPixIdInt(0);
		const Eigen::Vector3f& refPoint = RefFrameData.get_vCoord(thidPointId);
		const Eigen::Vector3f& refNormal = RefFrameData.get_vNrv(thidPointId);
		if (fabs(refPoint(2)) < 1e-5 || fabs(refNormal(2)) < 1e-5 || isnan(refPoint(2)) || isnan(refNormal(2)))
		{
			continue;
		}
		subResult = thisPointInRefCorr - refPoint;
		disTemp = fabs(subResult.dot(refNormal));
		if (/*disTemp > _corrDisThr ||*/ disTemp < _deleteDisThread /*|| subResult.norm() > _corrDisThr*/)///<如果两个对应点之间的距离过大很有可能是因为视角的问题导致对应点找错，所以距离过大的对应点不考虑
		{
			//temp 降低残差较大点的权重
			if (disTemp > _corrDisThr || disTemp > 0.1) {
				frameData.set_vWeight(pointId, frameData.get_vWeight(pointId) * 0.1);
			}
			continue;
		}
		//如果发现是杂点，只把当前删除
		thisPoint.setZero();  thisNormal.setZero();
	}
}

void TeethSLAM::reduce_weight_of_volume_through_raycast(const PointImage& currentFrame, const RigidMatrix& viewPoint,
	tbb::concurrent_vector<MiddleTree::middleTreeNode*>* changeMiddleNodePtr, const float reWeightRatio)
{
	//"reduce_weight_of_volume_through_raycast"
	bool isGetLock = _lockForChangeMesh.try_lock();
	if (!isGetLock) //删孤岛相关 see origin
		return;
	_fusionAttach->reduce_weight_through_raycast(_volumeFront->_pFusion->get_fusion_tree(), viewPoint, currentFrame, changeMiddleNodePtr, reWeightRatio, _isScanPlant);
	_lockForChangeMesh.unlock();
}

void TeethSLAM::get_projectguid_thread(const RigidMatrix& rtBeFrame, const PointImage& mapCurr, const PointImage& mapPre, PointImage& projectGuid)
{
	//利用之前的N帧数据知道当前数据的光线投射
	Cloud projectGuidCopy;
	projectGuidCopy.set_vCoords(mapPre.get_vCoords());
	projectGuid.set_vCoords(mapCurr.get_vCoords());
	RigidMatrix rtInver;
	rtInver = rtBeFrame.inverse();
	for (int i = 0; i < projectGuidCopy.get_vn(); ++i)
	{
		const Eigen::Vector3f& tempPoint = projectGuidCopy.get_vCoord(i);
		if (tempPoint(2) < 1e-5 || std::isnan(tempPoint(2)))
		{
			continue;
		}
		Eigen::Vector3f pointVaild = rtInver * tempPoint;
		Eigen::Vector2f camproId;
		const CameraInParam& fixCameraPar = mapPre.get_camPar();
		fixCameraPar.point_to_image(pointVaild, camproId);
		Eigen::Vector2i camproIdint;
		camproIdint(0) = camproId(0);   camproIdint(1) = camproId(1);
		if (camproIdint(0) < 0 || camproIdint(0) >= _fusionImageSize(0) || camproIdint(1) < 0 || camproIdint(1) >= _fusionImageSize(1))
		{
			continue;
		}
		int picId = camproIdint(1) * _fusionImageSize(0) + camproIdint(0);
		const Eigen::Vector3f& tempP = projectGuid.get_vCoord(picId);
		if (fabs(tempP(2)) < 1e-5 && !std::isnan(tempP(2)))
		{
			projectGuid.set_vCoord(picId, pointVaild);
		}
	}
}

void TeethSLAM::fusion(ptrScanData currFrame, const RigidMatrix& rtToglobalPos,
	tbb::concurrent_vector<MiddleTree::middleTreeNode*>& changeIdTbb, bool isRayCastBothWay)
{
	//SCOPE_LOG_TRACE("Fusion PointImage");

	FusionDataTeeth* currFusionData = dynamic_cast<FusionDataTeeth*>(currFrame->get_fusion_data());
	ReturnDataFusionTeeth* retFusionData = dynamic_cast<ReturnDataFusionTeeth*>(currFrame->get_fusion_return_data());
	ReturnDataRebuildTeeth* retRebuildData = dynamic_cast<ReturnDataRebuildTeeth*>(currFrame->get_rebuild_return_data());

	if (!currFusionData->get_isNeed())
	{
		// v6: 在续扫模式下，绝对尊重 Tracker 的拦截指令，禁止通过“空间贡献度”复活坏帧
		if (!_isResumeMode)
		{
			// SCOPE_LOG_WITHOUT_CHECK_MEM_TRACE("get_space_contribution");
			int spaceContriNum = 0;
			spaceContriNum = _volumeFront->_pFusion->get_space_contribution(*retRebuildData->get_PointImage_ptr(), rtToglobalPos);
			if (currFusionData->get_spaceConNum() < spaceContriNum)
			{
				currFusionData->set_isNeed(true);
			}
		}
	}

	if (currFusionData->get_isNeed())
	{
		_isUpdateWholeCloud = true;		//跟新整体点云，如果进行特征拼接要更新整体点云

		//井深以外的数据不参与融合
		deletePointsOfOutDepth(*retRebuildData->get_PointImage_ptr());

		PointImage oneFrameCopy = *retRebuildData->get_PointImage_ptr();

		if (_isLocalRange)
		{
			//range锁定模式下单帧点的过滤
			get_select_pos_range(oneFrameCopy, rtToglobalPos);
			retFusionData->get_outOfScanRangeId() = _deletePointId;	//返回单帧中被删除的点
		}
		if (_isLockVolume)
		{
			//volume锁定模式下单帧点过滤
			get_select_pos_volume(oneFrameCopy, rtToglobalPos); ////临时修改 seeorigin
			retFusionData->get_outOfScanRangeId() = _deletePointId;	//返回单帧中被删除的点
		}
		if (_isRangeScan)
		{
			//更新范围扫描质心
			if (_rangeCenterCoord(0) == 0 && _rangeCenterCoord(1) == 0 && _rangeCenterCoord(2) == 0)
			{
				ini_range_scan_center_coord();
			}
			//rangeScan 范围扫描模式下单帧点的过滤
			get_select_pos_scan_Range(oneFrameCopy, rtToglobalPos);
			retFusionData->get_outOfScanRangeId() = _deletePointId;	//返回单帧中被删除的点
		}

		//替代de_integrate;先把杂点删除，再用剩余的点参与融合
		if (!0)
			find_points_of_inconsistent_depth(oneFrameCopy, rtToglobalPos);

		//利用删除杂点后的单帧进行光线投射删除杂数据
		//光线投射删除杂点放在融合之前，防止网格被删出洞
		//if (currFusionData->get_isRayCastDelete() || (isRayCastBothWay & _isLockVolume))
		//{
		//	if(isRayCastBothWay & _isLockVolume)
		//		delete_through_raycast_chose_thread(oneFrameCopy, rtToglobalPos, (isRayCastBothWay & _isLockVolume), &changeIdTbb);
		//	else
		//   		reduce_weight_of_volume_through_raycast(oneFrameCopy, rtToglobalPos, &changeIdTbb, /*200.0f*/currFusionData->_reduceWeightRatio);
		//}

		if (currFusionData->get_isRayCastDelete())
		{
			reduce_weight_of_volume_through_raycast(oneFrameCopy, rtToglobalPos, &changeIdTbb, /*200.0f*/currFusionData->_reduceWeightRatio);
		}

		_lockForShow.lock();
		_lockForRayCast.lock();
		_lockForGetResult.lock();
		_volumeFront->_pFusion->fusion_one_frame_speckle_parallel_teeth(oneFrameCopy, rtToglobalPos, changeIdTbb, 1, retRebuildData->get_tex_image());
		_lockForGetResult.unlock();
		_lockForRayCast.unlock();
		_lockForShow.unlock();
	}
}

bool TeethSLAM::groud_regist_and_delete_noise(const PointImage& referFrame, PointImage& currentFrameCloud, int& pointsNum, int frameId)
{
	_pIcpRough->realTimeIcp(referFrame, currentFrameCloud, _groudIcpResult, _icpIniPosition, frameId, 0);
	RigidMatrix tempRT = _dataForTrack._globalPos * _groudIcpResult;
	regularizationRT(tempRT);
	auto consistDelete = [&](const tbb::blocked_range<size_t>& r)
		{
			for (size_t pN = r.begin(); pN <= r.end(); ++pN)
			{
				delete_frame_thread(pN, tempRT, currentFrameCloud);
			}
		};

	// 粗拼接和之前所有帧放在一起删除点
	_lockForRawDataQueue.lock();
	tbb::task_arena threadLimit(_codeNumSet);
	threadLimit.execute([&]
		{
			tbb::parallel_for(tbb::blocked_range<size_t>(0, _rawDataQueue.containSize - 1), consistDelete, tbb::auto_partitioner());///<刪除完雜店再精拼接
		});
	_lockForRawDataQueue.unlock();
	//如果删除后点太少，不拼，不可靠
	pointsNum = currentFrameCloud.count_vaildNum();
	if (pointsNum < _icpLimitNum)
	{
		//LOG(info) <<
		return false;
	}
	return true;
}

namespace
{
double rigid_rotation_delta_deg(const RigidMatrix& a, const RigidMatrix& b);
double rigid_translation_delta(const RigidMatrix& a, const RigidMatrix& b);
}

bool TeethSLAM::fine_regist(const PointImage& referFrame, const PointImage& currentFrameCloud, const int currFramePointsNum, float& residual, int frameId, bool& isTrackWithPreFrame,
	const char* initSource, bool usedReLoc, double roughCostMs, double roughResidual)
{
	auto fineStart = std::chrono::steady_clock::now();
	RetVal finalIcpRet = RetVal_OK;
	//string path = "D:/D-document/co-work/data/21-jm-find_misregistration-strange/output_2025_09_16/2/refer_frame/" + to_string(frameId) + ".txt";
	//_dataForTrack._referFrame.savePointImageToPly(path);

	//SCOPE_LOG_WITHOUT_CHECK_MEM_TRACE("Fine track");
	RigidMatrix rtToGlobal = _dataForTrack._globalPos;//参考帧2世界坐标系
	const RigidMatrix initialRt = _groudIcpResult;
	RetVal icpFailResult = _pIcpFine->realTime_icp_and_check_teeth(referFrame, currentFrameCloud, _rtTwoFrame, _groudIcpResult, frameId, _viewBox, 0, 1, 0);
	finalIcpRet = icpFailResult;
	bool isStable = _pIcpFine->get_isStable_icp();
	residual = _pIcpFine->get_residual();
	LogDebug("FineRegist Debug: frameId={}, result={}, isStable={}, residual={}", frameId, (int)icpFailResult, isStable, residual);
	const Eigen::Vector3f corrPar = _pIcpFine->get_corr_par();
	const double fineCostMs = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - fineStart).count();
	const double stepTranslation = _rtTwoFrame.get_translation().norm();
	double stepRotationDeg = 0.0;
	const double initToFinalTrans = rigid_translation_delta(initialRt, _rtTwoFrame);
	const double initToFinalRotDeg = rigid_rotation_delta_deg(initialRt, _rtTwoFrame);
	const RigidMatrix globalAfter = rtToGlobal * _rtTwoFrame;
	const double globalStepTrans = rigid_translation_delta(rtToGlobal, globalAfter);
	const double globalStepRotDeg = rigid_rotation_delta_deg(rtToGlobal, globalAfter);
	const bool largePoseJump = initToFinalTrans > 20.0 || initToFinalRotDeg > 10.0 || globalStepTrans > 20.0 || globalStepRotDeg > 10.0;

	if (RetVal_OK != icpFailResult)
	{
	const float ret7ResidualGate = std::min(std::max(_pIcpFine->get_disAvgThread() + 0.02f, 0.06f), 0.20f);
		const bool canBypassRet7InResume = false; // Never bypass ret=7 in resume; let ReLOC handle it properly

		LogWarn("TeethSLAM: fine_regist rejected by RetVal. frameId={}, ret={}, residual={:.6f}, isStable={}, referValid={}, currValid={}",
			frameId, (int)icpFailResult, residual, isStable, referFrame.count_vaildNum(), currentFrameCloud.count_vaildNum());
		if (canBypassRet7InResume)
		{
			LogWarn("TeethSLAM: fine_regist bypasses RetVal_MULTIPLY_REGIONS in first resume tracking window. frameId={}, residual={:.6f}, residualGate={:.6f}",
				frameId, residual, ret7ResidualGate);
		}
		else
		{
		//保存失败帧对应的refer_frame用于调试，平常注释
	/*		string path = "D:/D-document/co-work/data/11-jm-realtime-1/refer_frame/" + to_string(frameId) + ".txt";
		_dataForTrack._referFrame.savePointImageToPly(path);*/

		//和参考帧拼接失败后，尝试和前一帧进行拼接
		if (_printfFrameWithTrackFaild)
		{
			//LOG(info) << "Track failed with refer frame that residual = " << residual;
			debug_Printf_Frame(currentFrameCloud, referFrame, rtToGlobal, _rtTwoFrame, 0, _groudIcpResult, residual);
		}

		if (_framePre.count_vaildNum() >= (_icpLimitNum + 500) && isStable /*&& residual < (_pIcpFine->get_disAvgThread() + 0.02)*/)
		{
			////string path = "D:/D-document/co-work/data/21-jm-find_misregistration-strange/output_2025_09_16/2/pre_frame/" + to_string(frameId) + ".txt";
			////_framePre.savePointImageToPly(path);

			//rtToGlobal = _rtToGlobalOfFramePre; //前一帧到世界坐标系的rt
			//float thresholdWithPreFrame = _pIcpFine->get_disAvgThread() + 0.003;
			//icpFailResult = _pIcpFine->realTime_icp_and_check_teeth(_framePre, currentFrameCloud, _rtTwoFrame, _groudIcpResult, frameId, _viewBox, _scanMode, 1, 0);
			//residual = _pIcpFine->get_residual();

			//if (RetVal_OK != icpFailResult || (residual > thresholdWithPreFrame && currFramePointsNum < (_icpLimitNum + 1500)))
			//{
			//	//LOG(info) << "realTimeIcp with framePre residual = " << residual << " > " << thresholdWithPreFrame;
			//	if (_printfFrameWithTrackFaild)
			//	{
			//		debug_Printf_Frame(currentFrameCloud, _framePre, rtToGlobal, _rtTwoFrame, 0, _groudIcpResult, residual);
			//	}
			//	cout << "@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@" << endl;
			//	return false;
			//}
			//else
			//{
				//isTrackWithPreFrame = true;
				//const RigidMatrix& globalPos = _volumeFront->_rtRecord.back();
				//rayCast(currentFrameCloud, globalPos);
				//PointImage& referFrameComplete = _dataForTrack._referFrame;

				////string path = "D:/D-document/co-work/data/21-jm-find_misregistration-strange/output_2025_09_16/2/referframecomplete/" + to_string(frameId) + ".txt";
				////referFrameComplete.savePointImageToPly(path);

				//RigidMatrix checkResult;
				//icpFailResult = _pIcpFine->realTime_icp_and_check_teeth(referFrameComplete, currentFrameCloud, checkResult, _rtTwoFrame, frameId, _viewBox, _scanMode, 1, 0);
				//residual = _pIcpFine->get_residual();
				//if (RetVal_OK != icpFailResult)
				//{
				//	//LOG(info) << "realTimeIcp with framePre after check residual = " << residual;
				//	//LOG(info) << "@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@icp false@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@";
				//	return false;
				//}
				//_rtTwoFrame = checkResult;

			//}
			//isStable = _pIcpFine->get_isStable_icp();
			record_icp_frame_metrics(frameId, false, isStable, usedReLoc, false, initSource, finalIcpRet, residual,
				referFrame.count_vaildNum(), currentFrameCloud.count_vaildNum(), corrPar[0], corrPar[1], corrPar[2],
				fineCostMs, roughCostMs, roughCostMs + fineCostMs, stepTranslation, stepRotationDeg,
				initToFinalTrans, initToFinalRotDeg, globalStepTrans, globalStepRotDeg, roughResidual, largePoseJump, nullptr);
			return false;
		}
		else
		{
			//LOG(info) << "realTimeIcp residual = " << residual;
			//LOG(info) << "@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@fine icp false@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@";
			record_icp_frame_metrics(frameId, false, isStable, usedReLoc, false, initSource, finalIcpRet, residual,
				referFrame.count_vaildNum(), currentFrameCloud.count_vaildNum(), corrPar[0], corrPar[1], corrPar[2],
				fineCostMs, roughCostMs, roughCostMs + fineCostMs, stepTranslation, stepRotationDeg,
				initToFinalTrans, initToFinalRotDeg, globalStepTrans, globalStepRotDeg, roughResidual, largePoseJump, nullptr);
			return false;
		}
		}
	}

	if (!isStable)
	{
		LogWarn("TeethSLAM: fine_regist rejected by isStable=false. frameId={}, residual={:.6f}, referValid={}, currValid={}, rtTwoFrameT=({:.3f},{:.3f},{:.3f})",
			frameId, residual, referFrame.count_vaildNum(), currentFrameCloud.count_vaildNum(),
			_rtTwoFrame.get_translation()[0], _rtTwoFrame.get_translation()[1], _rtTwoFrame.get_translation()[2]);
		//LOG(info) << "icp false because _pIcpFine->get_isStable_icp() == false";
		if (_printfFrameWithTrackFaild)
		{
			debug_Printf_Frame(currentFrameCloud, referFrame, rtToGlobal, _rtTwoFrame, 0, _groudIcpResult, residual);
		}

		//LOG(info) << "@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@fine icp false@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@";
		record_icp_frame_metrics(frameId, false, isStable, usedReLoc, false, initSource, finalIcpRet, residual,
			referFrame.count_vaildNum(), currentFrameCloud.count_vaildNum(), corrPar[0], corrPar[1], corrPar[2],
			fineCostMs, roughCostMs, roughCostMs + fineCostMs, stepTranslation, stepRotationDeg,
			initToFinalTrans, initToFinalRotDeg, globalStepTrans, globalStepRotDeg, roughResidual, largePoseJump, nullptr);
		return false;
	}

	//查看前后两帧的旋转角度是否过大，旋转大于20°认为不稳定
	const Eigen::Matrix3d& M = _rtTwoFrame.get_rotation();
	Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> es;
	es.compute(M);
	float tr = es.eigenvalues()(0) + es.eigenvalues()(1) + es.eigenvalues()(2);
	if (tr > 3) tr = 3;
	if (tr < -3)tr = -3;
	float rotaAngle = acosf((tr - 1) / 2) * 180 / M_PI;
	stepRotationDeg = rotaAngle;
	if (rotaAngle > 20)
	{
		LogWarn("TeethSLAM: fine_regist rejected by rotation angle. frameId={}, rotaAngle={:.3f}, residual={:.6f}, referValid={}, currValid={}",
			frameId, rotaAngle, residual, referFrame.count_vaildNum(), currentFrameCloud.count_vaildNum());
		//LOG(info) <<";
		///<debug printf
		if (_printfFrameWithTrackFaild)
		{
			//debug_Printf_Frame(currentFrameCloud, referFrame, rtToGlobal, _rtTwoFrame, 0, _groudIcpResult, residual);
		}
		record_icp_frame_metrics(frameId, false, isStable, usedReLoc, false, initSource, finalIcpRet, residual,
			referFrame.count_vaildNum(), currentFrameCloud.count_vaildNum(), corrPar[0], corrPar[1], corrPar[2],
			fineCostMs, roughCostMs, roughCostMs + fineCostMs, stepTranslation, stepRotationDeg,
			initToFinalTrans, initToFinalRotDeg, globalStepTrans, globalStepRotDeg, roughResidual, largePoseJump, "rotation_jump");
		return false;
	}
	record_icp_frame_metrics(frameId, true, isStable, usedReLoc, isTrackWithPreFrame, initSource, finalIcpRet, residual,
		referFrame.count_vaildNum(), currentFrameCloud.count_vaildNum(), corrPar[0], corrPar[1], corrPar[2],
		fineCostMs, roughCostMs, roughCostMs + fineCostMs, stepTranslation, stepRotationDeg,
		initToFinalTrans, initToFinalRotDeg, globalStepTrans, globalStepRotDeg, roughResidual, largePoseJump, nullptr);
	return true;
}

bool TeethSLAM::fine_regist_nonRigid(const PointImage& referFrame, const PointImage& currentFrame, const int currFramePointsNum, float& residual, int frameId, bool& isTrackWithPreFrame)
{
	//SCOPE_LOG_WITHOUT_CHECK_MEM_TRACE("fine track nonRigid");
	PointImage currentFrameCloud = currentFrame;
	if (currentFrameCloud.is_enable_vFlag()) {
		for (int id = 0; id < currentFrameCloud.get_vn(); id++) {
			//<提高牙齿或种植杆等刚体区域的拼接权重
			//if (currentFrameCloud.get_vFlag(id).get_ai_flag() == 1)
			//{
				//currentFrameCloud.set_vWeight(id, currentFrameCloud.get_vWeight(id) * 5);
			//}
		}
	}

	RigidMatrix rtToGlobal = _dataForTrack._globalPos;//参考帧2世界坐标系
	RetVal icpFailResult = _pIcpFine->nonRigid_realTime_icp_and_check_teeth(referFrame, currentFrameCloud, _rtTwoFrame, _groudIcpResult, frameId, _viewBox, 0, 1, 0);
	bool isStable = _pIcpFine->get_isStable_icp();
	residual = _pIcpFine->get_residual();

	if (RetVal_OK != icpFailResult)
	{
		//和参考帧拼接失败后，尝试和前一帧进行拼接
		///<debug printf
		if (_printfFrameWithTrackFaild)
		{
			//LOG(info)
			debug_Printf_Frame(currentFrameCloud, referFrame, rtToGlobal, _rtTwoFrame, 0, _groudIcpResult, residual);
		}

		if (_framePre.count_vaildNum() >= (_icpLimitNum + 500) && isStable /*&& residual < (_pIcpFine->get_disAvgThread() + 0.02)*/)
		{
			rtToGlobal = _rtToGlobalOfFramePre; //前一帧2世界坐标系
			float thresholdWithPreFrame = _pIcpFine->get_disAvgThread() + 0.003;
			icpFailResult = _pIcpFine->realTime_icp_and_check_teeth(_framePre, currentFrameCloud, _rtTwoFrame, _groudIcpResult, frameId, _viewBox, 0, 1, 0);
			residual = _pIcpFine->get_residual();

			if (RetVal_OK != icpFailResult || (residual > thresholdWithPreFrame && currFramePointsNum < (_icpLimitNum + 1500)))
			{
				//LOG(info)
				if (_printfFrameWithTrackFaild)
				{
					debug_Printf_Frame(currentFrameCloud, _framePre, rtToGlobal, _rtTwoFrame, 0, _groudIcpResult, residual);
				}

				//LOG(info) << "@@@@@@@@@@@@@@@@@@@@@@@@@@fine icp false@@@@@@@@@@@@@@@@@@@@@@@@@@@@@";
				return false;
			}
			else
			{
				isTrackWithPreFrame = true;
				//新增步骤，待验证
				RigidMatrix checkResult;
				icpFailResult = _pIcpFine->nonRigid_realTime_icp_and_check_teeth(referFrame, currentFrameCloud, checkResult, _rtTwoFrame, frameId, _viewBox, 0, 1, 0);
				residual = _pIcpFine->get_residual();
				if (RetVal_OK != icpFailResult)
				{
					//LOG(info) << "realTimeIcp with framePre after check residual = " << residual;
					//LOG(info) << "fineeeeeeeeeeeeeeeeeeeeeeeeeeeeee icp falseeeeeeeeeeeeeeeeeeeeeeeeeeeeeeeeeeeeeeeeeeeee";
					return false;
				}
				_rtTwoFrame = checkResult;
			}
			isStable = _pIcpFine->get_isStable_icp();
		}
		else
		{
			//LOG(info)
			//LOG(info)
			return false;
		}
	}

	if (!isStable)
	{
		//LOG(info)
		///<debug printf
		if (_printfFrameWithTrackFaild)
		{
			debug_Printf_Frame(currentFrameCloud, referFrame, rtToGlobal, _rtTwoFrame, 0, _groudIcpResult, residual);
		}

		//LOG(info) << "@@@@@@@@@@@@@@@@@@@@@@@@@@fine icp false@@@@@@@@@@@@@@@@@@@@@@@@@@@@@";
		return false;
	}

	//查看前后两帧的旋转角度是否过大，旋转大于20°认为不稳定
	const Eigen::Matrix3d& M = _rtTwoFrame.get_rotation();
	Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> es;
	es.compute(M);
	float tr = es.eigenvalues()(0) + es.eigenvalues()(1) + es.eigenvalues()(2);
	if (tr > 3) tr = 3;
	if (tr < -3)tr = -3;
	float rotaAngle = acosf((tr - 1) / 2) * 180 / M_PI;
	if (rotaAngle > 20)
	{
		//LOG(info)
		if (_printfFrameWithTrackFaild)
		{
			debug_Printf_Frame(currentFrameCloud, referFrame, rtToGlobal, _rtTwoFrame, 0, _groudIcpResult, residual);
		}
		return false;
	}
	return true;
}

void TeethSLAM::rayCast(const PointImage& currFrame, const RigidMatrix& currRt)
//<*******光线投射为下一帧跟踪准备参考帧数据*********
{
	//SCOPE_LOG_WITHOUT_CHECK_MEM_TRACE("Raycast");
#if 0
	if (!_isRangeScan && !_isLocalRange)
	{
		_dataForTrack._referFrame = currFrame; //<raycast 没有检测到点用当前帧的数据
		_dataForTrack._referFrame.rigid_transformation(currRt);
		//_dataForTrack._referFrame.setZero();
	}
	else
	{
		_dataForTrack._referFrame.setZero();
	}
#endif
	_dataForTrack._referFrame.setZero();

	//_lockForChangeMesh.lock();
	//_lockForRayCast.lock();
	if (_isScanPlant)
	{
		raycast(_projectGuid, currRt, _dataForTrack._referFrame, true);
	}
	else
	{
		bool ifGuide = _projectGuid.get_vn() > 0; //<是否有引导点来决定使用引导帧还是全图raycast
		if (!ifGuide)
		{
			LogWarn("Raycast without guide point");
		}
		_fusionAttach->raycast_teeth(_volumeFront->_pFusion->get_fusion_tree(), _projectGuid, currRt,
			_dataForTrack._referFrame, ifGuide, _viewBox, _normalRange, _disThread, _rayCastDis, false);
	}
	//_lockForRayCast.unlock();
	//_lockForChangeMesh.unlock();
	_dataForTrack._referFrame.to_ori_coor();
}

void TeethSLAM::deletePointsOfOutDepth(PointImage& currentFrame)
{
	int movePointNum = currentFrame.get_vn();

	Eigen::Vector3f zero; zero.setZero();
	for (size_t pointIndex = 0; pointIndex < movePointNum; ++pointIndex)
	{
		const Eigen::Vector3f& coordTemp = currentFrame.get_vCoord(pointIndex);
		if (coordTemp(2) < 1e-6) continue;
		if (coordTemp(2) < _viewBox(0) || coordTemp(2) > _viewBox(1))
		{
			currentFrame.set_vCoord(pointIndex, zero);
			currentFrame.set_vNrv(pointIndex, zero);
		}
	}
}

bool TeethSLAM::feature_align_updata_dataForTrack(ptrScanData currentFrameData, MiddleDataForTrack& dataForTrack)
{
	const auto relocTimingStart = RelocClock::now();
	auto relocTimingFeatureDone = RelocClock::time_point{};
	auto relocTimingCandidateDone = RelocClock::time_point{};
	auto relocTimingRaycastDone = RelocClock::time_point{};
	auto relocTimingPrecheckDone = RelocClock::time_point{};
	auto relocTimingRoughDone = RelocClock::time_point{};
	auto relocTimingFineDone = RelocClock::time_point{};
	const auto relocTimingMs = [&](RelocClock::time_point t) -> double {
		return t == RelocClock::time_point{} ? -1.0 : reloc_elapsed_ms(relocTimingStart, t);
	};
	const auto relocDeltaMs = [&](RelocClock::time_point start, RelocClock::time_point end) -> double {
		if (start == RelocClock::time_point{} || end == RelocClock::time_point{})
		{
			return -1.0;
		}
		return reloc_elapsed_ms(start, end);
	};
	const auto logRelocTiming = [&](int attemptId, int frameId, const char* outcome, const char* reason,
		int candidateCount, int selectedCandidate, float selectedDelta) {
		const auto end = RelocClock::now();
		LogInfo("RELOC_TIMING attemptId={} frameId={} outcome={} reason={} totalMs={:.3f} featureMs={:.3f} multiCandidateMs={:.3f} candidateRaycastMs={:.3f} raycastMs={:.3f} precheckMs={:.3f} roughMs={:.3f} fineMs={:.3f} featureDeltaMs={:.3f} multiCandidateDeltaMs={:.3f} candidateRaycastDeltaMs={:.3f} raycastDeltaMs={:.3f} precheckDeltaMs={:.3f} roughDeltaMs={:.3f} fineDeltaMs={:.3f} candidateCount={} selectedCandidate={} selectedDelta={:.3f}",
			attemptId, frameId, outcome, reason, reloc_elapsed_ms(relocTimingStart, end),
			relocTimingMs(relocTimingFeatureDone), relocTimingMs(relocTimingCandidateDone), relocTimingMs(relocTimingCandidateDone), relocTimingMs(relocTimingRaycastDone),
			relocTimingMs(relocTimingPrecheckDone), relocTimingMs(relocTimingRoughDone), relocTimingMs(relocTimingFineDone),
			relocTimingMs(relocTimingFeatureDone), relocDeltaMs(relocTimingFeatureDone, relocTimingCandidateDone), relocDeltaMs(relocTimingFeatureDone, relocTimingCandidateDone),
			relocDeltaMs(relocTimingCandidateDone, relocTimingRaycastDone), relocDeltaMs(relocTimingRaycastDone, relocTimingPrecheckDone),
			relocDeltaMs(relocTimingPrecheckDone, relocTimingRoughDone), relocDeltaMs(relocTimingRoughDone, relocTimingFineDone),
			candidateCount, selectedCandidate, selectedDelta);
	};
	_icpBenchmarkStats.relocTriggered++;
	//LogInfo("Begin Feature align ");
	RigidMatrix featureAlignResult; featureAlignResult.set_identity();
	std::vector<RigidMatrix> relocFeatureCandidates;
	const Cloud* cloudPtr = nullptr;
	int relocCandidateCount = 0;
	int relocSelectedCandidate = -1;
	float relocSelectedDelta = -1.0f;
	FusionDataTeeth* fusionData = dynamic_cast<FusionDataTeeth*>(currentFrameData->get_fusion_data());
	const int relocFrameId = fusionData ? fusionData->get_frameId() : -1;
	const int relocAttemptId = _icpBenchmarkStats.relocTriggered;
	const auto& globalBeforeT = dataForTrack._globalPos.get_translation();

	int validNum(0);
	LogInfo("RELOC_ATTEMPT attemptId={} frameId={} referValid={} framePreValid={} lastFrameValid={} projectGuidValid={} picId={} globalBeforeT=({:.3f},{:.3f},{:.3f})",
		relocAttemptId, relocFrameId, dataForTrack._referFrame.count_vaildNum(), _framePre.count_vaildNum(), _theLastFrame.count_vaildNum(),
		_projectGuid.count_vaildNum(), dataForTrack._picId, globalBeforeT[0], globalBeforeT[1], globalBeforeT[2]);

	if (_isUpdateWholeCloud)
	{
		_isUpdateWholeCloud = false;

		cloudPtr = &(dataForTrack._referFrame);
	}

	if (!feature_align_and_check(currentFrameData, cloudPtr, featureAlignResult,
		&relocCandidateCount, &relocSelectedCandidate, &relocSelectedDelta))
	{
		_icpBenchmarkStats.relocFailure++;
		LogInfo("RELOC_FEATURE_RESULT attemptId={} frameId={} success=false candidateCount={} selectedCandidate={} selectedDelta={:.3f}",
			relocAttemptId, relocFrameId, relocCandidateCount, relocSelectedCandidate, relocSelectedDelta);
		logRelocTiming(relocAttemptId, relocFrameId, "failure", "feature_align_and_check", relocCandidateCount, relocSelectedCandidate, relocSelectedDelta);
		LogInfo("RELOC_METRIC frameId={} triggered=true success=false reason=feature_align_and_check candidateCount={} selectedCandidate={} selectedDelta={:.3f}",
			relocFrameId,
			relocCandidateCount, relocSelectedCandidate, relocSelectedDelta);
		LogWarn("TeethSLAM: ReLOC failed at feature_align_and_check. frameId={}, referValid={}, framePreValid={}, lastFrameValid={}, projectGuidValid={}, picId={}, globalT=({:.3f},{:.3f},{:.3f})",
			relocFrameId,
			dataForTrack._referFrame.count_vaildNum(), _framePre.count_vaildNum(), _theLastFrame.count_vaildNum(), _projectGuid.count_vaildNum(), dataForTrack._picId,
			dataForTrack._globalPos.get_translation()[0], dataForTrack._globalPos.get_translation()[1], dataForTrack._globalPos.get_translation()[2]);
		return false;
	}
	relocTimingFeatureDone = RelocClock::now();
	LogInfo("RELOC_FEATURE_RESULT attemptId={} frameId={} success=true candidateCount={} selectedCandidate={} selectedDelta={:.3f}",
		relocAttemptId, relocFrameId, relocCandidateCount, relocSelectedCandidate, relocSelectedDelta);

#ifdef SLAM_RELOC_MULTI_CANDIDATE
	if (_relocMultiCandidateEnable)
	{
		const Cloud* multiCloudPtr = _isUpdateWholeCloud ? &(dataForTrack._referFrame) : cloudPtr;
		if (feature_align_multi_candidate(currentFrameData, multiCloudPtr, relocFeatureCandidates) && !relocFeatureCandidates.empty())
		{
			relocCandidateCount = static_cast<int>(relocFeatureCandidates.size());
		}
		else
		{
			relocFeatureCandidates.clear();
			relocFeatureCandidates.push_back(featureAlignResult);
		}
	}
	else
#endif
	{
		relocFeatureCandidates.clear();
		relocFeatureCandidates.push_back(featureAlignResult);
	}
	relocTimingCandidateDone = RelocClock::now();

	const PointImage& currentFrameCloudRaw = *dynamic_cast<ReturnDataRebuildTeeth*>(currentFrameData->get_rebuild_return_data())->get_PointImage_ptr();
	PointImage currentFrameCloud = currentFrameCloudRaw;
	deletePointsOfOutDepth(currentFrameCloud);
	PointImage temp_refer = dataForTrack._referFrame;

	if (dataForTrack._referFrame.get_vn() != currentFrameCloud.get_vn())
	{
		dataForTrack._referFrame = currentFrameCloud;
	}
	dataForTrack._referFrame.setZero();
	_lockForRayCast.lock();

#ifdef SLAM_RELOC_MULTI_CANDIDATE
	if (_relocMultiCandidateEnable && relocFeatureCandidates.size() > 1)
	{
		PointImage selectedCandidateRefer;
		RigidMatrix selectedCandidatePose = featureAlignResult;
		RetVal selectedCandidateRaycastRet = RetVal_RUNNING_ERROR;
		int raycastSelectedCandidate = -1;
		int raycastSelectedReferValid = -1;
		if (select_reloc_candidate_by_raycast(relocFeatureCandidates, currentFrameCloud, selectedCandidatePose, selectedCandidateRefer,
			selectedCandidateRaycastRet, raycastSelectedCandidate, raycastSelectedReferValid, relocAttemptId, relocFrameId))
		{
			featureAlignResult = selectedCandidatePose;
			relocSelectedCandidate = raycastSelectedCandidate;
			const auto& selectedCandidateT = featureAlignResult.get_translation();
			relocSelectedDelta = static_cast<float>((selectedCandidateT - globalBeforeT).norm());
			LogInfo("RELOC_MULTI_CANDIDATE_SELECTED attemptId={} frameId={} selectedCandidate={} selectedReferValid={} selectedDelta={:.3f} raycastRet={}",
				relocAttemptId, relocFrameId, relocSelectedCandidate, raycastSelectedReferValid, relocSelectedDelta, static_cast<int>(selectedCandidateRaycastRet));
		}
	}
#endif

	RigidMatrix selectedFeatureAlignResult = featureAlignResult;
	RetVal relocRaycastResult = RetVal_OK;
	int relocSelectedTrial = 0;
	int relocSelectedTrialReferValid = -1;
	std::vector<RelocTrialSpec> relocTrialSpecs{ {"original", 0.0, Eigen::Vector3d(0.0, 0.0, 0.0)} };
	if (_relocExternalTrialMode == 1)
	{
		relocTrialSpecs = {
			{"original", 0.0, Eigen::Vector3d(0.0, 0.0, 0.0)},
			{"yaw", -4.0, Eigen::Vector3d(0.0, 0.0, 0.0)},
			{"yaw", 4.0, Eigen::Vector3d(0.0, 0.0, 0.0)},
			{"yaw", -8.0, Eigen::Vector3d(0.0, 0.0, 0.0)},
			{"yaw", 8.0, Eigen::Vector3d(0.0, 0.0, 0.0)},
			{"translate", 0.0, Eigen::Vector3d(-2.0, 0.0, 0.0)},
			{"translate", 0.0, Eigen::Vector3d(2.0, 0.0, 0.0)},
			{"translate", 0.0, Eigen::Vector3d(0.0, -2.0, 0.0)},
			{"translate", 0.0, Eigen::Vector3d(0.0, 2.0, 0.0)} };
	}
	else if (_relocExternalTrialMode == 2)
	{
		relocTrialSpecs = {
			{"original", 0.0, Eigen::Vector3d(0.0, 0.0, 0.0)},
			{"yaw", -4.0, Eigen::Vector3d(0.0, 0.0, 0.0)},
			{"yaw", 4.0, Eigen::Vector3d(0.0, 0.0, 0.0)},
			{"yaw", -8.0, Eigen::Vector3d(0.0, 0.0, 0.0)},
			{"yaw", 8.0, Eigen::Vector3d(0.0, 0.0, 0.0)} };
	}

	PointImage bestTrialRefer;
	if (bestTrialRefer.get_vn() != currentFrameCloud.get_vn())
	{
		bestTrialRefer = currentFrameCloud;
	}
	bestTrialRefer.setZero();
	int bestTrialScore = -1;
	RetVal bestTrialRet = RetVal_OK;

#ifdef SLAM_RELOC_MULTI_CANDIDATE
	if (_relocRaycastParallelEnable && relocTrialSpecs.size() > 1)
	{
		// Parallel trial raycast: each trial is independent with its own output PointImage.
		// raycast() internally uses tbb::parallel_for (pixel-level), so outer parallelism
		// leverages TBB work-stealing to share the thread pool efficiently.
		// Thread safety: raycast only reads _volumeFront (const octree) and writes to its own resultFrame.
		struct TrialResult {
			int score = -1;
			RetVal ret = RetVal_OK;
			int index = -1;
			RigidMatrix pose;
			PointImage refer;
		};
		std::vector<TrialResult> trialResults(relocTrialSpecs.size());
		for (size_t i = 0; i < relocTrialSpecs.size(); ++i)
		{
			trialResults[i].refer = currentFrameCloud;
			trialResults[i].refer.setZero();
			trialResults[i].index = static_cast<int>(i);
			trialResults[i].pose = make_reloc_trial_pose(featureAlignResult, relocTrialSpecs[i]);
		}
		tbb::parallel_for(tbb::blocked_range<size_t>(0, relocTrialSpecs.size()),
			[&](const tbb::blocked_range<size_t>& r)
			{
				for (size_t idx = r.begin(); idx < r.end(); ++idx)
				{
					trialResults[idx].ret = raycast(currentFrameCloud, trialResults[idx].pose, trialResults[idx].refer, /*ifGuide=*/false);
					trialResults[idx].score = trialResults[idx].ret == RetVal_OK ? trialResults[idx].refer.count_vaildNum() : -1;
				}
			}, tbb::auto_partitioner());
		// Select best trial from results
		for (size_t idx = 0; idx < relocTrialSpecs.size(); ++idx)
		{
			const auto& tr = trialResults[idx];
			const bool trialPass = tr.ret == RetVal_OK && tr.score >= _icpLimitNum;
			const RelocTrialSpec& trialSpec = relocTrialSpecs[idx];
			LogInfo("RELOC_TRIAL attemptId={} frameId={} trialIndex={} source={} yawDeg={:.3f} transDelta=({:.3f},{:.3f},{:.3f}) raycastRet={} referValid={} currValid={} pass={} externalMode={} parallel=true",
				relocAttemptId, relocFrameId, (int)idx, trialSpec.source, trialSpec.yawDeg,
				trialSpec.transDelta[0], trialSpec.transDelta[1], trialSpec.transDelta[2], (int)tr.ret,
				tr.score, currentFrameCloud.count_vaildNum(), trialPass, _relocExternalTrialMode);
			if (tr.ret == RetVal_OK && tr.score > bestTrialScore)
			{
				bestTrialScore = tr.score;
				bestTrialRet = tr.ret;
				relocSelectedTrial = (int)idx;
				relocSelectedTrialReferValid = tr.score;
				selectedFeatureAlignResult = tr.pose;
				bestTrialRefer = tr.refer;
			}
		}
	}
	else
#endif
	{
		for (size_t trialIndex = 0; trialIndex < relocTrialSpecs.size(); ++trialIndex)
		{
			const RelocTrialSpec& trialSpec = relocTrialSpecs[trialIndex];
			RigidMatrix trialPose = make_reloc_trial_pose(featureAlignResult, trialSpec);
			PointImage trialRefer = currentFrameCloud;
			trialRefer.setZero();
			RetVal trialRet = raycast(currentFrameCloud, trialPose, trialRefer, /*true*/false);
			const int trialReferValid = trialRefer.count_vaildNum();
			const bool trialPass = trialRet == RetVal_OK && trialReferValid >= _icpLimitNum;
			LogInfo("RELOC_TRIAL attemptId={} frameId={} trialIndex={} source={} yawDeg={:.3f} transDelta=({:.3f},{:.3f},{:.3f}) raycastRet={} referValid={} currValid={} pass={} externalMode={}",
				relocAttemptId, relocFrameId, (int)trialIndex, trialSpec.source, trialSpec.yawDeg,
				trialSpec.transDelta[0], trialSpec.transDelta[1], trialSpec.transDelta[2], (int)trialRet,
				trialReferValid, currentFrameCloud.count_vaildNum(), trialPass, _relocExternalTrialMode);
			if (trialRet == RetVal_OK && trialReferValid > bestTrialScore)
			{
				bestTrialScore = trialReferValid;
				bestTrialRet = trialRet;
				relocSelectedTrial = (int)trialIndex;
				relocSelectedTrialReferValid = trialReferValid;
				selectedFeatureAlignResult = trialPose;
				bestTrialRefer = trialRefer;
			}
		}
	}
	if (bestTrialScore >= 0)
	{
		dataForTrack._referFrame = bestTrialRefer;
		relocRaycastResult = bestTrialRet;
		featureAlignResult = selectedFeatureAlignResult;
	}
	else
	{
		relocRaycastResult = RetVal_RUNNING_ERROR;
	}
	LogInfo("RELOC_TRIAL_BEST attemptId={} frameId={} externalMode={} trialCount={} selectedTrial={} selectedReferValid={} selectedRaycastRet={} originalCandidateCount={} selectedCandidate={} selectedDelta={:.3f}",
		relocAttemptId, relocFrameId, _relocExternalTrialMode, (int)relocTrialSpecs.size(), relocSelectedTrial,
		relocSelectedTrialReferValid, (int)relocRaycastResult, relocCandidateCount, relocSelectedCandidate, relocSelectedDelta);
	LogInfo("RELOC_RAYCAST_RESULT attemptId={} frameId={} raycastRet={} referValidNew={} referValidOld={} currValid={} candidateCount={} selectedCandidate={} selectedDelta={:.3f}",
		relocAttemptId, relocFrameId, (int)relocRaycastResult, dataForTrack._referFrame.count_vaildNum(), temp_refer.count_vaildNum(),
		currentFrameCloud.count_vaildNum(), relocCandidateCount, relocSelectedCandidate, relocSelectedDelta);
	relocTimingRaycastDone = RelocClock::now();
	if (relocRaycastResult != RetVal_OK)
	{
		_icpBenchmarkStats.relocFailure++;
		logRelocTiming(relocAttemptId, relocFrameId, "failure", "raycast", relocCandidateCount, relocSelectedCandidate, relocSelectedDelta);
		LogInfo("RELOC_METRIC frameId={} triggered=true success=false reason=raycast candidateCount={} selectedCandidate={} selectedDelta={:.3f}",
			fusionData->get_frameId(), relocCandidateCount, relocSelectedCandidate, relocSelectedDelta);
		LogWarn("TeethSLAM: ReLOC failed at raycast. frameId={}, raycastRet={}, featureAlignT=({:.3f},{:.3f},{:.3f}), currValid={}, oldReferValid={}, picId={}",
			fusionData->get_frameId(), (int)relocRaycastResult,
			featureAlignResult.get_translation()[0], featureAlignResult.get_translation()[1], featureAlignResult.get_translation()[2],
			currentFrameCloud.count_vaildNum(), temp_refer.count_vaildNum(), dataForTrack._picId);
		printf("is_feature_aline_right false becasue raycast(currentframe, rtBeFrame, mapShield, true) != RetVal_OK\n");
		_lockForRayCast.unlock();
		return false;
	}

	if (dataForTrack._referFrame.count_vaildNum() < _icpLimitNum)
	{
		_icpBenchmarkStats.relocFailure++;
		relocTimingPrecheckDone = RelocClock::now();
		logRelocTiming(relocAttemptId, relocFrameId, "failure", "refer_too_small", relocCandidateCount, relocSelectedCandidate, relocSelectedDelta);
		LogInfo("RELOC_PRECHECK attemptId={} frameId={} mode={} action=skip reason=refer_too_small candidateCount={} selectedCandidate={} selectedDelta={:.3f} selectedDeltaMax={:.3f} referValid={} currValid={} referValidRequired={} passDeltaGate={} passReferGate=false",
			relocAttemptId, fusionData->get_frameId(), _relocPrecheckMode, relocCandidateCount, relocSelectedCandidate, relocSelectedDelta,
			_relocSelectedDeltaMax, dataForTrack._referFrame.count_vaildNum(), currentFrameCloud.count_vaildNum(), _icpLimitNum, true);
		LogInfo("RELOC_FINE_INPUT attemptId={} frameId={} skipped=true reason=refer_too_small candidateCount={} selectedCandidate={} selectedDelta={:.3f} referValid={} currValid={} icpLimitNum={}",
			relocAttemptId, fusionData->get_frameId(), relocCandidateCount, relocSelectedCandidate, relocSelectedDelta,
			dataForTrack._referFrame.count_vaildNum(), currentFrameCloud.count_vaildNum(), _icpLimitNum);
		LogInfo("RELOC_METRIC frameId={} triggered=true success=false reason=refer_too_small candidateCount={} selectedCandidate={} selectedDelta={:.3f}",
			fusionData->get_frameId(), relocCandidateCount, relocSelectedCandidate, relocSelectedDelta);
		LogWarn("TeethSLAM: ReLOC failed because refer frame too small. frameId={}, referValid={}, icpLimitNum={}, featureAlignT=({:.3f},{:.3f},{:.3f}), currValid={}, tempReferValid={}",
			fusionData->get_frameId(), dataForTrack._referFrame.count_vaildNum(), _icpLimitNum,
			featureAlignResult.get_translation()[0], featureAlignResult.get_translation()[1], featureAlignResult.get_translation()[2],
			currentFrameCloud.count_vaildNum(), temp_refer.count_vaildNum());
		dataForTrack._referFrame = temp_refer;
		printf("refer frame too small, ReLOC has incorrect result!!!\n");
		_lockForRayCast.unlock();
		return false;
	}

	_lockForRayCast.unlock();
	dataForTrack._referFrame.to_ori_coor();
	const int relocReferValid = dataForTrack._referFrame.count_vaildNum();
	const int relocCurrValid = currentFrameCloud.count_vaildNum();
	const int relocReferValidRequired = _icpLimitNum + _relocReferValidExtraMin;
	const bool passRelocDeltaGate = (_relocSelectedDeltaMax <= 0.0f || relocSelectedDelta < 0.0f || relocSelectedDelta <= _relocSelectedDeltaMax);
	const bool passRelocReferGate = relocReferValid >= relocReferValidRequired;
	const bool relocGateEnabled = _relocPrecheckMode >= 2;
	const bool passRelocPrecheck = passRelocDeltaGate && passRelocReferGate;
	const char* relocPrecheckAction = (!relocGateEnabled || passRelocPrecheck) ? "continue" : "skip";
	const char* relocPrecheckReason = passRelocPrecheck ? "pass" : (!passRelocDeltaGate ? "selected_delta" : "refer_weak");
	LogInfo("RELOC_PRECHECK attemptId={} frameId={} mode={} action={} reason={} candidateCount={} selectedCandidate={} selectedDelta={:.3f} selectedDeltaMax={:.3f} referValid={} currValid={} referValidRequired={} passDeltaGate={} passReferGate={}",
		relocAttemptId, fusionData->get_frameId(), _relocPrecheckMode, relocPrecheckAction, relocPrecheckReason,
		relocCandidateCount, relocSelectedCandidate, relocSelectedDelta, _relocSelectedDeltaMax,
		relocReferValid, relocCurrValid, relocReferValidRequired, passRelocDeltaGate, passRelocReferGate);
	relocTimingPrecheckDone = RelocClock::now();
	if (relocGateEnabled && !passRelocPrecheck)
	{
		_icpBenchmarkStats.relocFailure++;
		logRelocTiming(relocAttemptId, relocFrameId, "failure", relocPrecheckReason, relocCandidateCount, relocSelectedCandidate, relocSelectedDelta);
		LogInfo("RELOC_METRIC frameId={} triggered=true success=false reason=precheck_{} candidateCount={} selectedCandidate={} selectedDelta={:.3f}",
			fusionData->get_frameId(), relocPrecheckReason, relocCandidateCount, relocSelectedCandidate, relocSelectedDelta);
		LogInfo("RELOC_FINE_INPUT attemptId={} frameId={} skipped=true reason=precheck_{} candidateCount={} selectedCandidate={} selectedDelta={:.3f} referValid={} currValid={} icpLimitNum={}",
			relocAttemptId, fusionData->get_frameId(), relocPrecheckReason, relocCandidateCount, relocSelectedCandidate, relocSelectedDelta,
			relocReferValid, relocCurrValid, _icpLimitNum);
		dataForTrack._referFrame = temp_refer;
		return false;
	}

	//---------------------------------------------------------------//
	//以featureAlignSet为初始位置再进行依次粗配和精配
	int deletedFrameNum;
	double roughCostMs = 0.0;
	double roughResidual = 0.0;
	{
		//"Rough track"
		auto roughStart = std::chrono::steady_clock::now();
		_particleTrackRough->/*partical_track*/partical_track_teeth(dataForTrack._referFrame, currentFrameCloud, _icpIniPosition, fusionData->get_frameId());
		roughCostMs = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - roughStart).count();
		relocTimingRoughDone = RelocClock::now();
		roughResidual = _particleTrackRough->get_the_min_residual();

		//LogInfo("Frame ID:{} check ReLOC\nPF:\n{} ", fusionData->get_frameId(), eigen_to_string(_icpIniPosition.matrixf()));

		_currentTrackFrameid = fusionData->get_frameId();

		deletedFrameNum = currentFrameCloud.count_vaildNum();
		_groudIcpResult = _icpIniPosition;
	}
		LogInfo("RELOC_FINE_INPUT attemptId={} frameId={} skipped=false candidateCount={} selectedCandidate={} selectedDelta={:.3f} roughResidual={:.6f} referValid={} currValid={} deletedFrameNum={} icpLimitNum={} precheckMode={} selectedDeltaMax={:.3f} referValidExtraMin={} triggerFailOffset={}",
			relocAttemptId, fusionData->get_frameId(), relocCandidateCount, relocSelectedCandidate, relocSelectedDelta, roughResidual,
			dataForTrack._referFrame.count_vaildNum(), currentFrameCloud.count_vaildNum(), deletedFrameNum, _icpLimitNum,
			_relocPrecheckMode, _relocSelectedDeltaMax, _relocReferValidExtraMin, _relocTriggerFailOffset);

	//"Fine track"
	float residual;
	bool isTrackWithPreFrame(false);
	bool icpFineResult(false);
	const PointImage& thisFrame = currentFrameCloud;
	icpFineResult = fine_regist(dataForTrack._referFrame, thisFrame, deletedFrameNum, residual, fusionData->get_frameId(), isTrackWithPreFrame,
		"reloc_particle", true, roughCostMs, roughResidual);
	relocTimingFineDone = RelocClock::now();
	const Eigen::Vector3f relocFineCorrPar = _pIcpFine->get_corr_par();
	const bool relocFineStable = _pIcpFine->get_isStable_icp();
	const char* relocFineReason = icpFineResult ? "refined" : "fine_regist";
	const double relocFineOverlapFix = safe_ratio(static_cast<double>(relocFineCorrPar[0]), std::max(1, dataForTrack._referFrame.count_vaildNum()));
	const double relocFineOverlapMove = safe_ratio(static_cast<double>(relocFineCorrPar[0]), std::max(1, thisFrame.count_vaildNum()));
	{
		LogInfo("RELOC_FINE_ICP_RESULT attemptId={} frameId={} success={} isStable={} fineResidual={:.6f} corrCount={:.0f} overlapFix={:.6f} overlapMove={:.6f} referValid={} currValid={} candidateCount={} selectedCandidate={} selectedDelta={:.3f}",
			relocAttemptId, fusionData->get_frameId(), icpFineResult, relocFineStable, residual,
			relocFineCorrPar[0], relocFineOverlapFix, relocFineOverlapMove, dataForTrack._referFrame.count_vaildNum(), thisFrame.count_vaildNum(),
			relocCandidateCount, relocSelectedCandidate, relocSelectedDelta);
	}
	//---------------------------------------------------------------//
	//---------------------------------------------------------------//
	//---------------------------------------------------------------//
	// v11: Diagnostic Mode - Unlock Anchor (150mm), Hard Lock Residue (20um)
	// 目的是看在 Test 5 下，ReLOC 究竟把位姿定位到了哪里。
	if (icpFineResult)
	{
		float residualLimit = 0.020f; // v11 Diagnostic: Back to strict 20um to prevent tumors
		if (residual > residualLimit)
		{
			LogWarn("TeethSLAM: ReLOC refinement rejected by v11 Residual Gate. residual={:.6f}, limit={:.3f}", residual, residualLimit);
			icpFineResult = false;
			relocFineReason = "residual_gate";
		}

		// v11: Diagnostic Anchor - Allow huge jump to see where it lands
		if (icpFineResult && _isResumeMode)
		{
			RigidMatrix refinedGlobal = featureAlignResult * _rtTwoFrame;
			float distToAnchor = (refinedGlobal.get_translation() - _resumePose.get_translation()).norm();
			// diagnostic: 150mm limit
			float anchorLimit = 150.0f; 
			if (distToAnchor > anchorLimit)
			{
				LogWarn("TeethSLAM: ReLOC Anchor Guard REJECTED pose. frameId={}, distToAnchor={:.3f}, limit={:.3f}", 
					fusionData->get_frameId(), distToAnchor, anchorLimit);
				icpFineResult = false;
				relocFineReason = "anchor_guard";
			}
		}
	}
	LogInfo("RELOC_FINE_RESULT attemptId={} frameId={} success={} reason={} isStable={} fineResidual={:.6f} corrCount={:.0f} overlapFix={:.6f} overlapMove={:.6f} referValid={} currValid={} candidateCount={} selectedCandidate={} selectedDelta={:.3f}",
		relocAttemptId, fusionData->get_frameId(), icpFineResult, relocFineReason, relocFineStable, residual,
		relocFineCorrPar[0], relocFineOverlapFix, relocFineOverlapMove, dataForTrack._referFrame.count_vaildNum(), thisFrame.count_vaildNum(),
		relocCandidateCount, relocSelectedCandidate, relocSelectedDelta);

	if (icpFineResult)
	{
		_icpBenchmarkStats.relocSuccess++;
		logRelocTiming(relocAttemptId, relocFrameId, "success", "refined", relocCandidateCount, relocSelectedCandidate, relocSelectedDelta);
		LogInfo("RELOC_METRIC frameId={} triggered=true success=true reason=refined candidateCount={} selectedCandidate={} selectedDelta={:.3f} roughResidual={:.6f} fineResidual={:.6f}",
			fusionData->get_frameId(), relocCandidateCount, relocSelectedCandidate, relocSelectedDelta, roughResidual, residual);
		// v7 correct: Use the refined pose (ReLOC + ICP)
		RigidMatrix refinedGlobalPos = featureAlignResult * _rtTwoFrame;
		dataForTrack._globalPos = refinedGlobalPos;
		_volumeFront->_rtRecord.push_back(refinedGlobalPos);
		regularizationRT(_volumeFront->_rtRecord.back());
		log_legacy_frame_pose(fusionData->get_frameId(), "reloc",
			_volumeFront->_rtRecord.back(),
			static_cast<int>(_volumeFront->_rtRecord.size()) - 1);
		dataForTrack._picId = _volumeFront->_rtRecord.size() - 1;
		_rtToGlobalOfFramePre = _volumeFront->_rtRecord.back();
		
		// ReLOC成功时，也需要将RT赋值给returnDataFusion
		ReturnDataFusionTeeth* retFusionData = dynamic_cast<ReturnDataFusionTeeth*>(currentFrameData->get_fusion_return_data());
		if (retFusionData) {
			retFusionData->_currentFramRT = _volumeFront->_rtRecord.back();
		}
		
		_projectGuid = currentFrameCloud;
		printf("ICP check pass, update the refer frame!!!\n");
	}
	else
	{
		_icpBenchmarkStats.relocFailure++;
		logRelocTiming(relocAttemptId, relocFrameId, "failure", relocFineReason, relocCandidateCount, relocSelectedCandidate, relocSelectedDelta);
		LogInfo("RELOC_METRIC frameId={} triggered=true success=false reason=fine_regist candidateCount={} selectedCandidate={} selectedDelta={:.3f} roughResidual={:.6f} fineResidual={:.6f}",
			fusionData->get_frameId(), relocCandidateCount, relocSelectedCandidate, relocSelectedDelta, roughResidual, residual);
		LogWarn("TeethSLAM: ReLOC failed at fine_regist. frameId={}, residual={:.6f}, referValid={}, currValid={}, featureAlignT=({:.3f},{:.3f},{:.3f}), globalBeforeT=({:.3f},{:.3f},{:.3f})",
			fusionData->get_frameId(), residual,
			dataForTrack._referFrame.count_vaildNum(), thisFrame.count_vaildNum(),
			featureAlignResult.get_translation()[0], featureAlignResult.get_translation()[1], featureAlignResult.get_translation()[2],
			dataForTrack._globalPos.get_translation()[0], dataForTrack._globalPos.get_translation()[1], dataForTrack._globalPos.get_translation()[2]);
		dataForTrack._referFrame = temp_refer;
		printf("ICP check wrong, ReLOC has incorrect result!!!\n");
		return false;
	}

	//下面两种做法试一下哪种做法合适
	//<将特征拼接成功的的当前帧当作下一帧的前一帧，用于在下一帧和referFrame ICP失败后和当前特征拼接的帧（下一帧的前一帧）做ICP
	/*_framePre = currentFrameCloud;
	_rtToGlobalOfFramePre = featureAlignResult;*/

	//<特征拼接条件放宽松，则特征拼接成功的当前帧是不可信的，所以不能当作前一帧用于去拼接
	_framePre.clear();
	_rtToGlobalOfFramePre.set_identity();

	//LogInfo("Feature align  end");
	return true;
}

bool TeethSLAM::feature_align_and_check(const ptrScanData thisFrameData, const Cloud* cloud, RigidMatrix& featureAlignResult,
	int* candidateCount, int* selectedCandidateIndex, float* selectedCandidateDelta)
{
	static int count(0);

	//这里设置成一个位姿数组，为了后续对前面全局点云重定位找到多个候选位姿用，目前和前一个referframe拼的情况，数组里就一个结果
	std::vector<RigidMatrix> featureAlignSet;
	bool isReLOC = false;
#ifdef SLAM_RELOC_MULTI_CANDIDATE
	if (_relocMultiCandidateEnable)
	{
		isReLOC = feature_align_multi_candidate(thisFrameData, cloud, featureAlignSet);
	}
	else
#endif
	{
		isReLOC = feature_align(thisFrameData, cloud, featureAlignSet);
	}
	if (candidateCount) {
		*candidateCount = static_cast<int>(featureAlignSet.size());
	}
	if (isReLOC)
	{
		const auto& globalT = _dataForTrack._globalPos.get_translation();
		LogInfo("TeethSLAM: feature_align_and_check candidate count={}, globalBeforeT=({:.3f},{:.3f},{:.3f})",
			(int)featureAlignSet.size(), globalT[0], globalT[1], globalT[2]);
		int bestCandidateIndex = 0;
		float bestDelta = FLT_MAX;
		for (size_t i = 0; i < featureAlignSet.size() && i < 5; ++i)
		{
			const auto& candT = featureAlignSet[i].get_translation();
			const float delta = (candT - globalT).norm();
			LogInfo("TeethSLAM: feature_align candidate[{}] T=({:.3f},{:.3f},{:.3f}) deltaToGlobal={:.3f}",
				(int)i, candT[0], candT[1], candT[2], delta);
			if (delta < bestDelta)
			{
				bestDelta = delta;
				bestCandidateIndex = (int)i;
			}
		}
		for (size_t i = 5; i < featureAlignSet.size(); ++i)
		{
			const auto& candT = featureAlignSet[i].get_translation();
			const float delta = (candT - globalT).norm();
			if (delta < bestDelta)
			{
				bestDelta = delta;
				bestCandidateIndex = (int)i;
			}
		}
		featureAlignResult = featureAlignSet[bestCandidateIndex];
		const auto& faT = featureAlignResult.get_translation();
		const float delta = (faT - globalT).norm();
		const int candidateLogCount = std::min<int>(static_cast<int>(featureAlignSet.size()), 5);
		for (int i = 0; i < candidateLogCount; ++i)
		{
			const auto& candT = featureAlignSet[i].get_translation();
			const float candidateDelta = (candT - globalT).norm();
			LogInfo("RELOC_CANDIDATE_DETAIL frameId={} candidateIndex={} selected={} deltaToGlobal={:.3f} T=({:.3f},{:.3f},{:.3f})",
				dynamic_cast<FusionDataTeeth*>(thisFrameData->get_fusion_data())->get_frameId(),
				i, i == bestCandidateIndex, candidateDelta, candT[0], candT[1], candT[2]);
		}
		if (selectedCandidateIndex) {
			*selectedCandidateIndex = bestCandidateIndex;
		}
		if (selectedCandidateDelta) {
			*selectedCandidateDelta = delta;
		}
		LogInfo("RELOC_CANDIDATE frameId={} candidateCount={} selectedCandidate={} selectedDelta={:.3f}",
			dynamic_cast<FusionDataTeeth*>(thisFrameData->get_fusion_data())->get_frameId(),
			static_cast<int>(featureAlignSet.size()), bestCandidateIndex, delta);
		LogInfo("TeethSLAM: feature_align_and_check success. frameId={}, selectedCandidate={}, featureAlignT=({:.3f},{:.3f},{:.3f}), globalBeforeT=({:.3f},{:.3f},{:.3f}), delta={:.3f}",
			dynamic_cast<FusionDataTeeth*>(thisFrameData->get_fusion_data())->get_frameId(),
			bestCandidateIndex,
			faT[0], faT[1], faT[2],
			globalT[0], globalT[1], globalT[2], delta);
	}
	else {
		if (selectedCandidateIndex) {
			*selectedCandidateIndex = -1;
		}
		if (selectedCandidateDelta) {
			*selectedCandidateDelta = -1.0f;
		}
	}

	//"is_feature_aline_right_thread failed !!!!";

	return isReLOC;
}

bool TeethSLAM::select_reloc_candidate_by_raycast(const std::vector<RigidMatrix>& candidates, const PointImage& currentFrameCloud,
	RigidMatrix& selectedFeatureAlignResult, PointImage& selectedReferFrame, RetVal& selectedRaycastResult,
	int& selectedCandidateIndex, int& selectedReferValid, int relocAttemptId, int relocFrameId)
{
	selectedCandidateIndex = -1;
	selectedReferValid = -1;
	selectedRaycastResult = RetVal_RUNNING_ERROR;
	if (candidates.empty())
	{
		return false;
	}

	PointImage bestRefer;
	if (bestRefer.get_vn() != currentFrameCloud.get_vn())
	{
		bestRefer = currentFrameCloud;
	}
	bestRefer.setZero();

	// Conservative sparse candidate scoring: fast pre-filter before full raycast
	if (_relocCandidateSparseScoreEnable && candidates.size() > 1)
	{
		const int stride = _relocCandidateSparseScoreStride;
		const int minValid = _relocCandidateSparseScoreMinValid;
		const bool fallbackFull = _relocCandidateSparseScoreFallbackFull;

		// Build sparse guide: retain only every stride-th pixel from currentFrameCloud
		PointImage sparseGuide;
		if (sparseGuide.get_vn() != currentFrameCloud.get_vn())
		{
			sparseGuide = currentFrameCloud;
		}
		sparseGuide.setZero();
		// Copy every stride-th valid point from currentFrameCloud to sparseGuide
		// We only copy coords; raycast will fill normals via ifGuide=false path
		int sparsePointCount = 0;
		const size_t totalPoints = currentFrameCloud.get_vn();
		for (size_t pid = 0; pid < totalPoints; pid += static_cast<size_t>(stride))
		{
			const Eigen::Vector3f& coord = currentFrameCloud.get_vCoord(pid);
			if (fabs(coord(2)) < 1e-6)
				continue;
			sparseGuide.set_vCoord(sparsePointCount, coord);
			// Also copy normal if available
			const Eigen::Vector3f& nrv = currentFrameCloud.get_vNrv(pid);
			sparseGuide.set_vNrv(sparsePointCount, nrv);
			++sparsePointCount;
		}
		// Truncate sparseGuide to actual used size
		sparseGuide.resize_vn(sparsePointCount);

		// Score each candidate with sparse raycast (ifGuide=false to get full result)
		int bestSparseValid = -1;
		int bestSparseCandidateIndex = -1;
		PointImage sparseBestRefer;
		if (sparseBestRefer.get_vn() != static_cast<int>(sparsePointCount))
		{
			sparseBestRefer = sparseGuide;
		}
		sparseBestRefer.setZero();

#ifdef SLAM_RELOC_MULTI_CANDIDATE
		if (_relocRaycastParallelEnable && candidates.size() > 1)
		{
			// Parallel sparse raycast: each candidate gets its own output PointImage
			struct SparseResult { int valid = -1; RetVal ret = RetVal_RUNNING_ERROR; int index = -1; PointImage refer; };
			std::vector<SparseResult> sparseResults(candidates.size());
			for (size_t i = 0; i < candidates.size(); ++i)
			{
				sparseResults[i].refer = sparseGuide;
				sparseResults[i].refer.setZero();
				sparseResults[i].index = static_cast<int>(i);
			}
			tbb::parallel_for(tbb::blocked_range<size_t>(0, candidates.size()),
				[&](const tbb::blocked_range<size_t>& r)
				{
					for (size_t idx = r.begin(); idx < r.end(); ++idx)
					{
						sparseResults[idx].ret = raycast(sparseGuide, candidates[idx], sparseResults[idx].refer, /*ifGuide=*/false);
						sparseResults[idx].valid = sparseResults[idx].ret == RetVal_OK ? sparseResults[idx].refer.count_vaildNum() : -1;
					}
				}, tbb::auto_partitioner());
			for (size_t idx = 0; idx < candidates.size(); ++idx)
			{
				const auto& sr = sparseResults[idx];
				LogInfo("RELOC_CANDIDATE_SPARSE_SCORE attemptId={} frameId={} candidateIndex={} sparseValid={} sparseRet={}",
					relocAttemptId, relocFrameId, static_cast<int>(idx), sr.valid, static_cast<int>(sr.ret));
				if (sr.valid > bestSparseValid)
				{
					bestSparseValid = sr.valid;
					bestSparseCandidateIndex = static_cast<int>(idx);
					sparseBestRefer = sr.refer;
				}
			}
		}
		else
#endif
		{
			for (size_t candidateIndex = 0; candidateIndex < candidates.size(); ++candidateIndex)
			{
				PointImage sparseResult = sparseGuide;
				sparseResult.setZero();
				RetVal sparseRet = raycast(sparseGuide, candidates[candidateIndex], sparseResult, /*ifGuide=*/false);
				const int sparseValid = sparseResult.count_vaildNum();
				LogInfo("RELOC_CANDIDATE_SPARSE_SCORE attemptId={} frameId={} candidateIndex={} sparseValid={} sparseRet={}",
					relocAttemptId, relocFrameId, static_cast<int>(candidateIndex), sparseValid, static_cast<int>(sparseRet));
				if (sparseValid > bestSparseValid)
				{
					bestSparseValid = sparseValid;
					bestSparseCandidateIndex = static_cast<int>(candidateIndex);
					sparseBestRefer = sparseResult;
				}
			}
		}

		// Decide: run full raycast on winner or fallback to full per-candidate loop
		if (bestSparseValid < minValid && fallbackFull)
		{
			LogInfo("RELOC_CANDIDATE_SPARSE_FALLBACK attemptId={} frameId={} bestSparseValid={} minValid={} -> full per-candidate raycast",
				relocAttemptId, relocFrameId, bestSparseValid, minValid);
			// Fall back to existing full per-candidate loop (original behavior)
			// Parallel full raycast for all candidates
#ifdef SLAM_RELOC_MULTI_CANDIDATE
			if (_relocRaycastParallelEnable && candidates.size() > 1)
			{
				struct CandResult { int valid = -1; RetVal ret = RetVal_RUNNING_ERROR; int index = -1; PointImage refer; };
				std::vector<CandResult> candResults(candidates.size());
				for (size_t i = 0; i < candidates.size(); ++i)
				{
					candResults[i].refer = currentFrameCloud;
					candResults[i].refer.setZero();
					candResults[i].index = static_cast<int>(i);
				}
				tbb::parallel_for(tbb::blocked_range<size_t>(0, candidates.size()),
					[&](const tbb::blocked_range<size_t>& r)
					{
						for (size_t idx = r.begin(); idx < r.end(); ++idx)
						{
							candResults[idx].ret = raycast(currentFrameCloud, candidates[idx], candResults[idx].refer, /*ifGuide=*/false);
							candResults[idx].valid = candResults[idx].ret == RetVal_OK ? candResults[idx].refer.count_vaildNum() : -1;
						}
					}, tbb::auto_partitioner());
				for (size_t idx = 0; idx < candidates.size(); ++idx)
				{
					const auto& cr = candResults[idx];
					LogInfo("RELOC_CANDIDATE_RAYCAST attemptId={} frameId={} candidateIndex={} raycastRet={} referValid={} currValid={} pass={}",
						relocAttemptId, relocFrameId, static_cast<int>(idx), static_cast<int>(cr.ret),
						cr.valid, currentFrameCloud.count_vaildNum(), (cr.ret == RetVal_OK && cr.valid >= _icpLimitNum));
					if (cr.ret == RetVal_OK && cr.valid > selectedReferValid)
					{
						selectedCandidateIndex = static_cast<int>(idx);
						selectedReferValid = cr.valid;
						selectedRaycastResult = cr.ret;
						selectedFeatureAlignResult = candidates[idx];
						bestRefer = cr.refer;
					}
				}
			}
			else
#endif
			{
				for (size_t candidateIndex = 0; candidateIndex < candidates.size(); ++candidateIndex)
				{
					PointImage candidateRefer = currentFrameCloud;
					candidateRefer.setZero();
					RetVal candidateRet = raycast(currentFrameCloud, candidates[candidateIndex], candidateRefer, /*true*/false);
					const int candidateReferValid = candidateRefer.count_vaildNum();
					const bool candidatePass = candidateRet == RetVal_OK && candidateReferValid >= _icpLimitNum;
					LogInfo("RELOC_CANDIDATE_RAYCAST attemptId={} frameId={} candidateIndex={} raycastRet={} referValid={} currValid={} pass={}",
						relocAttemptId, relocFrameId, static_cast<int>(candidateIndex), static_cast<int>(candidateRet),
						candidateReferValid, currentFrameCloud.count_vaildNum(), candidatePass);
					if (candidateRet == RetVal_OK && candidateReferValid > selectedReferValid)
					{
						selectedCandidateIndex = static_cast<int>(candidateIndex);
						selectedReferValid = candidateReferValid;
						selectedRaycastResult = candidateRet;
						selectedFeatureAlignResult = candidates[candidateIndex];
						bestRefer = candidateRefer;
					}
				}
			}
		}
		else
		{
			// Run full raycast only for the sparse winner
			LogInfo("RELOC_CANDIDATE_SPARSE_WINNER attemptId={} frameId={} winnerCandidate={} sparseValid={} -> full raycast",
				relocAttemptId, relocFrameId, bestSparseCandidateIndex, bestSparseValid);
			PointImage fullResult = currentFrameCloud;
			fullResult.setZero();
			RetVal fullRet = raycast(currentFrameCloud, candidates[bestSparseCandidateIndex], fullResult, /*ifGuide=*/false);
			const int fullValid = fullResult.count_vaildNum();
			selectedCandidateIndex = bestSparseCandidateIndex;
			selectedReferValid = fullValid;
			selectedRaycastResult = fullRet;
			selectedFeatureAlignResult = candidates[bestSparseCandidateIndex];
			bestRefer = fullResult;
			// Run full raycast on remaining candidates to update selectedReferValid if better
#ifdef SLAM_RELOC_MULTI_CANDIDATE
			if (_relocRaycastParallelEnable && candidates.size() > 2)
			{
				struct RemResult { int valid = -1; RetVal ret = RetVal_RUNNING_ERROR; int index = -1; PointImage refer; };
				std::vector<RemResult> remResults(candidates.size());
				for (size_t i = 0; i < candidates.size(); ++i)
				{
					remResults[i].refer = currentFrameCloud;
					remResults[i].refer.setZero();
					remResults[i].index = static_cast<int>(i);
				}
				tbb::parallel_for(tbb::blocked_range<size_t>(0, candidates.size()),
					[&](const tbb::blocked_range<size_t>& r)
					{
						for (size_t idx = r.begin(); idx < r.end(); ++idx)
						{
							if (static_cast<int>(idx) == bestSparseCandidateIndex) continue;
							remResults[idx].ret = raycast(currentFrameCloud, candidates[idx], remResults[idx].refer, /*ifGuide=*/false);
							remResults[idx].valid = remResults[idx].ret == RetVal_OK ? remResults[idx].refer.count_vaildNum() : -1;
						}
					}, tbb::auto_partitioner());
				for (size_t idx = 0; idx < candidates.size(); ++idx)
				{
					if (static_cast<int>(idx) == bestSparseCandidateIndex) continue;
					const auto& rr = remResults[idx];
					LogInfo("RELOC_CANDIDATE_RAYCAST attemptId={} frameId={} candidateIndex={} raycastRet={} referValid={} currValid={} pass={}",
						relocAttemptId, relocFrameId, static_cast<int>(idx), static_cast<int>(rr.ret),
						rr.valid, currentFrameCloud.count_vaildNum(),
						(rr.ret == RetVal_OK && rr.valid >= _icpLimitNum));
					if (rr.ret == RetVal_OK && rr.valid > selectedReferValid)
					{
						selectedCandidateIndex = static_cast<int>(idx);
						selectedReferValid = rr.valid;
						selectedRaycastResult = rr.ret;
						selectedFeatureAlignResult = candidates[idx];
						bestRefer = rr.refer;
					}
				}
			}
			else
#endif
			{
				for (size_t candidateIndex = 0; candidateIndex < candidates.size(); ++candidateIndex)
				{
					if (static_cast<int>(candidateIndex) == bestSparseCandidateIndex)
						continue;
					PointImage candidateRefer = currentFrameCloud;
					candidateRefer.setZero();
					RetVal candidateRet = raycast(currentFrameCloud, candidates[candidateIndex], candidateRefer, /*true*/false);
					const int candidateReferValid = candidateRefer.count_vaildNum();
					LogInfo("RELOC_CANDIDATE_RAYCAST attemptId={} frameId={} candidateIndex={} raycastRet={} referValid={} currValid={} pass={}",
						relocAttemptId, relocFrameId, static_cast<int>(candidateIndex), static_cast<int>(candidateRet),
						candidateReferValid, currentFrameCloud.count_vaildNum(),
						(candidateRet == RetVal_OK && candidateReferValid >= _icpLimitNum));
					if (candidateRet == RetVal_OK && candidateReferValid > selectedReferValid)
					{
						selectedCandidateIndex = static_cast<int>(candidateIndex);
						selectedReferValid = candidateReferValid;
						selectedRaycastResult = candidateRet;
						selectedFeatureAlignResult = candidates[candidateIndex];
						bestRefer = candidateRefer;
					}
				}
			}
		}
	}
	else
	{
		// Original behavior when sparse scoring is disabled
#ifdef SLAM_RELOC_MULTI_CANDIDATE
		if (_relocRaycastParallelEnable && candidates.size() > 1)
		{
			struct CandResult { int valid = -1; RetVal ret = RetVal_RUNNING_ERROR; int index = -1; PointImage refer; };
			std::vector<CandResult> candResults(candidates.size());
			for (size_t i = 0; i < candidates.size(); ++i)
			{
				candResults[i].refer = currentFrameCloud;
				candResults[i].refer.setZero();
				candResults[i].index = static_cast<int>(i);
			}
			tbb::parallel_for(tbb::blocked_range<size_t>(0, candidates.size()),
				[&](const tbb::blocked_range<size_t>& r)
				{
					for (size_t idx = r.begin(); idx < r.end(); ++idx)
					{
						candResults[idx].ret = raycast(currentFrameCloud, candidates[idx], candResults[idx].refer, /*ifGuide=*/false);
						candResults[idx].valid = candResults[idx].ret == RetVal_OK ? candResults[idx].refer.count_vaildNum() : -1;
					}
				}, tbb::auto_partitioner());
			for (size_t idx = 0; idx < candidates.size(); ++idx)
			{
				const auto& cr = candResults[idx];
				const bool candidatePass = cr.ret == RetVal_OK && cr.valid >= _icpLimitNum;
				LogInfo("RELOC_CANDIDATE_RAYCAST attemptId={} frameId={} candidateIndex={} raycastRet={} referValid={} currValid={} pass={}",
					relocAttemptId, relocFrameId, static_cast<int>(idx), static_cast<int>(cr.ret),
					cr.valid, currentFrameCloud.count_vaildNum(), candidatePass);
				if (cr.ret == RetVal_OK && cr.valid > selectedReferValid)
				{
					selectedCandidateIndex = static_cast<int>(idx);
					selectedReferValid = cr.valid;
					selectedRaycastResult = cr.ret;
					selectedFeatureAlignResult = candidates[idx];
					bestRefer = cr.refer;
				}
			}
		}
		else
#endif
		{
			for (size_t candidateIndex = 0; candidateIndex < candidates.size(); ++candidateIndex)
			{
				PointImage candidateRefer = currentFrameCloud;
				candidateRefer.setZero();
				RetVal candidateRet = raycast(currentFrameCloud, candidates[candidateIndex], candidateRefer, /*true*/false);
				const int candidateReferValid = candidateRefer.count_vaildNum();
				const bool candidatePass = candidateRet == RetVal_OK && candidateReferValid >= _icpLimitNum;
				LogInfo("RELOC_CANDIDATE_RAYCAST attemptId={} frameId={} candidateIndex={} raycastRet={} referValid={} currValid={} pass={}",
					relocAttemptId, relocFrameId, static_cast<int>(candidateIndex), static_cast<int>(candidateRet),
					candidateReferValid, currentFrameCloud.count_vaildNum(), candidatePass);
				if (candidateRet == RetVal_OK && candidateReferValid > selectedReferValid)
				{
					selectedCandidateIndex = static_cast<int>(candidateIndex);
					selectedReferValid = candidateReferValid;
					selectedRaycastResult = candidateRet;
					selectedFeatureAlignResult = candidates[candidateIndex];
					bestRefer = candidateRefer;
				}
			}
		}
	}

	if (selectedCandidateIndex < 0)
	{
		return false;
	}
	selectedReferFrame = bestRefer;
	LogInfo("RELOC_CANDIDATE_RAYCAST_BEST attemptId={} frameId={} candidateCount={} selectedCandidate={} selectedReferValid={} selectedRaycastRet={}",
		relocAttemptId, relocFrameId, static_cast<int>(candidates.size()), selectedCandidateIndex, selectedReferValid, static_cast<int>(selectedRaycastResult));
	return true;
}

bool TeethSLAM::feature_align(const ptrScanData thisFrameData, const Cloud* cloud, std::vector<RigidMatrix>& featureAlignResult)
{
	static int count(0);

	/*
	if (cloud != nullptr)
	{
		_refCloud.clear();
		const Cloud& cloudShow = *cloud;
		int vaildNum = cloudShow.get_vn();
		_refCloud.enable_vNormal();
		_refCloud.reserve_vn(vaildNum);
		for (int pointId = 0; pointId < vaildNum; ++pointId)
		{
			const Eigen::Vector3f& pointRef = cloudShow.get_vCoord(pointId);
			const Eigen::Vector3f& normalRef = cloudShow.get_vNrv(pointId);
			if (abs(pointRef(2)) > 1e-6 && abs(normalRef(2)) > 1e-6)
			{
				_refCloud.add_vCoord(pointRef);

				_refCloud.set_vNrv(_refCloud.get_vn() - 1, normalRef);
			}
		}

		//------------------------------------------------------//
		//设置重定位的refcloud
		//------------------------------------------------------//
	}

	int pointNum = thisFrame.get_vn();
	_objCloud.clear();
	_objCloud.enable_vNormal();
	_objCloud.reserve_vn(pointNum);
	for (int pointId = 0; pointId < pointNum; ++pointId)
	{
		const Vector3f& pointObj = thisFrame.get_vCoord(pointId);
		const Vector3f& normalObj = thisFrame.get_vNrv(pointId);
		if (pointObj(2) > 1e-6 && abs(normalObj(2)) > 1e-6 && !pointObj.hasNaN() && !normalObj.hasNaN())
		{
			_objCloud.add_vCoord(pointObj);
			_objCloud.set_vNrv(_objCloud.get_vn() - 1, normalObj);
		}
	}

	///<判断当前帧的点数是否满足数据量要求
	if (_objCloud.get_vn() < _icpLimitNum)
	{
		//"feature aline false because obj.get_vn() < _icpLimitNum obj.get_vn() = " << _objCloud.get_vn();
		return false;
	}
	*/

	const PointImage& thisFrame = *(dynamic_cast<ReturnDataRebuildTeeth*>(thisFrameData->get_rebuild_return_data())->get_PointImage_ptr());

	//------------------------------------------------------//
	//对_objCloud降采样，并且给重定位算法的objcloud
	//------------------------------------------------------//

	//------------------------------------------------------//
	//运行重定位算法，把当前帧相对世界坐标的位姿结果赋值给featureAlignResult
	//------------------------------------------------------//
	//全颌mesh与单帧mesh接口
	RigidMatrix oriMat; oriMat.set_identity();
	std::tuple < std::vector<Eigen::Vector3f>, std::vector<Eigen::Vector3i >> meshdataFull;
	std::tuple < std::vector<Eigen::Vector3f>, std::vector<Eigen::Vector3i >> meshdataOne;

	get_frame_meshdata(thisFrame, oriMat, meshdataOne);
	if (std::get<0>(meshdataOne).size() == 0)
	{
		LogError("get_frame_meshdata mesh points 0");
		return false;
	}

	get_fulljaw_meshdata(meshdataFull);
	if (std::get<0>(meshdataFull).size() == 0)
	{
		LogError("get_fulljaw_meshdata mesh points 0");
		return false;
	}

	vtkPolyDataCollection* cMeshes = vtkPolyDataCollection::New();

	vtkPolyData* polyFull = vtkPolyData::New();
	//get_fulljaw_meshdata(meshdataFull);
	polyFull = ReLOC::ConvertToVtkPolyData(meshdataFull);
	cMeshes->AddItem(polyFull);
	polyFull->Delete();
	polyFull = nullptr;

	vtkPolyData* polyOne = vtkPolyData::New();
	//get_frame_meshdata(thisFrame, oriMat, meshdataOne);
	polyOne = ReLOC::ConvertToVtkPolyData(meshdataOne);
	cMeshes->AddItem(polyOne);
	polyOne->Delete();
	polyOne = nullptr;

	//重定位
	ReLOC::Preprocessing(cMeshes);
	float Rx = 20;			//radius (in unit of mesh resolution) of the support used for computing the X axis。在建立z轴之后，确定x轴之前用的搜索半径，[0.85*R_x，R_x]
	ReLOC::ReLOC reLOC;
	reLOC.Verbose(true);
	reLOC.GetFLAREParams().radiusInmeshRes_tangent = Rx;
	reLOC.GetFLAREParams().selector = "FLARE";
	std::vector<vtkTransform*> vPairwiseRigidMotions;
#ifdef SLAM_RELOC_MULTI_CANDIDATE
	if (_relocMultiCandidateEnable)
	{
		vPairwiseRigidMotions = reLOC.AlignCandidates(cMeshes, -1.0, std::vector< std::pair<int,int> >(), _relocMaxCandidates);
		LogInfo("RELOC_MULTI_CANDIDATE rawTransformCount={} maxCandidates={}",
			static_cast<int>(vPairwiseRigidMotions.size()), _relocMaxCandidates);
	}
	else
#endif
	{
		vPairwiseRigidMotions = reLOC.Align(cMeshes);
	}

		if (vPairwiseRigidMotions.size() > 0)
		{
			ReLOC::ConvertVTKTransformsToRigidMatrices(vPairwiseRigidMotions, featureAlignResult);
			//ReLOC::VisualizeRegistrationResults(cMeshes, vPairwiseRigidMotions);//可视化，用于调试

		cMeshes->Delete();
		cMeshes = nullptr;
		return true;
	}
	else
	{
		cMeshes->Delete();
		cMeshes = nullptr;
		return false;
		}
}

#ifdef SLAM_RELOC_MULTI_CANDIDATE
bool TeethSLAM::feature_align_multi_candidate(const ptrScanData thisFrameData, const Cloud* cloud, std::vector<RigidMatrix>& featureAlignResult)
{
	featureAlignResult.clear();
	if (!feature_align(thisFrameData, cloud, featureAlignResult))
	{
		return false;
	}
	if (featureAlignResult.empty())
	{
		return false;
	}
	const int maxCandidates = std::max(1, _relocMaxCandidates);
	if (static_cast<int>(featureAlignResult.size()) > maxCandidates)
	{
		featureAlignResult.resize(maxCandidates);
	}
	LogInfo("RELOC_MULTI_CANDIDATE_PATH enabled=true candidateCount={} maxCandidates={}",
		static_cast<int>(featureAlignResult.size()), maxCandidates);
	return true;
}
#endif

namespace
{
double rigid_rotation_delta_deg(const RigidMatrix& a, const RigidMatrix& b)
{
	Eigen::Matrix3d delta = a.get_rotation().inverse() * b.get_rotation();
	double trace = delta.trace();
	trace = std::max(-1.0, std::min(3.0, trace));
	const double cosTheta = std::max(-1.0, std::min(1.0, (trace - 1.0) * 0.5));
	return std::acos(cosTheta) * 180.0 / M_PI;
}

double rigid_translation_delta(const RigidMatrix& a, const RigidMatrix& b)
{
	return (a.get_translation() - b.get_translation()).norm();
}

const char* classify_icp_failure_reason(RetVal icpRet, bool isStable, float corrCount, double overlapFix, double overlapMove,
	double initToFinalTrans, double initToFinalRotDeg, double residual)
{
	if (icpRet != RetVal_OK) {
		if (icpRet == 7 && corrCount <= 0.5f) {
			return "ret7_no_correspondence";
		}
		if (icpRet == 7 && (overlapFix < 0.02 || overlapMove < 0.02)) {
			return "ret7_low_overlap";
		}
		if (icpRet == 7) {
			return "ret7_other";
		}
		return "ret_non_ok";
	}
	if (!isStable) {
		if (overlapFix < 0.05 || overlapMove < 0.05) {
			return "unstable_low_overlap";
		}
		return "unstable_degenerate";
	}
	if (initToFinalRotDeg > 20.0) {
		return "rotation_jump";
	}
	if (initToFinalTrans > 20.0) {
		return "translation_jump";
	}
	if (residual > 0.1f) {
		return "high_residual";
	}
	return "other";
}
}

void TeethSLAM::record_icp_frame_metrics(int frameId, bool success, bool isStable, bool usedReLoc, bool isTrackWithPreFrame, const char* initSource,
	RetVal icpRet, float residual, int referValid, int currValid, float corrCount, float corrThresholdFix,
	float corrThresholdMove, double fineCostMs, double roughCostMs, double trackCostMs, double stepTranslation,
	double stepRotationDeg, double initToFinalTrans, double initToFinalRotDeg, double globalStepTrans,
	double globalStepRotDeg, double roughResidual, bool largePoseJump, const char* failureReason)
{
	IcpBenchmarkStats& stats = _icpBenchmarkStats;
	stats.framesSeen++;
	stats.fineAttempted++;
	if (success) {
		stats.fineSuccess++;
		stats.trackSuccess++;
		stats.sumResidualSuccess += residual;
		stats.residualSuccess.push_back(residual);
		if (isTrackWithPreFrame) {
			stats.successWithPreFrame++;
		}
	}
	else {
		stats.fineFailure++;
		stats.trackFailure++;
		if (icpRet != RetVal_OK) {
			stats.rejectByRetVal++;
		}
		else if (!isStable) {
			stats.rejectByUnstable++;
		}
		else {
			stats.rejectByRotation++;
		}
	}

	stats.sumResidualAll += residual;
	stats.sumFineCostMs += fineCostMs;
	stats.sumRoughCostMs += roughCostMs;
	stats.sumTrackCostMs += trackCostMs;
	stats.maxResidual = std::max(stats.maxResidual, static_cast<double>(residual));
	stats.maxFineCostMs = std::max(stats.maxFineCostMs, fineCostMs);
	stats.maxTrackCostMs = std::max(stats.maxTrackCostMs, trackCostMs);
	stats.residualAll.push_back(residual);
	stats.fineCostMs.push_back(fineCostMs);
	stats.trackCostMs.push_back(trackCostMs);
	stats.corrCounts.push_back(corrCount);
	const double overlapFix = safe_ratio(static_cast<double>(corrCount), std::max(1, referValid));
	const double overlapMove = safe_ratio(static_cast<double>(corrCount), std::max(1, currValid));
	const char* reason = success ? "success" : (failureReason ? failureReason :
		classify_icp_failure_reason(icpRet, isStable, corrCount, overlapFix, overlapMove, initToFinalTrans, initToFinalRotDeg, residual));
	stats.sumOverlapFix += overlapFix;
	stats.sumOverlapMove += overlapMove;
	stats.overlapFix.push_back(overlapFix);
	stats.overlapMove.push_back(overlapMove);

	LogInfo(
		"ICP_METRIC frameId={} success={} reason={} initSource={} icpRet={} stable={} reloc={} preFrame={} residual={:.6f} roughResidual={:.6f} corrCount={:.0f} corrFixTh={:.0f} corrMoveTh={:.0f} overlapFix={:.4f} overlapMove={:.4f} fineMs={:.3f} roughMs={:.3f} trackMs={:.3f} stepT={:.3f} stepRDeg={:.3f} initToFinalT={:.3f} initToFinalRDeg={:.3f} globalStepT={:.3f} globalStepRDeg={:.3f} largeJump={} referValid={} currValid={}",
		frameId,
		success,
		reason,
		(initSource ? initSource : "unknown"),
		static_cast<int>(icpRet),
		isStable,
		usedReLoc,
		isTrackWithPreFrame,
		residual,
		roughResidual,
		corrCount,
		corrThresholdFix,
		corrThresholdMove,
		overlapFix,
		overlapMove,
		fineCostMs,
		roughCostMs,
		trackCostMs,
		stepTranslation,
		stepRotationDeg,
		initToFinalTrans,
		initToFinalRotDeg,
		globalStepTrans,
		globalStepRotDeg,
		largePoseJump,
		referValid,
		currValid);
}

void TeethSLAM::log_icp_benchmark_summary() const
{
	const IcpBenchmarkStats& s = _icpBenchmarkStats;
	if (s.fineAttempted <= 0) {
		return;
	}

	LogInfo(
		"ICP_SUMMARY attempted={} success={} failure={} successRate={:.2f}% rejectRet={} rejectUnstable={} rejectRotation={} relocTriggered={} relocSuccess={} relocFailure={} relocSuccessRate={:.2f}% preFrameSuccess={} avgResidualAll={:.6f} avgResidualSuccess={:.6f} p50Residual={:.6f} p95Residual={:.6f} maxResidual={:.6f} avgOverlapFix={:.4f} avgOverlapMove={:.4f} avgFineMs={:.3f} p95FineMs={:.3f} maxFineMs={:.3f} avgTrackMs={:.3f} p95TrackMs={:.3f} maxTrackMs={:.3f}",
		s.fineAttempted,
		s.fineSuccess,
		s.fineFailure,
		safe_ratio(s.fineSuccess * 100.0, s.fineAttempted),
		s.rejectByRetVal,
		s.rejectByUnstable,
		s.rejectByRotation,
		s.relocTriggered,
		s.relocSuccess,
		s.relocFailure,
		safe_ratio(s.relocSuccess * 100.0, s.relocTriggered),
		s.successWithPreFrame,
		safe_ratio(s.sumResidualAll, s.fineAttempted),
		safe_ratio(s.sumResidualSuccess, s.fineSuccess),
		percentile_sorted(s.residualAll, 0.50),
		percentile_sorted(s.residualAll, 0.95),
		s.maxResidual,
		safe_ratio(s.sumOverlapFix, s.fineAttempted),
		safe_ratio(s.sumOverlapMove, s.fineAttempted),
		safe_ratio(s.sumFineCostMs, s.fineAttempted),
		percentile_sorted(s.fineCostMs, 0.95),
		s.maxFineCostMs,
		safe_ratio(s.sumTrackCostMs, s.fineAttempted),
		percentile_sorted(s.trackCostMs, 0.95),
		s.maxTrackCostMs);
}

void TeethSLAM::track_and_fusion_thread_function()
{
	//"track_and_fusion_thread_function"
	ptrScanData currFrame(NULL);
	// v13: Using class members for icpFailTime and isLastFrameFuncTrackSucc

#if Fusion_Track_Parallel
	_bufferForFusion = new MtBuffer<MiddleDataForShowFA>();
	std::thread fusionThread = std::thread([this] {
		fusion_thread_function();
		});
	_dataForShowArray.resize(3);//<几个线程会用到大小设置为几，当前this以及fusion_thread_function和get_show_thread_function会用到
#else
	_dataForShowArray.resize(2); //<几个线程会用到大小设置为几，当前this和get_show_thread_function会用到
#endif
	std::list<Eigen::Vector3f> pose, norm;

	while (_bufferCurrentFrame.PopFrontEv(currFrame))
	{
		try {
			//根据SLAM 控制加速消费，只留最新一帧
			// ZhouDev1211: Re-enabled queue clearing logic.
			// 修复 714 帧崩溃：重构队列清理逻辑
			if (get_framequeue_clearflg())
			{
				int dummyFrameNum = 0;
				// 持续消耗直到队列剩下一帧（最新帧）
				while (_bufferCurrentFrame.Size() > 0)
				{
					ptrScanData nextFrame(NULL);
					// 修复：确保 nextFrame 确实有效才进行替换，否则可能导致后续解引用崩溃
					if (_bufferCurrentFrame.PopFrontEv(nextFrame) && nextFrame)
					{
						// 将当前（旧）帧标记为失败，以保持计数平衡
						if (currFrame) _failCallBack(currFrame);
						currFrame = nextFrame; // 更新为较新的帧
						dummyFrameNum++;
					}
					else { break; }
				}
				if (dummyFrameNum > 0) {
					LogWarn("******SLAM clear old {} frame(s), using latest frameId={}******", dummyFrameNum, 
						dynamic_cast<FusionDataTeeth*>(currFrame->get_fusion_data())->get_frameId());
				}
				set_framequeue_clearflg(false);

				// Issue 2 Fix: 清理后开启 5 帧保护期
				_postClearRecoveryRemaining = 5;
			}

			//"Single track fusion"
			//<******获取带拼接单帧数据，并检查单帧数据和参考帧数据******
			{
				//currFrame.reset();
				//"Prepare next frame for track"
				//currFrame = _bufferCurrentFrame->get();

				//see origin

				if (!currFrame)
				{
					//Sleep(5);
					//continue;
					//icpFailTime = 0;
					//isLastFrameFuncTrackSucc = false;
					// [Lifecycle] Drain remaining frames to prevent leak
					ptrScanData leftover(NULL);
					// PopFrontEv blocks, so we must check Size() first.
					// Assuming single consumer, this is safe-ish.
					while (_bufferCurrentFrame.Size() > 0) {
						_bufferCurrentFrame.PopFrontEv(leftover);
						if (_failCallBack && leftover) _failCallBack(leftover);
						leftover = nullptr;
					}
					_bufferCurrentFrame.ClearAll();
					break; //终止线程
				}
			}

			FusionDataTeeth* fusionData = dynamic_cast<FusionDataTeeth*>(currFrame->get_fusion_data());
			ReturnDataFusionTeeth* retFusionData = dynamic_cast<ReturnDataFusionTeeth*>(currFrame->get_fusion_return_data());
			ReturnDataRebuildTeeth* returnDataBuild = dynamic_cast<ReturnDataRebuildTeeth*>(currFrame->get_rebuild_return_data());

			if (!fusionData || !retFusionData || !returnDataBuild) {
				LogWarn("TeethSlam: Frame cast failed! fusionData={}, ret={}, build={}",
					(void*)fusionData, (void*)retFusionData, (void*)returnDataBuild);
				if (_failCallBack) _failCallBack(currFrame);
				currFrame = nullptr;
				continue;
			}
			//const RigidMatrix& globalPos = _volumeFront->_rtRecord.back(); //ZhouDev1204删除，采用下述方式获取全局位姿，目的是为了防止出现globalPos为空的情况

			bool isFirstFrame = _volumeFront->_rtRecord.empty();//ZhouDev1204, 首帧判断逻辑，不去看kdtree是否为空，直接看rtRecord是否为空

			RigidMatrix globalPos;
			if (!isFirstFrame)
			{
				globalPos = _volumeFront->_rtRecord.back();
			}
			else
			{
				globalPos.set_identity();
			}

			//如果上一帧是特征拼接成功，则当前帧isNeed置为true
			if (_isLastFrameFuncTrackSucc)
			{
				fusionData->set_isNeed(true);
				_isLastFrameFuncTrackSucc = false;
			}
			else
			{
				if (!isFirstFrame) //ZhouDev1204：这里改成了非首帧才进行 rayCast
				{
					rayCast(_framePre, globalPos);
				}

				_dataForTrack._globalPos = globalPos;
				_dataForTrack._picId = _volumeFront->_rtRecord.size() - 1;
				if (_resumePoseDebugRemaining > 0)
				{
					const auto& globalT = _dataForTrack._globalPos.get_translation();
					const auto& prevT = _rtToGlobalOfFramePre.get_translation();
					const float delta = (globalT - prevT).norm();
					LogInfo("TeethSLAM: Resume debug pre-track frameId={} referPicId={} globalT=({:.3f},{:.3f},{:.3f}) prevT=({:.3f},{:.3f},{:.3f}) delta={:.3f}",
						fusionData->get_frameId(), _dataForTrack._picId,
						globalT[0], globalT[1], globalT[2],
						prevT[0], prevT[1], prevT[2], delta);
					if (delta > 15.0f)
					{
						LogWarn("TeethSLAM: Resume debug pre-track pose drift exceeds threshold before ICP (delta={:.3f}).", delta);
					}
				}
			}

			const PointImage& referFrame = _dataForTrack._referFrame;
			PointImage* pCurrentFrameCloud = returnDataBuild->get_PointImage_ptr();

			int ReLOC_threshold;
			ReLOC_threshold = get_ReLOC_threshold(0);//[0]:mesh 块计数；[1]:leaf 点计数
			if (ReLOC_threshold == -1)
			{
				LogWarn("fusion mesh has no leaf or mesh block!");
				// Unified Exit: Notify worker of drop
				if (_failCallBack) {
					_failCallBack(currFrame);
				}
				currFrame = nullptr;
				continue;
			}

			bool isFeatureAlignSuccess;
			bool isAlignProcess;

			//拼接失败后lambda函数
			auto trackFailedOperator = [&](bool isMust) //ismust 是否必须进行特征拼接
				{
					isFeatureAlignSuccess = false;

					isAlignProcess = false;
					auto frameCloudCoords = pCurrentFrameCloud->count_vaildNum();
					const int featureAlignThreshold = 10000;
					
					if (frameCloudCoords <= featureAlignThreshold)
					{
						LogWarn("trackFailedOperator currentFrameCloud count_vaildNum < {}, actual: {}", featureAlignThreshold, frameCloudCoords);
					}
					const bool forceResumeReLoc = _isFirstFrameForFusionTrack;
					const int meshBlockCount = get_mesh_block_count();
					const int currentIcpFailTime = _icpFailTime.load();
					// ZhouDev1211: Restore Best Config (379 frames).
					// Trigger ReLOC only after sustained failure (icpFailTime > ReLOC_threshold) and only on high-quality frames (>10000).
					// This prevents wasting time on weak frames and allows Queue Clearing to skip bad patches efficiently.
					// if ((isMust || icpFailTime > ReLOC_threshold) && (frameCloudCoords > 10000))
					const int relocEffectiveThreshold = std::max(0, ReLOC_threshold + _relocTriggerFailOffset);
					const bool passFailGate = isMust || forceResumeReLoc || currentIcpFailTime > relocEffectiveThreshold;
					const bool passPointGate = frameCloudCoords > featureAlignThreshold;
					LogInfo("RELOC_DIAG frameId={} isMust={} forceResumeReLoc={} icpFailTime={} relocThreshold={} relocEffectiveThreshold={} relocTriggerFailOffset={} meshBlockCount={} framePoints={} pointThreshold={} passFailGate={} passPointGate={}",
						fusionData->get_frameId(), isMust, forceResumeReLoc, currentIcpFailTime, ReLOC_threshold, relocEffectiveThreshold, _relocTriggerFailOffset, meshBlockCount,
						frameCloudCoords, featureAlignThreshold, passFailGate, passPointGate);
					if (passFailGate && passPointGate)
					{
						if (forceResumeReLoc)
						{
							LogInfo("TeethSLAM: Forcing ReLOC during first resume tracking window. frameId={} points={}", fusionData->get_frameId(), frameCloudCoords);
						}
						else if (isMust)
						{
							LogInfo("RELOC_DIAG frameId={} entering feature_align because isMust=true", fusionData->get_frameId());
						}
						else
						{
							LogInfo("RELOC_DIAG frameId={} entering feature_align because icpFailTime={} > relocEffectiveThreshold={}", fusionData->get_frameId(), currentIcpFailTime, relocEffectiveThreshold);
						}
						isFeatureAlignSuccess = feature_align_updata_dataForTrack(currFrame, _dataForTrack);
						isAlignProcess = true;
					}
					else
					{
						// Even if we skip feature alignment (e.g. low point count), we MUST report the failure
						// via the callback so FusionTrackWorker can update its counters.
						// Otherwise, the frame is "lost" and shutdown drain will timeout.
						LogWarn("trackFailedOperator: Skipping feature align (points={}, threshold={}, icpFailTime={}, relocThreshold={}, meshBlockCount={}, passFailGate={}, passPointGate={}). Reporting failure.",
							frameCloudCoords, featureAlignThreshold, currentIcpFailTime, ReLOC_threshold, meshBlockCount, passFailGate, passPointGate);
						isFeatureAlignSuccess = false;
					}

					///<需要回收当前 currFrame 指向的内存
					if (isFeatureAlignSuccess)
					{
						//test
						_isLastFrameFuncTrackSucc = true;
						_isFirstFrameForFusionTrack = false;

						fusionData->set_isNeed(false);
						_icpFailTime = 0;
						// [Lifecycle] Removed early callback. Handled in fusion thread.
						// _successCallBack(currFrame);///<特征拼接成功的callBack
					}
					else
					{
						if (isAlignProcess)
						{
							// ZhouDev1211: Re-enable queue clearing. With aggressive trigger, we clear likely only 1-2 frames.
							// This allows skipping bad patches effectively.
							_frameQueueClear = true;
						}
						isFeatureAlignSuccess = false;
						// [Lifecycle] Removed early callback. Handled in fusion thread.
						// _failCallBack(currFrame);
						if (frameCloudCoords <= featureAlignThreshold)
						{
							LogWarn("trackFailedOperator currentFrameCloud count_vaildNum < {}, actual: {}", featureAlignThreshold, frameCloudCoords);
						}
					}
				};

			//<参考帧不满足数据量要求，直接开启特征拼接
			//<因为单帧点数阈值 _icpLimitNum 要求降低，但是referFrame点数太少容易拼错（特别是特征拼接后给出错误的RT，referFrame点数比较少），所以referFrame的要求为2*_icpLimitNum
			int refValidNum = referFrame.count_vaildNum();
			if (refValidNum < _icpLimitNum)
			{
				//LOG(info)
				//cout << "need much more oneFrame pointnumber";
				//fusionData->set_isNeed(false);
				///<开启特征拼接,直到特征拼接成功；更新currFrame 和 dataForTrack
				trackFailedOperator(true);
				if (!isFeatureAlignSuccess)
				{
					// [Lifecycle] Tracking failed and skipped.
					if (_failCallBack) _failCallBack(currFrame);
					currFrame = nullptr;
					continue;
				}
			}

			// if (currentFrameCloud.is_enable_vFlag()) {
				// for (int id = 0; id < currentFrameCloud.get_vn(); id++) {
					// see origin
				// }
			// }
			/////降低AI分割后搞权重 seeorigin

			//<***********track***********
			int deletedFrameNum;
			double roughCostMs = 0.0;
			double roughResidual = 0.0;
			const char* initSource = "particle";
			if (!isFirstFrame) // 非首帧才进行粒子滤波跟踪
			{
				if (_isFirstFrameForFusionTrack)
				{
					_icpIniPosition.set_identity();
					initSource = "resume_identity";
					LogInfo("TeethSLAM: Skip rough track in first resume tracking window. frameId={}", fusionData->get_frameId());
				}
				else
				{
					//"Rough track"
					auto roughStart = std::chrono::steady_clock::now();
					_particleTrackRough->/*partical_track*/partical_track_teeth(referFrame, *pCurrentFrameCloud, _icpIniPosition, fusionData->get_frameId());
					roughCostMs = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - roughStart).count();
					roughResidual = _particleTrackRough->get_the_min_residual();
				}

				/*		cout << "Frame ID: " << fusionData->get_frameId()
							<< ", PF success\n Pos.R:\n" << _icpIniPosition.get_rotation()
							<< "\nPos.T\n" << _icpIniPosition.get_translation() << endl << endl;*/

							//std::cout << "Frame ID: " << fusionData->get_frameId() << "\n"  << "PF: " << "\n" << _icpIniPosition.get_rotation()(0) << " " << _icpIniPosition.get_rotation()(1) << " " << _icpIniPosition.get_rotation()(2) << " " << _icpIniPosition.get_translation()(0) << "\n"
							//		  << _icpIniPosition.get_rotation()(3) << " " << _icpIniPosition.get_rotation()(4) << " " << _icpIniPosition.get_rotation()(5) << " " << _icpIniPosition.get_translation()(1) << "\n"
							//		  << _icpIniPosition.get_rotation()(6) << " " << _icpIniPosition.get_rotation()(7) << " " << _icpIniPosition.get_rotation()(8) << " " << _icpIniPosition.get_translation()(2) << "\n"
							//		  << "0" << " " << "0" << " " << "0" << " " << "1" << endl;

				//LogInfo("Frame ID:{}\nPF:\n{}", fusionData->get_frameId(), eigen_to_string(_icpIniPosition.matrixf()));

				_currentTrackFrameid = fusionData->get_frameId();

				//粗拼接代码
#if 0
					///<粗拼接，并删除杂数据;
				bool icpRoughResult = groud_regist_and_delete_noise(referFrame, currentFrameCloud, deletedFrameNum, currFrame->_frameId);
				if (!icpRoughResult) {
					if (_printfFrameWithTrackFaild)
					{
						float avgDis = _pIcpRough->get_residual();
						debug_Printf_Frame(*currFrame->_currentFrame, referFrame, _dataForTrack._globalPos, _groudIcpResult, 0, _groudIcpResult, avgDis);
					}

					currFrame->_isNeed = false;
					_icpFailTime++;
					trackFailedOperator(false);
					// [Lifecycle] Loop continues (skipping fusion), so we must callback here.
					if (isFeatureAlignSuccess) {
						if (_successCallBack) _successCallBack(currFrame);
					}
					else {
						if (_failCallBack) _failCallBack(currFrame);
					}
					currFrame = nullptr; // Ensure pointer is cleared
					continue;
				}
#else
				deletedFrameNum = pCurrentFrameCloud->count_vaildNum();
				_groudIcpResult = _icpIniPosition;
#endif
			}
			else
			{
				// 首帧直接设置默认值
				deletedFrameNum = pCurrentFrameCloud->count_vaildNum();
				_icpIniPosition.set_identity();
				LogInfo("First frame detected, skipping rough track.");
			}
			//LogInfo("track_and_fusion_thread_function start");

			///<进行精拼接
			const RigidMatrix& rtToGlobal = _dataForTrack._globalPos;//参考帧2世界坐标系
			if (_resumePoseDebugRemaining > 0)
			{
				LogInfo("TeethSLAM: Resume ICP input refer => {}",
					point_image_summary("referFrame", referFrame, &rtToGlobal));
				LogInfo("TeethSLAM: Resume ICP input curr  => {}",
					point_image_summary("currentFrame", *pCurrentFrameCloud, &(rtToGlobal * _icpIniPosition)));
				const auto& initT = _icpIniPosition.get_translation();
				LogInfo("TeethSLAM: Resume ICP init poseT=({:.3f},{:.3f},{:.3f}) rtToGlobalT=({:.3f},{:.3f},{:.3f}) currFrameRtT=({:.3f},{:.3f},{:.3f})",
					initT[0], initT[1], initT[2],
					rtToGlobal.get_translation()[0], rtToGlobal.get_translation()[1], rtToGlobal.get_translation()[2],
					pCurrentFrameCloud->get_rt().get_translation()[0], pCurrentFrameCloud->get_rt().get_translation()[1], pCurrentFrameCloud->get_rt().get_translation()[2]);
			}
			else if (fusionData->get_frameId() >= 2 && fusionData->get_frameId() <= 4)
			{
				LogInfo("TeethSLAM: Normal ICP input refer => {}",
					point_image_summary("referFrame", referFrame, &rtToGlobal));
				LogInfo("TeethSLAM: Normal ICP input curr  => {}",
					point_image_summary("currentFrame", *pCurrentFrameCloud, &(rtToGlobal * _icpIniPosition)));
			}
			else if (fusionData->get_frameId() == 100 || fusionData->get_frameId() == 101 || fusionData->get_frameId() == 102)
			{
				LogInfo("TeethSLAM: NormalF100 ICP input refer => {}",
					point_image_summary("referFrame", referFrame, &rtToGlobal));
			}
			float residual;
			bool isTrackWithPreFrame(false);
			bool icpFineResult(false);
			if (!isFirstFrame) // 非首帧才进行精拼接
			{
				if (!_isScanPlant || 0)
				{
					icpFineResult = fine_regist(referFrame, *pCurrentFrameCloud, deletedFrameNum, residual, fusionData->get_frameId(), isTrackWithPreFrame,
						initSource, false, roughCostMs, roughResidual);
				}
				else
				{
					icpFineResult = fine_regist_nonRigid(referFrame, *pCurrentFrameCloud, deletedFrameNum, residual, fusionData->get_frameId(), isTrackWithPreFrame);
				}

				if (_resumePoseGuardRemaining > 0)
				{
					const float stepTranslation = _rtTwoFrame.get_translation().norm();
					if (icpFineResult && stepTranslation > 4.5f)
					{
						LogWarn("TeethSLAM: Resume guard rejected suspicious ICP step. frameId={}, stepTranslation={:.3f}, residual={:.6f}, remain={}",
							fusionData->get_frameId(), stepTranslation, residual, _resumePoseGuardRemaining);
						icpFineResult = false;
					}
					--_resumePoseGuardRemaining;
				}
			}
			if (icpFineResult)
			{
				// Residual Gate: 物理绝杀肿瘤 (v13: 15um 动态阶梯审计)
				float residualLimit = 0.045f;
				if (_isResumeMode)
				{
					residualLimit = 0.020f; 
					// v13: 启动初期执行 15um 极高压审计，绝杀一切抖动产生的起始肿瘤
					if (_volumeFront->_rtRecord.size() < 510) { 
						residualLimit = 0.015f; 
					} else if (_volumeFront->_rtRecord.size() < 530) {
						residualLimit = 0.018f;
					}
				}

				if (residual > residualLimit && !isFirstFrame)
				{
					LogWarn("TeethSLAM: [v13] Residual Gate REJECTED frame. frameId={}, residual={:.6f}, limit={:.3f}, resumeMode={}", 
						fusionData->get_frameId(), residual, residualLimit, _isResumeMode);
					icpFineResult = false;
				}

				// Jump Gate: 严限位姿跳变 (v11.1: 允许续扫初始跳转 15mm)
				if (_isResumeMode)
				{
					float jumpLimit = 1.2f; 
					if (_volumeFront->_rtRecord.size() < 505) {
						jumpLimit = 15.0f; // 允许初始 5 帧大跳转
					}

					if (!isAlignProcess && _rtTwoFrame.get_translation().norm() > jumpLimit && !isFirstFrame)
					{
						LogWarn("TeethSLAM: Jump Gate REJECTED frame. frameId={}, stepT={:.3f}, limit={:.3f}", 
							fusionData->get_frameId(), _rtTwoFrame.get_translation().norm(), jumpLimit);
						icpFineResult = false;
					}

					// Anchor Guard: v11 Diagnostic (150mm)
					if (icpFineResult)
					{
						RigidMatrix nextEntry = rtToGlobal * _rtTwoFrame;
						float distToAnchor = (nextEntry.get_translation() - _resumePose.get_translation()).norm();
						float anchorLimit = 150.0f;
						if (distToAnchor > anchorLimit)
						{
							LogWarn("TeethSLAM: Anchor Guard REJECTED frame. frameId={}, distToAnchor={:.3f}, limit={:.3f}",
								fusionData->get_frameId(), distToAnchor, anchorLimit);
							icpFineResult = false;
						}
					}
				}
			}

			if (icpFineResult)
			{
				// 稳定期恢复检查 (v12: 续扫首帧即时融合，绝杀接缝偏移)
				if (_isResumeMode)
				{
					const float stableResidualLimit = 0.020f;
					if (residual < stableResidualLimit) {
						_stableFrameCount++;
					} else {
						_stableFrameCount = 0;
					}

					// v13: 恢复 3 帧观察期 (回归 V11 稳定性，解决 V12 引入的肿瘤回归)
					const int neededStable = 3; 
					if (_stableFrameCount < neededStable && !isFirstFrame) {
						fusionData->set_isNeed(false);
					}
				}

				_isFirstFrameForFusionTrack = false;
				if (_trackingStatuscb) _trackingStatuscb(true);
				//<拼接成功，拼接失败次数置0
				_icpFailTime = 0;
				_volumeFront->_rtRecord.push_back(rtToGlobal * _rtTwoFrame);
				regularizationRT(_volumeFront->_rtRecord.back());
				log_legacy_frame_pose(fusionData->get_frameId(), "tracking",
					_volumeFront->_rtRecord.back(),
					static_cast<int>(_volumeFront->_rtRecord.size()) - 1);
				
				// 将计算好的全局RT赋值给returnDataFusion，供后续PoseFusionWorker使用
				retFusionData->_currentFramRT = _volumeFront->_rtRecord.back();
				
				get_projectguid_thread(_rtTwoFrame, *pCurrentFrameCloud, referFrame, _projectGuid);

				_framePre = *pCurrentFrameCloud;//记录前一帧数据，拼接失败后和前一帧进行拼接
				_theLastFrame = *pCurrentFrameCloud;
				_rtToGlobalOfFramePre = _volumeFront->_rtRecord.back();
				/*if (_resumePoseDebugRemaining > 0)
				{
					const auto& referT = rtToGlobal.get_translation();
					const auto& stepT = _rtTwoFrame.get_translation();
					const auto& fusedT = _rtToGlobalOfFramePre.get_translation();
					const float jump = (fusedT - referT).norm();
					LogInfo("TeethSLAM: Resume debug post-track frameId={} referT=({:.3f},{:.3f},{:.3f}) stepT=({:.3f},{:.3f},{:.3f}) fusedT=({:.3f},{:.3f},{:.3f}) jump={:.3f}",
						fusionData->get_frameId(),
						referT[0], referT[1], referT[2],
						stepT[0], stepT[1], stepT[2],
						fusedT[0], fusedT[1], fusedT[2], jump);
					if (jump > 20.0f)
					{
						LogWarn("TeethSLAM: Resume debug post-track jump exceeds threshold (jump={:.3f}).", jump);
					}
					--_resumePoseDebugRemaining;
				}*/
				//std::cout << "_rtTwoFrame:\n" << _rtTwoFrame.get_rotation()(0) << " " << _rtTwoFrame.get_rotation()(1) << " " << _rtTwoFrame.get_rotation()(2) << " " << _rtTwoFrame.get_translation()(0) << "\n"
				//	<< _rtTwoFrame.get_rotation()(3) << " " << _rtTwoFrame.get_rotation()(4) << " " << _rtTwoFrame.get_rotation()(5) << " " << _rtTwoFrame.get_translation()(1) << "\n"
				//	<< _rtTwoFrame.get_rotation()(6) << " " << _rtTwoFrame.get_rotation()(7) << " " << _rtTwoFrame.get_rotation()(8) << " " << _rtTwoFrame.get_translation()(2) << "\n"
				//	<< "0" << " " << "0" << " " << "0" << " " << "1" << std::endl;

				//LogDebug("_rtTwoFrame:\n{}", eigen_to_string(_rtTwoFrame.matrixf()));
				//LogDebug("_rtTwoFrame:\n{}", eigen_to_string(_rtTwoFrame.matrixf()));
				// [Lifecycle] Defer success callback to fusion thread to prevent double-count
				// _successCallBack(currFrame);
			}
			else
			{
				fusionData->set_isNeed(false);
				_icpFailTime++;
				trackFailedOperator(false);
				if (_trackingStatuscb) _trackingStatuscb(false);

				// [Lifecycle] Loop continues (skipping fusion), so we must callback here.
				if (isFeatureAlignSuccess) {
					if (_successCallBack) _successCallBack(currFrame);
				}
				else {
					if (_failCallBack) _failCallBack(currFrame);
				}

				currFrame = nullptr;
				continue;
			}

			//LogInfo("track_and_fusion_thread_function end");

			if (0)
			{
				// pointCloudcb
				std::list<Eigen::Vector3f> myCurrentPose(pCurrentFrameCloud->get_vCoords().begin(), pCurrentFrameCloud->get_vCoords().end());
				std::list<Eigen::Vector3f> myCurrentNorm(pCurrentFrameCloud->get_vNrvs().begin(), pCurrentFrameCloud->get_vNrvs().end());

				auto itPose = myCurrentPose.begin();
				auto itNorm = myCurrentNorm.begin();
				while (itPose != myCurrentPose.end())
				{
					if (itPose->norm() < 1e-3)
					{
						itPose = myCurrentPose.erase(itPose);
						itNorm = myCurrentNorm.erase(itNorm);
					}
					else
					{
						itPose++;
						itNorm++;
					}
				}

				for (Eigen::Vector3f& pose : myCurrentPose)
					pose = _rtToGlobalOfFramePre * pose;

				if (pose.size() + myCurrentPose.size() > 2'000'000)
				{
					int count_pose = 0;
					pose.remove_if([&](const Eigen::Vector3f&) {return ((count_pose++) % 5) == 0; });

					int count_norm = 0;
					norm.remove_if([&](const Eigen::Vector3f&) {return ((count_norm++) % 5) == 0; });
				}

				pose.insert(pose.end(), myCurrentPose.begin(), myCurrentPose.end());
				norm.insert(norm.end(), myCurrentNorm.begin(), myCurrentNorm.end());

				static int nCallBackCount = 0;
				if (_pointCloudcb && nCallBackCount++ % 20 == 0)
				{
					Eigen::Matrix4f ret;
					std::vector<Eigen::Vector3f> tPose(pose.begin(), pose.end());
					std::vector<Eigen::Vector3f> tNorm(norm.begin(), norm.end());
					//_pointCloudcb(std::vector<Eigen::Vector3f>(pose.begin(), pose.end()), std::vector<Eigen::Vector3f>(norm.begin(), norm.end()), ret);
					_pointCloudcb(tPose, tNorm, ret);
				}
			}

			//<************fusion*************
			//const RigidMatrix& globalPos = _volumeFront->_rtRecord.back();
			MiddleDataForShowFA* dataForShow = NULL;
			for (MiddleDataForShowFA& data : _dataForShowArray)
			{
				if (!data._isUse)
				{
					dataForShow = &data;
					dataForShow->_isUse = true;
					break;
				}
			}

			// 修复 733 帧崩溃：增加显示/融合缓冲区空值检查
			if (!dataForShow)
			{
				LogWarn("TeethSLAM: SHOW_BUFFER EXHAUSTED (all in use). Skipping broadcast/fusion for frameId={}", 
					fusionData ? (int)fusionData->get_frameId() : -1);
				if (_failCallBack && currFrame) _failCallBack(currFrame);
				currFrame = nullptr;
				continue;
			}

			if (_postClearRecoveryRemaining > 0)
			{
				LogInfo("TeethSLAM: Post-clear recovery skips TSDF fusion. frameId={}, remain={}", fusionData->get_frameId(), _postClearRecoveryRemaining);
				fusionData->set_isNeed(false);
				--_postClearRecoveryRemaining;
			}

			if (_printfFrameWithTrackSuccess && fusionData->get_isNeed())
			{
				//"Track Success debug"
				debug_Printf_Frame(*returnDataBuild->get_PointImage_ptr(), referFrame, rtToGlobal, _rtTwoFrame, 1, RigidMatrix(), residual);
			}

#if !Fusion_Track_Parallel
			fusion(currFrame, globalPos, dataForShow->_changeIdTbb);

			//单帧重建中如果把可能解码错误的点设置为1，光线投射后这里将其复原
			if (returnDataBuild->get_PointImage_ptr()->is_enable_vFlag()) {
				for (int pointId = 0; pointId < returnDataBuild->get_PointImage_ptr()->get_vn(); ++pointId)
				{
					if (returnDataBuild->get_PointImage_ptr()->get_vFlag(pointId).Selected) {
						returnDataBuild->get_PointImage_ptr()->get_vFlag(pointId).Selected = 0;
					}
				}
			}

			//<*******为网格检测线程put数据********
			{
				//SCOPE_LOG_WITHOUT_CHECK_MEM_TRACE("Put data for show");
				dataForShow->ini(currFrame, globalPos);
				_bufferForShow->put(dataForShow);
			}
#endif

			//<*******光线投射为下一帧跟踪准备参考帧数据*********
			//rayCast(currentFrameCloud, globalPos);

			//_dataForTrack._globalPos = globalPos;
			//_dataForTrack._picId = _volumeFront->_rtRecord.size() - 1;

#if Fusion_Track_Parallel

				//<*******为Fusion线程put数据********
			{
				//SCOPE_LOG_WITHOUT_CHECK_MEM_TRACE("Put data for fusion");
				dataForShow->ini(currFrame, globalPos);

				// [Lifecycle] Propagate tracking status to fusion thread
				bool isTrackingSuccess = false;
				if (icpFineResult) {
					isTrackingSuccess = true;
				}
				else {
					// If ICP failed, check result of trackFailedOperator (ReLOC)
					isTrackingSuccess = isFeatureAlignSuccess;
				}
				dataForShow->_isTrackingSuccess = isTrackingSuccess;

				_bufferForFusion->put(dataForShow);
			}
		}
		catch (...)
		{
			LogWarn("Exception caught in TeethSLAM processing loop!");
			std::cout << "[EXCEPTION] TeethSlam Loop Crash!" << std::endl;
			if (_failCallBack && currFrame) {
				_failCallBack(currFrame);
			}
			currFrame = nullptr;
		}
	}

	if (_bufferForFusion)
		_bufferForFusion->put(NULL);
	fusionThread.join();
	if (_bufferForFusion)
	{
		delete _bufferForFusion;
		_bufferForFusion = NULL;
	}
#endif
}

void TeethSLAM::fusion_thread_function()
{
	MiddleDataForShowFA* dataForShow = NULL;
	while (true)
	{
		{
			//"Get next data for fusion"
			dataForShow = _bufferForFusion->get();
			if (dataForShow == NULL)
			{
				break;//线程结束
			}
		}
		ptrScanData currFrame = dataForShow->_fusionInputData;
		FusionDataTeeth* fusionData = dynamic_cast<FusionDataTeeth*>(currFrame->get_fusion_data());
		ReturnDataFusionTeeth* retFusionData = dynamic_cast<ReturnDataFusionTeeth*>(currFrame->get_fusion_return_data());
		ReturnDataRebuildTeeth* returnDataBuild = dynamic_cast<ReturnDataRebuildTeeth*>(currFrame->get_rebuild_return_data());

		//<************fusion*************
		const RigidMatrix& globalPos = _volumeFront->_rtRecord.back();

		// [Lifecycle] Check tracking status
		if (dataForShow->_isTrackingSuccess) {
			fusion(currFrame, globalPos, dataForShow->_changeIdTbb);

			//单帧重建中如果把可能解码错误的点设置为1，光线投射后这里将其复原
			if (returnDataBuild->get_PointImage_ptr()->is_enable_vFlag()) {
				for (int pointId = 0; pointId < returnDataBuild->get_PointImage_ptr()->get_vn(); ++pointId)
				{
					if (returnDataBuild->get_PointImage_ptr()->get_vFlag(pointId).Selected) {
						returnDataBuild->get_PointImage_ptr()->get_vFlag(pointId).Selected = 0;
					}
				}
			}

			//<*******为网格检测线程put数据********
			{
				dataForShow->ini(currFrame, globalPos);
				_bufferForShow->put(dataForShow);
			}

			// 确保生命周期正常结束
			if (_successCallBack) {
				_successCallBack(currFrame);
			}
		}
		else {
			// [Lifecycle] Tracking failed (Failure Path)
			// Skip fusion, directly report failure to close lifecycle
			if (_failCallBack) {
				_failCallBack(currFrame);
			}
		}
	}
}

void TeethSLAM::get_show_thread_function()
{
	MiddleDataForShowFA* dataForShow(NULL);
	int showMeshTimes(0);//<网格显示的次数，用于判断是否要删除网格孤岛
	//	//see origin

	while (true)
	{
		try
		{
			//"Single get show mesh"
			{
				//SCOPE_LOG_WITHOUT_CHECK_MEM_TRACE("Get next data for show");
				dataForShow = _bufferForShow->get();
				if (dataForShow == NULL)
				{
					break;///<线程结束
				}
			}

			ptrScanData inputData = dataForShow->_fusionInputData;
			FusionDataTeeth* fusionData = dynamic_cast<FusionDataTeeth*>(inputData->get_fusion_data());
			ReturnDataFusionTeeth* returnFusionData = dynamic_cast<ReturnDataFusionTeeth*>(inputData->get_fusion_return_data());
			if (fusionData->get_isNeed())
			{
				tbb::concurrent_vector<MiddleTree::middleTreeNode*>* changeId = &dataForShow->_changeIdTbb;

				//Realtime_Marching_Cube<LeafTSDFTeeth>* _fusionMarchingCube = _volumeFront->_fusionMarchingCube;
				FusionAttach<LeafTSDFTeeth>* _fusionshow = _volumeFront->_pFusionshow;

				_lockForShow.lock();
				_lockForChangeMesh.lock();
				_isRunGetShow = true;

				//	//_fusionMarchingCube->get_show_data_mesh(_volumeFront->_pFusion->get_fusion_tree(), *inputData->_currentFrame, volumeChangedId);
				//	_fusionMarchingCube->get_show_data_mesh(_volumeFront->_pFusion->get_fusion_tree(), *changeId);

				auto camDir = dataForShow->_currentPos.get_rotation() * Eigen::Vector3d::UnitZ();
				//_fusionshow->get_show_data(_volumeFront->_pFusion->get_fusion_tree(), *(_volumeFront->_cloudparashow), 1, camDir, *changeId);
				_fusionshow->get_show_data(_volumeFront->_pFusion->get_fusion_tree(), *(_volumeFront->_cloudparashow), 1, camDir.cast<float>(), *changeId);

				if (0)
				{
					//callback fusion cloud
					auto points = _volumeFront->_cloudparashow->get_cloud().get_vCoords();
					auto normals = _volumeFront->_cloudparashow->get_cloud().get_vNrvs();
					auto transform = _volumeFront->_rtRecord.back().matrixf();
					if (_pointCloudcb) _pointCloudcb(points, normals, transform);
				}

				if (1)
				{//MC 颜色 增量更新
					static int meshIndex = 0;
					_realtimeMC.Reset();
					_realtimeMC.GetShowDataChunkColorMesh(_volumeFront->_pFusion->get_fusion_tree(), *changeId);
					RealtimeMarchingCubes<LeafTSDFTeeth>::MeshForParall meshBuilder(&_realtimeMC);
					auto chunkMesh = meshBuilder.GetChunkColorMesh(true);

					auto transform = _volumeFront->_rtRecord.back().matrixf();

				if (_chunkColorMeshCallBack) _chunkColorMeshCallBack(chunkMesh, transform, fusionData->get_frameId());

			}

				_isRunGetShow = false;
				_lockForChangeMesh.unlock();
				_lockForShow.unlock();
				_delFramesCond.notify_all();

				//	MeshForParall* meshshow = &_fusionMarchingCube->_meshshow;
				//	vector<float>* istable = &(meshshow->get_pointWeight());
				//	int validNum = meshshow->get_vaild_meshnum_vert();
				//	int validFaces = meshshow->get_vaild_meshnum_face();

				//	++showMeshTimes;

				//	//因效率问题，往后放
				//	_delFramesCond.notify_all();//bugbugbugbug

				//	returnFusionData->set_fusion_result(false, dataForShow->_currentPos, &meshshow->get_mesh(), &(meshshow->get_pointWeight()),
				//		validNum, validFaces, &(_fusionMarchingCube->_showChangeVertId), &(_fusionMarchingCube->_showChangefaceId), &(meshshow->get_pointAIFlag()));

				//	{
				//		//SCOPE_LOG_TRACE("Success callBack");

				//		_successCallBack(inputData);
				//	}
				//	_fusionMarchingCube->_showChangefaceId.clear();
				//	_fusionMarchingCube->_showChangeVertId.clear();
				//}
			}
			else
			{///<isNeed = false
				////see origin
				//MeshForParall* meshshow = &_volumeFront->_fusionMarchingCube->_meshshow;
				//int validNum = meshshow->get_vaild_meshnum_vert();
				//int validFaces = meshshow->get_vaild_meshnum_face();

				//returnFusionData->set_fusion_result(false, dataForShow->_currentPos, &meshshow->get_mesh(), &(meshshow->get_pointWeight()),
				//	validNum, validFaces, nullptr, nullptr, &(meshshow->get_pointAIFlag()));
				//{
				//	//"Success callBack";
				//	_successCallBack(inputData);
				//}
			}
			dataForShow->clear();
		}
		catch (...) {
			LogWarn("Exception caught in get_show_thread_function!");
		}
	}
}

void TeethSLAM::debug_Printf_Frame(const PointImage& currFrame, const PointImage& referFrame, const RigidMatrix& rtToGlobal,
	const RigidMatrix& rt, bool isTrackSuccess, const RigidMatrix& groudrt, float avgDis)
{
	if (isTrackSuccess)
	{
		PointImage tempRefFrame = referFrame;
		tempRefFrame.rigid_transformation(rtToGlobal);
		dTracksuccessRefFrame.push_back(tempRefFrame);
		PointImage tempFrame = currFrame;
		tempFrame.rigid_transformation(rtToGlobal * rt);
		dTracksuccessFrame.push_back(tempFrame);
		dTracksuccessFrameInCam.push_back(currFrame);
		//LOG(info) <<
	}
	else
	{
		PointImage tempRefFrame = referFrame;
		tempRefFrame.rigid_transformation(rtToGlobal);
		dTrackFailedRefFrame.push_back(tempRefFrame);
		PointImage tempFrame = currFrame;
		tempFrame.rigid_transformation(rtToGlobal * rt);
		dTrackFailedFrame.push_back(tempFrame);
		PointImage tempParticalRT;
		tempParticalRT = currFrame;
		tempParticalRT.rigid_transformation(rtToGlobal * groudrt);
		dTrackFailedOfPartical.push_back(tempParticalRT);
		//LOG(info) <<
	}
}

void TeethSLAM::switch_volume_point()
{
	if (_volumeFront != &_volumeFirst)
	{
		_volumeFront = &_volumeFirst;
		_volumeBehind = &_volumeSecond;
	}
	else
	{
		_volumeFront = &_volumeSecond;
		_volumeBehind = &_volumeFirst;
	}

	//抽完网格后要进行场clear，clear时间会比较长实时性差，应该抽完网格后做，11月中旬前我们先在这里做
	_volumeBehind->reset_clean();
}

void TeethSLAM::switch_volume_reset_ini_mutual_data()
{
	_projectGuid.setZero();
	_mapPre.setZero();
	_rawDataQueue.clear();
	_deleteVolume.clear();
	_framePre.setZero();
}

void TeethSLAM::register_chunk_color_mesh_callback(mastercontrol::MCChunkColorMeshCallBack cb)
{
	_chunkColorMeshCallBack = cb;
}

int TeethSLAM::get_fulljaw_leaf_num()
{
	auto& leafPool = _volumeFront->_pFusion->get_fusion_tree().get_leaf().leaf;
	const int leafStartId = 0;
	const int leafEndId = (int)leafPool.size();
	int FullMeshValidLeaf = 0;
	for (int leafId = leafStartId; leafId < leafEndId; ++leafId)
	{
		auto& leafNode = leafPool.get_LeafNode(leafId);

		if (leafNode.leafCoor(0) < 0 ||
			leafNode.leafCoor(1) < 0 ||
			leafNode.leafCoor(2) < 0)
			continue;
		FullMeshValidLeaf++;
	}

	return FullMeshValidLeaf;
}

void TeethSLAM::get_StartReLOC_Threshold(int ThreadValidLeaf)
{
	int target_depth = 3;
	float weight_threshold = 1.0;
	ThreadValidLeaf = _realtimeMC.GetCountOfSparseVoxelAtDepth(_volumeFront->_pFusion->get_fusion_tree(), target_depth, weight_threshold);
}

int TeethSLAM::get_mesh_block_count()
{
	return _realtimeMC.GetMeshBlockCount();
}

int TeethSLAM::get_ReLOC_threshold(int mode)
{
	int ReLOC_threshold = -1;
	if (mode == 0)
	{
		int meshcount;
		meshcount = get_mesh_block_count();
		ReLOC_threshold = (meshcount < 9) ? 5 :
			(meshcount < 17) ? 5 : 2;
	}
	else if (mode == 1)
	{
		int leafcount;
		leafcount = get_fulljaw_leaf_num();
		ReLOC_threshold = (leafcount < 150000) ? 10000 :
			(leafcount < 300000) ? 5 : 2;
	}
	return ReLOC_threshold;
}

void TeethSLAM::set_optimization_mode(bool useTeethScanOptDirectImpl)
{
	_useTeethScanOptDirectImpl = useTeethScanOptDirectImpl;
	LogInfo("Global optimization mode set to: {}", useTeethScanOptDirectImpl ? "TeethScanOptDirectImpl" : "ContinuousRegistration");
}

void TeethSLAM::configure_teeth_scan_opt_direct_impl(int simpleRate, double maxDistance, double centerDiffThr,
	double angleDiffThr, double adjMeanDisThr, double deleteThr, bool accurateMode, int leastNum, int adjPairNumThr)
{
	if (_teethScanOptDirectImpl) {
		_teethScanOptDirectImpl->set_simpleRate(simpleRate);
		_teethScanOptDirectImpl->set_maxDistance(maxDistance);
		_teethScanOptDirectImpl->set_center_diff_thr(centerDiffThr);
		_teethScanOptDirectImpl->set_angle_diff_thr(angleDiffThr);
		_teethScanOptDirectImpl->set_adj_mean_dis_thr(adjMeanDisThr);
		_teethScanOptDirectImpl->set_delete_thr(deleteThr);
		_teethScanOptDirectImpl->set_mode(accurateMode);
		_teethScanOptDirectImpl->set_leastNum(leastNum);
		_teethScanOptDirectImpl->set_adj_pair_num_thr(adjPairNumThr);
		LogInfo("Configured TeethScanOptDirectImpl: simpleRate={}, maxDistance={}, centerDiffThr={}, angleDiffThr={}, adjMeanDisThr={}, deleteThr={}, accurateMode={}, leastNum={}, adjPairNumThr={}",
			simpleRate, maxDistance, centerDiffThr, angleDiffThr, adjMeanDisThr, deleteThr, accurateMode, leastNum, adjPairNumThr);
	}
}

void TeethSLAM::set_fusion_manager(FusionAlgoManagerTeeth* mgr)
{
	_fusionMgr = mgr;
}

void TeethSLAM::register_global_optimization_pointcloud_callback(mastercontrol::GlobalOptimizationPointCloudCallbackPtr cb)
{
	_globalOptimizationPointCloudCallback = cb;
}

void TeethSLAM::register_force_optimization_callback(std::function<void(std::shared_ptr<std::promise<void>>)> cb)
{
	_forceOptimizationCallback = cb;
}

void TeethSLAM::get_for_save(std::tuple<std::vector<Eigen::Vector3f>, std::vector<Eigen::Vector3i>>& meshdata)
{
	_realtimeMC.GetShowDataforSave(_volumeFront->_pFusion->get_fusion_tree(), meshdata);
}

bool TeethSLAM::global_optimization()
{
	// Branch based on optimization mode flag
	std::vector<int> frameIds;
	std::vector<Eigen::Matrix4f> frameRts;

	if (_useTeethScanOptDirectImpl) {
		// === TeethScanOptDirectImpl Path ===
		LogInfo("Using TeethScanOptDirectImpl for global optimization");
		
		if (!_teethScanOptDirectImpl) {
			LogError("TeethScanOptDirectImpl not initialized!");
			return false;
		}

		// Step 1: Retrieve historical frames from FusionAlgoManagerTeeth
		std::vector<RangeImage*> historicalFrames;
		std::vector<PointImage*> historicalPointFrames;
		FinderForRangeImage::ImageExtraInfo historicalFinderExtra(5);
		if (_fusionMgr) {
			_fusionMgr->get_record_track_result(historicalFrames, historicalPointFrames, historicalFinderExtra);
			LogInfo(
				"TeethSLAM::global_optimization: Retrieved {} range frames and {} cached point frames from FusionAlgoManagerTeeth",
				historicalFrames.size(),
				historicalPointFrames.size());
		} else {
			LogError("TeethSLAM::global_optimization: _fusionMgr is nullptr!");
			return false;
		}

		if (historicalFrames.empty()) {
			LogWarn("No historical frames available for global optimization.");
			return false;
		}

		// Convert to const pointers as required by TeethScanOpt interface
		std::vector<const RangeImage*> constFrames(historicalFrames.begin(), historicalFrames.end());
		// Step 2: Prepare output containers
		std::vector<RigidMatrix> deltaRigids;
		std::vector<bool> isDel;

		// Step 3: Execute optimization
		LogInfo("Starting global optimization with {} frames using TeethScanOptDirectImpl...", constFrames.size());
		
		const bool useCachedFinderExtra = _fusionMgr && _fusionMgr->get_precompute_finder_extra_during_scan()
			&& historicalFinderExtra.m_indexMaps && historicalFinderExtra.m_indexMaps->size() == constFrames.size();
		LogInfo("TeethSLAM::global_optimization: finder extra mode={}", useCachedFinderExtra ? "scan-time cached" : "pause-time build");
		RetVal ret = _teethScanOptDirectImpl->registration(
			constFrames,
			deltaRigids,
			isDel,
			nullptr,
			useCachedFinderExtra ? &historicalFinderExtra : nullptr);

		// 不等于0且不等于1才有问题
		if (ret != RetVal_OK && ret != RetVal_FINISHED) {
			LogError("TeethScanOptDirectImpl::registration() failed with error code {}", static_cast<int>(ret));
			return false;
		}
		// 等于1时只警告
		if (ret == RetVal_FINISHED) {
			LogWarn("TeethScanOptDirectImpl::registration() returned with unexpected code {}", static_cast<int>(ret));
		}
		if (ret == RetVal_OK) {
			LogInfo("TeethScanOptDirectImpl::registration() returned with expected code {}, CONGRATS!", static_cast<int>(ret));
		}

		// Step 4: Process results
		int deletedCount = std::count(isDel.begin(), isDel.end(), true);
		LogInfo("Global optimization completed: {} frames optimized, {} frames marked for deletion", 
				deltaRigids.size(), deletedCount);

		auto hasMeaningfulPoseDelta = [](const RigidMatrix& delta) -> bool
		{
			if (delta.is_identity()) {
				return false;
			}

			const double translationDelta = delta.get_translation().norm();
			const double rotationDelta = (delta.get_rotation() - Eigen::Matrix3d::Identity()).norm();
			return translationDelta > 1e-6 || rotationDelta > 1e-8;
		};

		// Step 5: Apply deltaRigids to update frame poses
		LogInfo("TeethSLAM::global_optimization: Applying {} deltaRigids to historical frames...", deltaRigids.size());
		int changedFrameCount = 0;
		int firstChangedFrame = -1;
		int lastChangedFrame = -1;
		std::vector<double> meaningfulTranslationDeltasMm;
		std::vector<double> meaningfulRotationDeltasDeg;
		int transOver1mm = 0;
		int transOver5mm = 0;
		int transOver10mm = 0;
		int rotOver1deg = 0;
		int rotOver5deg = 0;
		for (size_t i = 0; i < historicalFrames.size() && i < deltaRigids.size(); ++i) {
			if (historicalFrames[i]) {
				RigidMatrix oldRT = historicalFrames[i]->get_rigidMatrix();
				// 增量通常是左乘：New = Delta * Old
				RigidMatrix newRT = deltaRigids[i] * oldRT;
				historicalFrames[i]->set_rigidMatrix(newRT);

				auto oldT = oldRT.get_translation();
				auto newT = newRT.get_translation();
				const double poseTranslationDeltaMm = (newT - oldT).norm();
				const double rotationCos = std::clamp((deltaRigids[i].get_rotation().trace() - 1.0) * 0.5, -1.0, 1.0);
				const double poseRotationDeltaDeg = std::acos(rotationCos) * 180.0 / std::acos(-1.0);
				if (!(i < isDel.size() && isDel[i]) && hasMeaningfulPoseDelta(deltaRigids[i])) {
					++changedFrameCount;
					if (firstChangedFrame < 0) {
						firstChangedFrame = static_cast<int>(i);
					}
					lastChangedFrame = static_cast<int>(i);
					meaningfulTranslationDeltasMm.push_back(poseTranslationDeltaMm);
					meaningfulRotationDeltasDeg.push_back(poseRotationDeltaDeg);
					if (poseTranslationDeltaMm > 1.0) ++transOver1mm;
					if (poseTranslationDeltaMm > 5.0) ++transOver5mm;
					if (poseTranslationDeltaMm > 10.0) ++transOver10mm;
					if (poseRotationDeltaDeg > 1.0) ++rotOver1deg;
					if (poseRotationDeltaDeg > 5.0) ++rotOver5deg;
				}

			}
		}
		LogInfo(
			"TeethSLAM::global_optimization: Meaningful pose deltas = {} / {} non-deleted frames (deleted={}, firstChanged={}, lastChanged={})",
			changedFrameCount,
			static_cast<int>(historicalFrames.size()) - deletedCount,
			deletedCount,
			firstChangedFrame,
			lastChangedFrame);
		const auto transStats = make_scalar_stats(meaningfulTranslationDeltasMm);
		const auto rotStats = make_scalar_stats(meaningfulRotationDeltasDeg);
		LogInfo(
			"TeethSLAM::global_optimization: PoseDeltaDiagnostics translationMm[count={}, min={}, avg={}, p50={}, p95={}, p99={}, max={}], rotationDeg[count={}, min={}, avg={}, p50={}, p95={}, p99={}, max={}], thresholds[trans>1mm={}, trans>5mm={}, trans>10mm={}, rot>1deg={}, rot>5deg={}]",
			transStats.count, transStats.min, transStats.avg, transStats.p50, transStats.p95, transStats.p99, transStats.max,
			rotStats.count, rotStats.min, rotStats.avg, rotStats.p50, rotStats.p95, rotStats.p99, rotStats.max,
			transOver1mm, transOver5mm, transOver10mm, rotOver1deg, rotOver5deg);

		if (_volumeBehind && _volumeBehind->_pFusion) 
		{
			int fusedCount = 0;
			std::vector<int> deletedFrameIndices;
			double refusionPrepareMs = 0.0;
			double refusionResetConeMs = 0.0;
			double refusionDeleteHistoryMs = 0.0;
			double refusionFetchMeshMs = 0.0;
			double refusionCallbackMs = 0.0;
			double refusionLoopMs = 0.0;
			bool cleanRefusionExecuted = false;
			{
				auto prepareStartTime = std::chrono::steady_clock::now();
				std::vector<PointImage> pointImageStorage;
				std::vector<PointImage*> ptsImgs;
				std::vector<RigidMatrix> rts;
				const size_t survivingFrameCount = historicalFrames.size() >= static_cast<size_t>(deletedCount)
					? historicalFrames.size() - static_cast<size_t>(deletedCount)
					: 0;
				pointImageStorage.reserve(survivingFrameCount);
				ptsImgs.reserve(survivingFrameCount);
				rts.reserve(survivingFrameCount);
				frameIds.reserve(survivingFrameCount);
				frameRts.reserve(survivingFrameCount);
				size_t cachedPointFrameCount = 0;
				size_t fallbackConvertedCount = 0;
				
				// [诊断型加固] 预检所有帧的数据完整性
				bool anyCorrupted = false;
				for (size_t i = 0; i < historicalFrames.size(); ++i) {
					auto* r = historicalFrames[i];
					if (!r) {
						LogError("TeethSLAM::global_optimization: Frame {} is NULL!", i);
						anyCorrupted = true; continue;
					}
					
					int vn = r->get_vn();
					// 严格检查内部 Buffer 是否对齐
					if (r->get_vCoords().size() < (size_t)vn) {
						LogError("TeethSLAM::global_optimization: Frame {} Coords Buffer corruption! (vn:{}, size:{})", i, vn, r->get_vCoords().size());
						anyCorrupted = true;
					}
					if (r->is_enable_vNormal() && r->get_vNrvs().size() < (size_t)vn) {
						LogError("TeethSLAM::global_optimization: Frame {} Normal Buffer corruption! (vn:{}, size:{})", i, vn, r->get_vNrvs().size());
						anyCorrupted = true;
					}
					// [诊断型加固] 对不同类型的帧进行针对性预检
					if (r->get_type() == ObjectType_POINTIMAGE) {
						PointImage* p = (PointImage*)r;
						if (p->is_enable_vWeight() && p->get_vWeights().size() < (size_t)vn) {
							LogError("TeethSLAM::global_optimization: Frame {} Weight Buffer corruption! (vn:{}, size:{})", i, vn, p->get_vWeights().size());
							anyCorrupted = true;
						}
					}

					if (i < isDel.size() && isDel[i]) {
						deletedFrameIndices.push_back(static_cast<int>(i));
						continue;
					}

					PointImage* cachedPoint = i < historicalPointFrames.size() ? historicalPointFrames[i] : nullptr;
					if (cachedPoint) {
						const int pointVn = cachedPoint->get_vn();
						if (cachedPoint->get_vCoords().size() < static_cast<size_t>(pointVn)) {
							LogError("TeethSLAM::global_optimization: Cached PointImage {} Coords Buffer corruption! (vn:{}, size:{})",
								i, pointVn, cachedPoint->get_vCoords().size());
							anyCorrupted = true;
							continue;
						}
						if (cachedPoint->is_enable_vNormal() && cachedPoint->get_vNrvs().size() < static_cast<size_t>(pointVn)) {
							LogError("TeethSLAM::global_optimization: Cached PointImage {} Normal Buffer corruption! (vn:{}, size:{})",
								i, pointVn, cachedPoint->get_vNrvs().size());
							anyCorrupted = true;
							continue;
						}
						if (cachedPoint->is_enable_vWeight() && cachedPoint->get_vWeights().size() < static_cast<size_t>(pointVn)) {
							LogError("TeethSLAM::global_optimization: Cached PointImage {} Weight Buffer corruption! (vn:{}, size:{})",
								i, pointVn, cachedPoint->get_vWeights().size());
							anyCorrupted = true;
							continue;
						}

						ptsImgs.push_back(cachedPoint);
						++cachedPointFrameCount;
					}
					else {
						pointImageStorage.emplace_back();
						if (RangeImage_convert_to_PointImage(*r, pointImageStorage.back()) != 0) {
							LogError("TeethSLAM::global_optimization: Failed to convert frame {} from RangeImage to PointImage.", i);
							anyCorrupted = true;
							continue;
						}

						ptsImgs.push_back(&pointImageStorage.back());
						++fallbackConvertedCount;
					}

					rts.push_back(r->get_rigidMatrix());
					frameIds.push_back(r->get_id());
					frameRts.push_back(r->get_rigidMatrix().matrixf());
				}

				if (anyCorrupted) {
					LogError("TeethSLAM::global_optimization: Data corruption detected, ABORTING re-fusion to prevent crash.");
					return false;
				}

				auto prepareEndTime = std::chrono::steady_clock::now();
				refusionPrepareMs = elapsed_ms(prepareStartTime);
				const int prepareTimeMs = static_cast<int>(std::chrono::duration_cast<std::chrono::milliseconds>(prepareEndTime - prepareStartTime).count());
				LogInfo(
					"TeethSLAM::global_optimization: Prepared {} surviving frames for re-fusion in {} ms (cachedPointImages={}, fallbackConversions={}).",
					static_cast<int>(ptsImgs.size()),
					prepareTimeMs,
					static_cast<int>(cachedPointFrameCount),
					static_cast<int>(fallbackConvertedCount));

				const bool needCleanRefusion = changedFrameCount > 0 || !deletedFrameIndices.empty();
				if (!needCleanRefusion) {
					LogInfo("TeethSLAM::global_optimization: No meaningful pose change detected. Cloning front volume into background volume instead of re-fusion.");
					*_volumeBehind = *_volumeFront;
					fusedCount = static_cast<int>(ptsImgs.size());
				}
				else {
					int refusionTimeMs = 0;
					cleanRefusionExecuted = true;
					LogInfo(
						"TeethSLAM::global_optimization: Clean re-fusion triggered. survivingFrames={}, changedFrames={}, deletedFrames={}",
						static_cast<int>(ptsImgs.size()),
						changedFrameCount,
						static_cast<int>(deletedFrameIndices.size()));
					auto refusionLoopStart = std::chrono::steady_clock::now();
					RetVal refusionRet = ini_volume_and_fusion_all_frame(ptsImgs, rts, _codeNumSet, refusionTimeMs, nullptr);
					refusionLoopMs = elapsed_ms(refusionLoopStart);
					if (refusionRet != RetVal_OK) {
						LogError(
							"TeethSLAM::global_optimization: Clean re-fusion failed with error code {}.",
							static_cast<int>(refusionRet));
						return false;
					}
					LogInfo(
						"TeethSLAM::global_optimization: Clean re-fusion finished in {} ms for {} surviving frames.",
						refusionTimeMs,
						static_cast<int>(ptsImgs.size()));
					fusedCount = static_cast<int>(ptsImgs.size());
				}
			}

			// [修改] 重融合完成后，清空视锥缓存，强制由于位姿变动带来的重新计算
			auto resetConeStart = std::chrono::steady_clock::now();
			_volumeBehind->_pFusion->reset_pointsCone();
			refusionResetConeMs = elapsed_ms(resetConeStart);

			if (!deletedFrameIndices.empty() && _fusionMgr) {
				auto deleteHistoryStart = std::chrono::steady_clock::now();
				_fusionMgr->delete_Frames_form_record(deletedFrameIndices);
				refusionDeleteHistoryMs = elapsed_ms(deleteHistoryStart);
				LogInfo("TeethSLAM::global_optimization: Removed {} deleted frames from optimization history.", deletedFrameIndices.size());
			}
				
			LogInfo(
				"TeethSLAM::global_optimization: Re-fused {} / {} surviving frames into background volume (originalFrames={}, changedFrames={}, deletedFrames={}).",
				fusedCount,
				static_cast<int>(frameIds.size()),
				static_cast<int>(historicalFrames.size()),
				changedFrameCount,
				deletedCount);
			
			// 使用 get_fusion_data 接口直接获取后台场的最新数据
			mastercontrol::MeshData optimizedData;
			// isMesh=false (获取点云), isFront=false (从后台场获取)
			auto fetchMeshStart = std::chrono::steady_clock::now();
			if (get_fusion_data(optimizedData, true, false)) {
				refusionFetchMeshMs = elapsed_ms(fetchMeshStart);
				if (_globalOptimizationPointCloudCallback) {
					auto callbackStart = std::chrono::steady_clock::now();
					auto& vCoord = std::get<0>(optimizedData);
					auto& vNormal = std::get<2>(optimizedData);
					LogInfo("global_optimization: callback triggered with {} optimized points.", (int)vCoord.size());
					// 直接关联函数对象，避免解引用错误
					if (_globalOptimizationFrameRtCallback) _globalOptimizationFrameRtCallback(frameIds, frameRts);
					_globalOptimizationPointCloudCallback(vCoord, vNormal);
					refusionCallbackMs = elapsed_ms(callbackStart);
				}
			} else {
				refusionFetchMeshMs = elapsed_ms(fetchMeshStart);
				LogWarn("TeethSLAM::global_optimization: get_fusion_data failed for background volume.");
			}
			LogInfo(
				"[PERF] component=refusion event=stage_breakdown prepare_ms={:.3f} refusion_loop_ms={:.3f} reset_cone_ms={:.3f} delete_history_ms={:.3f} fetch_mesh_ms={:.3f} callback_ms={:.3f} clean_refusion={} survivingFrames={} changedFrames={} deletedFrames={}",
				refusionPrepareMs,
				refusionLoopMs,
				refusionResetConeMs,
				refusionDeleteHistoryMs,
				refusionFetchMeshMs,
				refusionCallbackMs,
				cleanRefusionExecuted,
				fusedCount,
				changedFrameCount,
				deletedCount);
		} else {
			LogWarn("TeethSLAM::global_optimization: _volumeBehind not available, skipping point cloud regeneration.");
		}

		return true;
	}
	else {
		// === ContinuousRegistration Path ===
		LogInfo("Using ContinuousRegistration for global optimization");
		
		if (_bufferForFusion)
		{
			// Trigger the actual optimization logic
			if (_forceOptimizationCallback) {
				auto prom = std::make_shared<std::promise<void>>();
				auto fut = prom->get_future();
				
				_forceOptimizationCallback(prom);

				// Synchronous wait with timeout
				int timeout_ms = 30000;  
				int poll_interval_ms = 1000;
				int waited_ms = 0;
				int fresh_ms = 5000;
				bool success = false;

				while (waited_ms < timeout_ms) {
					if (fut.wait_for(std::chrono::milliseconds(poll_interval_ms)) == std::future_status::ready) {
						success = true;
						break;
					}
					waited_ms += poll_interval_ms;
					if (waited_ms % fresh_ms == 0) {
						LogInfo("TeethSLAM::global_optimization: still waiting... ({}ms elapsed)", waited_ms);
					}
				}

				if (!success) {
					LogWarn("TeethSLAM::global_optimization waiting timed out ({}ms)! Proceeding to extract current cloud.", timeout_ms);
				}
				else {
					LogInfo("TeethSLAM::global_optimization finished successfully.");
				}
			}

			// Get only valid points
			int frontCloudNum = _volumeFront ? _volumeFront->_cloudparashow->get_vaild_cloudnum() : -1;
			const auto& allPoints = _volumeFront->_cloudparashow->get_cloud().get_vCoords();
			const auto& allNormals = _volumeFront->_cloudparashow->get_cloud().get_vNrvs();
			int validCount = frontCloudNum > 0 ? frontCloudNum : 0;
			
			std::vector<Eigen::Vector3f> points(allPoints.begin(), allPoints.begin() + std::min(validCount, (int)allPoints.size()));
			std::vector<Eigen::Vector3f> normals(allNormals.begin(), allNormals.begin() + std::min(validCount, (int)allNormals.size()));
			
			if (_globalOptimizationPointCloudCallback) {
				LogInfo("global_optimization: callback triggered with {} valid points and {} valid normals."
					, points.size(), normals.size());
				_globalOptimizationPointCloudCallback(points, normals);
			}
			return true;
		}

		return false;
	}
}

bool TeethSLAM::get_fusion_data(mastercontrol::MeshData& outData, bool isMesh, bool isFront)
{
	if (isFront)
	{//主动获取前台场数据
		if (isMesh)
		{
			outData = _realtimeMC.GetShowDataFullOctreeMesh(_volumeFront->_pFusion->get_fusion_tree());
		}
		else
		{
			// Get only valid points (truncate pre-allocated buffer to actual valid count)
			const auto& allPoints = _volumeFront->_cloudparashow->get_cloud().get_vCoords();
			const auto& allNormals = _volumeFront->_cloudparashow->get_cloud().get_vNrvs();
			int validCount = _volumeFront->_cloudparashow->get_vaild_cloudnum();
			validCount = std::max(0, std::min(validCount, (int)allPoints.size()));
			
			std::get<0>(outData) = std::vector<Eigen::Vector3f>(allPoints.begin(), allPoints.begin() + validCount);
			std::get<2>(outData) = std::vector<Eigen::Vector3f>(allNormals.begin(), allNormals.begin() + std::min(validCount, (int)allNormals.size()));
		}
	}
	else
	{//主动获取后台场数据
		if (isMesh)
		{
			outData = _realtimeMC.GetShowDataFullOctreeMesh(_volumeBehind->_pFusion->get_fusion_tree());
		}
		else
		{
			// Get only valid points (truncate pre-allocated buffer to actual valid count)
			const auto& allPoints = _volumeBehind->_cloudparashow->get_cloud().get_vCoords();
			const auto& allNormals = _volumeBehind->_cloudparashow->get_cloud().get_vNrvs();
			int validCount = _volumeBehind->_cloudparashow->get_vaild_cloudnum();
			validCount = std::max(0, std::min(validCount, (int)allPoints.size()));
			
			std::get<0>(outData) = std::vector<Eigen::Vector3f>(allPoints.begin(), allPoints.begin() + validCount);
			std::get<2>(outData) = std::vector<Eigen::Vector3f>(allNormals.begin(), allNormals.begin() + std::min(validCount, (int)allNormals.size()));
		}
	}
	return true;
}

void TeethSLAM::register_global_optimization_framert_callback(mastercontrol::GlobalOptimizationFrameRtCallbackPtr cb)
{
	_globalOptimizationFrameRtCallback = cb;
}

#include <fstream>

bool TeethSLAM::save_volume_teeth(const std::string& path)
{
	if (_volumeFront && _volumeFront->_pFusion)
	{
		const int rtSize = static_cast<int>(_volumeFront->_rtRecord.size());
		const auto& prevT = _rtToGlobalOfFramePre.get_translation();
		const auto& trackT = _dataForTrack._globalPos.get_translation();
		const auto& treeShift = _volumeFront->_pFusion->get_fusion_tree().get_treeShift();
		LogInfo("TeethSLAM: save_volume_teeth PRE path={} rtRecordSize={} framePreValid={} lastFrameValid={} projectGuidValid={} trackPicId={} prevT=({:.3f},{:.3f},{:.3f}) trackT=({:.3f},{:.3f},{:.3f})",
			path, rtSize, _framePre.count_vaildNum(), _theLastFrame.count_vaildNum(), _projectGuid.count_vaildNum(), _dataForTrack._picId,
			prevT[0], prevT[1], prevT[2],
			trackT[0], trackT[1], trackT[2]);
		LogInfo("TeethSLAM: save_volume_teeth PRE treeShift=({:.3f},{:.3f},{:.3f})", treeShift[0], treeShift[1], treeShift[2]);
		
		// DIAG: Verify mesh extraction before save
		std::tuple<std::vector<Eigen::Vector3f>, std::vector<Eigen::Vector3i>> meshBefore;
		get_fulljaw_meshdata(meshBefore);
		LogInfo("DIAG: save_volume_teeth - mesh before save: V={}, F={}", std::get<0>(meshBefore).size(), std::get<1>(meshBefore).size());
		
		// DIAG: Test raycast with current _projectGuid before save
		if (_hasResumePose || (_volumeFront->_rtRecord.size() > 0)) {
			RigidMatrix testViewPoint = _hasResumePose ? _resumePose : _volumeFront->_rtRecord.back();
			PointImage testReferBefore = _projectGuid;  // Copy structure from _projectGuid to get correct resolution
			testReferBefore.setZero();
			const bool useGuide = (_projectGuid.count_vaildNum() > 0);
			_fusionAttach->raycast_teeth(
				_volumeFront->_pFusion->get_fusion_tree(),
				_projectGuid,
				testViewPoint,
				testReferBefore,
				useGuide,
				_viewBox, _normalRange, _disThread, _rayCastDis);
			LogInfo("DIAG: save_volume_teeth - raycast before save: viewPointT=({:.3f},{:.3f},{:.3f}), projectGuidValid={}, useGuide={}, referValid={}",
				testViewPoint.get_translation()[0], testViewPoint.get_translation()[1], testViewPoint.get_translation()[2],
				_projectGuid.count_vaildNum(), useGuide, testReferBefore.count_vaildNum());
		}
		std::ofstream ofs(path, std::ios::binary);
		if (!ofs.is_open()) {
			std::cout << "[TeethSLAM] Failed to open TSDF file for WRITING: " << path << std::endl;
			return false;
		}
		_volumeFront->_pFusion->save_whole_tree(ofs);
		ofs.close();
		if (!save_pose_state_sidecar(path)) {
			LogWarn("TeethSLAM: Failed to save pose sidecar for {}", path);
		}
		LogInfo("TeethSLAM: save_volume_teeth POST path={} validLeafNum={} fullLeafNum={}",
			path, _volumeFront->_pFusion->get_vaild_leaf_num(), get_fulljaw_leaf_num());
		return true;
	}
	return false;
}

bool TeethSLAM::load_volume_teeth(const std::string& path)
{
	if (_volumeFront && _volumeFront->_pFusion)
	{
		LogInfo("TeethSLAM: load_volume_teeth PRE path={} rtRecordSize={} framePreValid={} lastFrameValid={} projectGuidValid={} trackPicId={}",
			path, static_cast<int>(_volumeFront->_rtRecord.size()), _framePre.count_vaildNum(), _theLastFrame.count_vaildNum(),
			_projectGuid.count_vaildNum(), _dataForTrack._picId);
		std::ifstream ifs(path, std::ios::binary);
		if (!ifs.is_open()) {
			std::cout << "[TeethSLAM] Failed to open TSDF file for READING: " << path << std::endl;
			return false;
		}
		_volumeFront->_pFusion->read_whole_tree(ifs);
		ifs.close();
		LogInfo("TeethSLAM: TSDF tree loaded from {}. validLeafNumAfterLoad={}, fullLeafNumAfterLoad={}",
			path, _volumeFront->_pFusion->get_vaild_leaf_num(), get_fulljaw_leaf_num());
		LogInfo("TeethSLAM: load_volume_teeth sidecar load begin for {}", path);
		if (!load_pose_state_sidecar(path)) {
			_hasResumePose = false;
		}
		LogInfo("TeethSLAM: load_volume_teeth sidecar load end for {} (hasResumePose={})", path, _hasResumePose);
		const auto& treeShift = _volumeFront->_pFusion->get_fusion_tree().get_treeShift();
		LogInfo("TeethSLAM: load_volume_teeth POST path={} rtRecordSize={} hasResumePose={} resumePoseT=({:.3f},{:.3f},{:.3f}) framePreValid={} lastFrameValid={} projectGuidValid={} trackPicId={}",
			path, static_cast<int>(_volumeFront->_rtRecord.size()), _hasResumePose,
			_resumePose.get_translation()[0], _resumePose.get_translation()[1], _resumePose.get_translation()[2],
			_framePre.count_vaildNum(), _theLastFrame.count_vaildNum(), _projectGuid.count_vaildNum(), _dataForTrack._picId);
		LogInfo("TeethSLAM: load_volume_teeth POST treeShift=({:.3f},{:.3f},{:.3f})", treeShift[0], treeShift[1], treeShift[2]);
		
		// DIAG: Verify mesh extraction after load
		std::tuple<std::vector<Eigen::Vector3f>, std::vector<Eigen::Vector3i>> meshAfter;
		get_fulljaw_meshdata(meshAfter);
		LogInfo("DIAG: load_volume_teeth - mesh after load: V={}, F={}", std::get<0>(meshAfter).size(), std::get<1>(meshAfter).size());
		
		// DIAG: Test raycast with current _projectGuid after load
		if (_hasResumePose) {
			RigidMatrix testViewPoint = _resumePose;
			PointImage testReferAfter = _projectGuid;  // Copy structure from _projectGuid to get correct resolution
			testReferAfter.setZero();
			const bool useGuide = (_projectGuid.count_vaildNum() > 0);
			_fusionAttach->raycast_teeth(
				_volumeFront->_pFusion->get_fusion_tree(),
				_projectGuid,
				testViewPoint,
				testReferAfter,
				useGuide,
				_viewBox, _normalRange, _disThread, _rayCastDis);
			LogInfo("DIAG: load_volume_teeth - raycast after load: viewPointT=({:.3f},{:.3f},{:.3f}), projectGuidValid={}, useGuide={}, referValid={}",
				testViewPoint.get_translation()[0], testViewPoint.get_translation()[1], testViewPoint.get_translation()[2],
				_projectGuid.count_vaildNum(), useGuide, testReferAfter.count_vaildNum());
		}
		
		return true;
	}

 	return false;
 }

bool TeethSLAM::clear_tsdf_volume()
{
	if (_volumeFront && _volumeFront->_pFusion)
	{
		LogInfo("TeethSLAM: clear_tsdf_volume PRE validLeafNum={} fullLeafNum={} rtRecordSize={} framePreValid={} lastFrameValid={} projectGuidValid={}",
			_volumeFront->_pFusion->get_vaild_leaf_num(), get_fulljaw_leaf_num(), static_cast<int>(_volumeFront->_rtRecord.size()),
			_framePre.count_vaildNum(), _theLastFrame.count_vaildNum(), _projectGuid.count_vaildNum());
		_volumeFront->_pFusion->clear();
		LogInfo("TeethSLAM: clear_tsdf_volume POST validLeafNum={} fullLeafNum={} rtRecordSize={}",
			_volumeFront->_pFusion->get_vaild_leaf_num(), get_fulljaw_leaf_num(), static_cast<int>(_volumeFront->_rtRecord.size()));
		return true;
	}
	return false;
}

bool TeethSLAM::save_pose_state_sidecar(const std::string& tsdfPath)
{
	try {
		nlohmann::json j;
		j["version"] = 1;
		j["rtRecordSize"] = static_cast<int>(_volumeFront ? _volumeFront->_rtRecord.size() : 0);

		RigidMatrix pose;
		pose.set_identity();
		const char* poseSource = "identity";
		RigidMatrix rtRecordPose;
		rtRecordPose.set_identity();
		if (_volumeFront && !_volumeFront->_rtRecord.empty()) {
			rtRecordPose = _volumeFront->_rtRecord.back();
			pose = rtRecordPose;
			poseSource = "rtRecord.back";
		}
		if (_framePre.count_vaildNum() > 0) {
			pose = _rtToGlobalOfFramePre;
			poseSource = "framePre";
		}
		// Load-only jaw has neither rtRecord nor framePre. Keep persisted resume pose
		// instead of writing back identity, otherwise both jaws collapse to same pose.
		if (poseSource == std::string("identity") && _hasResumePose) {
			pose = _resumePose;
			poseSource = "resumePose";
		}
		const auto& poseT = pose.get_translation();
		const auto& rtRecordT = rtRecordPose.get_translation();
		const auto& prevT = _rtToGlobalOfFramePre.get_translation();
		const auto& trackT = _dataForTrack._globalPos.get_translation();
		const double sidecarVsRtRecord = (poseT - rtRecordT).norm();
		const double prevVsRtRecord = (prevT - rtRecordT).norm();
		LogInfo("TeethSLAM: Saving pose sidecar for {} with source={}, framePreValid={}, lastFrameValid={}, projectGuidValid={}, rtRecordSize={}, trackPicId={}, savedPoseT=({:.3f},{:.3f},{:.3f}), prevT=({:.3f},{:.3f},{:.3f}), trackT=({:.3f},{:.3f},{:.3f}), rtRecordBackT=({:.3f},{:.3f},{:.3f}), savedVsRtRecord={:.3f}, prevVsRtRecord={:.3f}",
			tsdfPath, poseSource, _framePre.count_vaildNum(), _theLastFrame.count_vaildNum(), _projectGuid.count_vaildNum(),
			static_cast<int>(_volumeFront ? _volumeFront->_rtRecord.size() : 0), _dataForTrack._picId,
			poseT[0], poseT[1], poseT[2],
			prevT[0], prevT[1], prevT[2],
			trackT[0], trackT[1], trackT[2],
			rtRecordT[0], rtRecordT[1], rtRecordT[2],
			sidecarVsRtRecord, prevVsRtRecord);

		Eigen::Matrix4f m = pose.matrixf();
		std::vector<float> lastPose(16, 0.0f);
		for (int r = 0; r < 4; ++r) {
			for (int c = 0; c < 4; ++c) {
				lastPose[r * 4 + c] = m(r, c);
			}
		}
		j["lastPose"] = lastPose;

		const std::string sidecarPath = tsdfPath + ".state.json";
		std::ofstream ofs(sidecarPath, std::ios::out | std::ios::trunc);
		if (!ofs.is_open()) {
			return false;
		}
		ofs << j.dump(2);
		return true;
	}
	catch (const std::exception& e) {
		LogWarn("TeethSLAM: save_pose_state_sidecar exception: {}", e.what());
		return false;
	}
}

bool TeethSLAM::load_pose_state_sidecar(const std::string& tsdfPath)
{
	try {
		const std::string sidecarPath = tsdfPath + ".state.json";
		if (!std::filesystem::exists(sidecarPath)) {
			LogWarn("TeethSLAM: Pose sidecar not found: {}", sidecarPath);
			return false;
		}

		std::ifstream ifs(sidecarPath, std::ios::in);
		if (!ifs.is_open()) {
			return false;
		}

		nlohmann::json j;
		ifs >> j;

		if (!j.contains("lastPose") || !j["lastPose"].is_array() || j["lastPose"].size() != 16) {
			LogWarn("TeethSLAM: Invalid pose sidecar format: {}", sidecarPath);
			return false;
		}

		Eigen::Matrix4f m = Eigen::Matrix4f::Identity();
		for (int r = 0; r < 4; ++r) {
			for (int c = 0; c < 4; ++c) {
				m(r, c) = j["lastPose"][r * 4 + c].get<float>();
			}
		}

		_resumePose.set_rotation(m.block<3, 3>(0, 0).cast<double>());
		_resumePose.set_translation(m.block<3, 1>(0, 3).cast<double>());
		_hasResumePose = true;
		LogInfo("TeethSLAM: Loaded pose sidecar stats for {} trackPicId={} rtRecordSize={} resumePoseT=({:.3f},{:.3f},{:.3f})",
			tsdfPath,
			_dataForTrack._picId,
			static_cast<int>(_volumeFront ? _volumeFront->_rtRecord.size() : 0),
			_resumePose.get_translation()[0], _resumePose.get_translation()[1], _resumePose.get_translation()[2]);
		LogInfo("TeethSLAM: Loaded persisted pose sidecar for resume from {}", sidecarPath);
		return true;
	}
	catch (const std::exception& e) {
		LogWarn("TeethSLAM: load_pose_state_sidecar exception: {}", e.what());
		return false;
	}
}

bool TeethSLAM::get_resume_pose(Eigen::Matrix4f& pose) const
{
	if (!_hasResumePose)
	{
		return false;
	}

	pose = _resumePose.matrixf();
	return true;
}

void TeethSLAM::prepare_resume_after_load()
{
	LogInfo("TeethSLAM: prepare_resume_after_load START. framePreValid={}, lastFrameValid={}, projectGuidValid={}",
		_framePre.count_vaildNum(), _theLastFrame.count_vaildNum(), _projectGuid.count_vaildNum());
	LogInfo("TeethSLAM: prepare_resume_after_load PRE rtRecordSize={} trackPicId={} trackT=({:.3f},{:.3f},{:.3f}) prevT=({:.3f},{:.3f},{:.3f})",
		static_cast<int>(_volumeFront ? _volumeFront->_rtRecord.size() : 0), _dataForTrack._picId,
		_dataForTrack._globalPos.get_translation()[0], _dataForTrack._globalPos.get_translation()[1], _dataForTrack._globalPos.get_translation()[2],
		_rtToGlobalOfFramePre.get_translation()[0], _rtToGlobalOfFramePre.get_translation()[1], _rtToGlobalOfFramePre.get_translation()[2]);
	_bufferCurrentFrame.ClearAll();
	std::shared_ptr<ScanData> emptyPtr(NULL);
	_bufferCurrentFrame.PushBackEv(emptyPtr);
	_bufferCurrentFrame.PushBackEv(emptyPtr);
	LogInfo("TeethSLAM: prepare_resume_after_load injected poison pills.");

	if (_trackThread) {
		LogInfo("TeethSLAM: prepare_resume_after_load waiting track thread join.");
		_trackThread->join();
		delete _trackThread;
		_trackThread = nullptr;
		LogInfo("TeethSLAM: prepare_resume_after_load track thread joined.");
	}

	if (_bufferForFusion) _bufferForFusion->put(NULL);
	if (_bufferForShow) _bufferForShow->put(NULL);

	if (_getShowThread) {
		LogInfo("TeethSLAM: prepare_resume_after_load waiting show thread join.");
		_getShowThread->join();
		delete _getShowThread;
		_getShowThread = nullptr;
		LogInfo("TeethSLAM: prepare_resume_after_load show thread joined.");
	}
	
	if (_bufferForShow) {
		delete _bufferForShow;
		_bufferForShow = nullptr;
	}
	if (_bufferForFusion) {
		delete _bufferForFusion;
		_bufferForFusion = nullptr;
	}
	
	if (_volumeFront && _volumeFront->_rtRecord.size() > 0) {
		LogInfo("TeethSLAM: Preserving RT records after TSDF load. rtRecordSize={}",
			static_cast<int>(_volumeFront->_rtRecord.size()));
	}
	LogInfo("TeethSLAM: Preserving _projectGuid after TSDF load. projectGuidValid={}", _projectGuid.count_vaildNum());
	LogInfo("TeethSLAM: prepare_resume_after_load stats framePreValid={}, lastFrameValid={}, projectGuidValid={}",
		_framePre.count_vaildNum(), _theLastFrame.count_vaildNum(), _projectGuid.count_vaildNum());
	
	_resumeFromLoad = true;
	_isFirstFrameForFusionTrack = true;
	LogInfo("TeethSLAM: prepare_resume_after_load POST rtRecordSize={} resumeFromLoad={} hasResumePose={} trackPicId={} trackT=({:.3f},{:.3f},{:.3f}) resumePoseT=({:.3f},{:.3f},{:.3f})",
		static_cast<int>(_volumeFront ? _volumeFront->_rtRecord.size() : 0), _resumeFromLoad, _hasResumePose, _dataForTrack._picId,
		_dataForTrack._globalPos.get_translation()[0], _dataForTrack._globalPos.get_translation()[1], _dataForTrack._globalPos.get_translation()[2],
		_resumePose.get_translation()[0], _resumePose.get_translation()[1], _resumePose.get_translation()[2]);
	LogInfo("TeethSLAM: Prepared resume after TSDF load. Next frame will be treated as new start point.");
}


