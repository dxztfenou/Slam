#include "FusionAlgoManagerTeeth.h"
#include "FusionTrackInterface.h"
#include "RangeImage.h"
#include "Log.h"
#include <functional>
#include <vector>
#include <set>
#include <future>
#include <cmath>
#include "TeethSlam.h" // Required for casting _pFusionTrack and calling methods

static std::shared_ptr<PointImage> make_owned_point_image(PointImage* pImg, const ptrScanData& frameOwner)
{
	if (frameOwner && pImg) {
		return std::shared_ptr<PointImage>(frameOwner, pImg);
	}
	return std::shared_ptr<PointImage>();
}

static bool perf_shape_watch_frame(int frameId)
{
	return frameId == 585 || frameId == 590 || frameId == 598 || frameId == 608 || frameId == 615
		|| frameId == 623 || frameId == 624 || frameId == 626 || frameId == 628 || frameId == 640;
}

static int count_valid_coords(const Cloud& cloud)
{
	int valid = 0;
	for (int i = 0; i < cloud.get_vn(); ++i) {
		const auto& p = cloud.get_vCoord(i);
		if (std::fabs(p[2]) > 1e-6f && !std::isnan(p[2])) {
			++valid;
		}
	}
	return valid;
}

static void log_point_range_shape_summary(const char* tag, int frameId, const PointImage& pointImg, const RangeImage& rangeImg, const RigidMatrix& rt)
{
	Eigen::Vector3f pMin, pMax, rMin, rMax;
	pointImg.get_boundBox(pMin, pMax);
	rangeImg.get_boundBox(rMin, rMax);
	const auto t = rt.get_translation();
	LogInfo(
		"[PERF][SHAPE] {} frameId={} pointValid={} rangeValid={} pointBoxMin=({:.3f},{:.3f},{:.3f}) pointBoxMax=({:.3f},{:.3f},{:.3f}) rangeBoxMin=({:.3f},{:.3f},{:.3f}) rangeBoxMax=({:.3f},{:.3f},{:.3f}) rtT=({:.3f},{:.3f},{:.3f})",
		tag,
		frameId,
		pointImg.count_vaildNum(),
		count_valid_coords(rangeImg),
		pMin.x(), pMin.y(), pMin.z(),
		pMax.x(), pMax.y(), pMax.z(),
		rMin.x(), rMin.y(), rMin.z(),
		rMax.x(), rMax.y(), rMax.z(),
		 t.x(), t.y(), t.z());
}

FusionAlgoManagerTeeth::FusionAlgoManagerTeeth()
{
	_isIni = false;

	_fusionTrackWorker = nullptr;
	_addFrameWorker = nullptr;
	_poseFusionWorker = nullptr;

	_fusionTrackThread = nullptr;
	_addFrameThread = nullptr;

	_pFusionTrack = nullptr;
	_isScanPlant = false;
	_groupId = UINT32_MAX;

	//配置默认cb函数，以免未分配时崩溃 // zhou_realTimeDebuging1105
	_successCallBack = [](ptrScanData) {};
	_failCallBack = [](ptrScanData) {};
}

FusionAlgoManagerTeeth::~FusionAlgoManagerTeeth()
{
	release();
}

bool FusionAlgoManagerTeeth::is_algorithim_initialized() const
{
	return _isIni;
}

bool FusionAlgoManagerTeeth::ini(FusionParIScan* fusionPar)
{
	FusionParIScan* pFusionParam = fusionPar;

	_deleteIsLandPar = pFusionParam->get_deleteIsLandPara();
	_realTimeRegPar = pFusionParam->get_realTimeRegPar();

	_fusionTrackWorker = new FusionTrackWorker(this);
	_addFrameWorker = new AddFrameWorker(this);
	_poseFusionWorker = new PoseFusionWorker(this);

	if (!pFusionParam->is_leagal()) {
		return false;
	}

	_commonParam = pFusionParam->get_common_param();
	_fusionParam = pFusionParam->get_fusion_param();
	_trackParam = pFusionParam->get_track_param();

	//创建算法库句柄
	_pFusionTrack = fusion_and_track_ini_teeth(_commonParam, _trackParam, _fusionParam);

	if (_pFusionTrack) {
		// Set self as fusion manager reference in TeethSLAM
		// This is critical for TeethScanOptDirectImpl to access historical frames
		static_cast<TeethSLAM*>(_pFusionTrack)->set_fusion_manager(this);
	}

	//设置算法回调
	set_fusion_success_call_back_teeth(_pFusionTrack,
		bind(&FusionTrackWorker::success_fusion_callBack, _fusionTrackWorker, std::placeholders::_1));

	set_fusion_fail_call_back_teeth(_pFusionTrack,
		bind(&FusionTrackWorker::fail_fusion_callBack, _fusionTrackWorker, std::placeholders::_1));

    // Register force optimization callback to link TeethSLAM request to PoseFusionWorker
    set_force_optimization_call_back_teeth(_pFusionTrack, [this](std::shared_ptr<std::promise<void>> prom) {
        if (_poseFusionWorker) {
            _poseFusionWorker->force_global_optimization(prom);
        } else {
			// If worker is missing, don't block
			if (prom) prom->set_value();
		}
    });

	_isIni = true;

	return true;
}

bool FusionAlgoManagerTeeth::release()
{
	_isIni = false;

	//1) 若有运行中的线程，先将其停止并等待其退出，避免 join 阻塞或库句柄重置时死锁
	if (_fusionTrackThread != nullptr || _addFrameThread != nullptr) {
		stop_scan_i();
	}

	//2)释放算法库句柄（在所有并行任务停止后）
	if (_pFusionTrack) {
		//置空库内回调，避免reset期间触发业务回调造成互等
		set_fusion_success_call_back_teeth(_pFusionTrack, [](ptrScanData) {});
		set_fusion_fail_call_back_teeth(_pFusionTrack, [](ptrScanData) {});

		// 显式暂停，并等待进入暂停态。注：实测需要等待20ms左右，具体原因未知
		fusion_parallel_pause_teeth(_pFusionTrack);//显式暂停
		bool isPaused = false;
		int waitCnt = 0;
		do {
			get_fusion_scan_state_teeth(_pFusionTrack, isPaused);
			if (!isPaused) {
				std::this_thread::sleep_for(std::chrono::milliseconds(5));
			}
		} while (!isPaused && ++waitCnt < 20/*最多等100ms*/);

		if (fusion_reset_parallel_teeth(_pFusionTrack) != 0) {
			return false;
		}

		if (fusiontrack_release_teeth(_pFusionTrack) != 0) {
			return false;
		}

		_pFusionTrack = nullptr;
	}

	//3) 删除 worker 对象（线程已结束，不会再访问这些对象）
	if (_fusionTrackWorker) {
		delete _fusionTrackWorker;
		_fusionTrackWorker = nullptr;
	}

	if (_addFrameWorker) {
		delete _addFrameWorker;
		_addFrameWorker = nullptr;
	}

	if (_poseFusionWorker) {
		delete _poseFusionWorker;
		_poseFusionWorker = nullptr;
	}

	//4) 清理临时资源
	{
		std::lock_guard<std::recursive_mutex> lock(_mtxForRangeImgs);
		_historyFrames.clear();
	}

	return true;
}

bool FusionAlgoManagerTeeth::wait_for_processing(int timeout_ms)
{
	if (!_fusionTrackWorker) return true;

	auto start = std::chrono::steady_clock::now();

	while (true) {
		// Finish 只要求前台主链进入稳定态，不追求像 Stop() 一样的绝对排空。
		// 1. AddFrameWorker 必须完全空闲，而不只是输入缓冲区为空。
		// 否则会出现最后一帧已从队列取出、但仍在处理中时被误判为排空完成。
		bool isAddFrameIdle = _addFrameWorker->is_idle();

		// 2. FusionTrackWorker input buffer must be empty
		bool isFusionBufferEmpty = true;
		if (_fusionBuffer) {
			isFusionBufferEmpty = (_fusionBuffer->get_data_size() == 0);
		}

		// 3. ActiveCount 仅作为诊断项保留，不再作为 Finish 的硬门槛。
		int activeCount = _fusionTrackWorker->get_pending_frames();

		if (isAddFrameIdle && isFusionBufferEmpty) {
			LogInfo("Finish Wait: Front pipeline drained. ActiveCount={} (diagnostic only)", activeCount);
			return true;
		}

		if (timeout_ms >= 0) {
			auto now = std::chrono::steady_clock::now();
			// [DEBUG] Log status every 1s if stuck
			static auto lastLog = now;
			if (std::chrono::duration_cast<std::chrono::milliseconds>(now - lastLog).count() > 1000) {
				LogInfo("Finish Wait: AFIdle={} FBuffEmpty={} ActiveCount={}",
					isAddFrameIdle, isFusionBufferEmpty, activeCount);
				lastLog = now;
			}

			if (std::chrono::duration_cast<std::chrono::milliseconds>(now - start).count() > timeout_ms) {
				LogInfo("SlamInterface---> Finish: Front pipeline drain timed out.");
				return false;
			}
		}

		std::this_thread::sleep_for(std::chrono::milliseconds(10));
	}
}

void FusionAlgoManagerTeeth::fusion_start()
{
	std::lock_guard<std::mutex> lockGuard(_mtxForReq);

	//检查状态
	if (!is_algorithim_initialized()) {
		return;
	}

	if (_poseFusionWorker == nullptr)
		_poseFusionWorker = new PoseFusionWorker(this);

	if (_fusionBuffer == nullptr) {
		_fusionBuffer = std::make_unique<SlamBuffer<ScanData>>(5);
	}

	_fusionBuffer->ini(5);

	//开始时，需要判断是否有锁定区域，如果有，扫描期间禁止前后场切换
	_poseFusionWorker->enable_back_field_fusion(_fusionTrackWorker->check_lockArea_exist() == false);
	_addFrameWorker->set_stop(false);

	if (!_fusionTrackThread) {
		_fusionTrackThread = new std::thread([this]() { _fusionTrackWorker->fusion_operator(); });
	}

	if (!_addFrameThread) {
		_addFrameThread = new std::thread([this]() { _addFrameWorker->addFrame_operator(); });
	}

	fusion_parallel_start_teeth(_pFusionTrack);
}

void FusionAlgoManagerTeeth::fusion_pause()
{
	std::lock_guard<std::mutex> lockGuard(_mtxForReq);
	if (_pauseResumeState == PauseResumeState::Paused || _pauseResumeState == PauseResumeState::PauseOptimizing) {
		LogInfo("FusionAlgoManagerTeeth: Pause request ignored because system is already paused or optimizing.");
		return;
	}
	_pauseResumeState = PauseResumeState::PauseOptimizing;
	if (pause_and_commit_optimization_i()) {
		_pauseResumeState = PauseResumeState::Paused;
	}
	else {
		// 若优化失败，保持前台已暂停但生命周期仍回退到 Paused，避免外部误触发二次开始/停止混乱。
		_pauseResumeState = PauseResumeState::Paused;
	}
}

void FusionAlgoManagerTeeth::fusion_resume()
{
	std::lock_guard<std::mutex> lockGuard(_mtxForReq);
	if (_pauseResumeState != PauseResumeState::Paused) {
		LogInfo("FusionAlgoManagerTeeth: Resume request ignored because system is not in paused state.");
		return;
	}

	restart_scan_i();
	_pauseResumeState = PauseResumeState::Running;

	LogInfo("FusionAlgoManagerTeeth: Resumed scanning.");
}

void FusionAlgoManagerTeeth::fusion_end()
{
	std::lock_guard<std::mutex> lockGuard(_mtxForReq);
	if (!is_algorithim_initialized()) {
		return;
	}
    
	stop_scan_i();
}

void FusionAlgoManagerTeeth::reset_scan()
{
	std::lock_guard<std::mutex> lockGuard(_mtxForReq);

	if (_poseFusionWorker != nullptr) {
		delete _poseFusionWorker;
		_poseFusionWorker = nullptr;
	}

	reset_scan_i();

	if (_fusionTrackWorker) {
		_fusionTrackWorker->reset_ReFusion();
	}

	stop_scan_i();

	return;
}

bool FusionAlgoManagerTeeth::load_data(LoadDataTeeth* pLoadData)
{
	std::lock_guard<std::mutex> lockGuard(_mtxForReq);
	LoadDataTeeth* loadData = pLoadData;

	if (loadData->isClearField) {
		if (!reset_scan_i()) {
			return false;
		}
	}

	if (_poseFusionWorker != nullptr) {
		delete _poseFusionWorker;
		_poseFusionWorker = nullptr;
	}
	_poseFusionWorker = new PoseFusionWorker(this);
	_poseFusionWorker->enable_back_field_fusion(false);
	_poseFusionWorker->load_frames_From_Group(loadData);

	update_scanMesh_i(true);
	update_scanCloud_i();

	if (_fusionTrackWorker == nullptr) {
		_fusionTrackWorker = new FusionTrackWorker(this);
	}

	return true;
}

void FusionAlgoManagerTeeth::update_scanMesh(bool isDelIsland)
{
	std::lock_guard<std::mutex> lockGuard(_mtxForReq);
	update_scanMesh_i(isDelIsland);
}

void FusionAlgoManagerTeeth::update_scanCloud()
{
	std::lock_guard<std::mutex> lockGuard(_mtxForReq);
	update_scanCloud_i();
}

void FusionAlgoManagerTeeth::pause_scan_i()
{
	if (_poseFusionWorker) {
		_poseFusionWorker->enable_back_field_fusion(false);
	}

	if (_fusionTrackWorker) {
		_fusionTrackWorker->pause_fusion();
		while (!_fusionTrackWorker->is_pause_fusion())
		{
			std::this_thread::sleep_for(std::chrono::milliseconds(5));
		}
	}

	if (_poseFusionWorker) {
		_poseFusionWorker->switch_scan_fields_ifNeeded();
	}
}

bool FusionAlgoManagerTeeth::pause_and_commit_optimization_i()
{
	if (!_pFusionTrack) {
		LogWarn("FusionAlgoManagerTeeth: pause_and_commit_optimization_i skipped because fusion track is null.");
		return false;
	}

	pause_scan_i();

	// 冻结 ContinuousRegistration 后台线程，防止 DirectImpl 优化期间
	// 后台线程继续执行 deal_next 循环产生干扰。
	if (_poseFusionWorker) {
		_poseFusionWorker->pause_regist_worker();
	}

	std::lock_guard<std::recursive_mutex> rangeLock(_mtxForRangeImgs);
	bool oldMode = _useTeethScanOptDirectImpl;
	set_optimization_mode(true);
	LogInfo("FusionAlgoManagerTeeth: Pause lifecycle entering DirectImpl optimization path.");

	bool ret = fusion_global_optimization(_pFusionTrack);

	// 全局优化成功后，将后台场（优化后重融合的结果）交换到前台场，
	// 使前台显示数据反映优化后的位姿。交换后原前台场被清空变为新的后台场。
	if (ret) {
		static_cast<TeethSLAM*>(_pFusionTrack)->switch_volume_point();
		LogInfo("FusionAlgoManagerTeeth: Front/back volume pointers swapped after DirectImpl optimization.");
	}

	set_optimization_mode(oldMode);

	// Pause 事务完成后刷新当前暂停态的展示数据，但不重新启动扫描。
	update_scanMesh_i();
	update_scanCloud_i();

	if (ret) {
		LogInfo("FusionAlgoManagerTeeth: Pause optimization committed successfully while staying paused.");
	}
	else {
		LogWarn("FusionAlgoManagerTeeth: Pause optimization failed while staying paused.");
	}
	return ret;
}

void FusionAlgoManagerTeeth::restart_scan_i()
{
	// 恢复后台配准线程
	if (_poseFusionWorker) {
		_poseFusionWorker->resume_regist_worker();
	}

	_fusionTrackWorker->enable_reSynchDeltaInfo();
	_fusionTrackWorker->start_fusion();
}

void FusionAlgoManagerTeeth::stop_scan_i()
{
	if (_poseFusionWorker || _fusionTrackWorker || _addFrameWorker ||
		_fusionTrackThread || _addFrameThread) {
		if (_fusionTrackWorker) {
			LogInfo("Calling _fusionTrackWorker->end_fusion(true)...");
			_fusionTrackWorker->end_fusion(true);
			LogInfo("_fusionTrackWorker->end_fusion(true) returned");
		}
		if (_addFrameWorker) {
			LogInfo("Calling _addFrameWorker->set_stop(true)...");
			_addFrameWorker->set_stop(true);
			LogInfo("_addFrameWorker->set_stop(true) returned");
		}
	}

	if (_fusionTrackThread)
	{
		LogInfo("Joining _fusionTrackThread...");
		_fusionTrackThread->join();
		delete _fusionTrackThread;
		_fusionTrackThread = nullptr;
		LogInfo("_fusionTrackThread joined");
	}

	if (_addFrameThread)
	{
		LogInfo("Joining _addFrameThread...");
		_addFrameThread->join();
		delete _addFrameThread;
		_addFrameThread = nullptr;
		LogInfo("_addFrameThread joined");
	}

	//线程已退出，读取一次最终数据避免并发
	update_scanMesh_i();
	update_scanCloud_i();

	if (_poseFusionWorker != nullptr)
	{
		delete _poseFusionWorker;
		_poseFusionWorker = nullptr;
	}
	LogInfo("FusionAlgoManagerTeeth::stop_scan_i finished");
}

void FusionAlgoManagerTeeth::update_scanMesh_i(bool isDelIsland)
{
	_fusionTrackWorker->get_scan_mesh(nullptr, _pointsWeight, isDelIsland);
}

void FusionAlgoManagerTeeth::record_track_result(PointImage* pImg, RigidMatrix rt, int frameId)
{
	record_track_result(pImg, rt, frameId, ptrScanData());
}

void FusionAlgoManagerTeeth::record_track_result(PointImage* pImg, RigidMatrix rt, int frameId, ptrScanData frameOwner)
{
	std::lock_guard<std::recursive_mutex> lock(_mtxForRangeImgs);
	if (!pImg) {
		LogWarn("FusionAlgoManagerTeeth::record_track_result skipped because input PointImage is null.");
		return;
	}
	
	// [修复] 输入端去重 (Input Pollution Fix)
	// 检查该帧 ID 是否已经记录，防止由于前端重复分发导致的帧计数膨胀
	if (_recordedFrameIds.count(frameId)) {
		return;
	}

	auto rangeImg = std::make_unique<RangeImage>();
	PointImage_convert_to_RangeImage(*pImg, *rangeImg);
	
	rangeImg->set_rigidMatrix(rt);
	auto finderExtra = std::make_shared<FinderForRangeImage::ImageExtraInfo>(5);
	finderExtra->add_frame(rangeImg.get());
	std::shared_ptr<PointImage> pointImg = make_owned_point_image(pImg, frameOwner);
	if (!pointImg) {
		pointImg = std::make_shared<PointImage>(*pImg);
		pointImg->set_rt(rt);
	}
	if (perf_shape_watch_frame(frameId)) {
		log_point_range_shape_summary("record_track_result", frameId, *pImg, *rangeImg, rt);
	}

	HistoricalFrameRecord record;
	record.frameId = frameId;
	record.range = std::move(rangeImg);
	record.pointForRefusion = std::move(pointImg);
	record.finderExtra = std::move(finderExtra);
	_historyFrames.push_back(std::move(record));
	_recordedFrameIds.insert(frameId); // 标记 ID 已录入
}

bool FusionAlgoManagerTeeth::get_scan_result(ScanResultDataTeeth* resultData)
{
	if (!resultData) {
		return false;
	}

	ScanResultDataTeeth* resultDataTeeth = resultData;
	const auto& needReslutList = resultDataTeeth->get_result_list();
	for (const auto& iter : needReslutList) {
		switch (iter) {
		case  ScanResultData::resultType::showCloud:
			resultDataTeeth->get_scanCloud() = &get_scanCloud();
			break;
		case ScanResultData::resultType::deltaRtOfRealReg:
			resultDataTeeth->get_deltaRtOfRealReg() = &get_deltaRts_of_regist();
			break;
		case ScanResultData::resultType::cloudOfField:
			update_scanCloud();
			resultDataTeeth->get_scanCloud() = &get_scanCloud();
			break;
		default:
			break;
		}
	}

	return true;
}

std::vector<RigidMatrix> FusionAlgoManagerTeeth::get_deltaRts_of_regist()
{
	if (_poseFusionWorker) {
		return _poseFusionWorker->get_deltaRts_of_regist();
	}

	static const std::vector<RigidMatrix> empty;
	return empty;
}

void FusionAlgoManagerTeeth::get_record_track_result(std::vector<RangeImage*>& rgImgs)
{
	std::lock_guard<std::recursive_mutex> lock(_mtxForRangeImgs);
	rgImgs.clear();
	rgImgs.reserve(_historyFrames.size());
	for (auto& record : _historyFrames) {
		rgImgs.push_back(record.range.get());
	}
}

void FusionAlgoManagerTeeth::get_record_track_result(std::vector<RangeImage*>& rgImgs, std::vector<PointImage*>& ptImgs)
{
	std::lock_guard<std::recursive_mutex> lock(_mtxForRangeImgs);
	rgImgs.clear();
	ptImgs.clear();
	rgImgs.reserve(_historyFrames.size());
	ptImgs.reserve(_historyFrames.size());
	for (auto& record : _historyFrames) {
		rgImgs.push_back(record.range.get());
		ptImgs.push_back(record.pointForRefusion.get());
	}
}

void FusionAlgoManagerTeeth::get_record_track_result(std::vector<RangeImage*>& rgImgs, std::vector<PointImage*>& ptImgs, FinderForRangeImage::ImageExtraInfo& extraInfo)
{
	std::lock_guard<std::recursive_mutex> lock(_mtxForRangeImgs);
	rgImgs.clear();
	ptImgs.clear();
	int finderExtraRecordCount = 0;
	extraInfo = FinderForRangeImage::ImageExtraInfo(extraInfo.simpleRate > 0 ? extraInfo.simpleRate : 5);
	rgImgs.reserve(_historyFrames.size());
	ptImgs.reserve(_historyFrames.size());
	for (auto& record : _historyFrames) {
		rgImgs.push_back(record.range.get());
		ptImgs.push_back(record.pointForRefusion.get());
		if (record.finderExtra) {
			++finderExtraRecordCount;
			if (record.finderExtra->simpleRate > 0) {
				extraInfo.simpleRate = record.finderExtra->simpleRate;
			}
			for (const auto& map : *record.finderExtra->m_indexMaps) {
				extraInfo.m_indexMaps->push_back(map);
			}
			for (const auto& box : *record.finderExtra->m_localBoxs) {
				extraInfo.m_localBoxs->push_back(box);
			}
			for (const auto& center : *record.finderExtra->m_centers) {
				extraInfo.m_centers->push_back(center);
			}
			for (const auto& radius : *record.finderExtra->m_radius) {
				extraInfo.m_radius->push_back(radius);
			}
			for (const auto& camDir : *record.finderExtra->m_camDir) {
				extraInfo.m_camDir->push_back(camDir);
			}
			for (const auto& gbuf : *record.finderExtra->m_gBuf) {
				extraInfo.m_gBuf->push_back(gbuf);
			}
		}
	}
	LogInfo("[PERF][EXTRA] historyFrames={} pointFrames={} finderExtraRecords={} maps={} boxs={} centers={} radius={} camDir={} gBuf={} simpleRate={}",
		static_cast<int>(rgImgs.size()),
		static_cast<int>(ptImgs.size()),
		finderExtraRecordCount,
		static_cast<int>(extraInfo.m_indexMaps->size()),
		static_cast<int>(extraInfo.m_localBoxs->size()),
		static_cast<int>(extraInfo.m_centers->size()),
		static_cast<int>(extraInfo.m_radius->size()),
		static_cast<int>(extraInfo.m_camDir->size()),
		static_cast<int>(extraInfo.m_gBuf->size()),
		extraInfo.simpleRate);
}

void FusionAlgoManagerTeeth::delete_Frames_form_record(std::vector<int>& deleteIndex)
{
	std::lock_guard<std::recursive_mutex> lock(_mtxForRangeImgs);
	if (deleteIndex.empty()) {
		for (int i = 0; i < _historyFrames.size(); ++i) {
			deleteIndex.push_back(i);
		}
	}

	std::set<int, std::greater<int>> setIdx(deleteIndex.begin(), deleteIndex.end());

	for (auto idx : setIdx) {
		if (idx < 0 || idx >= static_cast<int>(_historyFrames.size())) {
			continue;
		}

		_historyFrames.erase(_historyFrames.begin() + idx);
	}
}

void FusionAlgoManagerTeeth::update_scanCloud_i()
{
	_fusionTrackWorker->get_scan_cloud(_scanCloud);
}

bool FusionAlgoManagerTeeth::reset_scan_i()
{
	_scanCloud.clear();

	_historyFrames.clear();
	_recordedFrameIds.clear(); // [同步清理] 确保重新扫描时帧 ID 计数从零开始
	_isScanPlant = false;

	fusion_reset_parallel_teeth(get_fusiontrack_handle());
	return true;
}

std::vector<Eigen::Vector3f> FusionAlgoManagerTeeth::refine_ScanMesh_i(bool deleteIsland, bool deleteBuccalLingual)
{
	if (deleteBuccalLingual) {
	}

	if (deleteIsland) {
	}

	return std::vector<Eigen::Vector3f>();
}

void FusionAlgoManagerTeeth::set_chunk_mesh_call_back(mastercontrol::MCChunkColorMeshCallBack chunkColorMeshCallBack)
{
	if (_pFusionTrack)
	{
		set_fusion_color_mesh_call_back_teeth(_pFusionTrack, chunkColorMeshCallBack);
	}
}

void FusionAlgoManagerTeeth::set_tracking_status_call_back(mastercontrol::TrackingStatusCallBack trackingStatusCallBack)
{
	if (_pFusionTrack)
	{
		set_tracking_status_call_back_teeth(_pFusionTrack, trackingStatusCallBack);
	}
}

void FusionAlgoManagerTeeth::set_global_optimization_pointcloud_call_back(mastercontrol::GlobalOptimizationPointCloudCallbackPtr globalOptimizationPointCloudCallBack)
{
	if (_pFusionTrack)
	{
		set_global_optimization_pointcloud_call_back_teeth(_pFusionTrack, globalOptimizationPointCloudCallBack);
	}
}

bool  FusionAlgoManagerTeeth::global_optimization()
{
    if (!_pFusionTrack) return false;

	// [深度加固] 必须在这里就加锁！
	// 因为后续的优化器组件（如 Finder）会立即读取历史帧数据。
	// 通过持有这把锁，我们确保了在全局优化结束前，release() 过程中的 delete 操作必须阻塞等待。
	std::lock_guard<std::recursive_mutex> lock(_mtxForRangeImgs);

	if (_useTeethScanOptDirectImpl)
	{
		// [Thread Safety] Pause tracking thread before running DirectImpl optimization
		// This prevents race conditions on _rangeImgs and IcpBaseOnCam usage
		LogInfo("FusionAlgoManagerTeeth: Pausing tracking for Global Optimization...");
		fusion_pause();
		
		// Wait for threads to actually settle
		std::this_thread::sleep_for(std::chrono::milliseconds(200));

		// Execute optimization in main thread
		bool ret = fusion_global_optimization(_pFusionTrack);

		// Resume tracking
		LogInfo("FusionAlgoManagerTeeth: Resuming tracking after Global Optimization.");
		fusion_start();
		return ret;
	}
	else
	{
		// Old mode uses worker callback mechanism, so we don't pause explicitly
		return fusion_global_optimization(_pFusionTrack);
	}
}

bool FusionAlgoManagerTeeth::finalize_pending_optimization_update()
{
	if (!_pFusionTrack) return false;

	if (_useTeethScanOptDirectImpl) {
		LogInfo("Finish finalization: skip auto optimization in TeethScanOptDirectImpl mode.");
		return true;
	}

	if (!_poseFusionWorker) {
		LogInfo("Finish finalization: PoseFusionWorker unavailable, nothing to apply.");
		return true;
	}

	return _poseFusionWorker->finalize_pending_optimization_update();
}

bool FusionAlgoManagerTeeth::get_fusion_data(mastercontrol::MeshData& outData, bool isMesh, bool isFront)
{
	if (_pFusionTrack)
	{
		return get_volume_fusion_data(_pFusionTrack, outData, isMesh, isFront);
	}
	return false;
}

bool FusionAlgoManagerTeeth::save_tsdf_volume(const std::string& path)
{
	if (_pFusionTrack) {
		return fusion_save_volume_teeth(_pFusionTrack, path.c_str());
	}
	return false;
}

bool FusionAlgoManagerTeeth::load_tsdf_volume(const std::string& path)
{
	if (_pFusionTrack) {
		bool loadOk = fusion_load_volume_teeth(_pFusionTrack, path.c_str());
		if (loadOk) {
			static_cast<TeethSLAM*>(_pFusionTrack)->prepare_resume_after_load();
		}
		return loadOk;
	}
	return false;
}

bool FusionAlgoManagerTeeth::get_resume_pose(Eigen::Matrix4f& pose) const
{
	if (_pFusionTrack)
	{
		return static_cast<TeethSLAM*>(_pFusionTrack)->get_resume_pose(pose);
	}
	return false;
}

bool FusionAlgoManagerTeeth::clear_tsdf_volume()
{
	if (_pFusionTrack) {
		return fusion_clear_volume_teeth(_pFusionTrack);
	}
	return false;
}

void FusionAlgoManagerTeeth::set_optimization_mode(bool useTeethScanOptDirectImpl)
{
	_useTeethScanOptDirectImpl = useTeethScanOptDirectImpl;
	if (_pFusionTrack) {
		static_cast<TeethSLAM*>(_pFusionTrack)->set_optimization_mode(useTeethScanOptDirectImpl);
	}
}

void FusionAlgoManagerTeeth::configure_teeth_scan_opt_direct_impl(int simpleRate, double maxDistance, double centerDiffThr,
	double adjMeanDisThr, double deleteThr, bool accurateMode, int leastNum, int adjPairNumThr)
{
	if (_pFusionTrack) {
		static_cast<TeethSLAM*>(_pFusionTrack)->configure_teeth_scan_opt_direct_impl(
			simpleRate, maxDistance, centerDiffThr, adjMeanDisThr, deleteThr, accurateMode, leastNum, adjPairNumThr);
	}
}

void FusionAlgoManagerTeeth::set_global_optimization_framert_call_back(mastercontrol::GlobalOptimizationFrameRtCallbackPtr globalOptimizationFrameRtCallBack)
{
	if (_pFusionTrack)
	{
		set_global_optimization_framert_call_back_teeth(_pFusionTrack, globalOptimizationFrameRtCallBack);
	}
}
