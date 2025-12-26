#include "FusionAlgoManagerTeeth.h"
#include "FusionTrackInterface.h"
#include "RangeImage.h"
#include "Log.h"
#include <functional>
#include <vector>
#include <set>
#include <future>
#include "TeethSlam.h" // Required for casting _pFusionTrack and calling methods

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
	// [修改] 不创建 PoseFusionWorker，完全禁用后场融合
	// _poseFusionWorker = new PoseFusionWorker(this);
	_poseFusionWorker = nullptr;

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
	for (auto p : _rangeImgs) {
		if (p) {
			delete p;
			p = nullptr;
		}
	}

	_rangeImgs.clear();

	return true;
}

bool FusionAlgoManagerTeeth::wait_for_processing(int timeout_ms)
{
	if (!_fusionTrackWorker) return true;

	auto start = std::chrono::steady_clock::now();
	auto stallStart = std::chrono::steady_clock::now(); // Track stall duration
	bool stallDetected = false;

	while (true) {
        // [修改] 移除 AddFrameWorker 检查，只检查 FusionTrackWorker
		// bool isAddFrameInputEmpty = _addFrameWorker->is_buffer_empty();

		// 2. FusionTrackWorker input buffer must be empty
		bool isFusionBufferEmpty = true;
		if (_fusionBuffer) {
			isFusionBufferEmpty = (_fusionBuffer->get_data_size() == 0);
		}

		// 3. FusionTrackWorker must be idle (Active Logic)
		int activeCount = _fusionTrackWorker->get_active_count();
		bool isFusionIdle = (activeCount == 0);

		// [修改] 只检查 FusionBuffer 和 ActiveCount
		if (isFusionBufferEmpty && isFusionIdle) {
			return true; // Clean exit
		}

		// Force Drain Logic:
		// If buffers are empty but ActiveCount > 0 for too long, we assume leak/stall and force exit.
		if (!stallDetected) {
			stallStart = std::chrono::steady_clock::now(); // Start stall timer
			stallDetected = true;
		}
		else {
			auto now = std::chrono::steady_clock::now();
			if (std::chrono::duration_cast<std::chrono::milliseconds>(now - stallStart).count() > 5000) {
				LogWarn("Finish Wait: Force Drain triggered! Buffers empty but ActiveCount={}. Proceeding with shutdown.", activeCount);
				return true; // Force exit
			}
		}

		if (timeout_ms >= 0) {
			auto now = std::chrono::steady_clock::now();
			// [DEBUG] Log status every 1s if stuck
			static auto lastLog = now;
			if (std::chrono::duration_cast<std::chrono::milliseconds>(now - lastLog).count() > 1000) {
				LogInfo("Finish Wait: FBuffEmpty={} ActiveCount={}",
					isFusionBufferEmpty, activeCount);
				lastLog = now;
			}

			if (std::chrono::duration_cast<std::chrono::milliseconds>(now - start).count() > timeout_ms) {
				LogInfo("SlamInterface---> Finish: Timeout reached.");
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

	// [修改] 不创建 PoseFusionWorker，禁用后场融合
	// if (_poseFusionWorker == nullptr)
	// 	_poseFusionWorker = new PoseFusionWorker(this);

	if (_fusionBuffer == nullptr) {
		_fusionBuffer = std::make_unique<SlamBuffer<ScanData>>(5);
	}

	_fusionBuffer->ini(5);

	// [修改] 禁用后场融合
	// _poseFusionWorker->enable_back_field_fusion(_fusionTrackWorker->check_lockArea_exist() == false);
	
	// [修改] 不启动 AddFrameWorker 线程，或者设置为停止状态
	// _addFrameWorker->set_stop(false);
	if (_addFrameWorker) {
		_addFrameWorker->set_stop(true);  // 禁用 AddFrameWorker
	}

	if (!_fusionTrackThread) {
		_fusionTrackThread = new std::thread([this]() { _fusionTrackWorker->fusion_operator(); });
	}

	// [修改] 不启动 AddFrameWorker 线程
	// if (!_addFrameThread) {
	// 	_addFrameThread = new std::thread([this]() { _addFrameWorker->addFrame_operator(); });
	// }

	fusion_parallel_start_teeth(_pFusionTrack);
}

void FusionAlgoManagerTeeth::fusion_pause()
{
	std::lock_guard<std::mutex> lockGuard(_mtxForReq);

	pause_scan_i();

	update_scanMesh_i();
}

void FusionAlgoManagerTeeth::fusion_end()
{
	std::lock_guard<std::mutex> lockGuard(_mtxForReq);
	if (!is_algorithim_initialized()) {
		return;
	}
    
	stop_scan_i();

	// [新增] 跟踪完成后，进行全局优化
	LogInfo("FusionAlgoManagerTeeth: Tracking finished, starting global optimization...");
	
	// 确保所有帧都已记录
	wait_for_processing(5000);  // 等待处理完成，最多等待5秒
	
	// [修改] 强制使用 TeethScanOptDirectImpl 模式（因为已禁用 PoseFusionWorker，ContinuousRegistration 模式无法工作）
	LogInfo("FusionAlgoManagerTeeth: Force using TeethScanOptDirectImpl mode for global optimization...");
	set_optimization_mode(true);
	// [修改] 调整参数以提高成功率：更宽松的参数设置
	// simpleRate=3（降低采样率，保留更多点），maxDistance=15.0（增加搜索范围），
	// adjMeanDisThr=0.2（更宽松的匹配阈值），leastNum=3（降低最少对应关系要求）
	// 这些参数更适合少量帧或数据质量较差的情况
	LogInfo("FusionAlgoManagerTeeth: Configuring TeethScanOptDirectImpl with relaxed parameters for small frame count...");
	configure_teeth_scan_opt_direct_impl(3, 15.0, 90.0, 0.2, 10.0, true, 3);
	
	// 调用全局优化（此时跟踪已停止，不需要暂停/恢复）
	if (global_optimization()) {
		LogInfo("FusionAlgoManagerTeeth: Global optimization completed successfully.");
	} else {
		LogWarn("FusionAlgoManagerTeeth: Global optimization failed.");
	}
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
    // [修改] 移除 PoseFusionWorker 相关调用
	// _poseFusionWorker->enable_back_field_fusion(false);

	_fusionTrackWorker->pause_fusion();
	while (!_fusionTrackWorker->is_pause_fusion())
	{
		std::this_thread::sleep_for(std::chrono::milliseconds(5));
	}
	// [修改] 移除前后场切换
	// _poseFusionWorker->switch_scan_fields_ifNeeded();
}

void FusionAlgoManagerTeeth::restart_scan_i()
{
	_fusionTrackWorker->enable_reSynchDeltaInfo();
	_fusionTrackWorker->start_fusion();
}

void FusionAlgoManagerTeeth::stop_scan_i()
{
	LogInfo("FusionAlgoManagerTeeth::stop_scan_i called");
	if (_fusionTrackWorker || _fusionTrackThread) {
		if (_fusionTrackWorker) {
			LogInfo("Calling _fusionTrackWorker->end_fusion(true)...");
			_fusionTrackWorker->end_fusion(true);
			LogInfo("_fusionTrackWorker->end_fusion(true) returned");
		}
		// [修改] 移除 AddFrameWorker 相关逻辑（如果存在则停止，但不等待）
		if (_addFrameWorker) {
			_addFrameWorker->set_stop(true);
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

	// [修改] 移除 AddFrameThread 相关逻辑（因为不再启动该线程）
	// if (_addFrameThread)
	// {
	// 	LogInfo("Joining _addFrameThread...");
	// 	_addFrameThread->join();
	// 	delete _addFrameThread;
	// 	_addFrameThread = nullptr;
	// 	LogInfo("_addFrameThread joined");
	// }

	//线程已退出，读取一次最终数据避免并发
	update_scanMesh_i();
	update_scanCloud_i();

	// [修改] 移除 PoseFusionWorker 相关逻辑（因为不再使用）
	// if (_poseFusionWorker != nullptr)
	// {
	// 	delete _poseFusionWorker;
	// 	_poseFusionWorker = nullptr;
	// }
	LogInfo("FusionAlgoManagerTeeth::stop_scan_i finished");
}

void FusionAlgoManagerTeeth::update_scanMesh_i(bool isDelIsland)
{
	_fusionTrackWorker->get_scan_mesh(nullptr, _pointsWeight, isDelIsland);
}

void FusionAlgoManagerTeeth::record_track_result(PointImage* pImg, RigidMatrix rt)
{
	RangeImage* rangeImg = new RangeImage;
	PointImage_convert_to_RangeImage(*pImg, *rangeImg);
	
	// Log RT assignment
	auto trans = rt.get_translation();
	LogInfo("FusionAlgoManagerTeeth::record_track_result - Assigning RT to RangeImage, Translation: [{:.3f}, {:.3f}, {:.3f}], Total frames: {}",
		trans.x(), trans.y(), trans.z(), _rangeImgs.size() + 1);
	
	rangeImg->set_rigidMatrix(rt);
	_rangeImgs.push_back(rangeImg);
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

const std::vector<RigidMatrix>& FusionAlgoManagerTeeth::get_deltaRts_of_regist()
{
	if (_poseFusionWorker) {
		return _poseFusionWorker->get_deltaRts_of_regist();
	}

	return std::vector<RigidMatrix>();
}

void FusionAlgoManagerTeeth::get_record_track_result(std::vector<RangeImage*>& rgImgs)
{
	rgImgs = _rangeImgs;
}

void FusionAlgoManagerTeeth::delete_Frames_form_record(std::vector<int>& deleteIndex)
{
	if (deleteIndex.empty()) {
		for (int i = 0; i < _rangeImgs.size(); ++i) {
			deleteIndex.push_back(i);
		}
	}

	std::set<int> setIdx(deleteIndex.begin(), deleteIndex.end());

	std::vector<RangeImage*>::iterator iterPImg = _rangeImgs.begin();

	for (auto idx : setIdx) {
		RangeImage* p = _rangeImgs[idx];
		if (p) {
			delete p;
			p = nullptr;
		}
		_rangeImgs.erase(_rangeImgs.begin() + idx);
	}
}

void FusionAlgoManagerTeeth::update_scanCloud_i()
{
	_fusionTrackWorker->get_scan_cloud(_scanCloud);
}

bool FusionAlgoManagerTeeth::reset_scan_i()
{
	_scanCloud.clear();

	for (auto p : _rangeImgs) {
		if (p) {
			delete p;
			p = nullptr;
		}
	}

	_rangeImgs.clear();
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

    if (_useTeethScanOptDirectImpl)
    {
        // [修改] 检查跟踪是否还在运行，如果已停止则不需要暂停/恢复
        bool isTrackingActive = (_fusionTrackThread != nullptr);
        
        if (isTrackingActive) {
            // [Thread Safety] Pause tracking thread before running DirectImpl optimization
            // This prevents race conditions on _rangeImgs and IcpBaseOnCam usage
            LogInfo("FusionAlgoManagerTeeth: Pausing tracking for Global Optimization...");
            fusion_pause();
            
            // Wait for threads to actually settle
            std::this_thread::sleep_for(std::chrono::milliseconds(200));
        } else {
            LogInfo("FusionAlgoManagerTeeth: Tracking already stopped, skipping pause/resume.");
        }

        // Execute optimization in main thread
        bool ret = fusion_global_optimization(_pFusionTrack);

        if (isTrackingActive) {
            // Resume tracking
            LogInfo("FusionAlgoManagerTeeth: Resuming tracking after Global Optimization.");
            fusion_start();
        }
        return ret;
    }
    else
    {
        // [修改] ContinuousRegistration 模式已禁用，因为 PoseFusionWorker 被禁用
        LogWarn("FusionAlgoManagerTeeth: ContinuousRegistration mode is disabled (PoseFusionWorker disabled). Use TeethScanOptDirectImpl instead.");
        return false;
    }
}

bool FusionAlgoManagerTeeth::get_fusion_data(mastercontrol::MeshData& outData, bool isMesh, bool isFront)
{
	if (_pFusionTrack)
	{
		return get_volume_fusion_data(_pFusionTrack, outData, isMesh, isFront);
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
	double adjMeanDisThr, double deleteThr, bool accurateMode, int leastNum)
{
	if (_pFusionTrack) {
		static_cast<TeethSLAM*>(_pFusionTrack)->configure_teeth_scan_opt_direct_impl(
			simpleRate, maxDistance, centerDiffThr, adjMeanDisThr, deleteThr, accurateMode, leastNum);
	}
}
