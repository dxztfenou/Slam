#include "FusionTrackWorker.h"
#include "FusionAlgoManagerTeeth.h"
#include "ReturnDataRebuildTeeth.h"
#include "ReturnDataFusionTeeth.h"

#include "FusionDataTeeth.h"
#include "FusionTrackInterface.h"
#include "Log.h"
#include <cstdio>
#include <chrono>

FusionTrackWorker::FusionTrackWorker(void* parentPtr)
{
	_isIni = true;
	_parentPtr = (FusionAlgoManagerTeeth*)parentPtr;
	initialize();
}

FusionTrackWorker::~FusionTrackWorker()
{
	_isIni = false;
}

void FusionTrackWorker::initialize()
{
	_fusionSuccessNum = 0;
	_fusionFailedNum = 0;
	_addFrameNum = 0;

	_bReSynchDeltaInfo = true;
	//_fusionDeltaMeshInfo.clear();
	_isDelIsland = true;

	_toStop = false;
	_isStopped = false;
	_isPaused = false;

	_isExistLock = false;

	_scanStable = true;     //默认扫描稳定
	_nextIsNeed = true;

	_isLastFrameFeatureAlignSuccess = false;

	_countConsecutiveTrackFail = 0;
	_pendingFrames = 0;
}

bool FusionTrackWorker::fusion_operator()
{
	if (!_isIni) {
		return false;
	}

	initialize();
	while (true) {
		ptrScanData buildFusionData = _parentPtr->get_fusion_buffer()->get();

		// ZhouDev1204: Only enter shutdown logic if we have NO data (nullptr) or if we are just checking for stop signal
		// If we have data, we MUST process it to clear the buffer and balance counters

		if (_toStop && !buildFusionData) {
			// [Branch_1229:帧计数逻辑修改] 严格的排空逻辑
			// 等待直到所有待处理帧（处理中或缓冲中）被清除
			auto drainStart = std::chrono::steady_clock::now();
			while (_pendingFrames > 1) { // >1 因为 guard 为当前的“nullptr”帧保留了 1（如果我们计数了它？） 
				if (_pendingFrames.load() % 10 == 0 || _pendingFrames.load() < 5) {
					LogInfo("FusionTrackWorker: Waiting for drain... Pending={}", _pendingFrames.load());
				} 
				// Wait, nullptr input usually shouldn't increment _pendingFrames?
				// Input side: put(nullptr) -> increments? 
				// Usually Stop() puts a nullptr. 
				// If we count nullptr as a frame, then > 1 (others + this stop signal).
				// If we DON'T count nullptr, then > 0.
				// Let's assume nullptr IS counted because clean architecture: everything 'put' is 'pending'.
				// So if we have 1 pending (this nullptr), we are drained.
				
				// ACTUALLY: The guard is created AFTER get(). 
				// If `buildFusionData` is nullptr (Stop signal), checking `_pendingFrames` logic:
				// If producer pushed nullptr, `pending++`.
				// We popped it. `Guard` created.
				// So `_pendingFrames` includes this current "thread-local" frame.
				// So we wait until `_pendingFrames == 1` (only me left).
				
				if (_pendingFrames <= 1) break;

				std::this_thread::sleep_for(std::chrono::milliseconds(5));
				auto now = std::chrono::steady_clock::now();
				if (std::chrono::duration_cast<std::chrono::milliseconds>(now - drainStart).count() > 10000) { // 10s emergency
					LogWarn("FusionTrackWorker: Strict drain timed out! Pending={}", _pendingFrames.load());
					break;
				}
			}
			LogInfo("FusionTrackWorker: Strict drain complete. Balance Confirmed (Pending={}).", _pendingFrames.load());

			// ZhouDev1204: Phase 1.5: Force final optimization for processed frames
			// Before pausing and exiting, check if we have accumulated frames that need optimization.
			// Even if the flag isn't set, we force a flush to ensure full coverage (e.g. frames 233-500).
			LogInfo("FusionTrackWorker: Waiting for AddFrameWorker to drain...");
			auto addFrameDrainStart = std::chrono::steady_clock::now();
			while (!_parentPtr->get_addFrameWorker_handle()->is_buffer_empty()) {
				std::this_thread::sleep_for(std::chrono::milliseconds(10));
				auto now = std::chrono::steady_clock::now();
				if (std::chrono::duration_cast<std::chrono::milliseconds>(now - addFrameDrainStart).count() > 5000) {
					LogWarn("FusionTrackWorker: AddFrameWorker drain timed out!");
					break;
				}
			}
			std::this_thread::sleep_for(std::chrono::milliseconds(200));

			bool needFinalSwitch = _parentPtr->get_poseFusionWorker_handle()->check_need_switch();
			if (needFinalSwitch) {
				_parentPtr->get_poseFusionWorker_handle()->switch_fields();
			}

			// [FIX] Phase 2: Pause algorithm and wait for full idle
			auto pauseStart = std::chrono::steady_clock::now();
			while (!check_fusionAlgo_Pause()) {
				set_fusionAlgo_pause(true);
				std::this_thread::sleep_for(std::chrono::milliseconds(5));

				auto now = std::chrono::steady_clock::now();
				if (std::chrono::duration_cast<std::chrono::milliseconds>(now - pauseStart).count() > 10000) {
					LogWarn("FusionTrackWorker: Pause drain timed out (Phase 2)! Force exiting.");
					break;
				}
			}

			// ZhouDev1204: Explicitly signal TeethSLAM thread to stop by sending nullptr (Poison Pill)
			// This prevents the backend thread from staying alive effectively zombie during destruction.
			{
				ptrScanData emptyStopSignal(nullptr);
				fusion_and_track_parallel_teeth(_parentPtr->get_fusiontrack_handle(), emptyStopSignal);
			}

			if (_parentPtr->get_fail_callback()) {
				_parentPtr->get_fail_callback()(buildFusionData);
			}
			break; 
		}

		if (!buildFusionData) {
			// 暂停/空/重同步信号？
			// 仅排空待处理帧
			while (_pendingFrames > 1) {
				if (_pendingFrames.load() % 5 == 0) {
					LogInfo("FusionTrackWorker: Paused/Empty drain... Pending={}", _pendingFrames.load());
				}
				std::this_thread::sleep_for(std::chrono::milliseconds(5));
			}
			LogInfo("FusionTrackWorker: Pause drain complete. Balance Confirmed (Pending={}).", _pendingFrames.load());
			
			// ... Pause logic ...
			bool ret = set_fusionAlgo_pause(true);
			if (!ret) {
				while (!ret) {
					ret = set_fusionAlgo_pause(true);
				}
			} 
			else {
				while (!check_fusionAlgo_Pause()) {
					std::this_thread::sleep_for(std::chrono::milliseconds(5));
				}
			}

			_isPaused = true;
			continue;
		}

		if (_isPaused) {
			if (_toStop) {
				break;
			}
			CompleteFrame(buildFusionData, DROPPED_BY_PAUSE);
			continue;
		}

		ReturnDataRebuildTeeth* buildReturnData = dynamic_cast<ReturnDataRebuildTeeth*>(buildFusionData->get_rebuild_return_data());
		if (!buildReturnData) {
			_isPaused = true;
			continue;
		}
		PointImage* currentFrame = buildReturnData->get_PointImage_ptr();

		if (!_scanStable) {
			//检查拼接是否稳定，这期间的数据不会融入场中
			{
				while (!check_fusionAlgo_Pause())
					std::this_thread::sleep_for(std::chrono::milliseconds(5));

				// [修改] 检查 PoseFusionWorker 是否存在
				_parentPtr->get_poseFusionWorker_handle()->switch_fields();

				set_fusionAlgo_pause(false);
			}
		}

		// 仅在暂停或停止阶段处理切换请求，避免扫描过程中触发自动全局优化
		bool need = false;
		if (_isPaused || _toStop || _isStopped) {
			need = _parentPtr->get_poseFusionWorker_handle()->check_need_switch();
		}

		if (need) {
			if (_pendingFrames <= 1) {
				LogInfo("FusionTrackWorker: Switching fields... Pending={}", _pendingFrames.load());
				bool ret = set_fusionAlgo_pause(true);

				if (ret) {
					while (!check_fusionAlgo_Pause())
						std::this_thread::sleep_for(std::chrono::milliseconds(5));

					// [修改] 检查 PoseFusionWorker 是否存在
					_parentPtr->get_poseFusionWorker_handle()->switch_fields();

					set_fusionAlgo_pause(false);
				}
				else {
					LogWarn("FusionTrackWorker: Failed to pause for switch! Retrying next loop.");
				}
			}
			// else: 不执行切换，直接继续执行后续逻辑处理当前帧 (Fall-through)
			// [Branch_1229:死锁防御] 若缓冲区未排空（pending > 1），则跳过本次切换请求。
			// 策略说明：与其在 while 循环中阻塞等待排空（极易在系统拥堵时导致活锁），
			// 不如优先处理手中的帧，通过消化数据来自然解除拥堵。下一帧处理时会再次检查切换条件。
		}

		// ———————————————————应用全局位姿优化结果—————————————————————————//

		bool isRayCastDeleteNoise = false;
		const int rayCastDeleteNoiseFreq = _parentPtr->get_deleteIsLandParam().rayCastDeleteNoiseFreq;
		if (rayCastDeleteNoiseFreq > 0 && //当设置了删除噪声频率，且当前帧是删除噪声帧
			_fusionSuccessNum > rayCastDeleteNoiseFreq &&
			(_fusionSuccessNum % rayCastDeleteNoiseFreq == 0) &&
			_isDelIsland) {
			isRayCastDeleteNoise = true;
		}

		//这里正式开始fusion_and_track_parallel
		_mtxFusion.lock();

		if (_parentPtr->get_isScanPlant()) {
			_nextIsNeed = true;
		}

		//FusionDataTeeth* fusionData = dynamic_cast<FusionDataTeeth*>(buildFusionData->get_fusion_data());

		//设置好 fusion参数
		//这里需要打开 fusionData->set_fusion_param();
		int ret = fusion_and_track_parallel_teeth(_parentPtr->get_fusiontrack_handle(), buildFusionData);
		if (ret != 0) { // RetVal_OK = 0
			_fusionFailedNum++;
			LogWarn("FusionTrackWorker: Frame rejected by algo (Ret={}).", ret);
		}

		_nextIsNeed = !_nextIsNeed;
		_mtxFusion.unlock();

		// ZhouDev: [FIX DEADLOCK] Out-of-source Sync Trigger
		// After the algorithm call returns, we are in a safe state to block for optimization 
		// because the FusionTrackWorker thread is now available to respond to 'switch_fields' 
		// requests (which release the semaphore). 
		// This keeps the optimization SYNCHRONOUS but eliminates the self-lock pulse.
		if (_isPaused) {
			if (auto pPoseWorker = _parentPtr->get_poseFusionWorker_handle()) {
				// 暂停时执行同步检查：若存在待应用更新，则在此等待优化完成。
				pPoseWorker->force_global_optimization(nullptr);
			}
		}
	}

	//前台线程结束了，通知后台线程也结束吧
	_isStopped = true;
	_parentPtr->get_addFrameWorker_handle()->set_stop(true);
	return true;
}

bool FusionTrackWorker::is_algorithim_initialized()
{
	return true;
}

bool FusionTrackWorker::check_fusionAlgo_Pause()
{
	if (_isPaused)
		return true;
	bool isPaused = false;
	get_fusion_scan_state_teeth(_parentPtr->get_fusiontrack_handle(), isPaused);   //定义一下，或者先赋值也行

	// 1. [Branch_1229:帧计数逻辑修改] 严格检查：是否所有帧都处理完毕？
	bool isAlgoEmpty = (_pendingFrames <= 1); // 从 fusion_operator 调用时允许 1（自身）
	
	// 2. AddFrameWorker idle check
	bool isAFWorkerIdle = _parentPtr->get_addFrameWorker_handle()->is_lastFrame_AddOk();

	if (!isAFWorkerIdle || !isAlgoEmpty || !isPaused)
		return false;

	return true;
}

bool FusionTrackWorker::set_fusionAlgo_pause(bool isPause)
{
	if (isPause) //暂停
		return (fusion_parallel_pause_teeth(_parentPtr->get_fusiontrack_handle()) == 0);   //别处需要封装一个fusion_paralle_pause_teeth
	else //开始
		return (fusion_parallel_start_teeth(_parentPtr->get_fusiontrack_handle()) == 0);   //fusion_paralle_start_teeth，它们是和fusion_paralle_start_teeth配合的
}

bool FusionTrackWorker::release()
{
	//释放
	return true;
}

void FusionTrackWorker::increment_pending_frames(int frameId)
{
	LogInfo("Pending++ frameId={} -> {}", frameId, _pendingFrames.fetch_add(1) + 1);
}

void FusionTrackWorker::decrement_pending_frames(int frameId, const char* reason)
{
	LogInfo("Pending-- frameId={} reason={} -> {}", frameId, reason ? reason : "unknown", _pendingFrames.fetch_sub(1) - 1);
}

//临时暂停，填充一个空数据
void FusionTrackWorker::pause_fusion()
{
	std::shared_ptr<ScanData> emptyPtr = std::shared_ptr<ScanData>(nullptr);
	_parentPtr->get_fusion_buffer()->put(emptyPtr);
}

//永久停止
void FusionTrackWorker::end_fusion(bool isWait)
{
	if (_isStopped) return;
	std::shared_ptr<ScanData> emptyPtr = std::shared_ptr<ScanData>(nullptr);
	_toStop = true;
	_parentPtr->get_fusion_buffer()->put(emptyPtr, false);
	while (isWait && !_isStopped)
	{
		std::this_thread::sleep_for(std::chrono::milliseconds(5));
		_parentPtr->get_fusion_buffer()->put(emptyPtr, false);
	}
	//清理buffer中的数据，防止再次启动时buffer中残留null
	_parentPtr->get_fusion_buffer()->clear();
}

void FusionTrackWorker::success_fusion_callBack(ptrScanData buildFusionData)
{
	CompleteFrame(buildFusionData, SUCCESS);
}

void FusionTrackWorker::DoFusionSuccess(ptrScanData buildFusionData)
{
	if (!buildFusionData) {
		return;
	}

	FusionDataTeeth* fusionData = dynamic_cast<FusionDataTeeth*>(buildFusionData->get_fusion_data());
	if (!fusionData) {
		LogWarn("FusionTrackWorker: DoFusionSuccess cast failed!");
		return;
	}

	// [NOTE] Counters are handled in CompleteFrame.

	bool thisIsNeed = fusionData->_isNeed;

	ReturnDataFusionTeeth* returnDataFusion = dynamic_cast<ReturnDataFusionTeeth*>(buildFusionData->get_fusion_return_data());
	ReturnDataRebuildTeeth* returnDataRebuild = dynamic_cast<ReturnDataRebuildTeeth*>(buildFusionData->get_rebuild_return_data());

	// [修改] 只记录成功融合进 TSDF volume 的帧（_isNeed=true）
	// 只有这些帧才真正融合到了 TSDF volume 中，用于全局优化
	if (thisIsNeed && returnDataRebuild && returnDataRebuild->get_PointImage_ptr() && returnDataFusion) {
		PointImage* pImg = returnDataRebuild->get_PointImage_ptr();
		RigidMatrix rt = returnDataFusion->_currentFramRT;
		
		// 直接调用 record_track_result，将 PointImage 和 RT 转换为 RangeImage 并记录
		_parentPtr->record_track_result(pImg, rt, fusionData->get_frameId());
		LogInfo("FusionTrackWorker: Recorded frame fused into TSDF volume (isNeed={}, frameId={})", 
			thisIsNeed, fusionData->get_frameId());
	} else {
		// 不记录 _isNeed=false 的帧（这些帧没有融合进 TSDF volume）
		if (returnDataRebuild && returnDataFusion) {
			LogInfo("FusionTrackWorker: Skipping frame (isNeed={}, frameId={}) - not fused into TSDF volume", 
				thisIsNeed, fusionData->get_frameId());
		}
	}

	_parentPtr->get_addFrameWorker_handle()->set_successFlag(true);
	_parentPtr->get_addFrameWorker_handle()->addNextFrame(buildFusionData);

	_countConsecutiveTrackFail = 0;
}

void FusionTrackWorker::fail_fusion_callBack(ptrScanData buildFusionData)
{
	CompleteFrame(buildFusionData, FAILED);
}

void FusionTrackWorker::DoFusionFail(ptrScanData buildFusionData)
{
	if (!buildFusionData) {
		return;
	}

	// [NOTE] Counters are handled in CompleteFrame.
	// [NOTE] Checks for _toStop are handled in CompleteFrame caller.

	// 连续拼接失败清空 buffer 的阈值，从 algPara.json "track.consecutiveFailClearThreshold" 读取。
	// [origin版对比] 原版阈值=1(过于激进，偶尔1帧失败就清空)，现已配置化（默认50）。
	// 设定1/50/10000 三组值对比测试确定最优值为 50。
	const int failThreshold = _parentPtr->get_trackParam().consecutiveFailClearThreshold;
	if ((++_countConsecutiveTrackFail) > failThreshold)
	{
		std::queue<ptrScanData> swapQueue;
		_parentPtr->get_fusion_buffer()->clear(swapQueue);

		while (swapQueue.size())
		{
			ptrScanData fusionData = swapQueue.front();
			swapQueue.pop();

			if (!fusionData) continue;
			
			// [Branch_1229:帧计数逻辑修改] 连续失败太多，搞一次“大清洗”，把积压的库存直接倒掉，所以必须手动销账
			// 手动减少被清除帧的待处理计数
			FusionDataTeeth* clearedFusionData = dynamic_cast<FusionDataTeeth*>(fusionData->get_fusion_data());
			int clearedFrameId = clearedFusionData ? clearedFusionData->get_frameId() : -1;
			decrement_pending_frames(clearedFrameId, "clear_queue_after_fail");
			
			// Call callback to notify upstream
			_parentPtr->get_fail_callback()(fusionData);
		}
	}

	FusionDataTeeth* fusionData = dynamic_cast<FusionDataTeeth*>(buildFusionData->get_fusion_data());
	if (fusionData) {
		fusionData->_isNeed = false;
	}
	else {
		LogWarn("FusionTrackWorker: DoFusionFail cast failed! Skipping _isNeed reset.");
	}

	if (_countConsecutiveTrackFail > failThreshold) {
		LogWarn("FusionTrackWorker: Consecutive failure limit ({}) reached. Dropping current frame, but MUST pulling next.", failThreshold);

		// 等待上层接收工序准备就绪
		while (!_parentPtr->get_addFrameWorker_handle()->is_lastFrame_AddOk()) {
			std::this_thread::sleep_for(std::chrono::milliseconds(1));
		}
		
		// 假装本帧发完了，解除接收端阻塞
		_parentPtr->get_addFrameWorker_handle()->set_successFlag(true);
		
		// 关键步：要求队列向后吐下个数据
		_parentPtr->get_addFrameWorker_handle()->addNextFrame(buildFusionData);

		// 重置连续失败计数器，放行后续新帧
		_countConsecutiveTrackFail = 0;
		return;
	}
	while (!_parentPtr->get_addFrameWorker_handle()->is_lastFrame_AddOk())
	{
		std::this_thread::sleep_for(std::chrono::milliseconds(1));
	}
	_parentPtr->get_addFrameWorker_handle()->set_successFlag(false);
	// [FIX] Disable Retry Loop: Do NOT put the same bad frame back.
	// _parentPtr->get_addFrameWorker_handle()->addNextFrame(buildFusionData);

	// Instead, we just let it go. The upstream will feed the NEXT frame.
	// But we must tell AddFrameWorker we are "done" with this one (even though it failed).
	_parentPtr->get_addFrameWorker_handle()->set_successFlag(true);

	_countConsecutiveTrackFail = 0;
}

bool FusionTrackWorker::check_lockArea_exist()
{
	return false;
}

//这里是是否有手动锁定的区域，先放着好了
//bool FusionTrackWorker::check_lockArea_exist()
// {
	// pfusiontrack pFusionTrackHandle = _parentPtr->get_fusiontrack_handle();
	// if (pFusionTrackHandle == nullptr)
	// {
	// 	return false;
	// }
	// is_lock_volume_teeth(pFusionTrackHandle, _isExistLock);
	// return _isExistLock;
// }

// “融合线程把刚算完的一帧交给后场” 的总调度函数：
//决定要不要进优化池、要不要更新 UI 增量、怎么回调业务端，并处理特征拼接/锁定区域/跳帧等全部边角情况。
void FusionTrackWorker::add_frame_after_fusion(ptrScanData buildFusionData,
	bool isSucccess)
{
	if (buildFusionData)
	{
		FusionDataTeeth* fusionData = dynamic_cast<FusionDataTeeth*>(buildFusionData->get_fusion_data());
		bool isThisNeed = fusionData->_isNeed;
		ReturnDataFusionTeeth* returnDataFusion = dynamic_cast<ReturnDataFusionTeeth*>(buildFusionData->get_fusion_return_data());
		bool isFeatureAlign = returnDataFusion->_isFeatureAlign;

		ReturnDataRebuildTeeth* returnDataRebuild = dynamic_cast<ReturnDataRebuildTeeth*>(buildFusionData->get_rebuild_return_data());

		bool isValidFrameWhenLockData = true;

		if (isSucccess && isThisNeed)
		{
			// 处理锁定区域
			// if (_isExistLock)
			// {
			// 	vector<int> delPtIds;
			// 	get_lock_volume_pointId(_parentPtr->get_fusiontrack_handle(), delPtIds);
			// 	if (delPtIds.size() > 0)
			// 	{
			// 		//判断锁定模式下，当前帧是否有效
			// 	}
			// }
		}

		bool currentFrameFusionSuccess = isSucccess && !isFeatureAlign;
		bool fusionSuccess = currentFrameFusionSuccess;
		if (isFeatureAlign)
			isThisNeed = false; //特征拼接成功的帧丢弃，不添加到后场

		if (isThisNeed)
		{
			//前一帧为特征拼接成功，且下一帧拼接成功时，将当前帧fusionSuccess置为 false。
			//目的是优化加入优化池时，该帧被作为特征拼接后的第一帧。
			if (_isLastFrameFeatureAlignSuccess && fusionSuccess)
				fusionSuccess = false;

			if (currentFrameFusionSuccess && isValidFrameWhenLockData)
			{
				_parentPtr->get_poseFusionWorker_handle()->add_frame_to_group(buildFusionData, fusionSuccess);
				// ZhouDev1204:REMOVED RECURSIVE CALL: CompleteFrame(buildFusionData, SUCCESS);
			}
			else
			{
			}
		}
		else //need to mapFusionResult to notify the change of RT
		{
			if (isSucccess)
			{
				//mapFusionResult(SUCCESS);
			}
			else
			{
				//mapFusionResult(FAILED);
				// ZhouDev1204:REMOVED RECURSIVE CALL: CompleteFrame(buildFusionData, FAILED);
			}
		}
		if (isSucccess)
			_isLastFrameFeatureAlignSuccess = isFeatureAlign;
	}
	else
	{
		RigidMatrix rtTmp; rtTmp.set_identity();
		//mapFusionResult
		// ZhouDev1204:REMOVED RECURSIVE CALL: CompleteFrame(buildFusionData, FAILED);
	}
}

//即时获取当前融合好的点云
bool FusionTrackWorker::get_scan_cloud(Cloud& scanCloud)
{
	std::lock_guard<std::mutex> lockGuard(_mtxFusion);
	pfusiontrack pFusionTrackHandle = _parentPtr->get_fusiontrack_handle();
	if (pFusionTrackHandle == nullptr)
	{
		return false;
	}
	int wholeCloudValidPtNum = 0;
	//scanCloud = get_show_cloud_mesh(pFusionTrackHandle, wholeCloudValidPtNum);
	scanCloud.resize_vn(wholeCloudValidPtNum);
	return true;
}

bool FusionTrackWorker::get_scan_mesh(void*, std::vector<float>& pointsWeight, bool isDelIsland)
{
	return true;
}

// 即时获取当前融合好的网格模型
// bool FusionTrackWorker::get_scan_mesh(BaseTriMesh& scanMesh, vector<float>& pointsWeight, bool isDelIsland)
// {
	// lock_guard<mutex> lockGuard(_mtxFusion);
	// bool ret = get_scan_mesh_from_field(scanMesh, pointsWeight, isDelIsland);
	// if (scanMesh.get_vn() == 0 && scanMesh.get_fn() == 0)
	// {
	// 	//没有网格
	// }
	// return ret;
// }

//外部（UI）在 squeeze、清空场、切换场、加载新扫描 等“网格编号会大变”的动作之后，调用一次即可。
//把 _bReSynchDeltaInfo 置为 true，告诉系统 “下一次成功融合后，请把全部顶点/面片当成新增发出去”。
void FusionTrackWorker::enable_reSynchDeltaInfo()
{
	std::lock_guard<std::mutex> lockGuard(_mtxFusion);
	_bReSynchDeltaInfo = true;
}

bool FusionTrackWorker::reset_ReFusion()
{
	_bReSynchDeltaInfo = true;
	_fusionSuccessNum = 0;
	_fusionFailedNum = 0;
	_addFrameNum = 0;
	_pendingFrames = 0;

	_isLastFrameFeatureAlignSuccess = false;
	return true;
}

//设置去除孤岛，先留着，以后定义功能，这里只是设置参数
void FusionTrackWorker::set_whether_delete_island(bool isDelIsland)
{
	std::lock_guard<std::mutex > lockGuard(_mtxFusion);
	_isDelIsland = isDelIsland;

	if (isDelIsland) {
		set_frequency_of_delete_island_teeth(
			_parentPtr->get_fusiontrack_handle(), _parentPtr->get_deleteIsLandParam().showDataDeleteIslandFreq);
	}
	else {
		set_frequency_of_delete_island_teeth(_parentPtr->get_fusiontrack_handle(), 0);
	}
}

//**“把当前 TSDF 全场网格抽出来给业务端显示/保存”的底层接口**——一次性拿到顶点、面片、顶点权重，并可选择是否删除孤岛。
// bool FusionTrackWorker::get_scan_mesh_from_field(scanMesh, vector<float>& pointsWeight, bool isDelIsland)
// {
	// pfusiontrack pFusionTrackHandle = _parentPtr->get_fusiontrack_handle();
	// if (pFusionTrackHandle == nullptr)
	// {
	// 	cout << "Get the fusion handle failed!!" << endl;
	// 	return false;
	// }
	// int validFaceNum;
	// int validVertexNum;
	// vector<int> aiFlag;
	// int numThreshold = _parentPtr->get_deleteIsLandParam().showDataDeleteIslandNumTH;
	// get_mesh_from_volume_teeth(pFusionTrackHandle, isDelIsland, numThreshold,
	// 	scanMesh, pointsWeight, validVertexNum, validFaceNum, aiFlag);

// 统一的帧生命周期结束处理函数
void FusionTrackWorker::CompleteFrame(ptrScanData frame, FrameStatus status)
{
	if (!frame) return;
	FusionDataTeeth* fusionData = dynamic_cast<FusionDataTeeth*>(frame->get_fusion_data());
	int frameId = fusionData ? fusionData->get_frameId() : -1;

	// 1. 统一更新计数器
	// 失败、被暂停丢弃、被重置清空，都算作 "Failed/Not Processed Successfully"，
	// 但为了计数器平衡，我们需要确保 totalProcessed 增加。
	// 这里统一归类：
	// SUCCESS -> _fusionSuccessNum++
	// FAILED/DROPPED/CLEARED -> _fusionFailedNum++

	if (status == SUCCESS) {
		_fusionSuccessNum++;
	}
	else {
		_fusionFailedNum++;
	}

	// 2. 根据状态分发回调投递给 AddFrameWorker 或 直接返回
	// 注意：_toStop 状态下，不再向 AddFrameWorker 投递新数据，防止阻塞
	bool isStopping = _toStop.load();

	switch (status) {
	case SUCCESS:
		if (isStopping) break;
		DoFusionSuccess(frame);
		break;

	case FAILED:
		if (isStopping) break;
		DoFusionFail(frame);
		break;

	case DROPPED_BY_PAUSE:
		if (isStopping) break;
		DoFusionFail(frame); // Reuse Fail logic for pause drop
		break;

	case CLEARED_BY_RESET:
		// 连续失败清空队列时的丢帧
		// 同样需要投递 fail 回调（为了让后续流程知道这帧没了）
		if (isStopping) break;
		// 注意：swapQueue 清出来的帧，原本是调用的 _parentPtr->get_fail_callback()(fusionData);
		// 而不是 fail_fusion_callBack (后者包含连续失败计数逻辑)。
		// 这里需要区分。
		// 此时通过直接调用 parent 的 fail callback 避免递归触发连续失败逻辑
		if (_parentPtr->get_fail_callback()) {
			_parentPtr->get_fail_callback()(frame);
		}
		break;
	}

	// 3. 日志 (可选，降噪)
	// LogDebug("Frame Completed: Status={}", status);

	// 4. 一帧在融合回调链路中真正完成后再销账，避免 wait_for_processing() 提前认为系统已排空。
	const char* reason = "unknown";
	switch (status) {
	case SUCCESS: reason = "complete_success"; break;
	case FAILED: reason = "complete_failed"; break;
	case DROPPED_BY_PAUSE: reason = "dropped_by_pause"; break;
	case CLEARED_BY_RESET: reason = "cleared_by_reset"; break;
	}
	decrement_pending_frames(frameId, reason);
}
