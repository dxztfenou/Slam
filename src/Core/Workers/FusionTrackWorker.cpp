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

	_scanStable = true;
	_nextIsNeed = true;

	_isLastFrameFeatureAlignSuccess = false;

	_countConsecutiveTrackFail = 0;
	_countFramesSubmitted = 0;
}

bool FusionTrackWorker::fusion_operator()
{
	if (!_isIni) {
		return false;
	}

	initialize();
	while (true) {
		ptrScanData buildFusionData = _parentPtr->get_fusion_buffer()->get();
		
		// ZhouDev Only enter shutdown logic if we have NO data (nullptr) or if we are just checking for stop signal
			// [FIX] Phase 1: Drain pending frames (keep algorithm running)
			auto drainStart = std::chrono::steady_clock::now();
			while (true) {
				int totalProcessed = _fusionSuccessNum.load() + _fusionFailedNum.load();
				int submitted = _countFramesSubmitted.load();
				if (submitted == totalProcessed) {
					break;
				}
				
				// [FIX] Timeout to prevent infinite hang if a frame is lost
				auto now = std::chrono::steady_clock::now();
				if (std::chrono::duration_cast<std::chrono::milliseconds>(now - drainStart).count() > 2000) {
					LogWarn("FusionTrackWorker: Shutdown drain timed out! Force-completing lost frame (sub={}, proc={}).", submitted, totalProcessed);
					_fusionFailedNum += (submitted - totalProcessed); // Fake failure to balance counts
					break;
				}

				// Ensure algorithm is running so callbacks can return
				bool isPaused = false;
				get_fusion_scan_state_teeth(_parentPtr->get_fusiontrack_handle(), isPaused);
				if (isPaused) {
					set_fusionAlgo_pause(false);
				}
				std::this_thread::sleep_for(std::chrono::milliseconds(5));
			}

			// [FIX] Phase 2: Pause algorithm and wait for full idle
			while (!check_fusionAlgo_Pause()) {
				set_fusionAlgo_pause(true);
				std::this_thread::sleep_for(std::chrono::milliseconds(5));
			}
			
			_parentPtr->get_fail_callback()(buildFusionData);
			break; // Exit the main loop
		}

		if (!buildFusionData) {
			// [FIX] Drain pending frames BEFORE pausing the algorithm
			auto drainStart = std::chrono::steady_clock::now();
			while (true) {
				int totalProcessed = _fusionSuccessNum.load() + _fusionFailedNum.load();
				int submitted = _countFramesSubmitted.load();
				if (submitted == totalProcessed) {
					break;
				}

				// [FIX] Timeout to prevent infinite hang if a frame is lost
				auto now = std::chrono::steady_clock::now();
				if (std::chrono::duration_cast<std::chrono::milliseconds>(now - drainStart).count() > 2000) {
					LogWarn("FusionTrackWorker: Pause drain timed out! Force-completing lost frame (sub={}, proc={}).", submitted, totalProcessed);
					_fusionFailedNum += (submitted - totalProcessed);
					break;
				}

				std::this_thread::sleep_for(std::chrono::milliseconds(5));
			}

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
			_parentPtr->get_fail_callback()(buildFusionData);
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
				
				_parentPtr->get_poseFusionWorker_handle()->switch_fields();
				
				set_fusionAlgo_pause(false);
			}
		}

		// [FIX] Check if PoseFusionWorker requested a switch
        bool need = _parentPtr->get_poseFusionWorker_handle()->check_need_switch();
        
		if (need) {
            // [FIX] Drain pending frames BEFORE pausing
            // Otherwise, pausing might prevent the current frame from completing
            auto drainStart = std::chrono::steady_clock::now();
            while (true) {
				int totalProcessed = _fusionSuccessNum.load() + _fusionFailedNum.load();
                int submitted = _countFramesSubmitted.load();
				if (submitted == totalProcessed) {
					break;
				}
                
                // [FIX] Timeout to prevent infinite hang if a frame is lost
                auto now = std::chrono::steady_clock::now();
                if (std::chrono::duration_cast<std::chrono::milliseconds>(now - drainStart).count() > 2000) {
                    LogWarn("FusionTrackWorker: Switch drain timed out! Force-completing lost frame (sub={}, proc={}).", submitted, totalProcessed);
                    _fusionFailedNum += (submitted - totalProcessed); // Fake failure to balance counts
                    break;
                }
                
				std::this_thread::sleep_for(std::chrono::milliseconds(5));
			}

			bool ret = set_fusionAlgo_pause(true);

			if (ret) {
				while (!check_fusionAlgo_Pause())
					std::this_thread::sleep_for(std::chrono::milliseconds(5));

				_parentPtr->get_poseFusionWorker_handle()->switch_fields();

				set_fusionAlgo_pause(false);
			} else {
				LogWarn("FusionTrackWorker: Failed to pause for switch! Retrying next loop.");
			}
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
		_countFramesSubmitted++; //提交前计数
		fusion_and_track_parallel_teeth(_parentPtr->get_fusiontrack_handle(), buildFusionData);

		_nextIsNeed = !_nextIsNeed;
		_mtxFusion.unlock();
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

	// 双重检查：
	// 1. 确保发给 TeethSLAM 的都收回来了 (解决死锁)
	int totalProcessed = _fusionSuccessNum.load() + _fusionFailedNum.load();
    // [FIX] Relax check to allow totalProcessed > submitted (in case of timeout recovery)
	bool isAlgoEmpty = (_countFramesSubmitted.load() <= totalProcessed);

	// 2. 确保 AddFrameWorker 手里的活也干完了 (保留原有逻辑)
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
	if (!buildFusionData) {
		return;
	}

	FusionDataTeeth* fusionData = dynamic_cast<FusionDataTeeth*>(buildFusionData->get_fusion_data());
	++_fusionSuccessNum;

	// [FIX] If stopping, do not try to push to AddFrameWorker (which might be full/stopped).
	// Just increment the counter (done above) so the Drain Loop can finish.
	if (_toStop) {
		return;
	}

	bool thisIsNeed = fusionData->_isNeed;

	//等待上一帧添加完成
	// while (!_parentPtr->get_addFrameWorker_handle()->is_lastFrame_AddOk()) {
	// 	std::this_thread::sleep_for(std::chrono::milliseconds(1));
	// }

	ReturnDataFusionTeeth* returnDataFusion = dynamic_cast<ReturnDataFusionTeeth*>(buildFusionData->get_fusion_return_data());

	//增量网格信息也在这里添加，一大段

	_parentPtr->get_addFrameWorker_handle()->set_successFlag(true);
	_parentPtr->get_addFrameWorker_handle()->addNextFrame(buildFusionData);

	_countConsecutiveTrackFail = 0;
}

void FusionTrackWorker::fail_fusion_callBack(ptrScanData buildFusionData)
{
	if (!buildFusionData) {
		return;
	}

    // [FIX] Increment failed counter so totalProcessed is correct
    ++_fusionFailedNum;

	// [FIX] If stopping, do not try to push to AddFrameWorker
	if (_toStop) {
		return;
	}

	//<连续拼接失败清空buffer，用新的数据进行拼接
	//这里这样能否缓解重定位卡顿？
	//
	if ((++_countConsecutiveTrackFail) > 1)
	{
		std::queue<ptrScanData> swapQueue;
		_parentPtr->get_fusion_buffer()->clear(swapQueue);

		while (swapQueue.size())
		{
			ptrScanData fusionData = swapQueue.front();
			_parentPtr->get_fail_callback()(fusionData);
			swapQueue.pop();
		}
	}

	FusionDataTeeth* fusionData = dynamic_cast<FusionDataTeeth*>(buildFusionData->get_fusion_data());
	fusionData->_isNeed = false;

	while (!_parentPtr->get_addFrameWorker_handle()->is_lastFrame_AddOk())
	{
		std::this_thread::sleep_for(std::chrono::milliseconds(1));
	}
	_parentPtr->get_addFrameWorker_handle()->set_successFlag(false);
	_parentPtr->get_addFrameWorker_handle()->addNextFrame(buildFusionData);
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
				//数据移交给业务端用于文件映射
				_parentPtr->get_success_callback()(buildFusionData);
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
				//数据移交给业务端用于文件映射
				_parentPtr->get_success_callback()(buildFusionData);
			}
			else
			{
				//mapFusionResult(FAILED);
				_parentPtr->get_fail_callback()(buildFusionData);
			}
		}
		if (isSucccess)
			_isLastFrameFeatureAlignSuccess = isFeatureAlign;
	}
	else
	{
		RigidMatrix rtTmp; rtTmp.set_identity();
		//mapFusionResult
		_parentPtr->get_fail_callback()(buildFusionData);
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

	// scanMesh.resize_fn(validFaceNum);
	// scanMesh.resize_vn(validVertexNum);
	// pointsWeight.resize(validVertexNum);
	// return true;
// }