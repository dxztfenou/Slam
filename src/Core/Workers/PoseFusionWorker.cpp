#include "PoseFusionWorker.h"
#include "FusionAlgoManagerTeeth.h"
#include "FusionTrackInterface.h"
#include "ReturnDataFusionTeeth.h"
#include "ReturnDataRebuildTeeth.h"
#include "RealtimeMarchingCubes.h"
#include "RangeImage.h"
#include "RigidMatrix.h"
#include "Log.h"
#include <utility>

PoseFusionWorker::PoseFusionWorker(void* parentPtr)
{
	_parentPtr = (FusionAlgoManagerTeeth*)parentPtr;
	_groupId = _parentPtr->get_groupId();

	_enableBackFieldFusion = true;
	_needSwitch = false;
	_isRealRegDestroying = false;

	//初始化_pRealReg
	if (_parentPtr->get_realTimeRegParam().bEnable)
		_pRealReg = std::make_unique<RealtimeRegistWorker>(parentPtr);
	LogDebug("PoseFusionWorker created. bEnable={}, _pRealReg={}", 
		_parentPtr->get_realTimeRegParam().bEnable, _pRealReg ? "created" : "null");
}

PoseFusionWorker::~PoseFusionWorker()
{
	// 标记正在析构
	_isRealRegDestroying = true;

	// 标记 RealtimeRegistWorker 正在析构，防止新回调
	if (_pRealReg)
	{
		_pRealReg->mark_as_destroying();
	}

	// unique_ptr 会自动调用析构函数并释放内存
	_pRealReg.reset();

	_parentPtr = nullptr;
}

void PoseFusionWorker::enable_back_field_fusion(bool enable)
{
	_enableBackFieldFusion = enable;
}

bool PoseFusionWorker::load_frames_From_Group(LoadDataTeeth* pLoadData)
{
	const std::vector<PointImage*>* allPointImages = pLoadData->_loadFrames;
	const std::vector<RigidMatrix>* allRTs = pLoadData->_frameRt;

	RealtimeRegistWorker* pRealReg = get_real_reg_safe();
	if (pRealReg) {
		pRealReg->addFrames(*allPointImages, *allRTs, pLoadData->needDeltFrameId);
	}

	fusion_without_track_with_middleNode_teeth_parallel(_parentPtr->get_fusiontrack_handle(), *allPointImages, *allRTs);

	std::vector<int> vMeshFaceIds;
	std::vector<int> vMeshVertexIds;
	int validVertexNum = 0;
	int validFaceNum = 0;
	int timeCost = 0;
	std::vector<float>* pointsWeight = nullptr;

	get_show_data_teeth_mesh_with_middleNode(_parentPtr->get_fusiontrack_handle(), pointsWeight, validVertexNum, validFaceNum,
		false, 1000, vMeshFaceIds, vMeshVertexIds, timeCost, false);

	if (validVertexNum > 0)
	{
		//融合场内有数据
	}
	else
	{
		//融合场内无数据
	}

	////记录load的单片即对应的RT
	for (int i = 0; i < allPointImages->size(); ++i)
	{
		_parentPtr->record_track_result((*allPointImages)[i], (*allRTs)[i], (*allPointImages)[i]->get_id());
	}

	return true;
}

void PoseFusionWorker::reset()
{
    // a stub.
}

void PoseFusionWorker::clear()
{
	_mtxForFrameBuffer.lock();
	for (auto& data : _newAddFrameBuffer)
	{
		if (data.currentFrame)
		{
			//删除data
		}
	}
	_newAddFrameBuffer.clear();
	_mtxForFrameBuffer.unlock();

	// 使用 unique_ptr 的 reset()，自动调用析构并释放
	if (_pRealReg)
	{
		_pRealReg->mark_as_destroying();
		_pRealReg.reset();
	}
}

const std::vector<RigidMatrix>& PoseFusionWorker::get_deltaRts_of_regist()
{
	if (_pRealReg && !_isRealRegDestroying)
		return _pRealReg->get_last_deltaRts(true);//需要等reg的callback返回
	static std::vector<RigidMatrix> empty;
    return empty;
}

// 辅助函数：安全获取 _pRealReg 指针
RealtimeRegistWorker* PoseFusionWorker::get_real_reg_safe()
{
	if (_isRealRegDestroying)
		return nullptr;
	return _pRealReg.get();
}

void PoseFusionWorker::add_frame_to_group(ptrScanData buildFusionData, bool isFusionSuccess)
{
	add_frame_to_buffer(buildFusionData, isFusionSuccess);  //先把当前帧（含成败标志）塞进 _newAddFrameBuffer。

	LogDebug("add_frame_to_group called. isFusionSuccess={}", isFusionSuccess);

	//非阻塞抢锁：
	//成功 → updating=true → 表示当前没有人在做“切换场”或“squeeze”；
	//失败 → updating=false → 直接返回，帧只留在缓存里。
	bool updating = _mtxForUpdata.try_lock();//如果获取失败，表示被其他占用;如果获取成功，bUpdating == true;
	
	LogDebug("try_lock result: {}", updating);

	int frameNumInBuffer = 0; //get new frame number in buffer
	//获取成功表示线程没有正在后台场更新，直接从buffer中把数据加入优化池及DataManager;
	//如果在更新，数据暂时积累在buffer中
	if (updating)
	{
		//_newAddFrameBuffer 中的数据加入到优化池
		frameNumInBuffer = add_frames_from_buffer();
		_mtxForUpdata.unlock();
	}
}

bool PoseFusionWorker::switch_scan_fields_ifNeeded()
{
	_enableBackFieldFusion = false;
	_mtxForUpdata.lock(); //后场融合完毕，该锁释放，m_bNeedSwith = true
	if (_needSwitch && _parentPtr->get_realTimeRegParam().isApplayRealtimeReg)
	{
		int frameNumInBuffer = add_frames_from_buffer();
		switch_scan_back_field(frameNumInBuffer);
		_mtxForGetMesh.lock();
		//获取切换完场后的网格
		int validFaceNum = 0;
		int validVertexNum = 0;
		std::vector<float>* pointWeight = nullptr;
		mastercontrol::AdtMesh* scanMesh = nullptr;
		std::vector<int>* vertexAIFlag = nullptr;
		get_mesh_after_switch_volume(_parentPtr->get_fusiontrack_handle(), 1,
			scanMesh, pointWeight, validVertexNum, validFaceNum, vertexAIFlag);
		_mtxForGetMesh.unlock();
		_switchSemaphore.post();
	}
	_mtxForUpdata.unlock();

	return true;
}

bool PoseFusionWorker::switch_fields()
{
	//新拼接逻辑下，switchFields与addFrameToGroup在不同线程调用，可能导致此时frameNumInBuffer不等于实际switch时需要传入的帧数，
	//在switchScanBackField中根据实际的Fast的帧数进行Switch;
	int frameNumInBuffer = add_frames_from_buffer();

	switch_scan_back_field(frameNumInBuffer);

	//通知优化线程完成前后场切换
	_switchSemaphore.post();
	return true;
}

int PoseFusionWorker::add_frames_from_buffer()
{
	std::lock_guard<std::mutex> lockFuard(_mtxForFrameBuffer);
	int addFramesCount = 0;

	RealtimeRegistWorker* pRealReg = get_real_reg_safe();
	LogDebug("PoseFusionWorker::add_frames_from_buffer called: pRealReg={}, buffer_size={}",
		pRealReg ? "valid" : "null", _newAddFrameBuffer.size());

	for (auto& frameData : _newAddFrameBuffer)
	{
		if (!frameData.currentFrame)
			continue;

		if (pRealReg)
		{
			LogDebug("Calling pRealReg->add_frame");
			if (pRealReg->add_frame(
				frameData.currentFrame, frameData.currentPose, frameData.fusionSuccess))
			{
				++addFramesCount;
				_parentPtr->record_track_result(frameData.currentFrame, frameData.currentPose, frameData.frameId);
			}
		}
		else
		{
			++addFramesCount;
			_parentPtr->record_track_result(frameData.currentFrame, frameData.currentPose, frameData.frameId);
		}
	}
	_newAddFrameBuffer.clear();
	// 累加自上次优化以来的帧数，用于触发全局优化
	_framesSinceLastOpt += addFramesCount;
	LogTrace("PoseFusionWorker: Added {} frames. Total since last Opt: {}", addFramesCount, _framesSinceLastOpt);
	return addFramesCount;
}

//加载一帧数据
void PoseFusionWorker::add_frame_to_buffer(ptrScanData buildFusionData, bool isFusionSuccess)
{
	ReturnDataFusionTeeth* returnDataFusion = dynamic_cast<ReturnDataFusionTeeth*>(buildFusionData->get_fusion_return_data());
	ReturnDataRebuildTeeth* returnDataBuild = dynamic_cast<ReturnDataRebuildTeeth*>(buildFusionData->get_rebuild_return_data());

	_mtxForFrameBuffer.lock();
	AddFrameData frameData;   //加入到后场的数据结构 包含pointimage和rt
	frameData.currentFrame = returnDataBuild->get_PointImage_ptr();
    if(frameData.currentFrame) frameData.frameId = frameData.currentFrame->get_id();
	frameData.currentPose = returnDataFusion->_currentFramRT;
	frameData.fusionSuccess = isFusionSuccess;
	frameData.scanData = buildFusionData;
	_newAddFrameBuffer.push_back(frameData);
	_mtxForFrameBuffer.unlock();
}

bool PoseFusionWorker::switch_scan_back_field(int newFrameNum)
{
	LogInfo("PoseFusionWorker: switch_scan_back_field called");
	// 这里执行真正的后场融合和切换逻辑，由 FusionTrackWorker 线程调用（此时 fusion 已暂停）

	// 重置累计帧数，防止重复触发
	{
		std::lock_guard<std::mutex> lock(_mtxForFrameBuffer);
		LogInfo("=========== GLOBAL_OPT_START =========== Recorded frames: {}", _framesSinceLastOpt); // 显式记录触发时的帧数
		_framesSinceLastOpt = 0;
	}

	// 1. 准备数据
	//降低前场融合的并行核数
	reset_code_num_teeth(_parentPtr->get_fusiontrack_handle(), 2);
	int parallelNum = 3;
	int frameNum = -1; // 全局优化，使用所有帧

	LogInfo("PoseFusionWorker: Calling fastReg_and_deleteNoise...");
	fastReg_and_deleteNoise(frameNum, parallelNum);
	LogInfo("PoseFusionWorker: fastReg_and_deleteNoise finished");

	std::vector<RangeImage*> allPointImages;
	std::vector<RigidMatrix> DeltaRTs;
	get_frame_and_rt(-1, allPointImages, DeltaRTs);

	// 显式从 RealtimeRegistWorker 获取 FastReg 算出的 deltaRTs，并计算绝对世界位姿 (World Poses)
	// ini_volume 需要绝对世界位姿；若传 delta 位姿会导致帧在原点堆叠
	RealtimeRegistWorker* pRealReg = get_real_reg_safe();
	if (pRealReg) {
		const std::vector<RigidMatrix>& fastRegRTs = pRealReg->get_current_deltaRts();
		
		if (!fastRegRTs.empty()) {
			std::vector<RigidMatrix> worldRTs;
			worldRTs.reserve(allPointImages.size());

			// 1. 对于已优化的帧：World = Delta * Original
			size_t optCount = std::min(fastRegRTs.size(), allPointImages.size());
			for (size_t i = 0; i < optCount; ++i) {
				if (allPointImages[i]) {
					// rts[i] 是 delta，datas[i] 是 original
					worldRTs.push_back(fastRegRTs[i] * allPointImages[i]->get_rigidMatrix());
				} else {
					worldRTs.push_back(fastRegRTs[i]); // Fallback
				}
			}

			// 2. 对于超出优化范围的帧（尾部）：使用最后一个 Delta 继续跟随，保持连续性
			if (allPointImages.size() > optCount) {
				const RigidMatrix& lastDelta = fastRegRTs.back();
				for (size_t i = optCount; i < allPointImages.size(); ++i) {
					if (allPointImages[i]) {
						worldRTs.push_back(lastDelta * allPointImages[i]->get_rigidMatrix());
					} else {
						// 应该不会发生，保持该位置
						RigidMatrix id; id.set_identity();
						worldRTs.push_back(id); 
					}
				}
			}

			// 更新我们传递给 ini_volume 的 RT 集合
			DeltaRTs = worldRTs;
			LogInfo("PoseFusionWorker: Converted DeltaRTs to WorldRTs for reconstruction (size={})", DeltaRTs.size());
		} else {
			LogWarn("PoseFusionWorker: FastReg RTs empty, reconstructing with original poses.");
			// 如果没有优化结果，至少使用原始位姿，而不是 Identity (空 DeltaRTs 在 get_frame_and_rt 中被初始化了吗? 
			// get_frame_and_rt 初始化了前半部分 Delta(Identity) 和后半部分 Identity? 
			// 最好在这里显式重置为原始位姿以防万一
			DeltaRTs.clear();
			for(auto* img : allPointImages) {
				if(img) DeltaRTs.push_back(img->get_rigidMatrix());
			}
		}
	}

	// Convert RangeImage* to PointImage* for ini_volume_and_fusion_all_frame_teeth
	std::vector<PointImage> tempPointImages(allPointImages.size());
	std::vector<PointImage*> allPointImagesForRebuild;
	allPointImagesForRebuild.reserve(allPointImages.size());

	for (size_t i = 0; i < allPointImages.size(); ++i) {
		if (allPointImages[i]) {
			RangeImage_convert_to_PointImage(*allPointImages[i], tempPointImages[i]);
			// Ensure the converted PointImage has the correct RT
			tempPointImages[i].set_rt(allPointImages[i]->get_rigidMatrix());
			allPointImagesForRebuild.push_back(&tempPointImages[i]);
		}
	}

	// 2. 重建后场 volume (ini_volume_and_fusion_all_frame_teeth)
	int time = 0;
	LogInfo("PoseFusionWorker: Rebuilding behind volume with {} frames. IsEmpty={}", 
		allPointImagesForRebuild.size(), allPointImagesForRebuild.empty());

	if (RetVal_OK != ini_volume_and_fusion_all_frame_teeth(_parentPtr->get_fusiontrack_handle(), allPointImagesForRebuild, DeltaRTs, parallelNum, time))
	{
		LogWarn("PoseFusionWorker: ini_volume_and_fusion_all_frame_teeth failed");
		_needSwitch = false; // [FIX] Clear flag to prevent infinite retry loop
		return false;
	}
	LogInfo("PoseFusionWorker: ini_volume_and_fusion_all_frame_teeth finished");

	// 3. 切换 volume
	std::vector<RangeImage*> newRangeImages;
	std::vector<PointImage*> incrementalPointImages;
	std::vector<RigidMatrix> incrementalDeltaRTs;
	// get_frame_and_rt(newFrameNum, newRangeImages, deltaRTs); // 不需要了，因为我们做了全量更新

	LogInfo("PoseFusionWorker: Finalizing switch. Incremental data size: {}, Incremental RT size: {}", 
		incrementalPointImages.size(), incrementalDeltaRTs.size());

	LogInfo("PoseFusionWorker: Calling switch_volume_only_fusion_frames...");
	int ret = switch_volume_only_fusion_frames(_parentPtr->get_fusiontrack_handle(),
		incrementalPointImages, incrementalDeltaRTs, 8);
	LogInfo("PoseFusionWorker: switch_volume_only_fusion_frames returned {}", ret);

	if (ret != 0)
	{
		_needSwitch = false; // Clear flag on failure
		return false;
	}

	_parentPtr->get_fusionTrackWorker_handle()->enable_reSynchDeltaInfo();

	// 清理快速注册对象 (防止 race condition)
	pRealReg = get_real_reg_safe();
	if (pRealReg) {
		pRealReg->cleanup_fast_reg();
		// Apply the pending optimization update now that the switch is complete
		pRealReg->apply_optimization_update();
	}

	_needSwitch = false;
	return true;
}

bool PoseFusionWorker::fusion_scan_backField_waitSwitch(bool wait)
{
	_mtxForUpdata.lock();
	if (_enableBackFieldFusion && _parentPtr->get_realTimeRegParam().isApplayRealtimeReg)
	{
		auto optStartTime = std::chrono::steady_clock::now();
		int startFrameCount = 0;
		{
			std::vector<RangeImage*> tempFrames;
			_parentPtr->get_record_track_result(tempFrames);
			startFrameCount = (int)tempFrames.size();
		}
		LogInfo("=========== GLOBAL_OPT_START =========== Recorded frames: {}", startFrameCount);
		LogInfo("[OPTIMIZATION_REPORT] OPT_START: FrameCount={}, Type=Global(Fusion)", startFrameCount);
		//防止在后场融合期间前场删除杂数据，导致前后场切换后数据不一致
		_parentPtr->get_fusionTrackWorker_handle()->set_whether_delete_island(false);

		//降低前场融合的并行核数
		reset_code_num_teeth(_parentPtr->get_fusiontrack_handle(), 2);
		//int parallelNum = omp_get_max_threads() > 10 ? 4 : 3;
		int parallelNum = 3;
		int frameNum = -1;
		fastReg_and_deleteNoise(frameNum, parallelNum);

		std::vector<RangeImage*> allRangeImages;
		std::vector<RigidMatrix> DeltaRTs;
		//get_frame_and_rt(-1, allRangeImages, DeltaRTs); // [REPLACED] Direct retrieval lacks absolute pose calculation

		// Calculate Absolute World Poses for Reconstruction
		_parentPtr->get_record_track_result(allRangeImages);
		RealtimeRegistWorker* pRealReg = get_real_reg_safe();
		
		bool logicApplied = false;
		if (pRealReg) {
			const std::vector<RigidMatrix>& fastRegRTs = pRealReg->get_current_deltaRts();
			if (!fastRegRTs.empty()) {
				DeltaRTs.reserve(allRangeImages.size());
				size_t optCount = std::min(fastRegRTs.size(), allRangeImages.size());
				
				// 1. Optimized Frames: World = Delta * Original
				for (size_t i = 0; i < optCount; ++i) {
					if (allRangeImages[i]) {
						DeltaRTs.push_back(fastRegRTs[i] * allRangeImages[i]->get_rigidMatrix());
					} else {
						DeltaRTs.push_back(fastRegRTs[i]);
					}
				}
				// 2. Trailing Frames: Follow last delta
				if (allRangeImages.size() > optCount) {
					const RigidMatrix& lastDelta = fastRegRTs.back();
					for (size_t i = optCount; i < allRangeImages.size(); ++i) {
						if (allRangeImages[i]) {
							DeltaRTs.push_back(lastDelta * allRangeImages[i]->get_rigidMatrix());
						} else {
							RigidMatrix id; id.set_identity();
							DeltaRTs.push_back(id);
						}
					}
				}
				logicApplied = true;
				LogInfo("PoseFusionWorker: Calculated WorldRTs for {} frames.", DeltaRTs.size());
			}
		}

		if (!logicApplied) {
			LogWarn("PoseFusionWorker: FastReg empty, falling back to original poses.");
			DeltaRTs.clear();
			for(auto* img : allRangeImages) {
				if(img) DeltaRTs.push_back(img->get_rigidMatrix());
				else { RigidMatrix id; id.set_identity(); DeltaRTs.push_back(id); }
			}
		}

		// Convert RangeImage to PointImage for optimization
		std::vector<PointImage*> allPointImages_converted;
		for (auto* rImg : allRangeImages) {
			PointImage* pImg = new PointImage();
			RangeImage_convert_to_PointImage(*rImg, *pImg);
			allPointImages_converted.push_back(pImg);
		}

		LogInfo("Global Optimization: Prepared {} frames for fusion (Converted from RangeImage)", allPointImages_converted.size());

		int time = 0;
		// Use actual data instead of dummy
		RetVal optRet = ini_volume_and_fusion_all_frame_teeth(_parentPtr->get_fusiontrack_handle(), allPointImages_converted, DeltaRTs, parallelNum, time);

		// Delete temporary PointImages
		for (auto* pImg : allPointImages_converted) {
			delete pImg;
		}
		allPointImages_converted.clear();

		if (RetVal_OK != optRet)
		{
			_mtxForUpdata.unlock();
			auto optEndTime = std::chrono::steady_clock::now();
			auto elapsedMs = std::chrono::duration_cast<std::chrono::milliseconds>(optEndTime - optStartTime).count();
			LogInfo("=========== GLOBAL_OPT_END (FAILED) =========== Recorded frames: {}, Elapsed: {} ms", startFrameCount, elapsedMs);
			return false;
		}
		int frameNumInBuffer = get_frame_number_in_buffer();
		while (frameNumInBuffer > 10) //如果当前核数大于10帧，只进行后场融合。小于10帧时才进行切换
		{
			int newAddedNum = add_frames_from_buffer();
			fastReg_and_deleteNoise(newAddedNum, parallelNum);

			//获取新扫的数据
			std::vector<RangeImage*> newRangeImages;
			std::vector<RigidMatrix> newDeltaRTs;
			get_frame_and_rt(newAddedNum, newRangeImages, newDeltaRTs);

			// Convert new RangeImages to PointImages
			std::vector<PointImage*> newPointImages_converted;
			for (auto* rImg : newRangeImages) {
				PointImage* pImg = new PointImage();
				RangeImage_convert_to_PointImage(*rImg, *pImg);
				newPointImages_converted.push_back(pImg);
			}
			
			RetVal loopOptRet = ini_volume_and_fusion_all_frame_teeth(_parentPtr->get_fusiontrack_handle(), newPointImages_converted, newDeltaRTs, parallelNum, time);
			
			// Delete temporary PointImages
			for (auto* pImg : newPointImages_converted) {
				delete pImg;
			}
			newPointImages_converted.clear();

			if (0 != loopOptRet)
			{
				_mtxForUpdata.unlock();
				auto optEndTime = std::chrono::steady_clock::now();
				auto elapsedMs = std::chrono::duration_cast<std::chrono::milliseconds>(optEndTime - optStartTime).count();
				LogInfo("=========== GLOBAL_OPT_END (FAILED LOOP) =========== Recorded frames: {}, Elapsed: {} ms", startFrameCount, elapsedMs);
				return false;
			}
			frameNumInBuffer = get_frame_number_in_buffer();
		}
		_needSwitch = true;
		
		// ZhouDev: 修复死锁，当前台调用且 wait == false 时，直接切换
		if (!wait) {
			LogInfo("GLOBAL_OPT: Performing direct switch (Foreground thread context)...");
			// 关键点：前台线程，不需要等待，可以切换。
			int frameNumInBuffer = add_frames_from_buffer();
			switch_scan_back_field(frameNumInBuffer); //_needSwitch在内部置为false
			_mtxForUpdata.unlock();
			_switchSemaphore.post(); //完成切换，给_switchSemaphore.wait()放入一个信号
		} else {
			_mtxForUpdata.unlock();
		}

		LogInfo("GLOBAL_OPT_WAIT_SEMAPHORE: Requesting switch from frontend (Wait={})...", wait);
		_switchSemaphore.wait();//等待完成前后场切换
		LogInfo("GLOBAL_OPT_RESUME: Switch completed.");
		_mtxForGetMesh.lock();
		//获取切换完场后的网格
		int validFaceNum = 0;
		int validVertexNum = 0;
		std::vector<float>* pointWeight = nullptr;
		mastercontrol::AdtMesh* scanMesh = nullptr;
		std::vector<int>* vertexAIFlag = nullptr;
		get_mesh_after_switch_volume(_parentPtr->get_fusiontrack_handle(), 1,
			scanMesh, pointWeight, validVertexNum, validFaceNum, vertexAIFlag);

		//goto 更新fusion线程中的整体点云

		_parentPtr->get_fusionTrackWorker_handle()->set_whether_delete_island(true); //swtich 结束后开启杂数据删除
		reset_code_num_teeth(_parentPtr->get_fusiontrack_handle(), _parentPtr->get_fusionParam().codeNumSet);
		_mtxForGetMesh.unlock();

		// Notify frontend tracker to re-sync with new volume coordinates
		// This fixes the "Fracture" artifact where tracking continues on old coordinates.
		_parentPtr->get_fusionTrackWorker_handle()->enable_reSynchDeltaInfo();

		// Apply pending optimization updates to registration
		RealtimeRegistWorker* pRealRegSync = get_real_reg_safe();
		if (pRealRegSync) {
			pRealRegSync->cleanup_fast_reg();
			pRealRegSync->apply_optimization_update();
		}

		auto optEndTime = std::chrono::steady_clock::now();
		auto elapsedMs = std::chrono::duration_cast<std::chrono::milliseconds>(optEndTime - optStartTime).count();
		int endFrameCount = 0;
		{
			std::vector<RangeImage*> tempFrames;
			_parentPtr->get_record_track_result(tempFrames);
			endFrameCount = (int)tempFrames.size();
		}
		LogInfo("=========== GLOBAL_OPT_END =========== Recorded frames: {}, Elapsed: {} ms", endFrameCount, elapsedMs);
		LogInfo("[OPTIMIZATION_REPORT] APPLIED: Count={}, Elapsed={}ms", endFrameCount, elapsedMs);

		return true;
	}
	else
	{
		_mtxForUpdata.unlock();
		return false;
	}
}

void PoseFusionWorker::fastReg_and_deleteNoise(int& deleteFrameNum, int parallelNum)
{
	{
		std::vector<RangeImage*> resourceRangeImages;
		_parentPtr->get_record_track_result(resourceRangeImages);

		RealtimeRegistWorker* pRealReg = get_real_reg_safe();
		if (!pRealReg)
			return;

		// [FIX] Convert RangeImage to PointImage for Fast Reg
		std::vector<PointImage*> allPointImages_converted;
		allPointImages_converted.reserve(resourceRangeImages.size());
		for (auto* rImg : resourceRangeImages) {
			if (rImg) {
				PointImage* pImg = new PointImage();
				RangeImage_convert_to_PointImage(*rImg, *pImg);
				allPointImages_converted.push_back(pImg);
			}
		}

		int sizeOldRegFrame = (int)pRealReg->get_current_deltaRts().size();
		// Pass the converted images
		const std::vector<RigidMatrix>& deltaRT_new = pRealReg->get_fast_regNewDeltaRts(allPointImages_converted);

		// [Cleanup] Delete temporary PointImages
		for (auto* pImg : allPointImages_converted) {
			delete pImg;
		}
		allPointImages_converted.clear();

		int faseRegSize = (int)deltaRT_new.size() - sizeOldRegFrame;
		if (deleteFrameNum >= 0 && faseRegSize >= 0)
		{
			deleteFrameNum = faseRegSize;
		}
	}
	delete_frame_noisy_points(deleteFrameNum, parallelNum);
}

bool PoseFusionWorker::delete_frame_noisy_points(int updataFrameNum, int parallelNum)
{
	std::vector<RangeImage*> rangeImages;
	_parentPtr->get_record_track_result(rangeImages);

	RealtimeRegistWorker* pRealReg = get_real_reg_safe();
	if (!pRealReg)
		return false;

	const std::vector<RigidMatrix>& lastDeltaRTs = pRealReg->get_last_deltaRts();
	int startIdx = 0;
	if (updataFrameNum < 0)
		startIdx = 0;
	else
		startIdx = updataFrameNum > (int)rangeImages.size() ? 0 : ((int)rangeImages.size() - updataFrameNum);

	std::vector<RangeImage*> RangeImages2DelPoints(rangeImages.begin() + startIdx, rangeImages.end());
	std::vector<RigidMatrix> deltaRts;
	int pointImageSize = (int)rangeImages.size() - startIdx;
	deltaRts.reserve(pointImageSize);
	int currIdx = startIdx;
	for (; currIdx < lastDeltaRTs.size(); ++currIdx)
	{
		deltaRts.push_back(lastDeltaRTs[currIdx]);
	}
	for (; currIdx < rangeImages.size(); ++currIdx)
	{
		RigidMatrix rt; rt.set_identity();
		deltaRts.push_back(std::move(rt));
	}

	if (!delete_frames_parallel(RangeImages2DelPoints, deltaRts, parallelNum))
	{
		return false;
	}

	//updata Image in reg
	{
		for (int i = startIdx; i < rangeImages.size(); ++i)
		{
			bool ret(false);
			if (rangeImages[i]->get_vn() < 2500)
				ret = true;
			// Sync updated frame data (and RTs!) to RealtimeRegistWorker
			// This fixes the "Layer Cake" artifact by ensuring Registration uses cleaned data.
			pRealReg->updata_frame_data(i, *rangeImages[i]);
		}
	}
	return true;
}

bool PoseFusionWorker::delete_frames_parallel(std::vector<RangeImage*>& oriDataSet, const std::vector<RigidMatrix>& deltaRts,
	int parallelNum, const float disToIso)
{
	if (oriDataSet.size() != deltaRts.size())
	{
		return false;
	}
#if 0
	auto func = [&](const tbb::blocked_range<size_t>& br)
		{
			for (size_t idx = br.begin(); idx < br.end(); ++idx)
			{
				if (oriDataSet[idx]->get_vn() > 0)
					if (delete_single_frame_point_teeth(
						_parentPtr->get_fusiontrack_handle(), *oriDataSet[idx], deltaRts[idx], disToIso) == RetVal_OK)
						oriDataSet[idx]->squeeze(false);
			}
		};

	tbb::task_arena threadLimit(parallelNum);
	threadLimit.execute([&]
		{
			tbb::parallel_for(tbb::blocked_range<size_t>(0, oriDataSet.size()), func, tbb::auto_partitioner());
		});
#else
	for (int idx = 0; idx < oriDataSet.size(); idx++) {
		if (oriDataSet[idx]->get_vn() > 0) {
			PointImage ptImg;
			RangeImage_convert_to_PointImage(*oriDataSet[idx], ptImg);
			if (delete_single_frame_point_teeth(_parentPtr->get_fusiontrack_handle(), ptImg, deltaRts[idx], disToIso) == 0) {
				PointImage_convert_to_RangeImage(ptImg, *oriDataSet[idx]);
				oriDataSet[idx]->squeeze(false);
			}
		}
	}
#endif

	return true;
}

void PoseFusionWorker::get_frame_and_rt(int framesNum, std::vector<RangeImage*>& rangeImages, std::vector<RigidMatrix>& deltaRts)
{
	std::vector<RangeImage*> allRangeImages;
	_parentPtr->get_record_track_result(allRangeImages);

	int pImagSize = (int)allRangeImages.size();

	RealtimeRegistWorker* pRealReg = get_real_reg_safe();
	const std::vector<RigidMatrix>& deltaRTs = pRealReg ? pRealReg->get_current_deltaRts() : std::vector<RigidMatrix>();

	int startIdx = 0;
	if (framesNum < 0)
		startIdx = 0;
	else
		startIdx = pImagSize - framesNum;
	int fSize = pImagSize - startIdx;
	rangeImages.clear(); rangeImages.resize(fSize);
	copy(allRangeImages.begin() + startIdx, allRangeImages.end(), rangeImages.begin());
	deltaRts.clear(); deltaRts.reserve(fSize);
	int currIdx = startIdx;
	for (; currIdx < deltaRTs.size(); ++currIdx)
	{
		deltaRts.push_back(deltaRTs[currIdx]);
	}
	for (; currIdx < pImagSize; ++currIdx)
	{
		RigidMatrix rt; rt.set_identity();
		deltaRts.push_back(std::move(rt));
	}
}

int PoseFusionWorker::get_frame_number_in_buffer()
{
	std::lock_guard<std::mutex> lockFuard(_mtxForFrameBuffer);
	return (int)_newAddFrameBuffer.size();
}

bool PoseFusionWorker::refine_frame_data()
{
	// 目的是停止扫描时对pointImage进行洗单片，
	// 但是从未（包含git历史版本）被调用过，因此保留为空函数
    return true;
}

bool PoseFusionWorker::check_need_switch()
{
	// 逻辑 1: 算法引擎原本就请求了更新（如关键帧触发）
	if (_needSwitch) return true;

	// 逻辑 2: 基于缓冲区的阈值判断（收尾优化）
	// 当积压的帧数达到阈值时，强制触发切换。
	std::lock_guard<std::mutex> lock(_mtxForFrameBuffer);
	int threshold = _parentPtr->get_realTimeRegParam().opt.switchFrameThreshold;

	if (_newAddFrameBuffer.size() >= threshold) {
		LogInfo("PoseFusionWorker: check_need_switch forced by buffer threshold (size={}, threshold={})", 
			_newAddFrameBuffer.size(), threshold);
		return true;
	}

	return false;
}

bool PoseFusionWorker::force_global_optimization(std::shared_ptr<std::promise<void>> prom)
{
	// ZhouDev: Cruise heartbeat - verifying callback is alive
	LogTrace("PoseFusionWorker: Callback poll received (need_update check)...");
	
	// Only trigger the heavy sync waitSwitch if there's an actual update pending.
	// This prevents the system from accidentally hanging during idle frames.
	bool shouldTrigger = false;
	if (auto pRealReg = get_real_reg_safe()) {
		shouldTrigger = pRealReg->need_update();
	}

	bool ret = true;
	if (shouldTrigger) {
		LogWarn("PoseFusionWorker: [AUTO-TRIGGER] Pending update detected. Moving to sync waitSwitch (Direct)...");
		ret = fusion_scan_backField_waitSwitch(false);
	}

    if (prom) {
        try {
            prom->set_value();
        }
        catch (...) {}
    }
    return ret;
}