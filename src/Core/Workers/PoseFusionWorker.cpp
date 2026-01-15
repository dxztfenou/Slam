#include "PoseFusionWorker.h"
#include "FusionAlgoManagerTeeth.h"
#include "FusionTrackInterface.h"
#include "ReturnDataFusionTeeth.h"
#include "ReturnDataRebuildTeeth.h"
#include "ScanData.h"
#include "FusionDataTeeth.h"
#include "RealtimeMarchingCubes.h"
#include "RangeImage.h"
#include "RigidMatrix.h"
#include "Log.h"
#include <utility>
#include <vector>
#include <iostream>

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
		// [修正] 对于离线加载的帧，使用负数 ID 进行去重标识，避免与实时扫描 ID (>=0) 冲突
		_parentPtr->record_track_result((*allPointImages)[i], (*allRTs)[i], -(i + 1));
	}

	return true;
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

std::vector<RigidMatrix> PoseFusionWorker::get_deltaRts_of_regist()
{
	if (_pRealReg && !_isRealRegDestroying)
		return _pRealReg->get_last_deltaRts(true);//需要等reg的callback返回
	return std::vector<RigidMatrix>();
}

RealtimeRegistWorker* PoseFusionWorker::get_real_reg_safe()
{
	if (_isRealRegDestroying.load(std::memory_order_acquire)) {
		return nullptr;
	}
	return _pRealReg.get();
}

bool PoseFusionWorker::force_global_optimization(std::shared_ptr<std::promise<void>> prom)
{
	// Safely clear old promise if it exists (prevent deadlocks in caller)
	if (_globalOptimizationPromise) {
		try {
			_globalOptimizationPromise->set_value();
		} catch(...) {} 
	}
	_globalOptimizationPromise = prom;

	if (_isRealRegDestroying) {
		if (_globalOptimizationPromise) {
			_globalOptimizationPromise->set_value();
			_globalOptimizationPromise = nullptr;
		}
		return false;
	}
	
	auto* reg = get_real_reg_safe();
	if (reg) {
		reg->force_optimization();
		return true;
	} else {
		// If reg is missing, we must unblock
		if (_globalOptimizationPromise) {
			_globalOptimizationPromise->set_value();
			_globalOptimizationPromise = nullptr;
		}
	}
	return false;
}

void PoseFusionWorker::add_frame_to_group(ptrScanData buildFusionData, bool isFusionSuccess)
{
	add_frame_to_buffer(buildFusionData, isFusionSuccess);  //先把当前帧（含成败标志）塞进 _newAddFrameBuffer。

	//非阻塞抢锁：
	//成功 → updating=true → 表示当前没有人在做“切换场”或“squeeze”；
	//失败 → updating=false → 直接返回，帧只留在缓存里。
	bool updating = _mtxForUpdata.try_lock();//如果获取失败，表示被其他占用;如果获取成功，bUpdating == true;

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

	if (check_need_switch() && _parentPtr->get_realTimeRegParam().isApplayRealtimeReg)
	{
		// switch_fields handles locking and logic internaly
		return switch_fields();
	}

	return true;
}

bool PoseFusionWorker::switch_fields()
{
	auto switchStartTime = std::chrono::steady_clock::now(); // 计时开始
	
	int totalRecordedFramesStart = 0;
	{
		std::vector<RangeImage*> historicalFrames;
		_parentPtr->get_record_track_result(historicalFrames);
		totalRecordedFramesStart = (int)historicalFrames.size();
	}
	LogInfo("=========== GLOBAL_OPT_START =========== Recorded frames: {}", totalRecordedFramesStart);

	std::lock_guard<std::recursive_mutex> lock(_mtxForUpdata);
	
	//新拼接逻辑下，switchFields与addFrameToGroup在不同线程调用，可能导致此时frameNumInBuffer不等于实际switch时需要传入的帧数，
	//在switchScanBackField中根据实际的Fast的帧数进行Switch;
	int frameNumInBuffer = add_frames_from_buffer();

	LogInfo("PoseFusionWorker: Calling switch_scan_back_field with {} frames...", frameNumInBuffer);
	bool ret = switch_scan_back_field(frameNumInBuffer);
	LogInfo("PoseFusionWorker: switch_scan_back_field returned {}", ret);

	LogInfo("PoseFusionWorker: acquiring _mtxForGetMesh...");
	_mtxForGetMesh.lock();
	LogInfo("PoseFusionWorker: _mtxForGetMesh acquired. Calling get_mesh_after_switch_volume...");

	//获取切换完场后的网格
	int validFaceNum = 0;
	int validVertexNum = 0;
	std::vector<float>* pointWeight = nullptr;
	mastercontrol::AdtMesh* scanMesh = nullptr;
	std::vector<int>* vertexAIFlag = nullptr;
	get_mesh_after_switch_volume(_parentPtr->get_fusiontrack_handle(), 1,
		scanMesh, pointWeight, validVertexNum, validFaceNum, vertexAIFlag);

	LogInfo("PoseFusionWorker: get_mesh_after_switch_volume finished.");

	_parentPtr->get_fusionTrackWorker_handle()->set_whether_delete_island(true); //swtich 结束后开启杂数据删除
	reset_code_num_teeth(_parentPtr->get_fusiontrack_handle(), _parentPtr->get_fusionParam().codeNumSet);

	_mtxForGetMesh.unlock();
	LogInfo("PoseFusionWorker: _mtxForGetMesh unlocked. Switch sequence complete.");

	//通知优化线程完成前后场切换
	// _switchSemaphore.post();
	
	// Fulfill the global optimization promise if it exists
	if (_globalOptimizationPromise) {
		try {
			_globalOptimizationPromise->set_value();
		}
		catch (...) {
			LogWarn("PoseFusionWorker: Failed to set promise value.");
		}
		_globalOptimizationPromise = nullptr;
	}

	auto switchEndTime = std::chrono::steady_clock::now();
	auto elapsedMs = std::chrono::duration_cast<std::chrono::milliseconds>(switchEndTime - switchStartTime).count();

	// 使用更稳健的方式获取帧数
	std::vector<RangeImage*> finalFrames;
	_parentPtr->get_record_track_result(finalFrames);
	int totalRecordedFrames = (int)finalFrames.size();

	LogInfo("=========== GLOBAL_OPT_END =========== Recorded frames: {}, Elapsed: {} ms", totalRecordedFrames, elapsedMs);
	return true;
}

int PoseFusionWorker::add_frames_from_buffer()
{
	std::vector<AddFrameData> tempBuffer;
	{
		std::lock_guard<std::mutex> lockFuard(_mtxForFrameBuffer);
		tempBuffer.swap(_newAddFrameBuffer);
	}

	int addFramesCount = 0;

	RealtimeRegistWorker* pRealReg = get_real_reg_safe();

	for (auto& frameData : tempBuffer)
	{
		if (!frameData.currentFrame)
			continue;

		// [修正] 从 scanData 中提取显式帧 ID 进行去重记录
		int frameId = -1;
		if (frameData.scanData) {
			FusionDataTeeth* fusData = dynamic_cast<FusionDataTeeth*>(frameData.scanData->get_fusion_data());
			if (fusData) frameId = fusData->get_frameId();
		}

		if (pRealReg)
		{
			if (pRealReg->add_frame(
				frameData.currentFrame, frameData.currentPose, frameData.fusionSuccess))
			{
				++addFramesCount;
				_parentPtr->record_track_result(frameData.currentFrame, frameData.currentPose, frameId);
			}
		}
		else
		{
			++addFramesCount;
			_parentPtr->record_track_result(frameData.currentFrame, frameData.currentPose, frameId);
		}
	}
	// _newAddFrameBuffer.clear();
	// _newAddFrameBuffer.clear();

	// [FIX] Active Pooling for Optimization Request
	// Check if the registration module needs an update (optimization)
	// This ensures we trigger optimization even if the pause logic is flaky
	if (pRealReg && pRealReg->need_update()) {
		// LogInfo("PoseFusionWorker: Registration module requested update, setting _needSwitch = true");
		_needSwitch = true;
	}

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
	// 原版 Bug 修复：ini_volume 需要绝对位姿，传入 Delta 会导致所有帧在原点堆叠 ("千层饼")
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

	// [FIX] Convert RangeImage* to PointImage* for ini_volume_and_fusion_all_frame_teeth
	std::vector<PointImage> tempPointImages(allPointImages.size());
	std::vector<PointImage*> allPointImages_dummy;
	allPointImages_dummy.reserve(allPointImages.size());

	for (size_t i = 0; i < allPointImages.size(); ++i) {
		if (allPointImages[i]) {
			RangeImage_convert_to_PointImage(*allPointImages[i], tempPointImages[i]);
			// Ensure the converted PointImage has the correct RT
			tempPointImages[i].set_rt(allPointImages[i]->get_rigidMatrix());
			allPointImages_dummy.push_back(&tempPointImages[i]);
		}
	}

	// 2. 重建后场 volume (ini_volume_and_fusion_all_frame_teeth)
	int time = 0;
	LogInfo("PoseFusionWorker: Calling ini_volume_and_fusion_all_frame_teeth with {} frames...", allPointImages_dummy.size());
	if (RetVal_OK != ini_volume_and_fusion_all_frame_teeth(_parentPtr->get_fusiontrack_handle(), allPointImages_dummy, DeltaRTs, parallelNum, time))
	{
		LogWarn("PoseFusionWorker: ini_volume_and_fusion_all_frame_teeth failed");
		_needSwitch = false; // [FIX] Clear flag to prevent infinite retry loop
		return false;
	}
	LogInfo("PoseFusionWorker: ini_volume_and_fusion_all_frame_teeth finished");

	//fusion_global_optimization(_parentPtr->get_fusiontrack_handle());

	// 3. 切换 volume
	std::vector<RangeImage*> newRangeImages;
	std::vector<PointImage*> newRangeImages_dummy;
	std::vector<RigidMatrix> deltaRTs_dummy;
	// get_frame_and_rt(newFrameNum, newRangeImages, deltaRTs); // 不需要了，因为我们做了全量更新

	LogInfo("PoseFusionWorker: Calling switch_volume_only_fusion_frames...");
	int ret = switch_volume_only_fusion_frames(_parentPtr->get_fusiontrack_handle(),
		newRangeImages_dummy, deltaRTs_dummy, 8);
	LogInfo("PoseFusionWorker: switch_volume_only_fusion_frames returned {}", ret);

	if (ret != 0)
	{
		_needSwitch = false; // [FIX] Clear flag on failure
		return false;
	}

	_parentPtr->get_fusionTrackWorker_handle()->enable_reSynchDeltaInfo();

	// 清理快速注册对象 (防止 race condition)
	pRealReg = get_real_reg_safe();
	if (pRealReg) {
		pRealReg->cleanup_fast_reg();
		// [FIX] Apply the pending optimization update now that the switch is complete
		pRealReg->apply_optimization_update();
	}

	_needSwitch = false;
	return true;
}

bool PoseFusionWorker::fusion_scan_backField_waitSwitch()
{
	if (_enableBackFieldFusion.load() && _parentPtr->get_realTimeRegParam().isApplayRealtimeReg)
	{
		// 仅仅设置标志位，立即返回。繁重的重建工作移交到 switch_fields (FusionTrackWorker 线程)
		_needSwitch.store(true);
		return true;
	}
	else
	{
		return false;
	}
}

void PoseFusionWorker::fastReg_and_deleteNoise(int& deleteFrameNum, int parallelNum)
{
	{
		LogInfo("Fast regist");
		std::vector<RangeImage*> resourceRangeImages;
		_parentPtr->get_record_track_result(resourceRangeImages);

		RealtimeRegistWorker* pRealReg = get_real_reg_safe();
		if (!pRealReg)
			return;

		int sizeOldRegFrame = (int)pRealReg->get_current_deltaRts().size();
		const std::vector<RigidMatrix>& deltaRT_new = pRealReg->get_fast_regNewDeltaRts(resourceRangeImages);

		int faseRegSize = (int)deltaRT_new.size() - sizeOldRegFrame;
		if (deleteFrameNum >= 0 && faseRegSize >= 0)
		{
			deleteFrameNum = faseRegSize;
			std::cout << "deleteFrameNum= " << deleteFrameNum << "is modified to fastedSize= " << faseRegSize << std::endl;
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
			// This ensures Registration has the valid RTs that Fusion uses, fixing Identity logs.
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
			// 直接调用 RangeImage 重载版本，无需转换
			if (delete_single_frame_point_teeth(_parentPtr->get_fusiontrack_handle(), *oriDataSet[idx], deltaRts[idx], disToIso) == 0) {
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
	// [修复思路 2] 位姿重打基准 (Pose Rebasing)
	// 计算最后一帧优化帧的跳变增量 (Jump = Optimized / Original)
	RigidMatrix jump; jump.set_identity();
	if (!deltaRTs.empty() && deltaRTs.size() <= allRangeImages.size()) {
		int lastOptIdx = (int)deltaRTs.size() - 1;
		jump = deltaRTs.back() * allRangeImages[lastOptIdx]->get_rigidMatrix().inverse();
	}

	for (; currIdx < pImagSize; ++currIdx)
	{
		// [修正] 应用 Jump 到后缀帧的原始追踪位姿上，从而消除 100 帧与 101 帧之间的层状断层。
		deltaRts.push_back(jump * allRangeImages[currIdx]->get_rigidMatrix());
	}
}

int PoseFusionWorker::get_frame_number_in_buffer()
{
	std::lock_guard<std::mutex> lockFuard(_mtxForFrameBuffer);
	return (int)_newAddFrameBuffer.size();
}

// ZhouDev1204: Active Trigger for Global Optimization
// Check both the flag and the buffer size to ensure we don't hold frames indefinitely.
bool PoseFusionWorker::check_need_switch()
{
	if (_needSwitch) return true;

	// Check if buffer has accumulated enough frames to warrant a switch.
	// This ensures that even if RealtimeRegistWorker thinks it has 0 frames (because they are buffered here),
	// we force a transfer once we have a batch.
	std::lock_guard<std::mutex> lock(_mtxForFrameBuffer);
	// We use switchFrameThreshold (default 50) as a safe default threshold to match the typical optimization interval.
	int threshold = _parentPtr->get_realTimeRegParam().opt.switchFrameThreshold;
	if (_newAddFrameBuffer.size() >= threshold) {
		return true;
	}
	return false;
}