#include "RealtimeRegistWorker.h"
#include "FusionAlgoManagerTeeth.h"
#include "PoseFusionWorker.h"
#include "ContinuousRegistrationWithKeyframe.h"
#include "Eigen/Core"
#include <thread>

static Eigen::Vector3f get_genter_of_gravity(const std::vector<Eigen::Vector3f>& vCoords)
{
	int sample = 4;
	Eigen::Vector3f value(0, 0, 0);
	int num = vCoords.size();
	for (int i = 0; i < num; i += sample)
		value += vCoords[i];

	int sampleNum = num / sample;
	return value = value / (sampleNum * (1.0));
}

RealtimeRegistWorker::RealtimeRegistWorker(void* parentPtr)
{
	std::lock_guard<std::recursive_mutex> lk(m_regMtx);
	_parentPtr = (FusionAlgoManagerTeeth*)parentPtr;
	ContinuousRegistration::CallBack func = std::bind(
		&RealtimeRegistWorker::realTime_regist_callBack, this, std::placeholders::_1, std::placeholders::_2, std::placeholders::_3);
	_realTimeReg = ContinuousRegistration::create(
		func, ContinuousRegistration::KeyframeDentalVersion, _parentPtr->get_realTimeRegParam().opt);
	_fastReg = nullptr;
}

RealtimeRegistWorker::~RealtimeRegistWorker()
{
	// 第一步：标记正在析构，阻止新的回调操作
	_isDestroying.store(true, std::memory_order_release);

	// 第二步：获取锁，确保任何进行中的回调完成
	std::lock_guard<std::recursive_mutex> lk(m_regMtx);

	// 第三步：清理资源
	_realTimeReg = nullptr;
	_fastReg = nullptr;
	_parentPtr = nullptr;
}

// 新增：标记对象正在析构的方法
void RealtimeRegistWorker::mark_as_destroying()
{
	_isDestroying.store(true, std::memory_order_release);
}

void RealtimeRegistWorker::pause_regist_worker()
{
	auto pReg = dynamic_cast<RegContinousWithKeyFrame*>(_realTimeReg.get());
	if (pReg) {
		pReg->pause_worker();
		LogInfo("RealtimeRegistWorker: registration worker paused.");
	}
}

void RealtimeRegistWorker::resume_regist_worker()
{
	auto pReg = dynamic_cast<RegContinousWithKeyFrame*>(_realTimeReg.get());
	if (pReg) {
		pReg->resume_worker();
		LogInfo("RealtimeRegistWorker: registration worker resumed.");
	}
}

bool RealtimeRegistWorker::wait_for_fresh_pending_update(int timeout_ms)
{
	auto pReg = dynamic_cast<RegContinousWithKeyFrame*>(_realTimeReg.get());
	if (!pReg) {
		LogWarn("RealtimeRegistWorker: wait_for_fresh_pending_update skipped, registration object unavailable.");
		return false;
	}

	unsigned long long startGeneration = _pendingGeneration.load(std::memory_order_acquire);
	pReg->resume_worker();
	// 触发一轮自然计算；只发一次请求，避免重回 FORCE RUN 死循环
	pReg->set_update(true);

	auto start = std::chrono::steady_clock::now();
	while (true) {
		if (_pendingGeneration.load(std::memory_order_acquire) > startGeneration) {
			LogInfo("RealtimeRegistWorker: fresh pending update observed after pause request.");
			return true;
		}
		auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
			std::chrono::steady_clock::now() - start).count();
		if (elapsed >= timeout_ms) {
			LogWarn("RealtimeRegistWorker: wait_for_fresh_pending_update timed out after {} ms.", timeout_ms);
			return false;
		}
		std::this_thread::sleep_for(std::chrono::milliseconds(20));
	}
}

void RealtimeRegistWorker::realTime_regist_callBack(std::vector<RigidMatrix> deltaRts, std::vector<bool> validFrames,
	std::vector<bool> needPersists)
{
	LogInfo("RealtimeRegistWorker: Callback entered (deltaRts size: {})", deltaRts.size());
	// 检查是否正在析构，如果是则直接返回
	if (_isDestroying.load(std::memory_order_acquire))
	{
		return;
	}

	// 如果当前处于 PauseOptimizing 或 Paused 状态，丢弃回调结果。
	// DirectImpl 优化完成后也会触发此回调，但此时 ContinuousRegistration
	// 不应再被唤醒，否则会导致 Pause 后台线程额外循环。
	if (_parentPtr && !_parentPtr->is_scan_running())
	{
		LogInfo("RealtimeRegistWorker: Callback discarded (pause state active, not Running).");
		return;
	}

	auto realTimeReg = _realTimeReg;
	if (realTimeReg != nullptr)
	{
		std::lock_guard<std::recursive_mutex> lk(m_regMtx);

		// 二次检查：获取锁后再次验证
		if (_isDestroying.load(std::memory_order_acquire))
		{
			return;
		}

		bool needUpdate = realTimeReg->need_update();
		LogInfo("RealtimeRegistWorker: Callback checking needUpdate: {}", needUpdate);
		if (needUpdate)
		{
			// [origin版对比] 原版(workerorigin/realTimeRegistWorker.cpp)在此回调内直接执行：
			//   create_fast_regist_object() -> fusion_scan_backField_waitSwitch() -> done_update() -> delete_fast_regist_object()
			// 虽然逻辑自包含、不存在 pending 丢失风险，但回调线程中执行后场融合（重活）
			// 极易导致死锁——当需要暂停前台融合 set_fusionAlgo_pause(true) 时，
			// 若前台也在等优化结果，形成循环等待。
			// 当前版本改为异步 pending：回调仅存储 deltaRTs，由主控线程
			// force_global_optimization() 在融合线程空闲时触发消费。
			// 此架构变更不可轻易回退，除非在原版基础上解决了死锁问题。
			
			_deltaRTs_new = deltaRts; 
			_pendingDeltaRTs = deltaRts;
			_pendingNeedPersists = needPersists;
			_pendingUpdateTimestamp = std::chrono::steady_clock::now(); // 记录 pending 生成时间
			_hasPendingUpdate.store(true);
			_pendingGeneration.fetch_add(1, std::memory_order_release);

			LogInfo("RealtimeRegistWorker: Callback received update. Stored pending update (frames: {}). Returning control.", deltaRts.size());
			
			// done_update 已移至 apply_optimization_update() 中执行。
			// FastReg 对象由流程主控方统一管理，此处不再创建或销毁。
		}
	}
}

bool RealtimeRegistWorker::add_frame(const PointImage* fusionFrame, const RigidMatrix& toGlobalRt, bool bFusionSuccess)
{
	// 仅在出错时打印日志，避免刷屏
	if (!bFusionSuccess || !_realTimeReg) {
		LogWarn("RealtimeRegistWorker::add_frame: bFusionSuccess={}, _realTimeReg={}", bFusionSuccess, _realTimeReg ? "valid" : "null");
	}
	RangeImage pRangeImage;
	PointImage_convert_to_RangeImage(*fusionFrame, pRangeImage);
	pRangeImage.set_rigidMatrix(toGlobalRt);

	const Eigen::Vector3f& gGravity = toGlobalRt * get_genter_of_gravity(pRangeImage.get_vCoords());
	_vFrameCogs.push_back(gGravity);                //把重心存起来，判断帧间关系用 cog识别标志
	const int index = _vFrameCogs.size() - 1;
	int corrFrameId = index - 1;                   //默认把它跟 上一帧 建立图优化边。
	if (corrFrameId >= 0)
	{
		const Eigen::Vector3f cogLast =
			(_deltaRTs.size() > corrFrameId) ? _deltaRTs[corrFrameId] * _vFrameCogs[corrFrameId] : _vFrameCogs[corrFrameId];
		const double dis = (gGravity - cogLast).norm();
		if (dis > 7)                              //重心差距大于7mm，则认为没有边连接
			bFusionSuccess = false;
	}
	_vFusionSuccess.push_back(bFusionSuccess);
	if (!bFusionSuccess)
		corrFrameId = get_corresponding_frameId(index);     //边断开，找最近的融合成功帧，连接边，不要让图断开。
	corrFrameId = corrFrameId < 0 ? 0 : corrFrameId;
	RetVal ret = _realTimeReg->add_frame(&pRangeImage, corrFrameId);     //realtimeRegist在registration模块里实现。真正把当前帧添加到优化图中
	if (ret != RetVal_OK)                             //回滚刚才压进去的重心与标志，当作这帧没来过。
	{
		_vFrameCogs.pop_back();
		_vFusionSuccess.pop_back();
		return false;
	}
	return true;
}

//批量续扫时，一次性给所有历史帧做重心跳变检查、找边、标成败，然后整包塞进图优化器，失败帧 ID 记下来留给外层删除。
void RealtimeRegistWorker::addFrames(const std::vector<PointImage*>& fusionFrames, const std::vector<RigidMatrix>& rtSet, std::vector<int>& needDeltFramesId)
{
	needDeltFramesId.clear();    //准备记录 “哪些帧没能加入优化池” 的清单
	int ptImgSize = fusionFrames.size();
	if (!ptImgSize) return;
	std::vector<int> vCorrIds;
	std::vector<int> vFrames2Delete;
	std::vector<RangeImage> pRangeImgObjs;
	pRangeImgObjs.resize(ptImgSize);

	for (int i = 0; i < ptImgSize; ++i)                              //此循环对每一帧做重心跳变检测：
	{
		RangeImage& pRangeImage = pRangeImgObjs[i];
		PointImage_convert_to_RangeImage(*fusionFrames[i], pRangeImage);
		pRangeImage.set_rigidMatrix(rtSet[i]);

		const Eigen::Vector3f& gGravity = rtSet[i] * get_genter_of_gravity(pRangeImage.get_vCoords());
		_vFrameCogs.push_back(gGravity);
		const int index = _vFrameCogs.size() - 1;
		int corrFrameId = index - 1;        //默认边：当前帧 ————上一帧
		if (corrFrameId < 0)                //如果是 第一帧，没上一帧，直接标 成功 并继续
		{
			_vFusionSuccess.push_back(true);
			vCorrIds.push_back(corrFrameId);
			continue;
		}

		auto cogFrame = _vFrameCogs[index];
		auto cogFrame_cor = _vFrameCogs[corrFrameId];
		const double len = (cogFrame - cogFrame_cor).norm();
		if (len < 5)                        //小于5 mm，则认为 连续跟踪成功，用默认边
		{
			_vFusionSuccess.push_back(true);
			vCorrIds.push_back(corrFrameId);
		}
		else                                //大于5 mm，认为 跳变/丢帧，标失败，并重新找最近成功帧当边，防止图断裂。
		{
			_vFusionSuccess.push_back(false);
			corrFrameId = get_corresponding_frameId(index);
			corrFrameId = corrFrameId < 0 ? 0 : corrFrameId;
			vCorrIds.push_back(corrFrameId);
		}
	}
	std::vector<const RangeImage*> pRangeImgPtrObjs;
	for (const auto& rgImg : pRangeImgObjs)
		pRangeImgPtrObjs.push_back(&rgImg);
	auto ret = _realTimeReg->add_frames(pRangeImgPtrObjs, vCorrIds);    //全部塞进图优化器
}

const std::vector<RigidMatrix>& RealtimeRegistWorker::get_last_deltaRts(bool isToLock)
{
	std::unique_lock<std::recursive_mutex> lk(m_regMtx, std::defer_lock);
	if (isToLock) {
		lk.lock();
	}

	return _deltaRTs;
}

const std::vector<RigidMatrix>& RealtimeRegistWorker::get_fast_regNewDeltaRts(const std::vector<PointImage*>& allRgImgs)
{
	fast_regist_new_frames(allRgImgs);
	return _deltaRTs_new;
}




const std::vector<RigidMatrix>& RealtimeRegistWorker::get_current_deltaRts()
{
	return _deltaRTs_new;
}

//如果某帧点云在后续处理（洗片、去噪）后被改了，就通知实时优化器用新数据替换旧帧，否则把它标记为空帧
bool RealtimeRegistWorker::updata_frame_data(int idx, const RangeImage& rangeImage)
{
	if (rangeImage.get_vn() < 2500)     //判断点数量
		return true;
	int vCoordNum = rangeImage.get_vCoords().size();
	int vNormalNum = rangeImage.get_vNrvs().size();
	if (vCoordNum > 0 && vNormalNum > 0)
	{
		auto ret = _realTimeReg->update_frame(idx, &rangeImage);
		if (ret != RetVal_OK)
		{
			return false;
		}
		return true;
	}
	else
	{
		_realTimeReg->update_frame(idx, nullptr);
		return false;
	}
}

//重心最近邻搜索，给丢帧（相较于前一帧重心跳变）去连接一个新的边，防止图优化断边。
int RealtimeRegistWorker::get_corresponding_frameId(int frameId)
{
	int frameCount = _vFrameCogs.size();
	if (frameId >= frameCount)
		return frameCount - 1;

	if (_vFrameCogs.size() != frameCount)
	{
		return frameCount - 1;
	}

	Eigen::Vector3f cogFrame = _vFrameCogs[frameId];
	if (frameId < _deltaRTs.size())
		cogFrame = _deltaRTs[frameId] * cogFrame;

	int corrFrameId = frameCount - 1;
	float disMin = FLT_MAX;
	for (int i = 0; i < frameId; ++i)
	{
		Eigen::Vector3f cog = _vFrameCogs[i];
		if (i < _deltaRTs.size())
			cog = _deltaRTs[i] * cog;
		float dis = (cogFrame - cog).norm();
		if (dis < disMin)
		{
			disMin = dis;
			corrFrameId = i;
		}
	}
	return corrFrameId;
}

void RealtimeRegistWorker::create_fast_regist_object()
{
	if (!_realTimeReg) return;
	if (_fastReg) _fastReg = nullptr;
	_fastReg = _realTimeReg->create_fast_reg_object(_deltaRTs_new.size());
	//if (!_fastReg)
		//cout << "fastreg create fail" << endl;
}
void RealtimeRegistWorker::delete_fast_regist_object()
{
	if (_fastReg) _fastReg = nullptr;
}

//新增的帧做一下快速配准
void RealtimeRegistWorker::fast_regist_new_frames(const std::vector<PointImage*>& allRgImgs)
{
	//cout << "Fast regist new frames .." << endl;
	if (allRgImgs.size() <= _deltaRTs_new.size())        //只处理 “新增” 的帧，旧的不重复算。
		return;
	std::vector<RigidMatrix> bufDelta;

	// Initialization of FastReg object
	if (!_fastReg) {
		create_fast_regist_object();
	}

	if (_fastReg && _deltaRTs_new.size() > 0)
	{
		int allPImgSize = allRgImgs.size();
		int lastNum = _deltaRTs_new.size();
		int newPImgSize = allPImgSize - lastNum;         //只处理新增帧数量，旧帧不再重复配准。

		if (newPImgSize > 0)
		{
			std::vector<const RangeImage*> buf;
			std::vector<int> bufIds;
			buf.reserve(newPImgSize);
			bufIds.reserve(newPImgSize);
			for (int i = lastNum; i < allRgImgs.size(); ++i)
			{
				RangeImage* rangeImage = new RangeImage();
				//转换
				PointImage_convert_to_RangeImage(*allRgImgs[i], *rangeImage);
				buf.push_back(rangeImage);
				if (i < 1)
				{
					bufIds.push_back(0);
					continue;
				}

				const Eigen::Vector3f& cogFrame = _vFrameCogs[i];
				const Eigen::Vector3f& cogFrameCor = _vFrameCogs[i - 1];
				double dis = (cogFrame - cogFrameCor).norm();
				if (_vFusionSuccess[i] && dis < 7)
				{
					bufIds.push_back(i - 1);
					continue;
				}
				int corrFrameId = get_corresponding_frameId(i);
				corrFrameId = corrFrameId < 0 ? 0 : corrFrameId;
				bufIds.push_back(corrFrameId);
			}

			_fastReg->fast_reg(buf, bufDelta, _deltaRTs_new, bufIds, true);

			for (auto& ptr : buf) {
				if (ptr) {
					delete ptr;
					ptr = nullptr;
				}
			}
		}
	}
	else
	{
		//cout << "m_fast_reg is null or no registed back rts before!" << endl;
	}

	for (auto& rt : bufDelta)
	{
		_deltaRTs_new.push_back(rt); //对于_deltaRTs的更新在realtimecallback中
	}
}

void RealtimeRegistWorker::cleanup_fast_reg()
{
    delete_fast_regist_object();
}

void RealtimeRegistWorker::apply_optimization_update()
{
	LogInfo("RealtimeRegistWorker::apply_optimization_update called");
	std::lock_guard<std::recursive_mutex> lk(m_regMtx);
	// Check if we have a pending update from the callback
	if (_hasPendingUpdate.load())
	{
		LogInfo("RealtimeRegistWorker: Applying pending optimization update (frames: {})", _pendingDeltaRTs.size());
		
		// Apply the update to internal state
		_deltaRTs = _pendingDeltaRTs;
		// Ensure _deltaRTs_new is also consistent, though it might be updated by fast_reg as well
		_deltaRTs_new = _pendingDeltaRTs; 

		// Notify the underlying registration module that we have consumed the update
		if (_realTimeReg)
		{
			_realTimeReg->done_update(_pendingDeltaRTs, _pendingNeedPersists);
		}

		// Clear the flag
		_hasPendingUpdate.store(false);

		// Cleanup fast registration object as it's now stale relative to the new global map
		delete_fast_regist_object();
	}
	else
	{
		LogInfo("RealtimeRegistWorker: No pending update to apply.");
	}
}

bool RealtimeRegistWorker::need_update()
{
	// ZhouDev: Return the local pending flag instead of re-polling the registration engine.
	// The engine already informed us via callback, and we stored it in _hasPendingUpdate.
	// It will be reset in apply_optimization_update() after sync is complete.
	return _hasPendingUpdate.load();
}
