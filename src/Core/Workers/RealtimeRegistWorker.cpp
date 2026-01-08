#include "RealtimeRegistWorker.h"
#include "FusionAlgoManagerTeeth.h"
#include "Eigen/Core"
#include <exception>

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

void RealtimeRegistWorker::cleanup_fast_reg()
{
	std::lock_guard<std::recursive_mutex> lk(m_regMtx);
	if (_fastReg) _fastReg = nullptr;
}

void RealtimeRegistWorker::realTime_regist_callBack(std::vector<RigidMatrix> deltaRts, std::vector<bool> validFrames,
	std::vector<bool> needPersists)
{
	try {
		// 检查是否正在析构，如果是则直接返回
		if (_isDestroying.load(std::memory_order_acquire))
		{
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
			if (needUpdate)
			{
				_deltaRTs_new = deltaRts;
				create_fast_regist_object();
				bool updated = _parentPtr->get_poseFusionWorker_handle()->fusion_scan_backField_waitSwitch();
				if (updated)
				{
					_deltaRTs = _deltaRTs_new;
					realTimeReg->done_update(deltaRts, needPersists);
				}
				// delete_fast_regist_object(); // 移至 PoseFusionWorker::switch_scan_back_field 中调用
			}
		}
	}
	catch (const std::exception& e) {
		LogError("Exception in realTime_regist_callBack: {}", e.what());
	}
	catch (...) {
		LogError("Unknown exception in realTime_regist_callBack");
	}
}

bool RealtimeRegistWorker::add_frame(const PointImage* fusionFrame, const RigidMatrix& toGlobalRt, bool bFusionSuccess)
{
	LogDebug("RealtimeRegistWorker::add_frame called: bFusionSuccess={}, _realTimeReg={}",
		bFusionSuccess, _realTimeReg ? "valid" : "null");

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

std::vector<RigidMatrix> RealtimeRegistWorker::get_fast_regNewDeltaRts(const std::vector<PointImage*>& allRgImgs)
{
	std::lock_guard<std::recursive_mutex> lk(m_regMtx);
	fast_regist_new_frames(allRgImgs);
	return _deltaRTs_new;
}

std::vector<RigidMatrix> RealtimeRegistWorker::get_fast_regNewDeltaRts(const std::vector<RangeImage*>& allRgImgs)
{
	std::lock_guard<std::recursive_mutex> lk(m_regMtx);
	fast_regist_new_frames(allRgImgs);
	return _deltaRTs_new;
}

std::vector<RigidMatrix> RealtimeRegistWorker::get_current_deltaRts()
{
	std::lock_guard<std::recursive_mutex> lk(m_regMtx);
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

void RealtimeRegistWorker::fast_regist_new_frames(const std::vector<RangeImage*>& allRgImgs)
{
	if (allRgImgs.size() <= _deltaRTs_new.size())
		return;
	std::vector<RigidMatrix> bufDelta;

	if (_fastReg && _deltaRTs_new.size() > 0)
	{
		int allImgSize = allRgImgs.size();
		int lastNum = _deltaRTs_new.size();
		int newImgSize = allImgSize - lastNum;

		if (newImgSize > 0)
		{
			std::vector<const RangeImage*> buf;
			std::vector<int> bufIds;
			buf.reserve(newImgSize);
			bufIds.reserve(newImgSize);
			for (int i = lastNum; i < allRgImgs.size(); ++i)
			{
				buf.push_back(allRgImgs[i]);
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
		}
	}

	for (auto& rt : bufDelta)
	{
		_deltaRTs_new.push_back(rt);
	}
}

void RealtimeRegistWorker::apply_optimization_update()
{
	std::lock_guard<std::recursive_mutex> lk(m_regMtx);
	if (_isDestroying.load(std::memory_order_acquire))
	{
		return;
	}

	if (_realTimeReg != nullptr)
	{
		// 这里简单处理：将当前最新位姿应用到 _deltaRTs 并通知优化器
		_deltaRTs = _deltaRTs_new;
		std::vector<bool> dummyNeedPersists(_deltaRTs.size(), false);
		_realTimeReg->done_update(_deltaRTs, dummyNeedPersists);
	}
}

bool RealtimeRegistWorker::need_update()
{
	std::lock_guard<std::recursive_mutex> lk(m_regMtx);
	if (_realTimeReg)
		return _realTimeReg->need_update();
	return false;
}

void RealtimeRegistWorker::force_optimization()
{
	std::lock_guard<std::recursive_mutex> lk(m_regMtx);
	if (_realTimeReg)
		_realTimeReg->set_update(true);
}