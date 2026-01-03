#include "RealtimeRegistWorker.h"
#include "FusionAlgoManagerTeeth.h"
#include "Eigen/Core"
#include "Log.h"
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
			// 将 lock_guard 改为 unique_lock，以便手动解锁
			std::unique_lock<std::recursive_mutex> lk(m_regMtx);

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

				// 在调用外部函数前解锁，防止死锁
				lk.unlock();

				bool updated = _parentPtr->get_poseFusionWorker_handle()->fusion_scan_backField_waitSwitch();

				lk.lock(); // 调用后重新加锁

				if (updated)
				{
					// [FIX] 不要立即调用 done_update，而是存储数据并等待 PoseFusionWorker 通知
					_pendingDeltaRts = deltaRts;
					_pendingNeedPersists = needPersists;
				}
			}
		}
	}
	catch (std::exception& e) {
		LogError("RealtimeRegistWorker: Exception in realTime_regist_callBack: {}", e.what());
	}
	catch (...) {
		LogError("RealtimeRegistWorker: Unknown exception in realTime_regist_callBack");
	}
}

// 新增：由 PoseFusionWorker 在 switch_fields 完成后调用
void RealtimeRegistWorker::apply_optimization_update()
{
	std::lock_guard<std::recursive_mutex> lk(m_regMtx);

	if (_isDestroying.load(std::memory_order_acquire) || !_realTimeReg) {
		return;
	}

	// 应用之前暂存的更新
	_deltaRTs = _deltaRTs_new;

	// 通知底层算法更新完成
	// Construct dummy isDel vector as we don't track deletions here explicitly
	std::vector<bool> dummyIsDel(_deltaRTs.size(), false);
	_realTimeReg->done_update(_deltaRTs, dummyIsDel);

	LogInfo("RealtimeRegistWorker: Global optimization done_update called.");
}

void RealtimeRegistWorker::create_fast_regist_object()
{
	// 注意：这个函数现在被调用时已经持有锁了
	if (_fastReg) _fastReg = nullptr;

	if (_realTimeReg) {
		// Use the instance method, not a static one
		_fastReg = _realTimeReg->create_fast_reg_object(0);
	}
}

bool RealtimeRegistWorker::add_frame(const PointImage* fusionFrame, const RigidMatrix& toGlobalRt, bool bFusionSuccess)
{
	std::lock_guard<std::recursive_mutex> lk(m_regMtx);
	if (_isDestroying.load(std::memory_order_acquire) || !_realTimeReg)
	{
		return false;
	}

	try {
		int id = _frameIndex++;
		int correspondingId = (id == 0) ? -1 : (id - 1);

		// [FIX] Convert PointImage to RangeImage because they are siblings, not parent-child.
		// Direct cast was causing crash.
		RangeImage rangeImg;
		if (fusionFrame) {
			PointImage_convert_to_RangeImage(*fusionFrame, rangeImg);
			// Ensure the converted RangeImage has the correct RT
			auto trans = toGlobalRt.get_translation();
			LogDebug("RealtimeRegistWorker::add_frame - Assigning RT to RangeImage, id={}, correspondingId={}, Translation: [{:.3f}, {:.3f}, {:.3f}]",
				id, correspondingId, trans.x(), trans.y(), trans.z());
			rangeImg.set_rigidMatrix(toGlobalRt);
		}

		_realTimeReg->add_frame(&rangeImg, correspondingId);
		LogDebug("RealtimeRegistWorker::add_frame: id={}, correspondingId={}, vCoords.size()={}", id, correspondingId, rangeImg.get_vCoords().size());
		return true;
	}
	catch (...) {
		LogError("RealtimeRegistWorker: Exception in add_frame");
		return false;
	}
}

const std::vector<RigidMatrix>& RealtimeRegistWorker::get_last_deltaRts(bool isToLock)
{
	std::lock_guard<std::recursive_mutex> lk(m_regMtx);
	return _deltaRTs;
}

std::vector<RigidMatrix> RealtimeRegistWorker::get_current_deltaRts()
{
	std::lock_guard<std::recursive_mutex> lk(m_regMtx);
	return _deltaRTs;
}

std::vector<RigidMatrix> RealtimeRegistWorker::get_fast_regNewDeltaRts(const std::vector<PointImage*>& allRgImgs)
{
	std::lock_guard<std::recursive_mutex> lk(m_regMtx);
	return _deltaRTs_new;
}

// Stubs for other methods to satisfy linker if they are used
void RealtimeRegistWorker::addFrames(const std::vector<PointImage*>& fusionFrames, const std::vector<RigidMatrix>& rtSet, std::vector<int>& needDeltFramesId) {}
bool RealtimeRegistWorker::updata_frame_data(int idx, const RangeImage& rgImage) { return true; }
int RealtimeRegistWorker::get_corresponding_frameId(int frameID) { return 0; }
void RealtimeRegistWorker::delete_fast_regist_object() {}
void RealtimeRegistWorker::fast_regist_new_frames(const std::vector<PointImage*>& allRgImgs) {}

bool RealtimeRegistWorker::need_update()
{
	if (_isDestroying) return false;
	std::lock_guard<std::recursive_mutex> lock(m_regMtx);
	// Double check after lock
	if (_isDestroying) return false;

	if (!_realTimeReg) return false;
	return _realTimeReg->need_update();
}

void RealtimeRegistWorker::force_optimization()
{
	if (_isDestroying) return;
	std::lock_guard<std::recursive_mutex> lock(m_regMtx);
	if (_isDestroying) return;

	if (!_realTimeReg) return;
	_realTimeReg->set_update(true);
}