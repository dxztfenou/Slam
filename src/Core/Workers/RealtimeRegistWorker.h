#pragma once
#include "ContinuousRegistration.h"
#include "PointImage.h"
#include "RangeImage.h"
#include "RigidMatrix.h"
#include <vector>
#include <mutex>
#include <atomic>
#include <chrono>
#include "Log.h"

class FusionAlgoManagerTeeth;
class RealtimeRegistWorker
{
public:
	RealtimeRegistWorker(void* parentPrt);
	~RealtimeRegistWorker();

	//添加帧到优化池
	bool add_frame(const PointImage* fusionFrame, const RigidMatrix& toGlobalRt, bool bFusionSuccess);

	///在加载group数据的时候，这个group中所有数据加载到优化池中,返回无法加入优化的单片index，该接口只能在加载单片时首次将单片批量加入优化池时调用；
	void addFrames(const std::vector<PointImage*>& fusionFrames, const std::vector<RigidMatrix>& rtSet, std::vector<int>& needDeltFramesId);

	//获取上一轮优化后优化池中单帧的RT
	const std::vector<RigidMatrix>& get_last_deltaRts(bool isToLock = false);
	///最新优化返回RT，包括快速注册
	const std::vector<RigidMatrix>& get_fast_regNewDeltaRts(const std::vector<PointImage*>& allRgImgs);
	const std::vector<RigidMatrix>& get_current_deltaRts();

	//更新优化池的RangeImage
	bool updata_frame_data(int idx, const RangeImage& rgImage);

	// 标记对象正在析构，用于阻止新的回调操作
	void mark_as_destroying();

	// 暂停/恢复后台配准线程（阻断 force_run 反馈环路）
	void pause_regist_worker();
	void resume_regist_worker();
	// 触发并等待一轮新的 pending update 生成（用于 Pause 场景）
	bool wait_for_fresh_pending_update(int timeout_ms);

	// 清理快速注册对象
	void cleanup_fast_reg();
	// 应用挂起的优化更新 (由 PoseFusionWorker 在切换场完成后调用)
	void apply_optimization_update();
	// Expose need_update for active polling by PoseFusionWorker
	bool need_update();
	// 获取 pending update 生成的时间戳，供 force_global_optimization 做超时监控
	std::chrono::steady_clock::time_point get_pending_timestamp() const { return _pendingUpdateTimestamp; }
    // --------------------------------------------------------------------

private:
	//优化池的实时callback，这里的设置是在m_reg通知需要update的时候 去进行后场融合
	void realTime_regist_callBack(std::vector<RigidMatrix> deltaRts, std::vector<bool> validFrames,
		std::vector<bool> needPersists);

private:
	//std::vector<RigidMatrix> _deltaRts;
	///实时优化对象锁
	std::recursive_mutex m_regMtx;
	std::atomic<bool> _isDestroying{ false };  // 标记是否正在析构

	//获得与当前frameID匹配的单帧id
	int get_corresponding_frameId(int frameID);
	//进行快速注册
	void create_fast_regist_object();
	void delete_fast_regist_object();
	void fast_regist_new_frames(const std::vector<PointImage*>& allRgImgs);


	FusionAlgoManagerTeeth* _parentPtr;

	ContinuousRegistration::Instance _realTimeReg;
	ContinuousRegistration::FastRegObject _fastReg;

	//已加入片的当前RT(上一轮优化完成)
	std::vector<RigidMatrix> _deltaRTs;
	//最新优化返回RT，包括快速注册
	std::vector<RigidMatrix> _deltaRTs_new;   //参与优化返回的位姿，但还没有用到fusion中。fastreg和全局reg都会更新这些位姿势

	// 暂存待应用的位姿增量矩阵集合。回调收到优化结果后先存于此待主控流程调用apply_optimization_update()时再正式应用
	std::vector<RigidMatrix> _pendingDeltaRTs;
	//std::vector<bool> _pendingValidFrames; // 如果 done_update 中不使用该参数，则实际上不需要存储。
	std::vector<bool> _pendingNeedPersists;// 暂存待应用的"是否需要持久化"标记
	std::atomic<bool> _hasPendingUpdate{ false };
	std::atomic<unsigned long long> _pendingGeneration{ 0 };
	// 记录 pending update 产生的时间戳，用于超时监控
	std::chrono::steady_clock::time_point _pendingUpdateTimestamp;
	//用于实时持续优化
	std::vector<Eigen::Vector3f> _vFrameCogs;
	//每帧融合成功标志
	std::vector<bool> _vFusionSuccess;
};
