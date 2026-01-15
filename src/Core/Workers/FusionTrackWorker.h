#pragma once
#include "ScanData.h"
#include "Cloud.h"
#include <mutex>
#include <atomic>
class FusionAlgoManagerTeeth;

class FusionTrackWorker
{
public:
	enum FrameStatus { SUCCESS, FAILED, DROPPED_BY_PAUSE, CLEARED_BY_RESET };

	FusionTrackWorker(void* parentPtr);
	~FusionTrackWorker();

	bool fusion_operator();

	bool is_algorithim_initialized();
	bool release();
	bool is_pause_fusion() { return _isPaused; }

	void start_fusion() {
		set_fusionAlgo_pause(false);
		_isPaused = false;
	}

	void pause_fusion();

	void end_fusion(bool isWait);

	void add_frame_after_fusion(ptrScanData buildFusionData, bool isSucccess);

	bool get_scan_cloud(Cloud& scanCloud);
	//从场中获得网格，显示
	//bool get_scan_mesh(scanMesh, std::vector<float>& pointsWeight, bool isDelIsland);
	bool get_scan_mesh(void*, std::vector<float>& pointsWeight, bool isDelIsland);

	//设置将增量网格信息清理后从无开始
	void enable_reSynchDeltaInfo();

	//重新初始化场，不支持扫描状态下清场
	bool reset_ReFusion();

	void set_whether_delete_island(bool isDelIsland);

	void success_fusion_callBack(ptrScanData buildFusionData);

	void fail_fusion_callBack(ptrScanData buildFusionData);

	bool check_lockArea_exist();
	
	// Getters for status monitoring
	int get_fusionSuccessNum() const { return _fusionSuccessNum; }
	int get_fusionFailedNum() const { return _fusionFailedNum; }


private:
	// 统一的帧生命周期结束处理函数
	void CompleteFrame(ptrScanData frame, FrameStatus status);
	
	// 内部逻辑处理函数 (避免递归调用)
	void DoFusionSuccess(ptrScanData frame);
	void DoFusionFail(ptrScanData frame);

	//初始化扫描状态
	void initialize();
	//检查并行拼接算法是否为暂停状态
	bool check_fusionAlgo_Pause();
	//设置拼接算法暂停或开始
	bool set_fusionAlgo_pause(bool isPause);
	//squeeze = “压缩重建”全场网格并重新编号，做完后增量信息全废，必须立 flag 告诉算法：下次把整份网格当新增发出去。
	//从融合场中获得网格，网格没有Squeeze
	//bool get_scan_mesh_from_field(scanMesh, std::vector<float>& pointsWeight, bool isDelIsland);
private:
	bool _isIni;

	FusionAlgoManagerTeeth* _parentPtr;  //一个管理算法的指针，数据，句柄等都在里面找

	//fusion 成功的数目
	std::atomic<int> _fusionSuccessNum;
	//fusion 失败的数目
	std::atomic<int> _fusionFailedNum;
	//addFrame 成功的数目
	int _addFrameNum;

	//squeeze = “压缩重建”全场网格并重新编号，做完后增量信息全废，必须立 flag 告诉算法：下次把整份网格当新增发出去。
	//增量网格是否重新开始的标志位。squeeze后该标志位必须置为true，因为squeeze后网格的与场里的网格不一致了
	bool _bReSynchDeltaInfo;

	//struct AdSlam::FusionDeltaMeshInfo _fusionDeltaMeshInfo;   //需要定义一下，增量网格信息，暂时注释

	//控制是否在抽网格时删孤岛
	bool _isDelIsland;

	//fusion 线程要停止的标志位
	std::atomic<bool> _toStop;
	//fusion 线程是否停止的标志位
	std::atomic<bool> _isStopped;
	//fusion 线程是否暂停的标志位
	std::atomic<bool> _isPaused;
	//是否有锁定区域
	bool _isExistLock;

	//标记扫描是否稳定，可以开始正式扫描
	bool _scanStable;

	//标记融合的下一帧是否参与融合
	bool _nextIsNeed;

	//标记上一帧是否为特征拼接成功
	bool _isLastFrameFeatureAlignSuccess;

	////locker for the process to get mesh from the field
	std::mutex _mtxFusion;

	//记录连续拼接失败的次数
	int _countConsecutiveTrackFail;

	//记录提交给 TeethSLAM 的帧数，用于防止提前退出
	// [Branch_1229:帧计数逻辑修改] 全局原子计数器：跟踪系统内的帧数（缓冲中 + 处理中）
	// 提交时增加，ActiveFrameGuard 析构时减少。
	std::atomic<int> _pendingFrames{ 0 };

	// [Branch_1229:帧计数逻辑修改] 用于自动帧计数的 RAII 守卫
	class ActiveFrameGuard {
	public:
		explicit ActiveFrameGuard(std::atomic<int>& counter, bool shouldCount)
			: _counter(counter), _active(shouldCount) {}
		~ActiveFrameGuard() {
			if (_active) _counter--;
		}
		ActiveFrameGuard(const ActiveFrameGuard&) = delete;
		ActiveFrameGuard& operator=(const ActiveFrameGuard&) = delete;
		ActiveFrameGuard(ActiveFrameGuard&& other) noexcept
			: _counter(other._counter), _active(other._active) {
			other._active = false;
		}
	private:
		std::atomic<int>& _counter;
		bool _active;
	};

public:
	int get_pending_frames() { return _pendingFrames.load(); }
	void increment_pending_frames() { _pendingFrames++; }
};
