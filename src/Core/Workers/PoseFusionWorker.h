#pragma once
#include "AddFrameData.h"
#include "LoadDataTeeth.h"
#include "ScanData.h"
#include "RealtimeRegistWorker.h"
#include "Semaphore.h"
#include <mutex>
#include <memory>
#include <atomic>
#include <future>

class FusionAlgoManagerTeeth;

class PoseFusionWorker
{
public:
    PoseFusionWorker(void* parentPrt);
    ~PoseFusionWorker();

    //是否开启后场融合
    void enable_back_field_fusion(bool enable = true);
    //根据groupID从内存映射中获得单帧数据
    bool load_frames_From_Group(LoadDataTeeth* pLoadData);
    //清除里面数据，并（如果需要）重新创建边扫边优化对像;
    void reset();
    //清除缓存数据及释放边扫边优化对像；
    void clear();
    void add_frame_to_group(ptrScanData buildFusionData, bool isFusionSuccess);
    //暂停或（未先暂停，直接停止时）调用该接口，如果在暂停或停止的时候需要交换场，需要调用这个接口， 内部会自动m_bEnableSwitch=false
    bool switch_scan_fields_ifNeeded();
    //新拼接在fusion的run中进行前后场切换
    bool switch_fields();
    //停止扫描时对pointImage进行洗单片
    bool refine_frame_data();
    //检查是否需要进行前后场切换
    bool check_need_switch();
    //后场融合
    bool fusion_scan_backField_waitSwitch(bool wait = true);
    //获取实时优化的delta rt
    const std::vector<RigidMatrix>& get_deltaRts_of_regist();

    // Active Trigger for Global Optimization (Waitable) - Added for compatibility
    bool force_global_optimization(std::shared_ptr<std::promise<void>> prom);
    bool finalize_pending_optimization_update();

    // 暂停/恢复后台配准线程
    void pause_regist_worker();
    void resume_regist_worker();

private:
    //前台场完成fusion后，当前帧会被加入到buffer中，然后后续可以一直从buffer中获取
	void add_frame_to_buffer(ptrScanData buildFusionData, bool isFusionSuccess);
	//获得帧数据，加入到算法数据和优化池中
	int add_frames_from_buffer();
	//快速配准 清洗单帧,如果传进来的deleteFrameNum>=0，则会根据实际FastReg片数修改deleteFrameNum并返回
	void fastReg_and_deleteNoise(int& deleteFrameNum, int parallelNum);
	//洗单帧，删除杂数据
	bool delete_frame_noisy_points(int updataFrameNum, int parallelNum);
	//前后场切换,并将_needSwith = false
	bool switch_scan_back_field(int newFrameNum);

	//根据融合场洗单片,rtSet乘以oriDataSet的toGlobal为调整后的转全局坐标系的rt
	bool delete_frames_parallel(std::vector<RangeImage*>& oriDataSet, const std::vector<RigidMatrix>& deltaRts,
		int parallelNum = -1, const float disToIso = 0.15);

	//从resource中得到数据，用于后场融合
	void get_frame_and_rt(int framesNum, std::vector<RangeImage*>& rangeImages, std::vector<RigidMatrix>& deltaRts);

	//获取在buffer中的单帧数
	int get_frame_number_in_buffer();

	// 安全获取 _pRealReg 指针的辅助函数
	RealtimeRegistWorker* get_real_reg_safe();

private:
    FusionAlgoManagerTeeth* _parentPtr;

	unsigned int _groupId;
	std::unique_ptr<RealtimeRegistWorker> _pRealReg;  // 使用 unique_ptr 自动管理生命周期
	std::atomic<bool> _isRealRegDestroying{ false };    // 析构同步标志

	//用于存储fusion后的数据容器
	std::vector<AddFrameData> _newAddFrameBuffer;
	std::mutex _mtxForFrameBuffer;//locker for _newAddFrameBuffer
	int _framesSinceLastOpt = 0; // 记录自上次优化以来累计处理的帧数，用于触发优化

	std::recursive_mutex _mtxForUpdata;//  增量网格的读写锁

	volatile bool _enableBackFieldFusion; // 为了与原始版本兼容，从原子锁改为了volatile
	volatile bool _needSwitch;
	Semaphore _switchSemaphore;
	std::mutex _mtxForGetMesh;//暂停时，如果需要switch需要等待获取完网格

	// 增量式TSDF融合状态管理
	int _lastFusedFrameIdx = -1;
	std::vector<RigidMatrix> _stablePoses;
};
