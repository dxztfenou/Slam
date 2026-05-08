#pragma once
#include "FusionParIScan.h"
#include "LoadDataTeeth.h"
#include "ScanResultDataTeeth.h"
#include "RangeImage.h"
#include "Registration/Abstraction/Finders/FinderForRangeImage.h"

#include "Workers/AddFrameWorker.h"
#include "Workers/FusionTrackWorker.h"
#include "Workers/PoseFusionWorker.h"

#include <Eigen/Core>
#include <memory>
#include <vector>
#include <mutex>
#include <set>

#include "SlamInterface.h"

typedef void* pfusiontrack;
typedef std::function<void(ptrScanData InputData)> SCAN_SUCCESS_CALLBACK;
typedef std::function<void(ptrScanData InputData)> SCAN_FAIL_CALLBACK;

class FusionAlgoManagerTeeth
{
	friend class TeethSLAM;
public:
	struct HistoricalFrameRecord {
		int frameId = -1;
		std::unique_ptr<RangeImage> range;
		std::shared_ptr<PointImage> pointForRefusion;
		std::shared_ptr<FinderForRangeImage::ImageExtraInfo> finderExtra;
	};

	enum class PauseResumeState {
		Running,
		PauseOptimizing,
		Paused
	};

	FusionAlgoManagerTeeth();
	~FusionAlgoManagerTeeth();

	bool is_algorithim_initialized() const;
	bool ini(FusionParIScan* fusionPar);
	bool release();

	//等待处理完成
	bool wait_for_processing(int timeout_ms);

	void fusion_start();
	void fusion_pause();
	void fusion_resume();  // 暂停后恢复扫描
	void fusion_end();

	void reset_scan();
	bool load_data(LoadDataTeeth* pLoadData);

	const std::vector<float>& get_scanMesh_pointsWeight() { return _pointsWeight; }
	const Cloud& get_scanCloud() { return _scanCloud; }
	const unsigned int get_groupId() { return _groupId; }
	pfusiontrack get_fusiontrack_handle() { return _pFusionTrack; }
	bool get_isScanPlant() { return _isScanPlant; }
	FusionTrackWorker* get_fusionTrackWorker_handle() { return _fusionTrackWorker; }
	AddFrameWorker* get_addFrameWorker_handle() { return _addFrameWorker; }
	PoseFusionWorker* get_poseFusionWorker_handle() { return _poseFusionWorker; }
	const FusionParameter get_fusionParam() { return _fusionParam; }
	bool get_scan_result(ScanResultDataTeeth* resultData);

	// 查询当前是否处于正常扫描状态（Running）。
	// PauseOptimizing / Paused 状态下返回 false，
	// 用于回调路径判断是否应丢弃优化结果。
	bool is_scan_running() const { return _pauseResumeState == PauseResumeState::Running; }

	//callbak
	void set_success_call_back(SCAN_SUCCESS_CALLBACK successCallBack) { _successCallBack = successCallBack; };
	SCAN_SUCCESS_CALLBACK get_success_callback() { return _successCallBack; }
	void set_fail_call_back(SCAN_FAIL_CALLBACK failCallBack) { _failCallBack = failCallBack; };
	SCAN_FAIL_CALLBACK get_fail_callback() { return _failCallBack; }
	void set_chunk_mesh_call_back(mastercontrol::MCChunkColorMeshCallBack chunkColorMeshCallBack);
	void set_tracking_status_call_back(mastercontrol::TrackingStatusCallBack trackingStatusCallBack);
	void set_global_optimization_pointcloud_call_back(mastercontrol::GlobalOptimizationPointCloudCallbackPtr globalOptimizationPointCloudCallBack);
	void set_global_optimization_framert_call_back(mastercontrol::GlobalOptimizationFrameRtCallbackPtr globalOptimizationFrameRtCallBack);

	SlamBuffer<ScanData>* get_fusion_buffer() const { return _fusionBuffer.get(); }

	//从扫描场里更新数据
	void update_scanMesh(bool isDelIsland);
	void update_scanCloud();

	//获取实时优化的delta rt
	std::vector<RigidMatrix> get_deltaRts_of_regist();

	//记录跟踪融合成功的单帧及其RT
	void record_track_result(PointImage* pImg, RigidMatrix rt, int frameId);
	void record_track_result(PointImage* pImg, RigidMatrix rt, int frameId, ptrScanData frameOwner);
	void get_record_track_result(std::vector<RangeImage*>& rImgs);   //@@@@@@@@@@@
	void get_record_track_result(std::vector<RangeImage*>& rImgs, std::vector<PointImage*>& pImgs);
	void get_record_track_result(std::vector<RangeImage*>& rImgs, std::vector<PointImage*>& pImgs, FinderForRangeImage::ImageExtraInfo& extraInfo);
	void delete_Frames_form_record(std::vector<int>& deleteIndex);       //@@@@@@@@@@@

	const TrackParameter& get_trackParam() { return _trackParam; }
	const RealtimeRegistPar& get_realTimeRegParam() { return _realTimeRegPar; }
	bool get_precompute_finder_extra_during_scan() const { return _precomputeFinderExtraDuringScan; }
	const DeleteIslandPar& get_deleteIsLandParam() { return _deleteIsLandPar; }

	bool finalize_pending_optimization_update();
    bool  global_optimization();

	// Global optimization configuration (TeethScanOptDirectImpl)
	void set_optimization_mode(bool useTeethScanOptDirectImpl);
	void configure_teeth_scan_opt_direct_impl(int simpleRate, double maxDistance, double centerDiffThr,
		double angleDiffThr, double adjMeanDisThr, double deleteThr, bool accurateMode, int leastNum, int adjPairNumThr);
	
	//读取SLAM 前台场或后台场数据 outData:输出的数据  isMesh:网格或点云  isFront:前台场或者后台场
	bool get_fusion_data(mastercontrol::MeshData& outData, bool isMesh, bool isFront);
	bool save_tsdf_volume(const std::string& path);
	bool load_tsdf_volume(const std::string& path);
	bool get_resume_pose(Eigen::Matrix4f& pose) const;
	bool clear_tsdf_volume();

private:
	void pause_scan_i();
	void restart_scan_i();
	void stop_scan_i();
	bool pause_and_commit_optimization_i();
	void update_scanMesh_i(bool isDelIsland = false);
	void update_scanCloud_i();

	bool reset_scan_i();

	std::vector<Eigen::Vector3f> refine_ScanMesh_i(bool deleteIsland, bool deleteBuccalLingual);

private:
	FusionTrackWorker* _fusionTrackWorker;
	AddFrameWorker* _addFrameWorker;
	PoseFusionWorker* _poseFusionWorker;

	std::thread* _fusionTrackThread;
	std::thread* _addFrameThread;

	CommonParameter _commonParam;
	FusionParameter _fusionParam;
	TrackParameter _trackParam;

	//实时优化的参数
	RealtimeRegistPar _realTimeRegPar;
	//删除杂数据，孤岛参数
	DeleteIslandPar _deleteIsLandPar;

	std::unique_ptr<SlamBuffer<ScanData>> _fusionBuffer;
	SCAN_SUCCESS_CALLBACK _successCallBack = nullptr;
	SCAN_FAIL_CALLBACK _failCallBack = nullptr;

	///扫描、暂停网格,已经resize
	std::vector<float> _pointsWeight; //_scanMesh对应的顶点权重，大小与_scanMesh 的大小一致
	Cloud _scanCloud;

	//// 历史帧缓存：RangeImage 给优化器，PointImage 给 pause 后 clean re-fusion 直接复用
	std::vector<HistoricalFrameRecord> _historyFrames;
	bool _isScanPlant; //是否扫描种植杆
	//当前扫描对应的groupId
	unsigned int _groupId;

	bool _isIni;
	pfusiontrack _pFusionTrack;//扫描跟踪融合句柄
	std::mutex _mtxForReq;//外部请求改变状态的接口锁
	std::recursive_mutex _mtxForRangeImgs; // 保护历史帧集合，支持递归访问以防死锁
	std::set<int> _recordedFrameIds;      // 记录已录入的帧 ID，用于去重
	bool _useTeethScanOptDirectImpl = false; // Track current optimization mode
	bool _precomputeFinderExtraDuringScan = false;
	PauseResumeState _pauseResumeState = PauseResumeState::Running;
};
