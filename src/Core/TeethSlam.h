#pragma once
#include "SlamBuffer.hpp"
#include "SynchronizedQueue.hpp"
#include "PointImage.h"
#include "Traits.h"
#include "ScanData.h"
#include "ReturnDataRebuildTeeth.h"
#include "ReturnDataFusionTeeth.h"
#include "ParticleTrack.h"
#include "IcpBaseOnCam.h"
#include "RealtimeMarchingCubes.h"
#include "FusionDataTeeth.h"
#include "CommonParameter.h"
#include "TrackParameter.h"
#include "FusionParameter.h"
#include "MiddleTree.h"
#include "FusionTsdf.hpp"
#include "FusionparallelInputDataTeeth.hpp"
#include "Volume.h"
#include "RawDataQueue.h"
#include "MtBuffer.h"
#include "RangeImage.h"
#include <functional>
#include <Eigen/Core>
#include <map>
#include <condition_variable>
#include <tbb/concurrent_vector.h>
#include <atomic>
#include "log.h"
#include <future>
#include <chrono>
#include <memory>
#include <vector>

// Forward declarations
class TeethScanOpt;
class FusionAlgoManagerTeeth;
struct Volume;

using TeethScanOptDirectImpl = TeethScanOpt;

class TeethSLAM
{
	typedef std::function<void(ptrScanData buildFusionData)> FUSION_SUCCESS_CALLBACK_TEETH;
	typedef std::function<void(ptrScanData buildFusionData)> FUSION_FAIL_CALLBACK_TEETH;

public:
	/**********************用于多线程并行的中间数据结构************************/
	struct MiddleDataForTrack
	{
		MiddleDataForTrack() { _picId = 0; _globalPos.set_identity(); _referFrame.setZero(); }
		~MiddleDataForTrack() {}
		void ini(const PointImage& referCloud, const RigidMatrix& referPos, const int debugId)
		{
			_referFrame = referCloud; _globalPos = referPos; _picId = debugId;
		}
		PointImage _referFrame;
		RigidMatrix _globalPos;
		int _picId;
	};

	struct MiddleDataForShowFA
	{
		MiddleDataForShowFA() { _fusionInputData = NULL; _currentPos.set_identity(); _isUse = false; }
		~MiddleDataForShowFA() {}
		void clear() { _fusionInputData = NULL; _currentPos.set_identity(); _changeIdTbb.clear(); _isUse = false; }
		void ini(ptrScanData fusionInputData, const RigidMatrix& currentPos) { _fusionInputData = fusionInputData; _currentPos = currentPos; }
		ptrScanData _fusionInputData;
		RigidMatrix _currentPos;
		tbb::concurrent_vector<MiddleTree::middleTreeNode*> _changeIdTbb;
		bool _isUse;
		bool _isTrackingSuccess{ true };
	};

public:
	TeethSLAM() = default;
	TeethSLAM(const CommonParameter& commPar, const TrackParameter& trackPar, const FusionParameter& fusionPar);
	virtual ~TeethSLAM();

	void ini(const int treeDepth, const float pointDis, const CameraInParam& cameraInParam, const Eigen::Vector2i& fusionImageSize,
		const int iterNum, const int iterNumFixed, const Eigen::Vector2f& icpDis, const Eigen::Vector2f& icpDisFeature, const float disAvgThread,
		const float disAvgThreadMax, const Eigen::Vector2f& IcpRataRay, const float rataRayMax, const int limitNum, const float currPointOffsetShow,
		const Eigen::Vector2f& viewBox, const int sample, const float rawPointDis, const std::string& outputPath, const float pointBelieveThread,
		const float particleSize, const int particleSample, const float rayCastDis, const int codeNumSet, const float disUniform,
		const float icpDisAvgFeatureThreshold, const Eigen::Vector2f icpRataRayFeature, int fusionLimitNumFeature, int frequencyOfDeleteIsland,
		int minTrackPointCount, const Eigen::Vector3i& particleCubeDistribution, const Eigen::Vector3f& particleDis,
		float particleTrackCorrDelRate, bool particleEllipsoid, bool particleTrackDiagnostics,
		int relocPrecheckMode = 0, float relocSelectedDeltaMax = -1.0f, int relocReferValidExtraMin = 0, int relocTriggerFailOffset = 0,
		int relocExternalTrialMode = 0, bool relocMultiCandidateEnable = false, int relocMaxCandidates = 5,
		bool relocCandidateSparseScoreEnable = false, int relocCandidateSparseScoreStride = 4, int relocCandidateSparseScoreMinValid = 10, bool relocCandidateSparseScoreFallbackFull = true,
		bool relocRaycastParallelEnable = false);

	// Getters and Setters
	void set_texParams(const CameraInParam& texcameraInParam, const RigidMatrix& cam2texRT, const Eigen::Vector2i& texImgSize, const int texSampleRata, const Eigen::Vector3f& moulageColor);
	void reset_code_Num(const int codeNum);
	bool is_ini_success() const { return _isIniSuccess; }
	bool get_isPause() { return _isPause; }
	const std::vector<RigidMatrix>& get_all_rt() { return _volumeFront->_rtRecord; }
	void set_frequency_of_delete_island(int frequencyOfDeleteIsland) { _frequencyOfDeleteIsland = frequencyOfDeleteIsland; }

	// Control actions
	RetVal fusion_and_track_parallel(ptrScanData inputData);
	bool reset_fusion_thread();
	void fusion_start();
	RetVal fusion_pause();

	// Manager-level interfaces
	RetVal check_track_is_stable(const PointImage& oneFrame, RigidMatrix& resultRt);
	int fusion_without_track_with_middleNode_parallel(const std::vector<PointImage*>& allsuccessPointImage,
		const std::vector<RigidMatrix>& allSuccessPos, std::vector<unsigned char*>* colorImageSet, const bool isIntergrate, const int codeNum);
	
	const mastercontrol::AdtMesh& get_show_data_Mesh_with_middleNode(std::vector<float>*& istable, int& vaildNum, int& validFaces, const bool isDeleteIsland,
		const int numThread, std::vector<int>& changeFaceId, std::vector<int>& changeVid, int& timeCost, bool isUsevolumeFront = true);
	const mastercontrol::AdtMesh& get_show_data_Mesh_with_middleNode(std::vector<float>*& istable, int& vaildNum, int& validFaces, const bool isDeleteIsland,
		const int numThread, std::vector<int>& changeFaceId, std::vector<int>& changeVid, int& timeCost, std::vector<int>*& AIFlag, bool isUsevolumeFront = true);

	void get_mesh_after_switch_volume(bool isDelIsland, mastercontrol::AdtMesh*& resultMesh, std::vector<float>*& pointWeight, int& validNum, int& validFaces, const std::vector<int>* AIFlag);
	RetVal switch_volume_only_fusion_frames(std::vector<PointImage*>& pointImageSet, const std::vector<RigidMatrix>& rt, const std::vector<unsigned char*>* colorImageSet, const int codeNum);
	RetVal fusion_frames_in_behind_volume(const std::vector<PointImage*>& pointImageSet, const std::vector<RigidMatrix>& rt, const std::vector<unsigned char*>* colorImageSet, const int codeNum);
	RetVal ini_volume_and_fusion_all_frame(std::vector<PointImage*>& pointImageSet, const std::vector<RigidMatrix>& rt, const int codeNum, int& timeCost, std::vector<unsigned char*>* colorImageSet = NULL);
	RetVal delete_single_frame_through_distoIso(PointImage& oriData, const RigidMatrix& rtSet, const float disToIso, int sampleRate, bool isUseVolumeBehind = false);
	RetVal delete_single_frame_through_distoIso(RangeImage& oriData, const RigidMatrix& rtSet, const float disToIso, int sampleRate, bool isUseVolumeBehind = false);
	void set_cameraInParam(const CameraInParam& camparSetIn);
	void reset_fusion_and_track_param(const TrackParameter& trackPar, const FusionParameter& fusionPar);
	void clear_volume(bool isClearFront, bool isClearBehind);
	void get_register_par(std::vector<float>& registerPar);

	// Callback registration
	void fusion_success_call_back_bundle(FUSION_SUCCESS_CALLBACK_TEETH successCallBack) { _successCallBack = successCallBack; }
	void fusion_fail_call_back_bundle(FUSION_FAIL_CALLBACK_TEETH failCallBack) { _failCallBack = failCallBack; }
	void register_pointcloud_callback(mastercontrol::PointCloudCallBackPtr ptr, mastercontrol::MarchingCubeMeshCallBack meshPtr, mastercontrol::MarchingCubeChunkMeshCallBack chunkMeshPtr);
	void register_tracking_status_callback(mastercontrol::TrackingStatusCallBack ptr);
	void register_chunk_color_mesh_callback(mastercontrol::MCChunkColorMeshCallBack cb);
	void register_global_optimization_pointcloud_callback(mastercontrol::GlobalOptimizationPointCloudCallbackPtr cb);
	void register_force_optimization_callback(std::function<void(std::shared_ptr<std::promise<void>>)> cb);
	void register_global_optimization_framert_callback(mastercontrol::GlobalOptimizationFrameRtCallbackPtr cb);

	// Special modes
	void close_scan_range_mode();
	bool is_lock_volume_mode() { return _isLockVolume; }
	void close_lock_volume();
	void close_range_scan();
	void ini_range_scan_center_coord();
	void enable_scan_plant(bool flag);
	RetVal set_range_scan(const float scanRadius);

	RetVal set_scan_range(const std::vector<float>& scanRange);
	std::vector<float> get_scan_range();
	void is_scan_range_mode(bool& isLocalRange);
	void get_delete_range_pos(std::vector<int>& deletePointId);
	float get_lock_volume_expand_range();
	bool get_is_range_scan();
	void enable_scan_staticLine(bool flag);
	void set_frame_roi(const Eigen::Vector4i& roi);
	Volume* get_volumeFront();

	// Mesh & Data access
	mastercontrol::AdtMesh get_fulljaw_mesh();
	mastercontrol::AdtMesh get_frame_mesh(const PointImage& oneFrame, const RigidMatrix& rt);
	void get_fulljaw_meshdata(std::tuple<std::vector<Eigen::Vector3f>, std::vector<Eigen::Vector3i>>& meshdata);
	void get_for_save(std::tuple<std::vector<Eigen::Vector3f>, std::vector<Eigen::Vector3i>>& meshdata);
	void get_frame_meshdata(const PointImage& oneFrame, const RigidMatrix& rt, std::tuple<std::vector<Eigen::Vector3f>, std::vector<Eigen::Vector3i>>& meshdata);
	int get_fulljaw_leaf_num();
	void get_StartReLOC_Threshold(int ThreadValidLeaf);

	// Status flags
	bool get_framequeue_clearflg() { return _frameQueueClear; };
	void set_framequeue_clearflg(bool flag) { _frameQueueClear = flag; };
	int get_mesh_block_count();
	int get_ReLOC_threshold(int mode);

	// Persistence and Optimization
	bool evaluate_initial_frame_quality(const PointImage& frame);
	bool global_optimization();
	void set_optimization_mode(bool useTeethScanOptDirectImpl);
	void configure_teeth_scan_opt_direct_impl(int simpleRate, double maxDistance, double centerDiffThr, double angleDiffThr, double adjMeanDisThr, double deleteThr, bool accurateMode, int leastNum, int adjPairNumThr);
	void set_fusion_manager(FusionAlgoManagerTeeth* mgr);
	bool get_fusion_data(mastercontrol::MeshData& outData, bool isMesh, bool isFront);
	bool save_volume_teeth(const std::string& path);
	bool load_volume_teeth(const std::string& path);
	void prepare_resume_after_load();
	bool clear_tsdf_volume();
	bool save_pose_state_sidecar(const std::string& tsdfPath);
	bool load_pose_state_sidecar(const std::string& tsdfPath);
	bool get_resume_pose(Eigen::Matrix4f& pose) const;
	void log_icp_benchmark_summary() const;

public:
	void switch_volume_point();
protected:
	void reset_fusion();
	void switch_volume_reset_ini_mutual_data();
	void find_points_of_inconsistent_depth(PointImage& oneFrame, RigidMatrix currPos);
	bool get_select_pos_range(PointImage& oneFrame, const RigidMatrix& rt);
	bool get_select_pos_volume(PointImage& oneFrame, const RigidMatrix& rt);
	bool get_select_pos_scan_Range(PointImage& oneFrame, const RigidMatrix& rt);
	void delete_frame_thread(int frameId, const RigidMatrix& posRT, PointImage& frameData);
	void reduce_weight_of_volume_through_raycast(const PointImage& currentFrame, const RigidMatrix& viewPoint,
		tbb::concurrent_vector<MiddleTree::middleTreeNode*>* changeMiddleNodePtr, const float reWeightRatio);
	void get_projectguid_thread(const RigidMatrix& rtBeFrame, const PointImage& mapCurr, const PointImage& mapPre, PointImage& projectGuid);
	void fusion(ptrScanData currFrame, const RigidMatrix& rtToglobalPos, tbb::concurrent_vector<MiddleTree::middleTreeNode*>& changeIdTbb, bool isRayCastBothWay = false);
	bool fine_regist(const PointImage& referFrame, const PointImage& currFrame, const int currFramePointsNum, float& residual, int frameId, bool& isTrackWithPreFrame,
		const char* initSource = "particle", bool usedReLoc = false, double roughCostMs = 0.0, double roughResidual = 0.0);
	bool fine_regist_nonRigid(const PointImage& referFrame, const PointImage& currFrame, const int currFramePointsNum, float& residual, int frameId, bool& isTrackWithPreFrame);
	void rayCast(const PointImage& currFrame, const RigidMatrix& currRt);
	RetVal raycast(const PointImage& guildFrame, const RigidMatrix& viewPoint, PointImage& resultFrame, const bool ifGuild, const bool usePCA = false);
	void deletePointsOfOutDepth(PointImage& currentFrame);
	bool feature_align_updata_dataForTrack(ptrScanData currentFrameData, MiddleDataForTrack& dataForTrack);
	bool feature_align_and_check(const ptrScanData thisFrameData, const Cloud* cloud, RigidMatrix& featureAlignResult,
		int* candidateCount = nullptr, int* selectedCandidateIndex = nullptr, float* selectedCandidateDelta = nullptr);
	bool feature_align(const ptrScanData thisFrameData, const Cloud* cloud, std::vector<RigidMatrix>& featureAlignResult);
#ifdef SLAM_RELOC_MULTI_CANDIDATE
	bool feature_align_multi_candidate(const ptrScanData thisFrameData, const Cloud* cloud, std::vector<RigidMatrix>& featureAlignResult);
#endif
bool select_reloc_candidate_by_raycast(const std::vector<RigidMatrix>& candidates, const PointImage& currentFrameCloud,
		RigidMatrix& selectedFeatureAlignResult, PointImage& selectedReferFrame, RetVal& selectedRaycastResult,
		int& selectedCandidateIndex, int& selectedReferValid, int relocAttemptId, int relocFrameId);
	void record_icp_frame_metrics(int frameId, bool success, bool isStable, bool usedReLoc, bool isTrackWithPreFrame, const char* initSource,
		RetVal icpRet, float residual, int referValid, int currValid, float corrCount, float corrThresholdFix,
		float corrThresholdMove, double fineCostMs, double roughCostMs, double trackCostMs, double stepTranslation,
		double stepRotationDeg, double initToFinalTrans, double initToFinalRotDeg, double globalStepTrans,
		double globalStepRotDeg, double roughResidual, bool largePoseJump, const char* failureReason);

	// Thread loops
	bool kill_all_thread_and_buffer();
	void track_and_fusion_thread_function();
	void fusion_thread_function();
	void get_show_thread_function();

	// Debug
	void debug_Printf_Frame(const PointImage& currFrame, const PointImage& referFrame, const RigidMatrix& rtToGlobal,
		const RigidMatrix& rt, bool isTrackSuccess, const RigidMatrix& groudrt, float avgDis);
	[[deprecated]] bool groud_regist_and_delete_noise(const PointImage& mapPre, PointImage& currFrame, int& pointsNum, int frameId);

protected:
	bool _isIniSuccess;
	bool _isPause;
	bool _isRunGetShow = false;
	bool _isScanPlant;
	int _codeNumSet;
	SynchronizedQueue<ptrScanData> _bufferCurrentFrame;
	std::thread* _trackThread = nullptr;
	std::thread* _fusionThread = nullptr;
	std::thread* _getShowThread = nullptr;
	MtBuffer<MiddleDataForShowFA>* _bufferForFusion = nullptr;
	MtBuffer<MiddleDataForShowFA>* _bufferForShow = nullptr;
	std::vector<MiddleDataForShowFA> _dataForShowArray;

	Volume _volumeFirst, _volumeSecond;
	Volume *_volumeFront, *_volumeBehind;
	FusionTsdf<LeafTSDFTeeth>* _pFusionOneFrame = nullptr;
	FusionAttach<LeafTSDFTeeth>* _fusionAttach = nullptr;
	RealtimeMarchingCubes<LeafTSDFTeeth> _realtimeMC;
	ParticleTrack* _particleTrackRough = nullptr;
	IcpBaseOnCam* _pIcpRough = nullptr;
	IcpBaseOnCam* _pIcpFine = nullptr;

	mastercontrol::PointCloudCallBackPtr _pointCloudcb = nullptr;
	mastercontrol::MarchingCubeMeshCallBack _mcMeshcb = nullptr;
	mastercontrol::MarchingCubeChunkMeshCallBack _mcChunkMeshcb = nullptr;
	mastercontrol::TrackingStatusCallBack _trackingStatuscb = nullptr;
	FUSION_SUCCESS_CALLBACK_TEETH _successCallBack;
	FUSION_FAIL_CALLBACK_TEETH _failCallBack;
	mastercontrol::MCChunkColorMeshCallBack _chunkColorMeshCallBack = nullptr;
	mastercontrol::GlobalOptimizationPointCloudCallbackPtr _globalOptimizationPointCloudCallback = nullptr;
	std::function<void(std::shared_ptr<std::promise<void>>)> _forceOptimizationCallback = nullptr;
	mastercontrol::GlobalOptimizationFrameRtCallbackPtr _globalOptimizationFrameRtCallback = nullptr;
	TeethScanOptDirectImpl* _teethScanOptDirectImpl = nullptr;
	bool _useTeethScanOptDirectImpl = false;
	FusionAlgoManagerTeeth* _fusionMgr = nullptr;

	CameraInParam _cameraInParam;
	Eigen::Vector2i _fusionImageSize;
	Eigen::Vector2f _viewBox;
	int _icpLimitNum;
	int _minTrackPointCount;
	RigidMatrix _icpIniPosition, _groudIcpResult, _rtTwoFrame, _rtToGlobalOfFramePre;
	PointImage _mapPre, _projectGuid, _framePre, _theLastFrame;
	int _normalRange;
	float _disThread, _rayCastDis;

	bool _isDebug;
	std::string _outputPath;
	int _debugPic;
	float _corrDisThr, _deleteDisThread, _deleteDisIcpThread;
	RawDataQueue _rawDataQueue;
	RawDataQueue::rawData _nowRawData;
	int _deleteRefFrameId;

	bool _isStaticLineScan = false;
	bool _isLocalRange = true;
	std::vector<float> _scanRange;
	std::vector<int> _deletePointId;
	bool _isLockVolume = false;
	float _lockExpandRange = 0.0f;
	bool _isRangeScan = false;
	float _rangeScanRadius = 0.0f;
	Eigen::Vector3f _rangeCenterCoord, _maxCoord, _minCoord;
	Eigen::Vector2i _limitWidth, _limitHeight;

	std::atomic<bool> _frameQueueClear{ false };
	std::atomic<bool> _isAbortTrackThread{ false };

	bool _isSwitching = false;
	tbb::concurrent_vector<MiddleTree::middleTreeNode*> _ChangeIdDuringSwitching;
	bool _isUpdateWholeCloud = false;
	bool _isClearBufferForTrack = false;
	MiddleDataForTrack _dataForTrack;

	std::mutex _lockForScanState, _lockForShow, _lockForRayCast, _lockForGetResult, _lockForChangeMesh, _lockForRawDataQueue, _lockForDelFrame;
	std::condition_variable_any _delFramesCond;
	
	bool _isResumeMode = false;
	bool _resumeFromLoad = false;
	bool _isFirstFrameForFusionTrack = false;
	bool _hasResumePose = false;
	RigidMatrix _resumePose;
	int _resumePoseDebugRemaining = 0;
	int _resumePoseGuardRemaining = 0;
	int _postClearRecoveryRemaining = 0;
	int _stableFrameCount = 0;
	const int _stableFrameThreshold = 5;

	bool _printfFrameWithTrackFaild = false;
	bool _printfFrameWithTrackSuccess = false;
	bool _printfFrameWithfeatureAlignSuccess = false;
	bool _printfFrameWithFeatureFaild = false;
	std::atomic<int> _currentTrackFrameid = 0;

	// v13: Promoted to class members for clean reset during Resume
	std::atomic<bool> _isLastFrameFuncTrackSucc{ false };
	std::atomic<int> _icpFailTime{ 0 };

	// Critical business variables
	int _trackCostTime = 0;
	float _whyFeatureAlinFail = 0.0f;
	bool _isGrougRegSuccess = false;

	// Deprecated / Remaining legacy members
	int _frequencyOfDeleteIsland = 0;
	float _pointBelieveThread = 0.0f;
	Eigen::Vector2f _icpDisFeature;
	Eigen::Vector4i _frameROI;
	PointImage _currFrame;
	tbb::concurrent_vector<Eigen::Vector3i> _deleteVolume;
	PointImage _oneFrameCopy;
	float _noisyDetectAngelThreshold = 0.0f, _icpStableThreadholdFeature = 0.0f, _disAvgThreadFeature = 0.0f;
	int _numForDelNosi = 0, _isNoisyThreshold = 0, _pointsNumThresholdFeature = 0;
	Eigen::Vector2f _icpRataFeature;
	int _relocPrecheckMode = 0;
	float _relocSelectedDeltaMax = -1.0f;
int _relocReferValidExtraMin = 0;
	int _relocTriggerFailOffset = 0;
	int _relocExternalTrialMode = 0;
	bool _relocMultiCandidateEnable = false;
	int _relocMaxCandidates = 5;
	bool _relocCandidateSparseScoreEnable = false;
	int _relocCandidateSparseScoreStride = 4;
	int _relocCandidateSparseScoreMinValid = 10;
	bool _relocCandidateSparseScoreFallbackFull = true;
	bool _relocRaycastParallelEnable = false;

	struct IcpBenchmarkStats
	{
		int framesSeen = 0;
		int fineAttempted = 0;
		int fineSuccess = 0;
		int fineFailure = 0;
		int rejectByRetVal = 0;
		int rejectByUnstable = 0;
		int rejectByRotation = 0;
		int trackSuccess = 0;
		int trackFailure = 0;
		int relocTriggered = 0;
		int relocSuccess = 0;
		int relocFailure = 0;
		int successWithPreFrame = 0;
		double sumResidualAll = 0.0;
		double sumResidualSuccess = 0.0;
		double sumOverlapFix = 0.0;
		double sumOverlapMove = 0.0;
		double sumFineCostMs = 0.0;
		double sumRoughCostMs = 0.0;
		double sumTrackCostMs = 0.0;
		double maxResidual = 0.0;
		double maxFineCostMs = 0.0;
		double maxTrackCostMs = 0.0;
		std::vector<double> residualAll;
		std::vector<double> residualSuccess;
		std::vector<double> fineCostMs;
		std::vector<double> trackCostMs;
		std::vector<double> overlapFix;
		std::vector<double> overlapMove;
		std::vector<double> corrCounts;
	};

	IcpBenchmarkStats _icpBenchmarkStats;
};
