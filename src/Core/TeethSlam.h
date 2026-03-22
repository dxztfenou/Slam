#pragma once
#include "SlamBuffer.hpp"
#include "SynchronizedQueue.hpp"
#include "PointImage.h"
//#include "RetVal.h"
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

// Forward declarations
class TeethScanOpt;  // Actual class from TeethScanOpt.h
class FusionAlgoManagerTeeth;

// Type alias for clarity
using TeethScanOptDirectImpl = TeethScanOpt;

//#define PART

class TeethSLAM
{
	typedef std::function<void(ptrScanData buildFusionData)> FUSION_SUCCESS_CALLBACK_TEETH;
	typedef std::function<void(ptrScanData buildFusionData)> FUSION_FAIL_CALLBACK_TEETH;

public:
	struct MiddleDataForTrack
	{
		MiddleDataForTrack()
		{
			_picId = 0;
			_globalPos.set_identity();
			_referFrame.setZero();
		}

		~MiddleDataForTrack() {}

		void ini(const PointImage& referCloud, const RigidMatrix& referPos, const int debugId)
		{
			_referFrame = referCloud;
			_globalPos = referPos;
			_picId = debugId;
		}

		PointImage _referFrame;  //单帧数据，这个数据在相机坐标系之下
		RigidMatrix _globalPos;  //这个数据从相机坐标系变换到世界坐标系之下的变换
		int _picId;  //当前帧的帧号。
	};

	struct MiddleDataForShowFA
	{
		MiddleDataForShowFA()
		{
			_fusionInputData = NULL;
			_currentPos.set_identity();
			_isUse = false;
		}

		~MiddleDataForShowFA() {}

		void clear()
		{
			_fusionInputData = NULL;
			_currentPos.set_identity();
			_changeIdTbb.clear();
			_isUse = false;
		}

		void ini(ptrScanData fusionInputData, const RigidMatrix& currentPos)
		{
			_fusionInputData = fusionInputData;
			_currentPos = currentPos;
		}

		ptrScanData _fusionInputData;		//融合的时候输入的数据
		RigidMatrix _currentPos;					//当前帧到世界坐标系的变换矩阵
		tbb::concurrent_vector<MiddleTree::middleTreeNode*> _changeIdTbb;			///<用于标记那些被更新过需要在显示阶段被显示的体块
		//UniformVoxel<typename AdOctree::Leaf<LeafTSDFTeeth>::LeafNode>* _currentUniformVoxel;	///<融合当前帧使用的UniformVoxel

		bool _isUse;								//<当前数据正在被使用
		bool _isTrackingSuccess{ true };			//< Result of tracking stage
	};

	struct MiddleDataForFusion//里面放的是当前帧数据，以及经过拼接当前帧数据在世界坐标系下的坐标。
	{
		MiddleDataForFusion()
		{
			_globalPos.set_identity();
			_guildFrame.setZero();
			_fusionInPutData = NULL;
			_fusionSeq = 0;
		}

		~MiddleDataForFusion()
		{
		}

		void ini(const PointImage& guildFrame, const RigidMatrix& referPos, const PointImage& mapPre,
			FusionparallelInputDataTeeth* fusionInPutData, const int fusionSeq)
		{
			_fusionInPutData = fusionInPutData;
			_guildFrame = guildFrame;
			_mapPre = mapPre;
			_globalPos = referPos;
			_fusionSeq = fusionSeq;
		}

		FusionparallelInputDataTeeth* _fusionInPutData;//启动
		PointImage _guildFrame;//单帧数据，用于指导光线投射
		PointImage _mapPre;//光线投射出来，拼接过程中的不动点
		RigidMatrix _globalPos;//这个数据从相机坐标系变换到世界坐标系之下的变换
		int _fusionSeq;//当前片点在整个fusion中序列中图片的ID号。
	};
	/**********************用于多线程并行的中间数据结构************************/

public:
	// 成员函数 组1. 构造析构初始化
	TeethSLAM() = default;

	TeethSLAM(const CommonParameter& commPar, const TrackParameter& trackPar, const FusionParameter& fusionPar);

	virtual ~TeethSLAM();

	void ini(const int treeDepth, const float pointDis, const CameraInParam& cameraInParam, const Eigen::Vector2i& fusionImageSize,
		const int iterNum, const int iterNumFixed, const Eigen::Vector2f& icpDis, const Eigen::Vector2f& icpDisFeature, const float disAvgThread,
		const float disAvgThreadMax, const Eigen::Vector2f& IcpRataRay, const float rataRayMax, const int limitNum, const float currPointOffsetShow,
		const Eigen::Vector2f& viewBox, const int sample, const float rawPointDis, const std::string& outputPath, const float pointBelieveThread,
		const float particleSize, const int particleSample, const float rayCastDis, const int codeNumSet, const float disUniform,
		const float icpDisAvgFeatureThreshold, const Eigen::Vector2f icpRataRayFeature, int fusionLimitNumFeature, int frequencyOfDeleteIsland,
		int minTrackPointCount);

	// 成员函数 组2. get set
	void set_texParams(const CameraInParam& texcameraInParam, const RigidMatrix& cam2texRT, const Eigen::Vector2i& texImgSize, const int texSampleRata, const Eigen::Vector3f& moulageColor);
	void reset_code_Num(const int codeNum);
	bool is_ini_success() const { return _isIniSuccess; }
	bool get_isPause() { return _isPause; }
	const std::vector<RigidMatrix>& get_all_rt() { return _volumeFront->_rtRecord; }
	void set_frequency_of_delete_island(int frequencyOfDeleteIsland) { _frequencyOfDeleteIsland = frequencyOfDeleteIsland; }

	// 成员函数 组3. fusion
	RetVal fusion_and_track_parallel(ptrScanData inputData);
	bool reset_fusion_thread();
	void fusion_start();
	RetVal fusion_pause();

	// 成员函数 组4. Mgr接口（前后台相关）
	RetVal check_track_is_stable(const PointImage& oneFrame, RigidMatrix& resultRt);  // Luo:Temp

	int fusion_without_track_with_middleNode_parallel(const std::vector<PointImage*>& allsuccessPointImage,
		const std::vector<RigidMatrix>& allSuccessPos, std::vector<unsigned char*>* colorImageSet, const bool isIntergrate, const int codeNum);  // Luo:Temp

	const mastercontrol::AdtMesh& get_show_data_Mesh_with_middleNode(std::vector<float>*& istable, int& vaildNum, int& validFaces, const bool isDeleteIsland,
		const int numThread, std::vector<int>& changeFaceId, std::vector<int>& changeVid, int& timeCost, bool isUsevolumeFront = true);

	void get_mesh_after_switch_volume(bool isDelIsland, mastercontrol::AdtMesh*& resultMesh, std::vector<float>*& pointWeight, int& validNum, int& validFaces, const std::vector<int>* AIFlag);  // Luo:Temp

	RetVal switch_volume_only_fusion_frames(std::vector<PointImage*>& pointImageSet, const std::vector<RigidMatrix>& rt, const std::vector<unsigned char*>* colorImageSet, const int codeNum);

	RetVal fusion_frames_in_behind_volume(const std::vector<PointImage*>& pointImageSet, const std::vector<RigidMatrix>& rt, const std::vector<unsigned char*>* colorImageSet, const int codeNum);

	RetVal ini_volume_and_fusion_all_frame(std::vector<PointImage*>& pointImageSet, const std::vector<RigidMatrix>& rt, const int codeNum, int& timeCost, std::vector<unsigned char*>* colorImageSet = NULL);

	RetVal delete_single_frame_through_distoIso(PointImage& oriData, const RigidMatrix& rtSet, const float disToIso, int sampleRate, bool isUseVolumeBehind = false);  // Luo:Temp
	RetVal delete_single_frame_through_distoIso(RangeImage& oriData, const RigidMatrix& rtSet, const float disToIso, int sampleRate, bool isUseVolumeBehind = false);

	//  成员函数 组5. 回调注册
	void fusion_success_call_back_bundle(FUSION_SUCCESS_CALLBACK_TEETH successCallBack) { _successCallBack = successCallBack; }
	void fusion_fail_call_back_bundle(FUSION_FAIL_CALLBACK_TEETH failCallBack) { _failCallBack = failCallBack; }
	void register_pointcloud_callback(mastercontrol::PointCloudCallBackPtr ptr, mastercontrol::MarchingCubeMeshCallBack meshPtr, mastercontrol::MarchingCubeChunkMeshCallBack chunkMeshPtr);
	void register_tracking_status_callback(mastercontrol::TrackingStatusCallBack ptr);
	void register_chunk_color_mesh_callback(mastercontrol::MCChunkColorMeshCallBack cb);
	void register_global_optimization_pointcloud_callback(mastercontrol::GlobalOptimizationPointCloudCallbackPtr cb);
	void register_force_optimization_callback(std::function<void(std::shared_ptr<std::promise<void>>)> cb);
	void register_global_optimization_framert_callback(mastercontrol::GlobalOptimizationFrameRtCallbackPtr cb);

	// 成员函数 组6. 特殊扫描相关：volume mode, range mode, plant
	void close_scan_range_mode();
	bool is_lock_volume_mode() { return _isLockVolume; }
	void close_lock_volume();
	void close_range_scan();
	void ini_range_scan_center_coord();
	void enable_scan_plant(bool flag);

	// 成员函数 组7. mesh相关
	mastercontrol::AdtMesh	get_fulljaw_mesh();
	mastercontrol::AdtMesh get_frame_mesh(const PointImage& oneFrame, const RigidMatrix& rt);

	void get_fulljaw_meshdata(std::tuple<std::vector<Eigen::Vector3f>, std::vector<Eigen::Vector3i>>& meshdata);
	void get_for_save(std::tuple<std::vector<Eigen::Vector3f>, std::vector<Eigen::Vector3i>>& meshdata);
	void get_frame_meshdata(const PointImage& oneFrame, const RigidMatrix& rt, std::tuple<std::vector<Eigen::Vector3f>, std::vector<Eigen::Vector3i>>& meshdata);

	/**	\brief 获取当前全颌重建三维网格的节点数量
			*/
	int get_fulljaw_leaf_num();

	/**	\brief 获取当前全颌在稀疏体素网格中已占据的数量
	*/
	void TeethSLAM::get_StartReLOC_Threshold(int ThreadValidLeaf);

	/**	\brief 清理帧队列标志
	*/
	bool	get_framequeue_clearflg() { return _frameQueueClear; };
	void	set_framequeue_clearflg(bool flag) { _frameQueueClear = flag; };

	/**	\brief 获取当前扫描颌位网格空间块数量
	*/
	int		get_mesh_block_count();

	int get_ReLOC_threshold(int mode);

	// deprecated
	[[deprecated]] int get_current_track_frameid() { return _currentTrackFrameid; }
	[[deprecated]] RetVal set_scan_range(const std::vector<float>& scanRange);
	[[deprecated]] std::vector<float> get_scan_range() { return _scanRange; }
	[[deprecated]] void is_scan_range_mode(bool& isLocalRange) { isLocalRange = _isLocalRange; }
	[[deprecated]] void get_delete_range_pos(std::vector<int>& deletePointId) { deletePointId = _deletePointId; }
	[[deprecated]] float get_lock_volume_expand_range() { return _lockExpandRange; }
	[[deprecated]] bool get_is_range_scan() { return _isRangeScan; };
	[[deprecated]] void enable_scan_staticLine(bool flag) { _isStaticLineScan = flag; };
	[[deprecated]] void set_frame_roi(const Eigen::Vector4i& roi) { _frameROI = roi; }
	[[deprecated]] volumePointer get_volumeFront() { return _volumeFront; }
	[[deprecated]] RetVal set_range_scan(const float scanRadius);
	[[deprecated]] void clear_volume(bool isClearFront, bool isClearBehind);

	[[deprecated]] void reset_fusion_and_track_param(const TrackParameter& trackPar, const FusionParameter& fusionPar);
	[[deprecated]] void get_register_par(std::vector<float>& registerPar);
	[[deprecated]] void output_whole_tree(const std::string& outputPath, const bool isCompact) { _volumeFront->_pFusion->tree_output(outputPath, isCompact); }
	[[deprecated]] void save_Leaf_teeth(const std::string& savePath, const bool isCompact) const { _volumeFront->_pFusion->tree_output(savePath, isCompact); }
	[[deprecated]] const RigidMatrix& get_current_rt() { return _volumeFront->_rtRecord.empty() ? RigidMatrix() : _volumeFront->_rtRecord.back(); }
	[[deprecated]] void set_point_dis(const float pointDis) { _volumeFront->_pFusion->set_point_dis(pointDis); };
	[[deprecated]] const Octree<LeafTSDFTeeth>& get_volumeFront_octree() const { return _volumeFront->_pFusion->get_fusion_tree(); }
	[[deprecated]] void set_cameraInParam(const CameraInParam& camparSetIn);
	[[deprecated]] void set_icpStableThreadhold(const float stableThreadhold) { _pIcpFine->set_icpStableThreadhold(stableThreadhold); }
	[[deprecated]] void set_icpStableThresholdFeature(const float stableThreadhold) { _icpStableThreadholdFeature = stableThreadhold; }
	[[deprecated]] void set_icpStable_ratioTH(const Eigen::Vector2f& stableRatioTH) { _pIcpFine->set_icpStable_ratio_threshold(stableRatioTH); }
	[[deprecated]] void set_icp_check_threshold(const float validNumMoveOfDisAvgLarge, const float allDisAvgTh, const Eigen::Vector2f& rataRay,
		const float disAvgThOfStable, const Eigen::Vector2f& rataRayOfStable)
	{
		_pIcpFine->set_icp_check_threshold(validNumMoveOfDisAvgLarge, allDisAvgTh, rataRay, disAvgThOfStable, rataRayOfStable);
	}

    //首帧质量评估函数
    bool evaluate_initial_frame_quality(const PointImage& frame);

    //触发全局优化
    bool global_optimization();

	// 全局优化配置
	void set_optimization_mode(bool useTeethScanOptDirectImpl);  ///< Switch between TeethScanOptDirectImpl and ContinuousRegistration
	void configure_teeth_scan_opt_direct_impl(int simpleRate, double maxDistance, double centerDiffThr, 
								  double adjMeanDisThr, double deleteThr, bool accurateMode, int leastNum, int adjPairNumThr);
	void set_fusion_manager(FusionAlgoManagerTeeth* mgr);  ///< Set reference to fusion manager for accessing historical frames

	bool get_fusion_data(mastercontrol::MeshData& outData, bool isMesh, bool isFront);
	bool save_volume_teeth(const std::string& path);
	bool load_volume_teeth(const std::string& path);
	void prepare_resume_after_load();  // TSDF 加载后准备续扫，清理线程和位姿记录
	bool clear_tsdf_volume();
	
	// TSDF sidecar pose-state persistence
	bool save_pose_state_sidecar(const std::string& tsdfPath);
	bool load_pose_state_sidecar(const std::string& tsdfPath);

protected:
	// 转发函数
	const mastercontrol::AdtMesh& get_show_data_Mesh_with_middleNode(std::vector<float>*& istable, int& vaildNum, int& validFaces, const bool isDeleteIsland,
		const int numThread, std::vector<int>& changeFaceId, std::vector<int>& changeVid, int& timeCost, std::vector<int>*& AIFlag, bool isUsevolumeFront = true);  // Luo:Temp

	// 初始化函数
	void reset_fusion();

	// 功能函数
	void switch_volume_reset_ini_mutual_data();

	void switch_volume_point();

	void find_points_of_inconsistent_depth(PointImage& oneFrame, RigidMatrix currPos);

	bool get_select_pos_range(PointImage& oneFrame, const RigidMatrix& rt);

	bool get_select_pos_volume(PointImage& oneFrame, const RigidMatrix& rt);

	bool get_select_pos_scan_Range(PointImage& oneFrame, const RigidMatrix& rt);

	/**  \brief 多线程中用于删除杂点的函数
	*   \param[in] frameId                          用于删除杂点的参考帧在_rawDataQueue 中的Id
	*   \param[in] posRT                            删除杂点的当前帧到世界坐标系的变换矩阵
	*   \param[in] frameId                          删除杂点的当前帧
	*/
	void delete_frame_thread(int frameId, const RigidMatrix& posRT, PointImage& frameData);

	/**	\brief 通过光线投射的方法找到模型中的杂数据，通过削减权重的方式累积
	*    \param[in] octreeObject                                      输入的树对象
	*    \param[in] mesh											  输入的当前的网格
	*    \param[in] viewPoint                                         当前相机位置
	*    \param[in] guildFrame                                        正确的那片点
	*    \param[out] changeMiddleNodePtr                              权重更新的树节点
	*    \param[out] reWeightRatio                                    削减权重的比例，越大削减越快
	*    \param[in] isPlant											  当前是否为种植杆模式（单帧存在解码错误的数据，会导致误删除）
	*/
	void reduce_weight_of_volume_through_raycast(const PointImage& currentFrame, const RigidMatrix& viewPoint,
		tbb::concurrent_vector<MiddleTree::middleTreeNode*>* changeMiddleNodePtr, const float reWeightRatio);

	/**  \brief 多线程中用于获取光线投射的指导帧
	*    \param[out] _projectGuid                       用于指导光线投射的点云
	*    \param[in] _mapPre                             当前用于融合的点云
	*    \param[in] rtBeFrame                           指导点云移动的RT
	*/
	void get_projectguid_thread(const RigidMatrix& rtBeFrame, const PointImage& mapCurr, const PointImage& mapPre, PointImage& projectGuid);

	/**	 \brief 融合
	*/
	void fusion(ptrScanData currFrame, const RigidMatrix& rtToglobalPos, tbb::concurrent_vector<MiddleTree::middleTreeNode*>& changeIdTbb, bool isRayCastBothWay = false);

	/**  \brief 精配准
	*/
	bool fine_regist(const PointImage& referFrame, const PointImage& currFrame, const int currFramePointsNum, float& residual, int frameId, bool& isTrackWithPreFrame);

	/**  \brief 精配准, 口内种植杆，无牙颌精拼接
	*/
	bool fine_regist_nonRigid(const PointImage& referFrame, const PointImage& currFrame, const int currFramePointsNum, float& residual, int frameId, bool& isTrackWithPreFrame);

	/** \brief 光线投射
	*/
	void rayCast(const PointImage& currFrame, const RigidMatrix& currRt);
	RetVal raycast(const PointImage& guildFrame, const RigidMatrix& viewPoint, PointImage& resultFrame, const bool ifGuild, const bool usePCA = false);

	/**  \brief删除当前单帧井深以外的数据
	*/
	void deletePointsOfOutDepth(PointImage& currentFrame);

	// feature_align相关
	bool feature_align_updata_dataForTrack(ptrScanData currentFrameData, MiddleDataForTrack& dataForTrack);
	bool feature_align_and_check(const ptrScanData thisFrameData, const Cloud* cloud, RigidMatrix& featureAlignResult);
	bool feature_align(const ptrScanData thisFrameData, const Cloud* cloud, std::vector<RigidMatrix>& featureAlignResult);

	// 线程函数，ThreadFunction相关
	bool kill_all_thread_and_buffer();
	void track_and_fusion_thread_function();  // 跟踪融合线程函数
	void fusion_thread_function();  // 融合的线程函数
	void get_show_thread_function();  // 抽网格线程函数

	// DEBUG相关
	void debug_Printf_Frame(const PointImage& currFrame, const PointImage& referFrame, const RigidMatrix& rtToGlobal,
		const RigidMatrix& rt, bool isTrackSuccess, const RigidMatrix& groudrt, float avgDis);

	[[deprecated]] bool groud_regist_and_delete_noise(const PointImage& mapPre, PointImage& currFrame, int& pointsNum, int frameId);

protected:
	bool _isIniSuccess;//判定初始化是否成功
	bool _isPause;
	bool _isRunGetShow = false;
	bool _isScanPlant;//<是否在扫描种植牙
	int _codeNumSet;//设置cpu并行核心数

	SynchronizedQueue<ptrScanData>  _bufferCurrentFrame;

	std::thread* _trackThread;///<跟踪线程
	std::thread* _fusionThread;///<融合线程
	std::thread* _getShowThread;///<显示线程

	MtBuffer<MiddleDataForShowFA>* _bufferForFusion;///<用于融合的数据
	MtBuffer<MiddleDataForShowFA>* _bufferForShow;///<记录了回调函数要交给软件端获取的数据
	std::vector<MiddleDataForShowFA> _dataForShowArray; //此案成间MiddleDataForShowFA传递的内存池

	volume _volumeFirst, _volumeSecond;//两个场
	volumePointer _volumeFront, _volumeBehind;//前台场 后台场的指针

	FusionTsdf<LeafTSDFTeeth>* _pFusionOneFrame = nullptr; //单帧体素场
	FusionAttach<LeafTSDFTeeth>* _fusionAttach;

	RealtimeMarchingCubes<LeafTSDFTeeth> _realtimeMC;

	ParticleTrack* _particleTrackRough;//粒子滤波跟踪类指针粗拼接
	IcpBaseOnCam* _pIcpRough;//用于粗拼接的Icp指针
	IcpBaseOnCam* _pIcpFine;//用于精拼接的Icp指针

	mastercontrol::PointCloudCallBackPtr _pointCloudcb = nullptr;
	mastercontrol::MarchingCubeMeshCallBack _mcMeshcb = nullptr;
	mastercontrol::MarchingCubeChunkMeshCallBack _mcChunkMeshcb = nullptr;
	mastercontrol::TrackingStatusCallBack _trackingStatuscb = nullptr;
	FUSION_SUCCESS_CALLBACK_TEETH _successCallBack;///<跟踪成功回调函数对象
	FUSION_FAIL_CALLBACK_TEETH _failCallBack;///<跟踪失败回调函数对象
	mastercontrol::MCChunkColorMeshCallBack  _chunkColorMeshCallBack = nullptr;
	mastercontrol::GlobalOptimizationPointCloudCallbackPtr _globalOptimizationPointCloudCallback = nullptr;
	std::function<void(std::shared_ptr<std::promise<void>>)> _forceOptimizationCallback = nullptr;
	mastercontrol::GlobalOptimizationFrameRtCallbackPtr _globalOptimizationFrameRtCallback = nullptr;


	// TeethScanOptDirectImpl integration
	TeethScanOptDirectImpl* _teethScanOptDirectImpl;  ///< Global optimization using TeethScanOptDirectImpl
	bool _useTeethScanOptDirectImpl;  ///< Flag: true = use TeethScanOptDirectImpl, false = use ContinuousRegistration
	FusionAlgoManagerTeeth* _fusionMgr;  ///< Reference to fusion manager for accessing historical frames

	CameraInParam _cameraInParam;//采集数据相机内参
	Eigen::Vector2i _fusionImageSize;//相机分辨率
	Eigen::Vector2f _viewBox;//该变量用于控制光线投射的距离（0）为最短距离（1）为最长距离

	int _icpLimitNum;//输入用于融合的点最小点个数限制，小于数，点太少不可靠，不进行跟踪和融合
	int _minTrackPointCount; // 跟踪所需的最小点数阈值

	RigidMatrix _icpIniPosition, _groudIcpResult;//（1）粒子跟踪后得到的位置，用于icp跟踪的初始位置（2）粗拼接結果
	RigidMatrix _rtTwoFrame;//两帧之间求得rt的结果
	RigidMatrix _rtToGlobalOfFramePre; ///<前一帧数据到世界坐标系的RT

	PointImage _mapPre;//光线投射出来，拼接过程中的不动点
	PointImage _projectGuid;///<光线投射指引点
	PointImage _framePre; ///<记录前一帧数据，拼接失败后和前一帧进行拼接
	PointImage _theLastFrame;//用于记录在后台场融合时的最后一帧，用于在后太场切换之后从场中光线投射一帧数据用于后续扫描。

	int _normalRange;//在光线投射出来的那片点求法相时，用于拟合平面的临域大小
	float _disThread;//在拟合平面时，如果点和中心在相机Z轴方向上的差距大于该值时，该点不参与拟合
	float _rayCastDis;//光线投射时，在指导点前后_rayCastDis距离内进行光线投射

	bool _isDebug;//是否进入调试模式的变量
	std::string _outputPath;//调试变量，调试打印输出的路径
	int _debugPic;//调试时输入的图片id号

	float _corrDisThr;//在找对应点时，判断两个点是否为对应点时的距离阈值
	float _deleteDisThread;//在删除杂点时对应点之间距离阈值，大于这个值这组对应点将会被删除
	float _deleteDisIcpThread;//在删除杂点时对应点之间距离阈值，大于这个值这组对应点将会在Icp过程中被隐藏

	RawDataQueue _rawDataQueue;//原始精拼接后數據的隊列
	RawDataQueue::rawData _nowRawData;///<公用的精拼接位置數據
	int _deleteRefFrameId;///<用於刪點的那個幅面ID

	// **几种特殊扫描状态标志及其变量**
	bool _isStaticLineScan; //是否是肌静力线扫描，（后续可用于非刚体扫描）

	bool _isLocalRange;//是否是全范围扫描 初始化为true
	std::vector<float> _scanRange; //区域扫描模式下体块的包围核大小。[0]xMin  [1]xMax  [2]yMin  [3]yMax  [4]zMin  [5]zMax
	std::vector<int> _deletePointId;//在区域锁定以及范围扫描下，在锁定区域外的单片点的ID

	bool _isLockVolume;//是否开启体块锁定模式
	float _lockExpandRange; //以某点为中心，锁定的体块范围

	bool _isRangeScan;//是否开启区域扫描
	float _rangeScanRadius;//区域扫描的半径
	// **几种特殊扫描状态标志及其变量**

	Eigen::Vector3f _rangeCenterCoord;///当前场的质心
	Eigen::Vector3f _maxCoord; ///当前场的最大坐标点
	Eigen::Vector3f _minCoord; ///当前场的最小坐标点

	//单帧的有效区域
	Eigen::Vector2i _limitWidth; //像素X的有效起始坐标和结束坐标
	Eigen::Vector2i _limitHeight;//像素Y的有效起始坐标和结束坐标

	std::atomic<bool> _frameQueueClear{ false };

	bool _isSwitching; //是否正在进行后场切换
	tbb::concurrent_vector<MiddleTree::middleTreeNode*> _ChangeIdDuringSwitching; //switch 期间fusion产生的changid

	//Cloud _objCloud; // 用于特征拼接的当前单帧点云
	//Cloud _refCloud; // 用于特征拼接的整体点云
	bool _isUpdateWholeCloud; ///<特征拼接时，是否更新整体点云

	bool _isClearBufferForTrack; ///<是否清理 _bufferForTrack中的参考帧
	MiddleDataForTrack _dataForTrack; ///<用于跟踪的参考帧

	std::mutex _lockForScanState;///<为了防止重复写扫描状态
	std::mutex _lockForShow;///<<防止fusion与获取显示数据同时操作的锁，防止同时读写
	std::mutex _lockForRayCast;///<防止fusion与光线投射同时操作的锁，防止同时读写
	std::mutex _lockForGetResult;///<为了防止软件端在获取融合结果时和fusion同时读写
	std::mutex _lockForChangeMesh; ///<防止对_volumeFront->_fusionMarchingCube->_meshshow 同时读写
	std::mutex _lockForRawDataQueue;///<防止对数据队列变量 _rawDataQueue 同时读写
	std::mutex _lockForDelFrame;//<防止洗单帧操作时同时修改网格
	std::condition_variable_any _delFramesCond;
	
	bool _resumeFromLoad = false; // TSDF 加载后续扫标志，下一帧将作为新起点重建跟踪参考系
	bool _hasResumePose = false;
	RigidMatrix _resumePose;
	int _resumePoseDebugRemaining = 0;

	bool _printfFrameWithTrackFaild;
	bool _printfFrameWithTrackSuccess;
	bool _printfFrameWithfeatureAlignSuccess;
	bool _printfFrameWithFeatureFaild;

	std::atomic<int>	 _currentTrackFrameid = 0;

	// -------- NOT USED --------
	int _frequencyOfDeleteIsland;  // [Not Used] 扫描进行时时，删除孤岛的频率
	float _pointBelieveThread; // [Not Used] 可靠点的权重，一般是大于非边缘点的权重
	Eigen::Vector2f _icpDisFeature;  // [Not Used] 记录在验证特征拼接icp在迭代过程中距离的收敛参数
	Eigen::Vector4i _frameROI;  // [Not Used] 单帧数据在像平面的ROI,wMin,wMax,hMin,hMax
	PointImage _currFrame;  // [Not Used] 当前输入点的拷贝，用於作爲最終融合點的拷貝
	tbb::concurrent_vector<Eigen::Vector3i> _deleteVolume;  // [Not Used] 在光线投射删点过程中，用于记录那些被设定为杂点的体块ID
	PointImage _oneFrameCopy;  // [Not Used] 用于拷贝当前帧数据
	float _noisyDetectAngelThreshold;  // [Not Used] 运动夹角和运动主方向夹角阈值，大于这个阈值就判断为杂点
	int _numForDelNosi;  // [Not Used] 参与杂点删除的帧数，即用当前点后多少帧点删除杂点
	float _icpStableThreadholdFeature;  // [Not Used] is_feature_aline_right 阶段 icpStableThreadhold 的值
	int _isNoisyThreshold;  // [Not Used] 评判一个点是否为杂点的阈值，只有当有大于_isNoisyThreshold片点认为这个点是杂点，这个点才会被删除
	int _trackCostTime;  // [Not Used] 跟踪和拼接所消耗的时间微妙
	bool _isGrougRegSuccess;  // [Not Used] 判断粗拼接是否成功的变量
	float _whyFeatureAlinFail;  // [Not Used] 输出特征拼接为什么失败
	Eigen::Vector2f _icpRataFeature;  // [Not Used] 用于特征拼接icp验证阶段是否正确的收敛准则
	float _disAvgThreadFeature;  // [Not Used] 用于特征拼接icp验证阶段收敛阈值
	int _pointsNumThresholdFeature;  // [Not Used] 用于特征拼接icp验证阶段 判断用于进行ICP的固定帧有效点数阈值
};
