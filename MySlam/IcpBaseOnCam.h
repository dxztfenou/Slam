#pragma once
#include "RigidMatrix.h"
#include "PointImage.hpp"
#include "CloudWithWeight.hpp"
#include "RetVal.h"
#include <Eigen/Core>
#include <tbb/concurrent_vector.h>
#include <thread>

class getIcpMat
{
public:
	void operator()(const tbb::blocked_range<size_t>& r)
	{
		for (size_t pN = r.begin(); pN < r.end(); ++pN)
		{
			Eigen::Matrix<double, 6, 1> covMatBThread;   covMatBThread.setZero();
			Eigen::Matrix<double, 6, 6> covMatThread;  covMatThread.setZero();
			_isWithPenalty ? _pIcp->getmat_penalty_tbb(pN, _limit, _disFactor, covMatBThread, covMatThread) : _pIcp->getmat_tbb(pN, _limit, covMatBThread, covMatThread);
			covMatB += covMatBThread;
			covMat += covMatThread;
		}
	}

	getIcpMat(getIcpMat& x, tbb::split)
	{
		_pIcp = x._pIcp;
		_limit = x._limit;
		_isWithPenalty = x._isWithPenalty;
		_disFactor = x._disFactor;
		covMatB.setZero();
		covMat.setZero();
	}

	void join(const getIcpMat& y)
	{
		covMatB += y.covMatB;
		covMat += y.covMat;
	}

	getIcpMat(IcpBaseOnCam* pIcp, float limit, bool isWithPenalty = false, float disFactor = 1)
	{
		_limit = limit;
		_pIcp = pIcp;
		covMatB.setZero();
		covMat.setZero();
		_isWithPenalty = isWithPenalty;
		_disFactor = disFactor;
	}

public:
	Eigen::Matrix<double, 6, 1> covMatB;
	Eigen::Matrix<double, 6, 6> covMat;

private:
	IcpBaseOnCam* _pIcp;
	float _limit;
	bool _isWithPenalty;
	float _disFactor;
};

class IcpBaseOnCam
{
	typedef Eigen::Matrix<double, 7, 1> Vector7d;

private:
	struct CorrespondInfo
	{
		Eigen::Vector3d pointMove;
		Eigen::Vector3f normalMove;
		Eigen::Vector3f pointFix;
		Eigen::Vector3f normalFix;
	};

public:
	IcpBaseOnCam(const int iterNum, const int iterNumFixed, const Eigen::Vector2f& icpDis, const float& disAvgThread,
		const Eigen::Vector2f& IcpRataRay, const std::string& outputPath, const Eigen::Vector2f& corrDeleteRata,
		int codeNumSet = std::thread::hardware_concurrency(), const float disAvgThreadMax = -1, const float rataRayMax = 0.5);

	inline Eigen::Vector2f& get_rata() { return _IcpRataRay; }

	inline void set_rata(const Eigen::Vector2f& setRata) { _IcpRataRay = setRata; }

	inline float get_disAvgThread() { return _disAvgThread; }

	inline void set_disAvgThread(const float disAvgThread)
	{
		_disAvgThread = disAvgThread;
		if (_disAvgThreadMax < _disAvgThread)
			_disAvgThreadMax = _disAvgThread;
	}

	inline float get_disAvgThreadMax() { return _disAvgThreadMax; }

	inline void set_disAvgThreadMax(const float disAvgThread) { _disAvgThreadMax = disAvgThread; }

	inline Eigen::Vector2f& get_icpDis() { return _icpDis; }

	const Eigen::Vector3f& get_corr_par() { return _corrPoint; }

	void reset_code_Num(const int codeNum)
	{
		_codeNumSet = codeNum;
		if (_codeNumSet <= 0)
		{
			_codeNumSet = 1;
		}
	}

	void get_bestRecord_rt(RigidMatrix& bestRecordRt) { bestRecordRt = _fineRtRecord; }

	RetVal realTime_icp_teeth(const PointImage& cloudFixed, const PointImage& cloudMove, RigidMatrix& rtResult, const RigidMatrix& oriTrack, const int picNum, const bool isCheckAllPoint, const bool isRigid);
	RetVal realTime_icp_and_check_teeth(const PointImage& cloudFixed, const PointImage& cloudMove, RigidMatrix& rtReslut, const RigidMatrix& oriTrack, const int picNum, const Eigen::Vector2f& boxDepth, const bool isCheckAllPoint, const bool isUseBoxDepth, const bool isFeatureAline);
	RetVal nonRigid_realTime_icp_and_check_teeth(const PointImage& cloudFixed, const PointImage& cloudMove, RigidMatrix& rtReslut, const RigidMatrix& oriTrack, const int picNum, const Eigen::Vector2f& boxDepth, const bool isCheckAllPoint, const bool isUseBoxDepth, const bool isFeatureAline);
	void set_icpStable_ratio_threshold(const Eigen::Vector2f& stableRatioThreshold);
	const Eigen::Vector2f& get_icpStable_ratio_threshold();
	void set_icp_check_threshold(const float validNumMoveOfDisAvgLarge, const float allDisAvgTh, const Eigen::Vector2f& rataRay, const float disAvgThOfStable, const Eigen::Vector2f& rataRayOfStable);
	bool get_isStable_icp();
	float get_residual();
	const float get_Stable_Threadhold();
	void set_icpStableThreadhold(const float stableThreadhold);
	void getmat_tbb(const size_t& pN, const float limit, Eigen::Matrix<double, 6, 1>& covMatBThread, Eigen::Matrix<double, 6, 6>& covMatThread);
	void getmat_tbb(const CloudWithWeight* cloudMove, const size_t& pN, const float limit, Eigen::Matrix<double, 6, 1>& covMatBThread, Eigen::Matrix<double, 6, 6>& covMatThread);
	void getmat_penalty_tbb(const size_t& pN, const float limit, const float disFactor, Eigen::Matrix<double, 6, 1>& covMatBThread, Eigen::Matrix<double, 6, 6>& covMatThread);
	void find_correspond_parallel(const int iterId, float& residualLimit, float& disAvg, const Cloud* cloudMove = nullptr);

	void error_correspond_detect_parallel(float& disAvg, float& colorResidualAvg, const bool isCheckAllPoint, const Cloud* cloudMove = nullptr);

	RetVal realTime_icp_and_check(const PointImage& cloudFixed, const PointImage& cloudMove, RigidMatrix& rtReslut, const RigidMatrix& oriTrack, const int picNum,
		const Eigen::Vector2f& boxDepth, const bool isCheckAllPoint = false, const bool isUseBoxDepth = false, const bool isFeatureAline = false);

	RetVal  check_overlap_rate_and_Stable_after_icp(const PointImage& cloudFixed, const PointImage& cloudMove, const RigidMatrix& rtResult,
		const bool isCheckAllPoint = false, const bool isFeatureAline = false, const bool isRecomputerCorr = false);

	bool slippage_analysis(const RigidMatrix& rtResult, const bool isFeatureAlign = false);

	void set_slippage_ratio(const Eigen::Vector2f slipRatio);

	void set_speed_for_slip_ratio(const Eigen::Vector2f slipRatio);

	RetVal realTime_icp(const PointImage& cloudFixed, const CloudWithWeight& cloudMove, RigidMatrix& rtResult,
		const RigidMatrix& oriTrack, const int pciNum, const bool isCheckAllPoint = false);
	RetVal realTimeIcp(const PointImage& cloudFixed, const PointImage& cloudMove, RigidMatrix& rtReslut,
		const RigidMatrix& oriTrack, const int picNum, std::vector<Eigen::Vector3f>& deletePoint, const bool isCheckAllPoint = false);
	RetVal realTimeIcp(const PointImage& cloudFixed, const PointImage& cloudMove, RigidMatrix& rtReslut,
		const RigidMatrix& oriTrack, const int picNum, const bool isCheckAllPoint = false);

	void noise_correspond_point_detect_parallel(tbb::concurrent_vector<Eigen::Vector2i>& deletePointPair);

	bool is_enable_slippage_analysis(const bool isenable) { isSlippageAnalysis = isenable;  return true; }

	bool get_is_slippage_analysis() { return isSlippageAnalysis; }

	void set_debug(bool isDebug, std::string& outPath) { _isDebug = isDebug; _outputPath = outPath; }

	std::vector<CloudWithWeight>& get_debugCorrPoint() { return _debugCorrPoint; }

	void set_icpDis(const Eigen::Vector2f& icpDisInput);

	RetVal run_one_icp(const int interNum, const RigidMatrix& oriTrack, RigidMatrix& rtReslut, float& avgDis);

	float computer_disAvg(const int iterId, float& residualLimit);

	void count_residual(const RigidMatrix& inputRt, const float interDis, int& corrNum, float& residualAvg);

	bool find_correspond_of_point_and_computer_residual(const int pointId, Eigen::Vector2d& pointProject, int& fixPointId,
		float& residual, const Cloud* cloudMove = nullptr);

	bool find_correspond_of_point(Eigen::Vector2d& pointProject, int& fixPointId, CorrespondInfo& corrInfo);

	bool find_correspond_of_point_correct_with_normal_and_computer_residual(const int pointId, Eigen::Vector2d& pointProject, int& fixPointId,
		float& residual, const Cloud* cloudMove = nullptr);

	void output_corr_point(const int picNum, const int interId, const std::string& outputPath);

	CloudWithWeight convert_corr_point_to_cloud(const int picNum, const float residualLimit, const int interId);

	void debug_outpu_data(const int picNum, const int interId, const std::string& outputPath, const int vaildNumMove);

	void find_correspond(const RigidMatrix& inputRt, const float interDis, std::vector<float>& disCorrespond, std::vector<Eigen::Vector2i>& corrRecord, std::vector<float>& pointWeight);

	void getmat_parallel(const float residualLimit);

	void get_mat(const std::vector<Eigen::Vector2i>& corrRecord, RigidMatrix& rtResult, const std::vector<float>& disRecord, const std::vector<float>& pointWeight, const float corrDelRate);

	void getmat_with_penalty_parallel(const float residualLimit, const float disFactor);

	void compact_movecloud(const PointImage& oricloudMove, int& vaildNumMove, int& fixVaildNum);

	void compact_movecloud(const CloudWithWeight& oriCloudMove, int& validNumMove, int& fixValidNum);

	void rigidMatrix_regularization(RigidMatrix& rtForRegu);

	void get_iterRT();

	void get_iterRT(RigidMatrix& rtIter, const Eigen::Matrix<double, 6, 6>& covMat, const Eigen::Matrix<double, 6, 1>& covMatT);

	void find_bad_corr_point(const Cloud& corrPoint, const std::vector<float>& corrDis, const float disDelete, PointImage& fixFrame, PointImage& moveFrame, const RigidMatrix& rtRsult);

	bool get_corrPoint(Eigen::Vector3d& pointfixed, Eigen::Vector3d& normalfixed, Eigen::Vector3d& pointMove,
		const int corrIndex, const float depthLimit = 1.0f, const Cloud* cloudMove = nullptr);

	bool prepare_for_next_inter(const float residualLimit);

	bool prepare_for_next_inter(const CloudWithWeight* cloudMove, const float residualLimit);

	bool prepare_for_next_inter(const float residualLimit, const float disFactor);

	bool track_result_posture_analysis(const PointImage& cloudFixed, const PointImage& cloudMove,
		const RigidMatrix& rtResult, const std::vector<Eigen::Vector4i>& corrPointInfo);

	RetVal realTimeIcpSparseData(const PointImage& cloudFixed, const PointImage& cloudMove, RigidMatrix& rtReslut,
		const RigidMatrix& oriTrack, const int picNum, const bool isCheckAllPoint = false);

	void find_correspond_sparse_parallel(
		const Cloud& cloudFix, const std::vector<bool>& fixValid,
		const Cloud& cloudMove, const  std::vector<int>& moveValidId,
		const RigidMatrix& curretRt,
		const CameraInParam& fixCamPar, const Eigen::Vector2f& viewRad, const Eigen::Vector2i& imgSize,
		float corrDisThreshold, float corrDisDelRate, int sampleRate, int codeNum,
		int& corrPtCount, float& residualLimit, float& disAvg, std::vector<float>& corrDisSet, std::vector<Eigen::Vector4i>& corrPtRecord);

	RetVal check_overlap_rate_and_Stable_after_icp_teeth(const PointImage& cloudFixed, const PointImage& cloudMove, const RigidMatrix& rtResult,
		const bool isCheckAllPoint = false, const bool isFeatureAline = false);

	RetVal check_overlap_rate_and_Stable_after_nonRigid_icp_teeth(const PointImage& cloudFixed, const PointImage& cloudMove, const RigidMatrix& rtResult,
		const bool isCheckAllPoint = false, const bool isFeatureAline = false, const bool isRecomputerCorr = false);

	void get_correspond_and_disAvg(const int iterId, const int sampleRata, float& residualLimit, float& disAvg, const bool isCheckAllPoint = 0, const bool isRigid = true);

	float computer_disAvg_with_weight(const int iterId, float& residualLimit, const bool isCheckAllPoint);

	RetVal noise_check_when_unstable(const PointImage& cloudFix, const PointImage& cloudMove, const RigidMatrix originRtconst,
		bool isCheckAllPoint = false, const bool isRigid = true);

public:
	const float Ad_F_EPS = 1e-5;
	int _iterNum; //<迭代总次
	int _iterNumFixed;//<固定迭代次数
	Eigen::Vector2f _IcpRataRay;//<收敛准则，（0）对应点个数占不动点个数的比例（1）对应点个数占浮动点个数的比
	float _rataRayMax;//<平均残差大于_disAvgThread，小于_disAvgThreadMax要求的当前帧对应点的重叠率，目前只在齿科ICP中应用
	Eigen::Vector2f _icpDis;//<记录查找对应点准则（0）为最小距离（1）为最大距
	float _disAvgThread; //<收敛准则，对应点平均误差小于这个值的时候才能判定收
	float _disAvgThreadMax;//<对于单帧噪声大，无法达到_disAvgThread的收敛条件时，如果平均残差小于_disAvgThreadMax，且达到对应点的重叠率达到_rataRayMax，则认为收敛。目前只在齿科ICP中应用
	std::vector<Eigen::Vector4i> _cloudCorr;//<为了提升算法效率，只记录对应点之间的ID，不再记录对应点具体内容(0)为定点ID）为动点ID (2)为记录该点是否需要进行插值计算得到对应点(3)这个点落在哪个像素范围之内，为了纹理拼接
	std::vector < Eigen::Vector2d> _corrProjectOri;
	std::vector<float>_iterDIsAndThread;//<用于记录对应点查找收敛记录变(0)为距离收(1)为角度收敛
	bool _isIniSuccess;	//<用于判定初始化输入参数是否正确，判断初始化是否成
	std::vector<float>_icpDelRata;//<每次Icp后会找到对应点，删除距离在_icpDelRata[i]之内的点
	float _weightThreshold;///<固定帧权重阈值，针对非刚体小于该权重不参与RT计算

	////////////////////////////////////ICP check threshold////////////////////////////
	int _validNumMoveOfDisAvgLarge; //<残差大于_disAvgThread小于_disAvgThreadMax的有效点数要
	Eigen::Vector2f _stableRatioTH;	//<齿科 判断当前拼接是否稳定的比率阈值：最大特征值比最小特征值；1：最大特征值比次小特征
	float _allDisAvgTh;				//<整体残差阈
	float _disAvgThOfStable;		//<稳定性检查不满足要求时整体残差阈
	Eigen::Vector2f _rataRayOfStable;//<稳定性检查不满足要求时重叠率残差阈

	Eigen::Matrix<double, 6, 1> _covMatT;///<几何求解rt的矩
	Eigen::Matrix<double, 6, 6> _covMat;///<几何求解rt的矩

	Eigen::Matrix<double, 6, 1> _covMatTResult;///<纹理求解rt的矩
	Eigen::Matrix<double, 6, 6> _covMatResult;///<纹理求解rt的矩

	int _converNum;///<当收敛恶化的次数达到这个次数时说明好的结果ICP收敛
	int _sampleRata;///<在金字塔采样时采样率
	std::atomic<int>_corrNum;///<在TBB中用于记录对应点个数
	std::atomic<long long>_allColorResidual;///<在TBB中用于记录对应点之间的误
	///<如果这个比例值大于saveRata时则认为这次拼接依然是成功的
	static const int _tbbfloattoint = 1e6;
	int _spacksampleRata;///<在迭代初期，为了加速对应点的查
	std::string _outputPath;///<程序在调试状态下的输出路
	std::vector<int>_cloudMoveVaildIdRecord;///<动点中有效点ID压缩记录
	bool _isDebug;///<用于开启调试的变量
	bool _isResidualCountAllCorr;///<在计算对应点误差的时候是否统计所有对应点的误差还是只统计参与rt计算的对应点的误
	const PointImage* _cloudFixCopy;///<对原始定点的拷贝，主要是不想一直传
	const PointImage* _cloudMoveCopy;///<对原始动点的拷贝，主要是不想一直传
	std::vector<bool>_fixCloudVaildMap;///<记录所动点中哪些点是有效的ID
	Eigen::Vector3d _focuseFixCloud;///<不动点重
	RigidMatrix _rtIterNow;///<记录当前找对应点时动点的变换
	RigidMatrix _fineRtRecord;///<记录在多次迭代中残差最小的一个变
	RigidMatrix _rtIter;///<某次两组对应点之间计算得到的rt
	std::vector<float>_disCorrespond;///<记录对应点之间的距离距离
	int _correspondNum;///<对应点个数统
	float _residual;///<拼接最終殘
	bool _isStable;///<当前拼接是否稳定
	int _codeNumSet;///<运行时CPU核心数字
	Eigen::Vector3f _corrPoint;///<记录icp拼接对应点个数以及判断是否成功对应点阈
	double _scale;///<坐标系归一化尺度值缩
	double _scaleInver;///<坐标系归一化尺度值放大为原始尺度
	float _stableThreadhold;///<判断当前拼接是否足够稳定的阈
	bool _isNormal;	///<固定帧和浮动帧法向不一致时不考虑法向

	std::atomic<int>_AAvg;///<图像Fix平均
	std::atomic<int>_BAvg;///<图像Move平均
	std::atomic<int>_Asqu;///<图像Fix立方
	std::atomic<int>_Bsqu;///<图像Move立方
	std::atomic<int>_AdotB;///<图像sum Fix /dots Move
	float _corrlation;///<图像相关系数
	Eigen::Vector2f _slippageRatio; ///齿科 判断当前拼接是否稳定的比率阈值：最大特征值比最小特征值；1：最大特征值比次小特征
	Eigen::Vector2f _speedRatioforSlip;
	bool isSlippageAnalysis = true;

	//Parallel _parallel;   // include相应改一

	std::vector<CloudWithWeight> _debugCorrPoint;
};