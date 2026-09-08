#pragma once
#include "PointImage.h"

#include <string>
#include <thread>
#include <vector>
#include <Eigen/Core>
#include <tbb/blocked_range.h>

struct ParticleTrackEvaluationBuffers
{
	std::vector<Eigen::Vector2i> cloudCorr;
	std::vector<float> disCorrespond;
	std::vector<float> disCorrespondScratch;
	std::vector<float> pointWeight;
};

struct ParticleTrackTimingSummary
{
	double dataPrepareSeconds = 0.0;
	double seedParticleSeconds = 0.0;
	double roughSearchSeconds = 0.0;
	double roughSelectSeconds = 0.0;
	double resampleGenerateSeconds = 0.0;
	double resampleSearchSeconds = 0.0;
	double resampleSelectSeconds = 0.0;
	double fineSearchSeconds = 0.0;
	double finalSelectSeconds = 0.0;
	int movingSampleCount = 0;
	int initialParticleCount = 0;
	int roughSelectedParticleCount = 0;
	int resampleParticleCount = 0;
	int resampleSelectedParticleCount = 0;
	int fineParticleCount = 0;
};

class ParticleTrack
{
public:
	ParticleTrack(const float interDis, const int interNum, const std::string& outputPath, const int pointNumAfterSample,
		const Eigen::Vector3i& particleCube, const Eigen::Vector3f& particleDis, const float corrRata, const float corrDeleteRata,
		int codeNumSet = std::thread::hardware_concurrency(), bool sowEllipsoid = false);

	void partical_track_teeth(const PointImage& cloudFixed,
		const PointImage& cloudMove,
		RigidMatrix& rtResult,
		const int picNum = 0,
		const std::vector<RigidMatrix>* forGuild = NULL,
		const RigidMatrix* searchCenter = NULL);

	float get_the_min_residual();

	const ParticleTrackTimingSummary& timing_summary() const noexcept { return _timingSummary; }

	void reset_particleSize(const float particleSize);

	Eigen::Vector3f get_particleSize();

	void set_diagnostics_enabled(bool enabled);

	//void count_one_particle(const int interNum, const RigidMatrix&particleinput,RigidMatrix&particleoutput, float&avgDis, const int picNum,
	//	const int particleId, const bool isDebug, const int corrThread, const std::string&pathName, std::shared_ptr<AVXImp::Algorithmavx> functor);
	void count_one_particle(const int interNum, const RigidMatrix& particleinput, RigidMatrix& particleoutput, float& avgDis, const int picNum,
		const int particleId, const bool isDebug, const int corrThread, const std::string& pathName);
	void count_one_particle(const int interNum, const RigidMatrix& particleinput, RigidMatrix& particleoutput, float& avgDis, const int picNum,
		const int particleId, const bool isDebug, const int corrThread, const std::string& pathName,
		ParticleTrackEvaluationBuffers& buffers);

	void reset_code_Num(const int codeNum)
	{
		_codeNumSet = codeNum;
		if (_codeNumSet <= 0)
		{
			_codeNumSet = 1;
		}
	}

protected:
	void get_result(const std::vector<RigidMatrix>& resultMatSet, RigidMatrix& bestResult, const int picNum, const std::vector<float>& disAvgRecord, int& bestParticleId);

	void output_corr_point(const RigidMatrix& thisRt, const std::vector<Eigen::Vector2i>& corrIdRecord, const int picNum, const int particleId, const std::string& outputPath, const std::vector<float>& disRecord);

	void get_mat(std::vector<Eigen::Vector2i>& corrRecord, RigidMatrix& rtResult, std::vector<float>& disRecord);
	void get_mat(std::vector<Eigen::Vector2i>& corrRecord, RigidMatrix& rtResult, std::vector<float>& disRecord,
		std::vector<float>& disRecordScratch,
		const std::vector<float>& pointWeight);

	void find_correspond(const RigidMatrix& particleintput, const Cloud& moveCloud, const std::vector<float>& weightRecord,
		std::vector<float>& avgDis, std::vector<Eigen::Vector2i>& corrRecord, std::vector<float>& pointWeight);

	void get_iterRT(RigidMatrix& rtIter, const Eigen::Matrix<double, 6, 6>& covMat, const Eigen::Matrix<double, 6, 1>& covMatT);

	void generate_partical(const Eigen::Vector3i& particleCube, const Eigen::Vector3f& particleDis,
		std::vector<RigidMatrix>& iniPosition, const RigidMatrix& oriPosiont,
		const bool isRound);

	void generate_sparse_partical(const Eigen::Vector3i& particleCube, const Eigen::Vector3f& particleDis,
		std::vector<RigidMatrix>& iniPosition, const RigidMatrix& oriPosiont, const bool isRound);

	void data_prepare(const PointImage& cloudFixed, const PointImage& cloudMove);

	void release();

	void count_residual(const RigidMatrix& particleintput, int& corrNum, float& residualAvg);

	void generate_supplementary_particle(const Eigen::Vector3i& particleCube, const Eigen::Vector3i& particleCubesupply,
		const Eigen::Vector3f& particleDis, std::vector<RigidMatrix>& iniPosition, const RigidMatrix& oriPosiont);

#if 0
	void generate_rotation_partical(float sampleAngle, std::vector<RigidMatrix>&iniPosition, const RigidMatrix&oriPosiont);

	void count_residual(const Cloud& fix, const Cloud& move,
		const Eigen::Vector2f& viewRad, const Eigen::Vector2i& imageSize,
		const std::vector<bool>& validMap,
		const CameraInParam& camPar,
		const float corrDisThreshold,
		const RigidMatrix&particleintput, int&corrNum, float&residualAvg);

	void track_supplementary_particle(const std::vector<RigidMatrix>& supplementaryRt, const int picNum, const bool isDebug, RigidMatrix &resultRt, float& res);

	void count_one_particle(const Cloud& cldFix, const std::vector<bool> fixValid,
		const CameraInParam& fixCamPar, Eigen::Vector2f&viewRad, Eigen::Vector2f& imageSize,
		const Cloud& cldMoveForIteration, const Cloud& cldMoveForResCount, int interNum,
		const RigidMatrix& particleinput, const int corrThread, const float corrDisThreshold,
		const std::vector<float>& cldMoveForIterationWeight, float corrDeleRate,
		Eigen::Vector3f&fixFocus,
		RigidMatrix& particleoutput, float& avgDis);

	void find_correspond(const RigidMatrix&particleintput,
		const Cloud& fixCld, const Cloud& moveCld,
		const std::vector<bool>& fixValid, const CameraInParam&fixCamPar,
		const Eigen::Vector2f& viewRadial, const Eigen::Vector2f& imageSize,
		const float& corrDisThreshold,
		const std::vector<float>& moveWeight,
		std::vector<float>&disCorrespond,
		std::vector<Eigen::Vector2i>&corrRecord,
		std::vector<float>&moveCorrWeight);


	void get_iterRT(RigidMatrix&rtIter, const Eigen::Vector3f&focus, const Eigen::Matrix<double, 6, 6>& covMat, const Eigen::Matrix<double, 6, 1>& covMatT);

	void get_mat(const Cloud& fixCld, const Cloud& moveCld, const float corrDeleRate, Eigen::Vector3f&focus,
		std::vector<Eigen::Vector2i>&corrRecord, RigidMatrix&rtResult, std::vector<float>&disRecord, const std::vector<float>&pointWeight);

	void count_residual(const Cloud& fixCld, const Cloud& moveCld,
		const Eigen::Vector2f& viewRadial, const Eigen::Vector2f& imageSize,
		const CameraInParam&fixCamPar,
		const RigidMatrix&particleintput, int&corrNum, float&residualAvg);
#endif

protected:
	std::string _outputPath;///<调试用变量，用于在调试过程的输出路径
	float _interDis;///<查找对应点时对应点查找距离阈值
	Eigen::Vector3i _particleCube;///<查找cube的大小
	Eigen::Vector3f _particleDis;///<每个粒子之间的间隔

	Eigen::Vector3f _focuseFixCloud;///<不动点重心
	int _pointNumAfterSample;///<用于跟踪的，经过采样后点的个数
	int _interNum;///<滤波时采样的次数
	std::vector<RigidMatrix>_particleSet;///<存放粒子的集合
	std::vector<RigidMatrix>_particleSetOri;///<存放原始粒子个数。
	std::vector<RigidMatrix>_particleResultSet;///<存放粒子运算结构的集合

	Cloud _cloudMoveSample;///<动点在被采样过后的点集
	Cloud _cloudForResudualCount;///<动点在被采样过后的点集

	std::vector<float>_disAvgRecord;///<用于记录每个粒子得到的误差的集合
	int _corrFindRange;///<在相机平面上查找对应像素的范围
	float _corrDeleteRata;///<对应点删除比率
	float _corrRata;///<对应点占原始点云比率的阈值
	std::vector<RigidMatrix>_particleNextSet;///<更精细的一步跟踪的初始位置
	std::vector<RigidMatrix>_particleResultNextSet;///<更精细一步跟踪的查找结果位置
	std::vector<float>_weightRecord;///<用于记录每个采样点的可靠值
	int _patricleSecondFlow;///<经过一轮计算之后留下的粒子的个数，进行第二轮优化粒子的个数
	int _lastInitialParticleNum = 0;
	int _lastSelectedParticleNum = 0;
	int _lastResampleParticleNum = 0;
	int _lastBestParticleId = -1;
	int _zRoationparticlNum;///<绕Z轴原地旋转的粒子个数
	bool _isResidualCountAllCorr;///<在计算对应点误差的时候是否统计所有对应点的误差还是只统计参与rt计算的对应点的误差
	std::vector<bool>_fixVaildMap;///<固定点有效点查找表
	const PointImage* _fixCloudCopy;///<对定点的拷贝
	float _theBestPosResidual;///<残差最小的粒子所对应的残差值
	int _codeNumSet;///<cpu并行核心数设置
	float _badDisThreshold; ///<ICP迭代过程中残差大于该阈值则认为是无效粒子，停止迭代

	std::vector<RigidMatrix> _particleSetSupplementary;///<存放原始粒子个数。
	bool _isDebug;
	std::vector<RigidMatrix>_particleSetOriSwarm;///<存放原始粒子个数。
	Eigen::Vector3f velocityVec;

	std::unordered_map<std::string, std::vector<std::tuple<int, int, int>>> _particleTable;// 粒子播撒位置的记录表
	bool _sowEllipsoid;		// 粒子播撒范围是否为椭球形。flase的话为立方体
	ParticleTrackTimingSummary _timingSummary;
	bool _diagnosticsEnabled = false;
};
