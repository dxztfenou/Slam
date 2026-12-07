#pragma once
//#include "RetVal.h"
#include "Traits.h"
#include "TrackingV3/Backend/CudaTsdfIntegrationPrepass.h"
#include "Octree.hpp"
#include "MiddleTree.h"
#include "ColorFusionPar.h"
#include "ColorFusionParAll.h"
#include "BottomTreeCoordShiftAndLeafShift.h"
#include <tbb/concurrent_vector.h>
#include <tbb/task_arena.h>
#include <tbb/parallel_for.h>
#include <tbb/partitioner.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <string>
#include <unordered_map>
#include <vector>

template<class T>
class FusionTsdf
{
public:
	FusionTsdf(const int treeDepth, const float pointDis, const float Smooththread,
		int fusionRange = 5, int codeNumSet = std::thread::hardware_concurrency(),
		int leafLayer = 1, int topTreeDepth = 8, unsigned oriNodeNumExponential = 20,
		bool isBuildMiddleNodesNeighbors = false, std::string outputpath = "");

	~FusionTsdf();

	void reset();
	void reset_leaf();
	void reset_leaf_tbb();
	RetVal clear();

	void delete_leaf_without_lock(std::vector<int>& delVertexIndex);

	int get_space_contribution(const PointImage& oneFrame, const RigidMatrix& rt);

	bool get_shift(const Cloud& oneFrame, const RigidMatrix& rt);
	const Eigen::Vector3f& get_treeShift() { return(_octreeObject.get_treeShift()); }

	void tree_output(const std::string& str, const int& isCompact);

	bool fusion_one_frame_speckle_parallel_teeth(const PointImage& oneFrame, const RigidMatrix& rt,
		tbb::concurrent_vector<MiddleTree::middleTreeNode*>& changeIdTbb,
		bool isIntegrate = true, const unsigned char* colorImage = nullptr);

	struct IntegrationTimingStats {
		double validPointCollectSeconds = 0.0;
		double parallelIntegrateSeconds = 0.0;
		double totalSeconds = 0.0;
		double cudaTsdfIntegrationPrepassPackSeconds = 0.0;
		double cudaTsdfIntegrationPrepassTransferSeconds = 0.0;
		double cudaTsdfIntegrationPrepassKernelSeconds = 0.0;
		int cudaTsdfIntegrationPrepassAttempts = 0;
		int cudaTsdfIntegrationPrepassSuccess = 0;
		int cudaTsdfIntegrationPrepassFallback = 0;
		int cudaTsdfIntegrationPrepassSourcePoints = 0;
		int cudaTsdfIntegrationPrepassCandidates = 0;
		int cudaTsdfIntegrationPrepassContributions = 0;
		int cudaTsdfIntegrationPrepassAggregatedWrites = 0;
		int calls = 0;
	};

	const IntegrationTimingStats& get_integration_timing_stats() const { return _integrationTimingStats; }
	void reset_integration_timing_stats() { _integrationTimingStats = IntegrationTimingStats{}; }
	void set_cuda_tsdf_integration_prepass_enabled(bool enabled) { _enableCudaTsdfIntegrationPrepass = enabled; }

	void integrate_tsdfcolor_speckle(const PointImage& oneFrame, const RigidMatrix& rt_inverse, const int leafId, const float pointDis);

	void integrate_tsdfvolume_speckle_teeth(const PointImage& oneFrame, const RigidMatrix& rt, const size_t& pN, tbb::concurrent_vector<MiddleTree::middleTreeNode*>& changeIdTbb,
		const float pointDis, const int vLimit, const std::vector<int>& isVaildId, const bool isIntegrate, const unsigned char* colorImage = nullptr, bool isImpressionFrame = false);
	void integrate_tsdfvolume_speckle_teeth_precomputed(const PointImage& oneFrame, const RigidMatrix& rt, int pointId, const Eigen::Vector3i& volumeId, tbb::concurrent_vector<MiddleTree::middleTreeNode*>& changeIdTbb,
		const float pointDis, const bool isIntegrate, const unsigned char* colorImage = nullptr, bool isImpressionFrame = false);
	bool integrate_tsdfvolume_speckle_teeth_cuda_accumulated(const PointImage& oneFrame, const RigidMatrix& rt, const std::vector<aidite::slam::tracking_v3::CudaTsdfIntegrationContribution>& contributions,
		tbb::concurrent_vector<MiddleTree::middleTreeNode*>& changeIdTbb, const float pointDis, const bool isIntegrate, bool isImpressionFrame = false);

	inline const int get_vaild_leaf_num() { return _octreeObject.get_vaild_leafNum(); }
	inline int get_odd(int n) { return n % 2 == 0 ? n + 1 : n; }
	inline const Eigen::Vector3f& get_model_shift() { return _octreeObject.get_treeShift(); }
	void set_shift(const Eigen::Vector3f& treeOriCoor) { _octreeObject.set_treeShift(treeOriCoor); }

	void set_point_dis(const float pointDis);
	void set_node_data(const Eigen::Vector3i& coor, float sdf, int scanTime, float weight);

	bool save_whole_tree(std::ofstream& output) { return _octreeObject.output_whole_tree(output); }
	bool read_whole_tree(std::ifstream& input) { return _octreeObject.read_whole_tree(input); }

	int get_treeDepth() { return _octreeObject.get_tree_depth(); }
	void set_treeDepth(const int treeDepth) { return _octreeObject.init(treeDepth); }
	float get_pointDis() { return _octreeObject.get_pointDis(); }
	const Octree<T>& get_fusion_tree() const { return _octreeObject; }
	inline Octree<T>& get_fusion_tree() { return _octreeObject; }


	inline int get_fusionRange() const { return _fusionRange; }
	inline void set_smooth_threshold(float smoothTh) { _Smooththread = smoothTh; }
	inline float get_smooth_threshold() const { return _Smooththread; }
	inline const std::vector<Eigen::Vector3f>& get_shiftLT() const { return _ShiftLT; }
	inline const std::vector<Eigen::Vector3i>& get_shiftLTInt() const { return _ShiftLTInt; }
	void reset_code_Num(const int codeNum)
	{
		_codeNumSet = codeNum < 1 ? 1 : codeNum;
	}
	int get_code_Num() { return _codeNumSet; }
	std::vector<std::vector<Eigen::Vector3f>>& get_pointscone() { return _pointsCone; }
	const BottomTreeCoordShiftAndLeafShift& get_parent_shift() { return _parentShiftAndLeafShift; }

	void set_fusionRange(const int fusionRange);

	void modify_smooth_and_fusionrange(const float smooth, const int fusionRange);

	void reset_smooth_and_fusionrange();

	void set_tex_params(const int texSampleRata, const RigidMatrix& cam2texRT,
		const CameraInParam& texCamPar, const Eigen::Vector2i& texImgSize, const Eigen::Vector3f& moulageColor);

	void set_colorFusionParam(const CameraInParam& texCamParam, const int texSampleRate, const RigidMatrix& cam2texRT, const Eigen::Vector2i& texImgSize);

	/**
	 * @brief 批量融合多帧点云到TSDF场（高效版本）
	 * 
	 * 相比逐帧调用 fusion_one_frame_speckle_parallel_teeth，此函数：
	 * 1. 只创建一次 tbb::task_arena，减少线程调度开销
	 * 2. 预计算所有帧的有效点，使用单次 parallel_for 处理
	 * 3. 适用于全局优化时的批量重融合场景
	 * 
	 * @param pointImageSet 所有帧的点云指针数组
	 * @param rtSet 对应的位姿变换矩阵
	 * @param changeIdTbb 输出：被更新的中间树节点
	 * @param colorImageSet 可选：纹理图像数组
	 * @return 成功融合的帧数
	 */
	int fusion_all_frames_parallel_teeth(
		const std::vector<PointImage*>& pointImageSet,
		const std::vector<RigidMatrix>& rtSet,
		tbb::concurrent_vector<MiddleTree::middleTreeNode*>& changeIdTbb,
		const std::vector<unsigned char*>* colorImageSet = nullptr);


private:
	Octree<T>_octreeObject; ///<八叉树对象
	std::vector<Eigen::Vector3f> _ShiftLT;///<用于记录125个偏移位置相对于中心点真实位置的偏移量
	std::vector<Eigen::Vector3i> _ShiftLTInt;///<用于记录125个偏移位置相对于中心点体块坐标位置的偏移量
	Eigen::Vector3f  _colorInvaildPoint;
	float _Smooththread;//fusion平滑参数
	float _lesserSmooththread;//较小的平滑参数，用于在单帧的边缘位置缩小平滑半径
	float _tsdfThread;//距离场构建范围
	std::string _outputpath;//debug输出路径
	int _codeNumSet; //设置cpu运行核心
	IntegrationTimingStats _integrationTimingStats;
	bool _enableCudaTsdfIntegrationPrepass = false;
	int _fusionRange;//融合时的融合半径			

	int _texSampleRata;//纹理图采样率
	Eigen::Vector2i _texImgSize;
	RigidMatrix _cam2texRT;//深度相机到纹理相机RT
	RigidMatrix _cam2tex2Img;//深度相机到纹理相机图像坐标系转换关系（相机内参*cam2texRT）
	CameraInParam _texCamPar;//纹理相机参数

	Eigen::Vector3f _moulageColor;

	ColorFusionPar _colorFusionPar;
	ColorFusionParAll _colorFuParAllFrame;//

	std::vector<std::vector<Eigen::Vector3f>> _pointsCone;//几何融合的约束半径视锥
	//std::vector<std::vector<Eigen::Vector3f>> _colorsCone;//颜色融合的约束半径视锥
	std::vector<std::vector<Eigen::Vector3f>> _lesserPointsCone;//半径较小的几何融合的约束视锥，用于在单帧的边缘位置，缩小平滑半径			

	bool _mc_opt;  //设定是否使用优化的mc
	bool _refine;  //设定是否使用refine功能
	bool _mc_out;  //设定是否输出mc的结果和dc的结果进行对比

	BottomTreeCoordShiftAndLeafShift _parentShiftAndLeafShift;

public:
	// [新增] 用于显式清空视锥点集缓存
	void reset_pointsCone() { _pointsCone.clear(); }
};

template<class T>
FusionTsdf<T>::FusionTsdf(const int treeDepth, const float pointDis, const float Smooththread, int fusionRange, int codeNumSet, int leafLayer, int topTreeDepth, unsigned oriNodeNumExponential, bool isBuildMiddleNodesNeighbors, std::string outputpath)
{
	if (pointDis <= 0)
	{
		_octreeObject.set_pointDis(0.5);
	}
	else
	{
		_octreeObject.set_pointDis(pointDis);
	}
	if (treeDepth < 10)
	{
		_octreeObject.init(10, 1, isBuildMiddleNodesNeighbors);
	}
	else
	{
		_octreeObject.init(treeDepth, leafLayer, topTreeDepth, oriNodeNumExponential, isBuildMiddleNodesNeighbors);
	}

	_Smooththread = Smooththread;
	_lesserSmooththread = 0.5; ///<0.5测试值
	Eigen::Vector3i ShiftLTInt;
	_fusionRange = get_odd(fusionRange);
	if (_fusionRange <= 0)
	{
		_fusionRange = 1;
	}
	int fusionRangeSize = _fusionRange * _fusionRange * _fusionRange;
	_ShiftLT.resize(fusionRangeSize, Eigen::Vector3f(0, 0, 0));
	_ShiftLTInt.resize(fusionRangeSize, Eigen::Vector3i(0, 0, 0));

	for (int vId = 0; vId < fusionRangeSize; vId++)
	{
		ShiftLTInt(2) = (vId / (_fusionRange * _fusionRange)) - (_fusionRange >> 1);
		int zY = vId % (_fusionRange * _fusionRange);
		ShiftLTInt(1) = zY / _fusionRange - (_fusionRange >> 1);
		ShiftLTInt(0) = zY % _fusionRange - (_fusionRange >> 1);
		_ShiftLT[vId] = Eigen::Vector3f(ShiftLTInt(0) * pointDis, ShiftLTInt(1) * pointDis, ShiftLTInt(2) * pointDis);
		_ShiftLTInt[vId] = ShiftLTInt;
	}

	_outputpath = outputpath;
	_codeNumSet = codeNumSet;
	if (_codeNumSet <= 0)
	{
		_codeNumSet = 1;
	}

	_mc_opt = false;
	_parentShiftAndLeafShift.ini(_fusionRange, pointDis);

	_texCamPar.set_param(0, 0, 0, 0);
	_texSampleRata = 1;
	_texImgSize = Eigen::Vector2i(0, 0);
	_cam2tex2Img = RigidMatrix();

	_moulageColor = Eigen::Vector3f(0, 0, 0);
}

template<class T>
FusionTsdf<T>::~FusionTsdf()
{
	_octreeObject.clear();
}

template<class T>
void FusionTsdf<T>::reset()
{
	_octreeObject.reset_tree();
	_pointsCone.clear();
}

template<class T>
void FusionTsdf<T>::reset_leaf()
{
	_octreeObject.reset_ini_leaf();
}

template<class T>
void FusionTsdf<T>::delete_leaf_without_lock(std::vector<int>& delVertexIndex)
{
	_octreeObject.delete_leaf_without_lock(delVertexIndex);
}

template<class T>
inline int FusionTsdf<T>::get_space_contribution(const PointImage& oneFrame, const RigidMatrix& rt)
{
	int result(0);
	int pointNum = oneFrame.get_vn();
	const std::vector<float>& weight = oneFrame.get_vWeights();
	Eigen::Vector3i coordinate;
	T* leafPointer;
	for (int pointId = 0; pointId < pointNum; pointId++)
	{
		const Eigen::Vector3f& normalTemp = oneFrame.get_vNrv(pointId);
		const Eigen::Vector3f& pointTemp = oneFrame.get_vCoord(pointId);
		if (abs(normalTemp(2)) < 1e-6 || fabs(pointTemp(2)) < 1e-6 || weight[pointId] < 1e-6)
		{
			continue;
		}
		_octreeObject.global_to_local(rt * pointTemp, coordinate);
		leafPointer = _octreeObject.get_node_without_create(coordinate);
		if (NULL == leafPointer)
		{
			++result;
		}
		else
		{
			if (abs(leafPointer->get_tsdf()) < 1e-6)
			{
				++result;
			}
		}
	}
	return result;
}

template<class T>
inline bool FusionTsdf<T>::get_shift(const Cloud& oneFrame, const RigidMatrix& rt)
{
	//利用第一帧数据求取RT用于将数据移动至体块中心
	Eigen::Vector3f pointFocus; pointFocus.setZero();
	int invaildNum = 0;
	int pointNum = oneFrame.get_vn();
	for (int pN = 0; pN < pointNum; ++pN)
	{
		const Eigen::Vector3f& tempPoint = oneFrame.get_vCoord(pN);
		const Eigen::Vector3f& tempNormal = oneFrame.get_vNrv(pN);
		if (tempPoint.isZero() || tempNormal.isZero())
		{
			continue;
		}
		pointFocus = pointFocus + tempPoint;
		++invaildNum;
	}
	if (invaildNum <= 50)
	{
		std::cout << "can not run function get_shift because invaildNum <= 50 invaildNum = " << invaildNum << std::endl;
		return false;
	}
	pointFocus = pointFocus / invaildNum;   pointFocus = rt * pointFocus;
	Eigen::Vector3f halfVolume;
	halfVolume(0) = halfVolume(1) = halfVolume(2) = (1 << _octreeObject.get_tree_depth()) * _octreeObject.get_pointDis() * 0.5;
	//设定树的原点在全局坐标下的位置
	Eigen::Vector3f modleShift = pointFocus - halfVolume;
	_octreeObject.set_treeShift(modleShift.cast<float>());
	return true;
}

template<class T>
inline void FusionTsdf<T>::tree_output(const std::string& str, const int& isCompact)
{
	_octreeObject.output_all_leaf(str, isCompact);
}

template<class T>
inline bool FusionTsdf<T>::fusion_one_frame_speckle_parallel_teeth(const PointImage& oneFrame, const RigidMatrix& rt, tbb::concurrent_vector<MiddleTree::middleTreeNode*>& changeIdTbb, bool isIntegrate, const unsigned char* colorImage)
{
	const auto totalStart = std::chrono::steady_clock::now();
	//TSDF点云融合（1）判断输入是否如何计算条件
	if (!oneFrame.is_enable_vNormal() || !oneFrame.is_enable_vWeight())
	{
		return false;
	}

	//TSDF点云融合（2）计算第一帧点云的重心，利用该重心将点云移至体块中心，并将该移动作用到每一片点云上的rt上。
	if (!_octreeObject.get_vaild_leafNum())
	{
		const Eigen::Vector3f& treeShift = _octreeObject.get_treeShift();
		if (fabs(treeShift(0)) < 1e-6 && fabs(treeShift(1)) < 1e-6 && fabs(treeShift(2)) < 1e-6)
		{
			if (get_shift(oneFrame, rt) == false)
			{
				std::cout << "can not run this function because get_shift(oneFrame, rt) == false" << std::endl;
				return false;
			}
		}
	}

	//TSDF点云融合（3）根据点云及相机位置构建距离场
	int vLimit = (1 << _octreeObject.get_tree_depth()) - 3;
	int frameNum = oneFrame.get_vn();
	///<把有效的点先聚集起来
	const auto collectStart = std::chrono::steady_clock::now();
	std::vector<int>isVaild; isVaild.reserve(frameNum);
	std::vector<aidite::slam::tracking_v3::CudaTsdfIntegrationContribution> cudaContributions;
	bool useCudaTsdfContributionPrepass = false;
	if (_enableCudaTsdfIntegrationPrepass)
	{
		++_integrationTimingStats.cudaTsdfIntegrationPrepassAttempts;
		const auto packStart = std::chrono::steady_clock::now();
		const std::vector<Eigen::Vector3f>& positions = oneFrame.get_vCoords();
		const std::vector<Eigen::Vector3f>& normals = oneFrame.get_vNrvs();
		const std::vector<float>& weights = oneFrame.get_vWeights();
		const std::vector<Eigen::Vector3f>& colors = oneFrame.get_vColors();
		std::vector<unsigned char> boundaryFlags;
		if (oneFrame.is_enable_vFlag() &&
			oneFrame.get_vFlags().size() == static_cast<size_t>(frameNum))
		{
			boundaryFlags.resize(static_cast<size_t>(frameNum), 0U);
			for (int pointId = 0; pointId < frameNum; ++pointId)
			{
				boundaryFlags[static_cast<size_t>(pointId)] =
					oneFrame.get_vFlag(pointId).Boundary ? 1U : 0U;
			}
		}

		aidite::slam::tracking_v3::CudaTsdfIntegrationContributionInput contributionInput;
		if (positions.size() == static_cast<size_t>(frameNum) &&
			normals.size() == static_cast<size_t>(frameNum) &&
			weights.size() == static_cast<size_t>(frameNum) &&
			colors.size() == static_cast<size_t>(frameNum) &&
			(sizeof(Eigen::Vector3f) % sizeof(float)) == 0U)
		{
			contributionInput.positions = reinterpret_cast<const float*>(positions.data());
			contributionInput.normals = reinterpret_cast<const float*>(normals.data());
			contributionInput.weights = weights.data();
			contributionInput.colors = reinterpret_cast<const float*>(colors.data());
			contributionInput.boundaryFlags = boundaryFlags.empty() ? nullptr : boundaryFlags.data();
			contributionInput.pointCount = static_cast<size_t>(frameNum);
			contributionInput.positionStrideFloats = sizeof(Eigen::Vector3f) / sizeof(float);
			contributionInput.normalStrideFloats = sizeof(Eigen::Vector3f) / sizeof(float);
			contributionInput.colorStrideFloats = sizeof(Eigen::Vector3f) / sizeof(float);
		}
		_integrationTimingStats.cudaTsdfIntegrationPrepassPackSeconds +=
			std::chrono::duration<double>(std::chrono::steady_clock::now() - packStart).count();
		if (contributionInput.positions == nullptr ||
			contributionInput.normals == nullptr ||
			contributionInput.weights == nullptr ||
			contributionInput.colors == nullptr ||
			!isIntegrate ||
			!T::can_batch_refusion_accumulate())
		{
			++_integrationTimingStats.cudaTsdfIntegrationPrepassFallback;
		}
		else
		{
		const Eigen::Matrix4f frameToMapMatrix = rt.matrixf();
		for (int r = 0; r < 4; ++r)
		{
			for (int c = 0; c < 4; ++c)
			{
				contributionInput.frameToMap[r * 4 + c] = frameToMapMatrix(r, c);
			}
		}
		const Eigen::Vector3f& cudaTreeShift = _octreeObject.get_treeShift();
		contributionInput.treeShift[0] = cudaTreeShift(0);
		contributionInput.treeShift[1] = cudaTreeShift(1);
		contributionInput.treeShift[2] = cudaTreeShift(2);
		contributionInput.pointDisMm = _octreeObject.get_pointDis();
		contributionInput.volumeLimit = vLimit;
		const auto cudaResult =
			aidite::slam::tracking_v3::computeTsdfIntegrationContributionsCuda(contributionInput, cudaContributions);
		_integrationTimingStats.cudaTsdfIntegrationPrepassTransferSeconds += cudaResult.transferSeconds;
		_integrationTimingStats.cudaTsdfIntegrationPrepassKernelSeconds += cudaResult.kernelSeconds;
		_integrationTimingStats.cudaTsdfIntegrationPrepassSourcePoints += cudaResult.sourcePointCount;
		_integrationTimingStats.cudaTsdfIntegrationPrepassCandidates += cudaResult.candidateCount;
		_integrationTimingStats.cudaTsdfIntegrationPrepassContributions += cudaResult.contributionCount;
		if (cudaResult.status == aidite::slam::tracking_v3::TrackingStatusCode::Ok)
		{
			useCudaTsdfContributionPrepass = true;
			++_integrationTimingStats.cudaTsdfIntegrationPrepassSuccess;
		}
		else
		{
			++_integrationTimingStats.cudaTsdfIntegrationPrepassFallback;
		}
		}
	}
	if (!useCudaTsdfContributionPrepass)
	{
		for (int pointId = 0; pointId < frameNum; ++pointId)
		{
			const Eigen::Vector3f& pointTemp = oneFrame.get_vCoord(pointId);
			const Eigen::Vector3f& normalTemp = oneFrame.get_vNrv(pointId);
			if (fabs(pointTemp(2)) < 1e-6 || fabs(normalTemp(2)) < 1e-6 || pointTemp.hasNaN() || normalTemp.hasNaN())
				continue;
			float reliablilty = oneFrame.get_vWeight(pointId);
			if (reliablilty < 1e-6)
				continue;
			isVaild.push_back(pointId);
		}
	}
	_integrationTimingStats.validPointCollectSeconds +=
		std::chrono::duration<double>(std::chrono::steady_clock::now() - collectStart).count();

	const Eigen::Vector3f& treeShift = _octreeObject.get_treeShift();

	//if (_pointsCone.size() == 0 /*|| _colorsCone.size() == 0*/)
	//{
	//	computer_fusion_cone(oneFrame);
	//}

	bool isImpressionFrame = false;
	//auto ptr = oneFrame.get_property_by_name("isImpressionFrame").get_data<bool>();
	//if (ptr != nullptr)
	//{
		//isImpressionFrame = *ptr;
	//}

	RigidMatrix cam2Img;
	cam2Img.get_rotation()(0, 0) = oneFrame.get_camPar().get_fx();
	cam2Img.get_rotation()(1, 1) = oneFrame.get_camPar().get_fy();
	cam2Img.get_rotation()(2, 2) = 1;
	_colorFusionPar.world2ImgC = cam2Img * rt.inverse();
	_colorFusionPar.world2ImgT = _cam2tex2Img * rt.inverse();

	int validNum = static_cast<int>(isVaild.size());
	const auto parallelStart = std::chrono::steady_clock::now();
	if (useCudaTsdfContributionPrepass)
	{
		if (!integrate_tsdfvolume_speckle_teeth_cuda_accumulated(
			oneFrame, rt, cudaContributions, changeIdTbb, _octreeObject.get_pointDis(), isIntegrate, isImpressionFrame))
		{
			useCudaTsdfContributionPrepass = false;
			++_integrationTimingStats.cudaTsdfIntegrationPrepassFallback;
			if (isVaild.empty())
			{
				for (int pointId = 0; pointId < frameNum; ++pointId)
				{
					const Eigen::Vector3f& pointTemp = oneFrame.get_vCoord(pointId);
					const Eigen::Vector3f& normalTemp = oneFrame.get_vNrv(pointId);
					if (fabs(pointTemp(2)) < 1e-6 || fabs(normalTemp(2)) < 1e-6 || pointTemp.hasNaN() || normalTemp.hasNaN())
						continue;
					float reliablilty = oneFrame.get_vWeight(pointId);
					if (reliablilty < 1e-6)
						continue;
					isVaild.push_back(pointId);
				}
				validNum = static_cast<int>(isVaild.size());
			}
		}
	}
	if (!useCudaTsdfContributionPrepass)
	{
		// 按 3x3x3 棋盘 27 色桶 + 同中心体素严格有序分组, 消除 CPU 并行写邻域体的自旋锁竞争和更新顺序抖动.
		const float pointDis = _octreeObject.get_pointDis();
		const int imageWidth = oneFrame.get_image_width();
		const int imageHeight = oneFrame.get_image_height();
		struct CpuPointVolumeTask
		{
			std::uint64_t key = 0U;
			int validId = 0;
			int pointId = 0;
			Eigen::Vector3i volumeId = Eigen::Vector3i::Zero();
		};
		std::array<std::vector<CpuPointVolumeTask>, 27> colorBuckets;
		for (int validId = 0; validId < validNum; ++validId)
		{
			const int pointId = isVaild[static_cast<size_t>(validId)];
			if (imageWidth <= 0 || imageHeight <= 0 ||
				pointId < 0 || pointId >= imageWidth * imageHeight)
			{
				continue;
			}
			const Eigen::Vector3f loacalPointPosition = rt * oneFrame.get_vCoord(pointId) - treeShift;
			const Eigen::Vector3i volumeId = (loacalPointPosition / pointDis).cast<int>();
			if (volumeId(0) <= 2 || volumeId(0) >= vLimit ||
				volumeId(1) <= 2 || volumeId(1) >= vLimit ||
				volumeId(2) <= 2 || volumeId(2) >= vLimit)
			{
				continue;
			}
			const std::uint64_t key =
				(static_cast<std::uint64_t>(static_cast<unsigned int>(volumeId(0))) << 42U) |
				(static_cast<std::uint64_t>(static_cast<unsigned int>(volumeId(1))) << 21U) |
				static_cast<std::uint64_t>(static_cast<unsigned int>(volumeId(2)));
			const int mx = ((volumeId(0) % 3) + 3) % 3;
			const int my = ((volumeId(1) % 3) + 3) % 3;
			const int mz = ((volumeId(2) % 3) + 3) % 3;
			colorBuckets[static_cast<size_t>((mx * 3 + my) * 3 + mz)].push_back(
				CpuPointVolumeTask{key, validId, pointId, volumeId});
		}

		struct VolumeGroup
		{
			size_t begin = 0U;
			size_t end = 0U;
		};
		tbb::task_arena threadLimit(_codeNumSet);
		threadLimit.execute([&]
		{
			for (int color = 0; color < 27; ++color)
			{
				auto& bucket = colorBuckets[static_cast<size_t>(color)];
				if (bucket.empty())
				{
					continue;
				}
				std::sort(bucket.begin(), bucket.end(),
					[](const CpuPointVolumeTask& lhs, const CpuPointVolumeTask& rhs)
					{
						if (lhs.key != rhs.key)
						{
							return lhs.key < rhs.key;
						}
						return lhs.validId < rhs.validId;
					});
				std::vector<VolumeGroup> groups;
				groups.reserve(bucket.size());
				size_t groupStart = 0U;
				for (size_t idx = 1U; idx < bucket.size(); ++idx)
				{
					if (bucket[idx].key != bucket[groupStart].key)
					{
						groups.push_back(VolumeGroup{groupStart, idx});
						groupStart = idx;
					}
				}
				groups.push_back(VolumeGroup{groupStart, bucket.size()});

				const int groupCount = static_cast<int>(groups.size());
				tbb::parallel_for(0, groupCount,
					[&](int groupIdx)
					{
						const VolumeGroup& g = groups[static_cast<size_t>(groupIdx)];
						for (size_t idx = g.begin; idx < g.end; ++idx)
						{
							const CpuPointVolumeTask& task = bucket[idx];
							this->integrate_tsdfvolume_speckle_teeth_precomputed(
								oneFrame, rt, task.pointId, task.volumeId,
								changeIdTbb, pointDis, isIntegrate, colorImage, isImpressionFrame);
						}
					},
					tbb::auto_partitioner()
				);
			}
		});
	}
	_integrationTimingStats.parallelIntegrateSeconds +=
		std::chrono::duration<double>(std::chrono::steady_clock::now() - parallelStart).count();
	_integrationTimingStats.totalSeconds +=
		std::chrono::duration<double>(std::chrono::steady_clock::now() - totalStart).count();
	++_integrationTimingStats.calls;

	return true;
}

template<class T>
inline void FusionTsdf<T>::integrate_tsdfcolor_speckle(const PointImage& oneFrame, const RigidMatrix& rt_inverse, const int leafId, const float pointDis)
{
	auto& thisLeafNode = _octreeObject.get_leaf().leaf[leafId];
	const Eigen::Vector3i& vP = thisLeafNode.leafCoor.template cast<int>();
	const Eigen::Vector3f& thisPoint = (vP.cast<float>() + Eigen::Vector3f(0.5, 0.5, 0.5)) * pointDis;


	const Eigen::Vector3f& picPointTemp2 = rt_inverse * thisPoint;
	Eigen::Vector2i picPointint = Eigen::Vector2i(int(picPointTemp2(0) / picPointTemp2(2)), int(picPointTemp2(1)) / picPointTemp2(2));


	Eigen::Vector2i imageSize = Eigen::Vector2i(oneFrame.get_image_width(), oneFrame.get_image_height());
	if (picPointint(0) < 0 || picPointint(1) < 0 || picPointint(0) >= imageSize(0) || picPointint(1) >= imageSize(1))
	{
		return;
	}
	int picPointID = picPointint(1) * imageSize(0) + picPointint(0);
	const Eigen::Vector3f& picNormalTemp = oneFrame.get_vNrv(picPointID);
	const Eigen::Vector3f& colorTemp = oneFrame.get_vColor(picPointID);
	T& nodeTemp = thisLeafNode.leafData;

	float colorWeight = abs(picNormalTemp(2));
	if (colorWeight < 1e-6)
	{
		colorWeight = 0.001;
	}
	nodeTemp.color_run(oneFrame.get_vColor(picPointID), colorWeight);
}

template<class T>
inline void FusionTsdf<T>::integrate_tsdfvolume_speckle_teeth(const PointImage& oneFrame, const RigidMatrix& rt, const size_t& pN, tbb::concurrent_vector<MiddleTree::middleTreeNode*>& changeIdTbb, const float pointDis, const int vLimit, const std::vector<int>& isVaildId, const bool isIntegrate, const unsigned char* colorImage, bool isImpressionFrame)
{
	int pointId = isVaildId[pN];
	const Eigen::Vector3f& normalTemp = oneFrame.get_vNrv(pointId);
	const Eigen::Vector3f& pointTemp = oneFrame.get_vCoord(pointId);
	const float reliablilty = oneFrame.get_vWeight(pointId);

	float w = 1.f;
	if (oneFrame.get_vFlag(pointId).Boundary)
	{
		w = 0.1f;
	}

	float coef = pointTemp(2) / 130.f;
	if (coef > 1.0769)
	{
		coef = 0.95f;
	}
	else if (coef < 1)
	{
		coef = 1.f;
	}
	else
	{
		coef = 0.95f + 0.05f * exp(-(coef - 1) * (coef - 1) / 0.001f);
	}


	Eigen::Vector2f imageId(pointId % oneFrame.get_image_width(), pointId / oneFrame.get_image_width());///<这个点在像平面上的投影
	if (imageId(0) < 0 || imageId(1) < 0 || imageId(0) >= oneFrame.get_image_width() || imageId(1) >= oneFrame.get_image_height())
	{
		return;
	}
	const Eigen::Vector3f& treeShift = _octreeObject.get_treeShift();
	const Eigen::Vector3f loacalPointPosition = rt * pointTemp - treeShift;
	const Eigen::Vector3i volumeId = (loacalPointPosition / pointDis).cast<int>();///<获取这个点在树局部坐标系之下叶子的树结构ID
	if (volumeId(0) <= 2 || volumeId(0) >= vLimit || volumeId(1) <= 2 || volumeId(1) >= vLimit || volumeId(2) <= 2 || volumeId(2) >= vLimit)
	{
		return;
	}
	integrate_tsdfvolume_speckle_teeth_precomputed(oneFrame, rt, pointId, volumeId, changeIdTbb, pointDis, isIntegrate, colorImage, isImpressionFrame);
}

template<class T>
inline void FusionTsdf<T>::integrate_tsdfvolume_speckle_teeth_precomputed(const PointImage& oneFrame, const RigidMatrix& rt, int pointId, const Eigen::Vector3i& volumeId, tbb::concurrent_vector<MiddleTree::middleTreeNode*>& changeIdTbb, const float pointDis, const bool isIntegrate, const unsigned char* colorImage, bool isImpressionFrame)
{
	const Eigen::Vector3f& normalTemp = oneFrame.get_vNrv(pointId);
	const Eigen::Vector3f& pointTemp = oneFrame.get_vCoord(pointId);
	const float reliablilty = oneFrame.get_vWeight(pointId);

	float w = 1.f;
	if (oneFrame.get_vFlag(pointId).Boundary)
	{
		w = 0.1f;
	}

	float coef = pointTemp(2) / 130.f;
	if (coef > 1.0769)
	{
		coef = 0.95f;
	}
	else if (coef < 1)
	{
		coef = 1.f;
	}
	else
	{
		coef = 0.95f + 0.05f * exp(-(coef - 1) * (coef - 1) / 0.001f);
	}


	Eigen::Vector2f imageId(pointId % oneFrame.get_image_width(), pointId / oneFrame.get_image_width());///<这个点在像平面上的投影
	if (imageId(0) < 0 || imageId(1) < 0 || imageId(0) >= oneFrame.get_image_width() || imageId(1) >= oneFrame.get_image_height())
	{
		return;
	}
	const Eigen::Vector3f& treeShift = _octreeObject.get_treeShift();
	const Eigen::Vector3f loacalPointPosition = rt * pointTemp - treeShift;
	const Eigen::Vector3f& centerPosition = (volumeId.cast<float>() + Eigen::Vector3f(0.5, 0.5, 0.5)) * pointDis;

	const float& cxC = float(oneFrame.get_camPar().get_cx());
	const float& cyC = float(oneFrame.get_camPar().get_cy());
	int imgHC = oneFrame.get_image_height();// 分辨率同深度图
	int imgWC = oneFrame.get_image_width();// 分辨率同深度图


	int imgHT = _texImgSize(1);// 全分辨率
	int imgWT = _texImgSize(0);// 全分辨率
	const float& cxT = float(_texCamPar.get_cx());
	const float& cyT = float(_texCamPar.get_cy());


	bool isFront = true;
	const Eigen::Vector3f& texCoordNormal = _cam2texRT.transform_normal(normalTemp);// 纹理相机坐标系下的法向

	/*float coef2 = abs(texCoordNormal(2));
	if (coef2 > 0.8)
	{
		coef2 = 1;
	}
	else
	{
		coef2 = 0.95f + 0.05f*exp(-(coef2 - 0.8)*(coef2 - 0.8) / 0.15f);
	}

	coef *= coef2;*/

	/*if (texCoordNormal(2) > 0)
	{
		isFront = false;
	}*/

	///<确定视椎的四个平面
	///<找到这个像素在像平面上的作用范围，并且开始求取这四个面的法向，这四个法向是像平面上在光心坐标系下的空间位置
	/*const Vector3f& leftPadLocal = _pointsCone[pointId][0], upPadLocal = _pointsCone[pointId][1];
	const Vector3f& rightPadLocal = _pointsCone[pointId][2], downPadLocal = _pointsCone[pointId][3];

	const Vector3f& leftPad = rt.transform_normal(leftPadLocal);
	const Vector3f& upPad = rt.transform_normal(upPadLocal);
	const Vector3f& rightPad = rt.transform_normal(rightPadLocal);
	const Vector3f& downPad = rt.transform_normal(downPadLocal);*/

	//const Vector3f&localViewPoint = rt.get_translation().cast<float>() - treeShift;
	const Eigen::Vector3f& globalNormalDirect = rt.transform_normal(normalTemp);
	float TSDF(0);
	//int fusionVolumeSize = _ShiftLT.size();
	//const Vector3f&forSpeed = localViewPoint - centerPosition;
	const Eigen::Vector3f& centerPosToPointPos = centerPosition - loacalPointPosition;
	Eigen::Vector3f normalizedNormal = normalTemp;
	normalizedNormal.normalize();
	const Eigen::Vector3f preparedColor = T::prepare_color_sample(oneFrame.get_vColor(pointId), normalizedNormal(2));
	const float preparedColorWeight = w * abs(normalTemp(2));

	bool iscreateFlag(false);
	int centerLeafId = 0;
	MiddleTree::middleTreeNode* pCenterMidTree = NULL;
	typename Leaf<T>::LeafNode* pCenterNode = _octreeObject.get_node_and_midtree_parallel(volumeId, iscreateFlag, centerLeafId, &pCenterMidTree);
	if (pCenterNode == NULL) return;

	//将middleNode及其邻域添加到_octreeMiddleNodesNeighbors中
	//middleNode->_idInChangeVect 为当前middle node在_octreeMiddleNodesNeighbors的索引
	MiddleNodeNeighbors& middleNodeNeighbor = _octreeObject.get_MiddleNodeNeighbors_of_middleNode(pCenterMidTree);

	typename Leaf<T>::LeafNode* neighbor3NodePtr[3][3][3] = { NULL };
	MiddleTree::middleTreeNode* neighbor3MiddleNodePtr[3][3][3] = { NULL };
	_octreeObject.get_neighbors3_of_currentNode_by_octreeMiddleNodesNeighbors(middleNodeNeighbor, volumeId, neighbor3NodePtr, neighbor3MiddleNodePtr);

	int parentId = -1;
	//for (int vId = 0; vId < fusionVolumeSize; ++vId)
	for (int i = 0; i < 3; ++i)for (int j = 0; j < 3; ++j)for (int k = 0; k < 3; ++k)
	{
		/*const Vector3f&tempDirect = forSpeed - _ShiftLT[vId];///<这行代码和forSpeed这两行代码构成了对上面两行代码的加速
		isValid = tempDirect.dot(leftPad);
		if (isValid > 0) { continue; }
		isValid = tempDirect.dot(upPad);
		if (isValid > 0) { continue; }
		isValid = tempDirect.dot(rightPad);
		if (isValid > 0) { continue; }
		isValid = tempDirect.dot(downPad);
		if (isValid > 0) { continue; }*/

		T* nodeTemp = neighbor3NodePtr[i][j][k] == NULL ? NULL : &(neighbor3NodePtr[i][j][k]->leafData);

		if (nodeTemp != NULL)
		{
			///<这里之前会造成体块在不进则退准则中删除，通过在不进则退准则中引入一定区域内有点被更新就不参与删除准则可以解决这个问题		
			//const Vector3f&pointToVolumeMiddle = centerPosition + _ShiftLT[vId] - loacalPointPosition;
			int vId = i + j * 3 + k * 9;
			const Eigen::Vector3f& pointToVolumeMiddle = centerPosToPointPos + _ShiftLT[vId];
			TSDF = pointToVolumeMiddle.dot(globalNormalDirect);
			if (isIntegrate)
			{
				nodeTemp->run_with_prepared_color_and_update(
					TSDF,
					reliablilty,
					preparedColor,
					preparedColorWeight,
					!isImpressionFrame,
					1);
				if (oneFrame.is_enable_vFlag())
				{
					//nodeTemp->upData_AI_flag(oneFrame.get_vFlag(pointId).get_ai_flag()); ///更新该节点的AI信息
				}
			}
			else
			{
				nodeTemp->run_deintegrate(TSDF, reliablilty);
				if (oneFrame.is_enable_vFlag())
				{
					//nodeTemp->upData_AI_flag_deintegrate(oneFrame.get_vFlag(pointId).get_ai_flag());
				}
			}

			///<颜色也在该阶段设置，因为减少叶子changeId的数量会导致虎斑纹。
			//const Vector3f&tempDirect = forSpeed - _ShiftLT[vId];///<这行代码和forSpeed这两行代码构成了对上面两行代码的加速
			////@@@@@@@@@@@@@@@@@@@颜色融合@@@@@@@@@@@@@@@@@@@@@@ see origin

			if (!isIntegrate)
			{
				nodeTemp->color_run(oneFrame.get_vColor(pointId), preparedColorWeight, 1, normalizedNormal(2));
				nodeTemp->set_isupdata(1);
			}
			if (neighbor3MiddleNodePtr[i][j][k]->set_update())
			{
				changeIdTbb.push_back(neighbor3MiddleNodePtr[i][j][k]);
			}
		}
	}
}

template<class T>
inline bool FusionTsdf<T>::integrate_tsdfvolume_speckle_teeth_cuda_accumulated(const PointImage& oneFrame, const RigidMatrix& rt, const std::vector<aidite::slam::tracking_v3::CudaTsdfIntegrationContribution>& contributions, tbb::concurrent_vector<MiddleTree::middleTreeNode*>& changeIdTbb, const float pointDis, const bool isIntegrate, bool isImpressionFrame)
{
	if (!isIntegrate || contributions.empty() || !T::can_batch_refusion_accumulate())
	{
		return false;
	}

	const auto packVolumeKey = [](const int x, const int y, const int z) -> std::uint64_t
	{
		return (static_cast<std::uint64_t>(static_cast<unsigned int>(x)) << 42U) |
			(static_cast<std::uint64_t>(static_cast<unsigned int>(y)) << 21U) |
			static_cast<std::uint64_t>(static_cast<unsigned int>(z));
	};

	struct KeyedContribution
	{
		std::uint64_t key = 0U;
		int index = -1;
	};
	std::vector<KeyedContribution> keyed;
	keyed.reserve(contributions.size());
	for (int i = 0; i < static_cast<int>(contributions.size()); ++i)
	{
		const auto& contribution = contributions[static_cast<size_t>(i)];
		if (contribution.weight <= 1.0e-6f || contribution.sampleCount <= 0)
		{
			continue;
		}
		keyed.push_back(KeyedContribution{
			packVolumeKey(contribution.volumeId[0], contribution.volumeId[1], contribution.volumeId[2]),
			i
		});
	}
	if (keyed.empty())
	{
		return false;
	}

	std::sort(keyed.begin(), keyed.end(),
		[&](const KeyedContribution& lhs, const KeyedContribution& rhs)
		{
			if (lhs.key != rhs.key)
			{
				return lhs.key < rhs.key;
			}
			// 对同体素内的乱序 CUDA 原子贡献按几何属性确定性排序, 消除单精度累加顺序差异.
			const auto& a = contributions[static_cast<size_t>(lhs.index)];
			const auto& b = contributions[static_cast<size_t>(rhs.index)];
			if (a.baseTsdfWeighted != b.baseTsdfWeighted) return a.baseTsdfWeighted < b.baseTsdfWeighted;
			if (a.weight != b.weight) return a.weight < b.weight;
			if (a.normalWeighted[0] != b.normalWeighted[0]) return a.normalWeighted[0] < b.normalWeighted[0];
			if (a.normalWeighted[1] != b.normalWeighted[1]) return a.normalWeighted[1] < b.normalWeighted[1];
			if (a.normalWeighted[2] != b.normalWeighted[2]) return a.normalWeighted[2] < b.normalWeighted[2];
			if (a.colorWeight != b.colorWeight) return a.colorWeight < b.colorWeight;
			if (a.colorWeighted[0] != b.colorWeighted[0]) return a.colorWeighted[0] < b.colorWeighted[0];
			if (a.colorWeighted[1] != b.colorWeighted[1]) return a.colorWeighted[1] < b.colorWeighted[1];
			return a.colorWeighted[2] < b.colorWeighted[2];
		});

	struct CenterAccumulation
	{
		Eigen::Vector3i volumeId = Eigen::Vector3i::Zero();
		float baseTsdfWeighted = 0.0f;
		Eigen::Vector3f normalWeighted = Eigen::Vector3f::Zero();
		float weight = 0.0f;
		Eigen::Vector3f colorWeighted = Eigen::Vector3f::Zero();
		float colorWeight = 0.0f;
		int sampleCount = 0;
	};

	struct CenterAccumulationDouble
	{
		Eigen::Vector3i volumeId = Eigen::Vector3i::Zero();
		double baseTsdfWeighted = 0.0;
		Eigen::Vector3d normalWeighted = Eigen::Vector3d::Zero();
		double weight = 0.0;
		Eigen::Vector3d colorWeighted = Eigen::Vector3d::Zero();
		double colorWeight = 0.0;
		int sampleCount = 0;
	};

	std::vector<CenterAccumulation> accumulations;
	accumulations.reserve(keyed.size());
	std::uint64_t activeKey = keyed.front().key;
	CenterAccumulationDouble current{};
	bool hasCurrent = false;
	auto flushCurrent = [&]()
	{
		if (hasCurrent && current.weight > 1.0e-6 && current.sampleCount > 0)
		{
			CenterAccumulation out{};
			out.volumeId = current.volumeId;
			out.baseTsdfWeighted = static_cast<float>(current.baseTsdfWeighted);
			out.normalWeighted = current.normalWeighted.cast<float>();
			out.weight = static_cast<float>(current.weight);
			out.colorWeighted = current.colorWeighted.cast<float>();
			out.colorWeight = static_cast<float>(current.colorWeight);
			out.sampleCount = current.sampleCount;
			accumulations.push_back(out);
		}
		current = CenterAccumulationDouble{};
		hasCurrent = false;
	};

	for (const KeyedContribution& keyedContribution : keyed)
	{
		if (keyedContribution.key != activeKey)
		{
			flushCurrent();
			activeKey = keyedContribution.key;
		}
		const auto& contribution = contributions[static_cast<size_t>(keyedContribution.index)];
		if (!hasCurrent)
		{
			current.volumeId = Eigen::Vector3i(contribution.volumeId[0],
				contribution.volumeId[1],
				contribution.volumeId[2]);
			hasCurrent = true;
		}
		current.baseTsdfWeighted += static_cast<double>(contribution.baseTsdfWeighted);
		current.normalWeighted += Eigen::Vector3d(
			static_cast<double>(contribution.normalWeighted[0]),
			static_cast<double>(contribution.normalWeighted[1]),
			static_cast<double>(contribution.normalWeighted[2]));
		current.weight += static_cast<double>(contribution.weight);
		current.colorWeighted += Eigen::Vector3d(
			static_cast<double>(contribution.colorWeighted[0]),
			static_cast<double>(contribution.colorWeighted[1]),
			static_cast<double>(contribution.colorWeighted[2]));
		current.colorWeight += static_cast<double>(contribution.colorWeight);
		current.sampleCount += contribution.sampleCount;
	}
	flushCurrent();
	if (accumulations.empty())
	{
		return false;
	}

	// 按 3x3x3 棋盘 27 色划分写入波次: 同色中心间隔 >=3 体素, 邻域更新严格互不相交, 兼顾多线程加速与写入顺序确定性.
	std::array<std::vector<int>, 27> colorBuckets;
	const int accumulationCount = static_cast<int>(accumulations.size());
	for (int accumulationIndex = 0; accumulationIndex < accumulationCount; ++accumulationIndex)
	{
		const Eigen::Vector3i& vid = accumulations[static_cast<size_t>(accumulationIndex)].volumeId;
		const int mx = ((vid(0) % 3) + 3) % 3;
		const int my = ((vid(1) % 3) + 3) % 3;
		const int mz = ((vid(2) % 3) + 3) % 3;
		colorBuckets[static_cast<size_t>((mx * 3 + my) * 3 + mz)].push_back(accumulationIndex);
	}

	std::atomic<int> aggregatedWrites{0};
	tbb::task_arena threadLimit(_codeNumSet);
	threadLimit.execute([&]
	{
		for (int color = 0; color < 27; ++color)
		{
			const auto& bucket = colorBuckets[static_cast<size_t>(color)];
			if (bucket.empty())
			{
				continue;
			}
			const int bucketSize = static_cast<int>(bucket.size());
			tbb::parallel_for(0, bucketSize,
				[&](int bucketIdx)
				{
					const CenterAccumulation& accumulation = accumulations[static_cast<size_t>(bucket[static_cast<size_t>(bucketIdx)])];
					bool iscreateFlag(false);
					int centerLeafId = 0;
					MiddleTree::middleTreeNode* pCenterMidTree = NULL;
					typename Leaf<T>::LeafNode* pCenterNode = _octreeObject.get_node_and_midtree_parallel(accumulation.volumeId, iscreateFlag, centerLeafId, &pCenterMidTree);
					if (pCenterNode == NULL || pCenterMidTree == NULL)
					{
						return;
					}

					MiddleNodeNeighbors& middleNodeNeighbor = _octreeObject.get_MiddleNodeNeighbors_of_middleNode(pCenterMidTree);
					typename Leaf<T>::LeafNode* neighbor3NodePtr[3][3][3] = { NULL };
					MiddleTree::middleTreeNode* neighbor3MiddleNodePtr[3][3][3] = { NULL };
					_octreeObject.get_neighbors3_of_currentNode_by_octreeMiddleNodesNeighbors(middleNodeNeighbor, accumulation.volumeId, neighbor3NodePtr, neighbor3MiddleNodePtr);

					for (int i = 0; i < 3; ++i)for (int j = 0; j < 3; ++j)for (int k = 0; k < 3; ++k)
					{
						T* nodeTemp = neighbor3NodePtr[i][j][k] == NULL ? NULL : &(neighbor3NodePtr[i][j][k]->leafData);
						MiddleTree::middleTreeNode* middleNode = neighbor3MiddleNodePtr[i][j][k];
						if (nodeTemp == NULL || middleNode == NULL)
						{
							continue;
						}

						const int vId = i + j * 3 + k * 9;
						const float accumulatedTsdfWeighted =
							accumulation.baseTsdfWeighted +
							accumulation.normalWeighted.dot(_ShiftLT[vId]);
						nodeTemp->run_accumulated_prepared_color_and_update(
							accumulatedTsdfWeighted,
							accumulation.weight,
							accumulation.colorWeighted,
							accumulation.colorWeight,
							!isImpressionFrame,
							1,
							accumulation.sampleCount);
						if (middleNode->set_update())
						{
							changeIdTbb.push_back(middleNode);
						}
						++aggregatedWrites;
					}
				},
				tbb::auto_partitioner()
			);
		}
	});

	_integrationTimingStats.cudaTsdfIntegrationPrepassAggregatedWrites += aggregatedWrites.load();
	return true;
}

template<class T>
inline void FusionTsdf<T>::set_point_dis(const float pointDis)
{
	_octreeObject.set_pointDis(pointDis);
	int fusionRangeSize = _ShiftLT.size();
	if (_fusionRange <= 0)
	{
		_fusionRange = 1;
	}
	for (int vId = 0; vId < fusionRangeSize; vId++)
	{
		_ShiftLT[vId] = Eigen::Vector3f(_ShiftLTInt[vId](0) * pointDis, _ShiftLTInt[vId](1) * pointDis, _ShiftLTInt[vId](2) * pointDis);
	}
	_parentShiftAndLeafShift.reset(_fusionRange, pointDis);
}

template<class T>
inline void FusionTsdf<T>::set_node_data(const Eigen::Vector3i& coor, float sdf, int scanTime, float weight)
{
	bool isCreate;
	auto leafdata = _octreeObject.get_node_parallel(coor, isCreate);
	leafdata->_TSDF = sdf;
	leafdata->_scanTime = scanTime;
	leafdata->_weight = weight;
}

template<class T>
inline void FusionTsdf<T>::set_fusionRange(const int fusionRange)
{
	float pointDis = _octreeObject.get_pointDis();
	Eigen::Vector3i ShiftLTInt;
	_fusionRange = get_odd(fusionRange);
	int fusionRangeSize = _fusionRange * _fusionRange * _fusionRange;
	_ShiftLT.resize(fusionRangeSize, Eigen::Vector3f(0, 0, 0));
	_ShiftLTInt.resize(fusionRangeSize, Eigen::Vector3i(0, 0, 0));

	for (int vId = 0; vId < fusionRangeSize; vId++)
	{
		ShiftLTInt(2) = (vId / (_fusionRange * _fusionRange)) - (_fusionRange >> 1);
		int zY = vId % (_fusionRange * _fusionRange);
		ShiftLTInt(1) = zY / _fusionRange - (_fusionRange >> 1);
		ShiftLTInt(0) = zY % _fusionRange - (_fusionRange >> 1);
		_ShiftLT[vId] = Eigen::Vector3f(ShiftLTInt(0) * pointDis, ShiftLTInt(1) * pointDis, ShiftLTInt(2) * pointDis);
		_ShiftLTInt[vId] = ShiftLTInt;
	}
}

template<class T>
inline void FusionTsdf<T>::modify_smooth_and_fusionrange(const float smooth, const int fusionRange)
{
	_fusionRange = fusionRange;
	_Smooththread = smooth;
	Eigen::Vector3i ShiftLTInt;
	int fusionRangeSize = _fusionRange * _fusionRange * _fusionRange;
	_ShiftLT.resize(fusionRangeSize, Eigen::Vector3f(0, 0, 0));
	_ShiftLTInt.resize(fusionRangeSize, Eigen::Vector3i(0, 0, 0));
	float pointDis = _octreeObject.get_pointDis();
	for (int vId = 0; vId < fusionRangeSize; vId++)
	{
		ShiftLTInt(2) = (vId / (_fusionRange * _fusionRange)) - (_fusionRange >> 1);
		int zY = vId % (_fusionRange * _fusionRange);
		ShiftLTInt(1) = zY / _fusionRange - (_fusionRange >> 1);
		ShiftLTInt(0) = zY % _fusionRange - (_fusionRange >> 1);
		_ShiftLT[vId] = Eigen::Vector3f(ShiftLTInt(0) * pointDis, ShiftLTInt(1) * pointDis, ShiftLTInt(2) * pointDis);
		_ShiftLTInt[vId] = ShiftLTInt;
	}

	_parentShiftAndLeafShift.reset(fusionRange, pointDis);
}

template<class T>
inline void FusionTsdf<T>::reset_smooth_and_fusionrange()
{
	_Smooththread = 0.5;
	_fusionRange = 5;
	Eigen::Vector3i ShiftLTInt;
	int fusionRangeSize = _fusionRange * _fusionRange * _fusionRange;
	_ShiftLT.resize(fusionRangeSize, Eigen::Vector3f(0, 0, 0));
	_ShiftLTInt.resize(fusionRangeSize, Eigen::Vector3i(0, 0, 0));
	float pointDis = _octreeObject.get_pointDis();
	for (int vId = 0; vId < fusionRangeSize; vId++)
	{
		ShiftLTInt(2) = (vId / (_fusionRange * _fusionRange)) - (_fusionRange >> 1);
		int zY = vId % (_fusionRange * _fusionRange);
		ShiftLTInt(1) = zY / _fusionRange - (_fusionRange >> 1);
		ShiftLTInt(0) = zY % _fusionRange - (_fusionRange >> 1);
		_ShiftLT[vId] = Eigen::Vector3f(ShiftLTInt(0) * pointDis, ShiftLTInt(1) * pointDis, ShiftLTInt(2) * pointDis);
		_ShiftLTInt[vId] = ShiftLTInt;
	}
	_parentShiftAndLeafShift.reset(_fusionRange, pointDis);
}

template<class T>
inline void FusionTsdf<T>::set_tex_params(const int texSampleRata, const RigidMatrix& cam2texRT, const CameraInParam& texCamPar, const Eigen::Vector2i& texImgSize, const Eigen::Vector3f& moulageColor)
{
	_texCamPar = texCamPar;
	_texSampleRata = texSampleRata;
	_texImgSize = texImgSize;

	RigidMatrix tex2Img;
	tex2Img.get_rotation()(0, 0) = _texCamPar.get_fx();
	tex2Img.get_rotation()(1, 1) = _texCamPar.get_fy();
	tex2Img.get_rotation()(2, 2) = 1;

	_cam2tex2Img = tex2Img * cam2texRT;
	_cam2texRT = cam2texRT;

	_moulageColor = moulageColor;

	_colorFuParAllFrame.imgWTs = int(texImgSize(0) / texSampleRata);
	_colorFuParAllFrame.imgHTs = int(texImgSize(1) / texSampleRata);
	_colorFuParAllFrame.texSampleRata = texSampleRata;
	_colorFuParAllFrame.cxT = float(texCamPar.get_cx());
	_colorFuParAllFrame.cyT = float(texCamPar.get_cy());

	_colorFuParAllFrame.cam2tex2Img = _cam2tex2Img;
	_colorFuParAllFrame.cam2texRT = _cam2texRT;

}

template<class T>
inline void FusionTsdf<T>::set_colorFusionParam(const CameraInParam& texCamParam, const int texSampleRate, const RigidMatrix& cam2texRT, const Eigen::Vector2i& texImgSize)
{
	_colorFuParAllFrame.imgWTs = int(texImgSize(0) / texSampleRate);
	_colorFuParAllFrame.imgHTs = int(texImgSize(1) / texSampleRate);
	_colorFuParAllFrame.texSampleRata = texSampleRate;
	_colorFuParAllFrame.cxT = float(texCamParam.get_cx());
	_colorFuParAllFrame.cyT = float(texCamParam.get_cy());
	RigidMatrix tex2Img;
	tex2Img.get_rotation()(0, 0) = texCamParam.get_fx();
	tex2Img.get_rotation()(1, 1) = texCamParam.get_fy();
	tex2Img.get_rotation()(2, 2) = 1;

	_colorFuParAllFrame.cam2tex2Img = tex2Img * cam2texRT;
	_colorFuParAllFrame.cam2texRT = cam2texRT;
}

template<class T>
inline void FusionTsdf<T>::reset_leaf_tbb()
{
	_octreeObject.reset_ini_leaf_tbb();
}

template<class T>
inline RetVal FusionTsdf<T>::clear()
{
	_octreeObject.clear();
	return RetVal_OK;
}

/**
 * 批量融合实现 - 高效版本
 * 优化策略：
 * 1. 预收集所有帧的有效点到一个扁平数组
 * 2. 使用单次 parallel_for 处理所有点
 * 3. 减少 tbb::task_arena 创建/销毁开销
 */
template<class T>
inline int FusionTsdf<T>::fusion_all_frames_parallel_teeth(
	const std::vector<PointImage*>& pointImageSet,
	const std::vector<RigidMatrix>& rtSet,
	tbb::concurrent_vector<MiddleTree::middleTreeNode*>& changeIdTbb,
	const std::vector<unsigned char*>* colorImageSet)
{
	if (pointImageSet.size() != rtSet.size() || pointImageSet.empty())
	{
		return 0;
	}

	// 第一帧用于初始化树的偏移
	if (!_octreeObject.get_vaild_leafNum())
	{
		for (size_t i = 0; i < pointImageSet.size(); ++i)
		{
			if (pointImageSet[i] && pointImageSet[i]->get_vn() > 0)
			{
				const Eigen::Vector3f& treeShift = _octreeObject.get_treeShift();
				if (fabs(treeShift(0)) < 1e-6 && fabs(treeShift(1)) < 1e-6 && fabs(treeShift(2)) < 1e-6)
				{
					if (!get_shift(*pointImageSet[i], rtSet[i]))
					{
						continue;
					}
				}
				break;
			}
		}
	}

	// 数据结构：存储所有帧的有效点信息
	struct PointData {
		size_t frameIdx;
		int pointIdx;
	};
	std::vector<PointData> allValidPoints;
	
	// 预估总点数以减少重分配
	size_t estimatedTotal = 0;
	for (const auto* frame : pointImageSet)
	{
		if (frame) estimatedTotal += frame->get_vn();
	}
	allValidPoints.reserve(estimatedTotal);

	// 收集所有帧的有效点
	int validFrameCount = 0;
	for (size_t frameIdx = 0; frameIdx < pointImageSet.size(); ++frameIdx)
	{
		const PointImage* frame = pointImageSet[frameIdx];
		// [FIX] Only require vNormal; vWeight is optional (default to 1.0 if not present)
		if (!frame || !frame->is_enable_vNormal())
		{
			continue;
		}

		int frameVn = frame->get_vn();
		bool hasValidPoints = false;
		bool hasWeight = frame->is_enable_vWeight();
		for (int pointId = 0; pointId < frameVn; ++pointId)
		{
			// [诊断型加固] 极尽防御：索引越界检查
			if (pointId >= (int)frame->get_vCoords().size()) {
				static bool once = true; if (once) { LogError("FusionTsdf::collect: Frame {} Point {} out of bounds (size:{})!", (int)frameIdx, pointId, frame->get_vCoords().size()); once = false; }
				continue;
			}
			const Eigen::Vector3f& pointTemp = frame->get_vCoord(pointId);

			if (frame->is_enable_vNormal() && pointId >= (int)frame->get_vNrvs().size()) {
				continue;
			}
			const Eigen::Vector3f& normalTemp = frame->get_vNrv(pointId);

			if (fabs(pointTemp(2)) < 1e-6 || fabs(normalTemp(2)) < 1e-6 || 
				pointTemp.hasNaN() || normalTemp.hasNaN())
				continue;
			
			// [FIX] Use default weight of 1.0 if vWeight is not enabled
			// [加固] 增加类型检测：只有 PointImage 有权重，RangeImage 是强转过来的，不能越界访问
			float reliability = 1.0f;
			if (frame->get_type() == ObjectType_POINTIMAGE && hasWeight) {
				if (pointId < (int)frame->get_vWeights().size()) {
					reliability = frame->get_vWeight(pointId);
				} else {
					continue; // 越界跳过
				}
			}
			if (reliability < 1e-6)
				continue;
			
			allValidPoints.push_back({frameIdx, pointId});
			hasValidPoints = true;
		}
		if (hasValidPoints)
		{
			validFrameCount++;
		}
	}

	if (allValidPoints.empty())
	{
		return 0;
	}

	// 批量并行融合
	int vLimit = (1 << _octreeObject.get_tree_depth()) - 3;
	float pointDis = _octreeObject.get_pointDis();
	const Eigen::Vector3f& treeShift = _octreeObject.get_treeShift();

	tbb::task_arena threadLimit(_codeNumSet);
	threadLimit.execute([&]
	{
		tbb::parallel_for(
			tbb::blocked_range<size_t>(0, allValidPoints.size()),
			[&](const tbb::blocked_range<size_t>& range)
			{
				for (size_t idx = range.begin(); idx < range.end(); ++idx)
				{
					const PointData& pd = allValidPoints[idx];
					const PointImage* frame = pointImageSet[pd.frameIdx];
					const RigidMatrix& rt = rtSet[pd.frameIdx];
					const unsigned char* colorImage = (colorImageSet && pd.frameIdx < colorImageSet->size()) 
						? (*colorImageSet)[pd.frameIdx] : nullptr;

					// 复用 integrate_tsdfvolume_speckle_teeth 的核心逻辑
					int pointId = pd.pointIdx;
					
					// [诊断型加固] 极尽防御：并行环境下的越界检测
					if (pointId >= (int)frame->get_vCoords().size() || (frame->is_enable_vNormal() && pointId >= (int)frame->get_vNrvs().size())) {
						continue;
					}

					const Eigen::Vector3f& normalTemp = frame->get_vNrv(pointId);
					const Eigen::Vector3f& pointTemp = frame->get_vCoord(pointId);
					
					// Use default weight of 1.0 if vWeight is not enabled
					// [加固] 增加类型检测：只有 PointImage 有权重
					float reliability = 1.0f;
					if (frame->get_type() == ObjectType_POINTIMAGE && frame->is_enable_vWeight()) {
						if (pointId < (int)frame->get_vWeights().size()) {
							reliability = frame->get_vWeight(pointId);
						} else {
							continue;
						}
					}

					float w = 1.f;
					// Check if vFlag is enabled before accessing it
					if (frame->is_enable_vFlag() && frame->get_vFlag(pointId).Boundary)
					{
						w = 0.1f;
					}

					const Eigen::Vector3f localPointPosition = rt * pointTemp - treeShift;
					const Eigen::Vector3i volumeId = (localPointPosition / pointDis).cast<int>();
					if (volumeId(0) <= 2 || volumeId(0) >= vLimit || 
						volumeId(1) <= 2 || volumeId(1) >= vLimit || 
						volumeId(2) <= 2 || volumeId(2) >= vLimit)
					{
						continue;
					}

					Eigen::Vector3f normalizedNormal = normalTemp;
					normalizedNormal.normalize();
					const Eigen::Vector3f preparedColor = T::prepare_color_sample(frame->get_vColor(pointId), normalizedNormal(2));
					const float preparedColorWeight = w * fabs(normalTemp(2));
					const Eigen::Vector3f& globalNormalDirect = rt.transform_normal(normalTemp);
					const Eigen::Vector3f centerPosition = (volumeId.cast<float>() + Eigen::Vector3f(0.5f, 0.5f, 0.5f)) * pointDis;
					const Eigen::Vector3f& centerPosToPointPos = centerPosition - localPointPosition;

					// Zhou fix:Enable node creation since we are rebuilding the map from scratch
					// //即使 Octree 结构有效，传递 false 也会阻止新节点的创建。对于 "从零开始重建" 的全局优化逻辑，这必须为 true
					bool isCreateFlag(true);
					int centerLeafId = 0;
					MiddleTree::middleTreeNode* pCenterMidTree = nullptr;
					typename Leaf<T>::LeafNode* pCenterNode = _octreeObject.get_node_and_midtree_parallel(volumeId, isCreateFlag, centerLeafId, &pCenterMidTree);
					if (pCenterNode == nullptr) continue;

					MiddleNodeNeighbors& middleNodeNeighbor = _octreeObject.get_MiddleNodeNeighbors_of_middleNode(pCenterMidTree);

					typename Leaf<T>::LeafNode* neighbor3NodePtr[3][3][3] = { nullptr };
					MiddleTree::middleTreeNode* neighbor3MiddleNodePtr[3][3][3] = { nullptr };
					_octreeObject.get_neighbors3_of_currentNode_by_octreeMiddleNodesNeighbors(middleNodeNeighbor, volumeId, neighbor3NodePtr, neighbor3MiddleNodePtr);

					for (int i = 0; i < 3; ++i)
					for (int j = 0; j < 3; ++j)
					for (int k = 0; k < 3; ++k)
					{
						T* nodeTemp = neighbor3NodePtr[i][j][k] == nullptr ? nullptr : &(neighbor3NodePtr[i][j][k]->leafData);
						if (nodeTemp != nullptr)
						{
							int vId = i + j * 3 + k * 9;
							const Eigen::Vector3f& pointToVolumeMiddle = centerPosToPointPos + _ShiftLT[vId];
							float TSDF = pointToVolumeMiddle.dot(globalNormalDirect);
							
							nodeTemp->run_with_prepared_color_and_update(
								TSDF,
								reliability,
								preparedColor,
								preparedColorWeight,
								true,
								1);
							if (neighbor3MiddleNodePtr[i][j][k]->set_update())
							{
								changeIdTbb.push_back(neighbor3MiddleNodePtr[i][j][k]);
							}
						}
					}
				}
			},
			tbb::auto_partitioner()
		);
	});

	return validFrameCount;
}
