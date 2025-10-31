#pragma once
#include "RetVal.h"
#include "Octree.h"
#include "MiddleTree.h"
#include "ColorFusionPar.h"
#include "ColorFusionParAll.h"
#include "BottomTreeCoordShiftAndLeafShift.h"

#include <tbb/concurrent_vector.h>
#include <tbb/task_arena.h>
#include <tbb/parallel_for.h>
#include <tbb/partitioner.h>

#include <string>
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

	void integrate_tsdfcolor_speckle(const PointImage& oneFrame, const RigidMatrix& rt_inverse, const int leafId
		, const float pointDis);

	void integrate_tsdfvolume_speckle_teeth(const PointImage& oneFrame, const RigidMatrix& rt, const size_t& pN, tbb::concurrent_vector<AdOctree::MiddleTree::middleTreeNode*>& changeIdTbb,
		const float pointDis, const int vLimit, const std::vector<int>& isVaildId, const bool isIntegrate, const unsigned char* colorImage = nullptr, bool isImpressionFrame = false);

	inline const int get_vaild_leaf_num() { return _octreeObject.get_vaild_leafNum(); }

	inline int get_odd(int n) { return n % 2 == 0 ? n + 1 : n; }

	inline const Eigen::Vector3f& get_model_shift() { return _octreeObject.get_treeShift(); }

	void set_point_dis(const float pointDis);

	void set_shift(const Eigen::Vector3f& treeOriCoor) { _octreeObject.set_treeShift(treeOriCoor); }

	void set_node_data(const Eigen::Vector3i& coor, float sdf, int scanTime, float weight);

	bool save_whole_tree(std::ofstream& output);

	bool read_whole_tree(std::ifstream& input);

	int get_treeDepth();

	void set_treeDepth(const int treeDepth);

	float get_pointDis();

	const Octree<T>& get_fusion_tree() const { return _octreeObject; }

	inline Octree<T>& get_fusion_tree() { return _octreeObject; }

	void set_fusionRange(const int fusionRange);

	inline int get_fusionRange() const { return _fusionRange; }

	inline void set_smooth_threshold(float smoothTh) { _Smooththread = smoothTh; }

	inline float get_smooth_threshold() const { return _Smooththread; }

	inline const std::vector<Eigen::Vector3f>& get_shiftLT() const { return _ShiftLT; }

	inline const std::vector<Eigen::Vector3i>& get_shiftLTInt() const { return _ShiftLTInt; }

	void reset_code_Num(const int codeNum)
	{
		_codeNumSet = codeNum;
		if (_codeNumSet <= 0)
		{
			_codeNumSet = 1;
		}
	}


	void modify_smooth_and_fusionrange(const float smooth, const int fusionRange)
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


	void reset_smooth_and_fusionrange()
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

	int get_code_Num() { return _codeNumSet; }

	void set_tex_params(const int texSampleRata, const RigidMatrix& cam2texRT,
		const CameraInParam& texCamPar, const Eigen::Vector2i& texImgSize, const Eigen::Vector3f& moulageColor)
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

	void set_colorFusionParam(const CameraInParam& texCamParam, const int texSampleRate, const RigidMatrix& cam2texRT, const Eigen::Vector2i& texImgSize);

	std::vector<std::vector<Eigen::Vector3f>>& get_pointscone() { return _pointsCone; }

	const BottomTreeCoordShiftAndLeafShift& get_parent_shift() { return _parentShiftAndLeafShift; }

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
	_octreeObject.outPut_all_leaf(str, isCompact);
}

template<class T>
inline bool FusionTsdf<T>::fusion_one_frame_speckle_parallel_teeth(const PointImage& oneFrame, const RigidMatrix& rt, tbb::concurrent_vector<MiddleTree::middleTreeNode*>& changeIdTbb, bool isIntegrate, const unsigned char* colorImage)
{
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
	std::vector<int>isVaild; isVaild.reserve(frameNum);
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

	int validNum = isVaild.size();
	tbb::task_arena threadLimit(_codeNumSet);

	threadLimit.execute([&]
	{
		tbb::parallel_for(0, validNum,
			[&](size_t validId)
			{
				this->integrate_tsdfvolume_speckle_teeth(oneFrame, rt, validId, changeIdTbb, _octreeObject.get_pointDis(),
					vLimit, isVaild, isIntegrate, colorImage, isImpressionFrame);
			},
			tbb::auto_partitioner()
		);
	});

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


