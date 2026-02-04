#include "RangeImage.h"
//#include "RigidMatrixOperator.h"
#include "Traits.h"
#include "geometryTool.h"
#include <algorithm>
#include <cmath>
#include <cstring>
#include <sstream>
#include <limits>

#if defined(_DEBUG_RANGEIMAGE)
#include <opencv2/core.hpp>
#endif

/////////////////////////////////////////构造函数和析构函数
RangeImage::RangeImage()
	: _width(0), _height(0), _offsetX(0.0f), _offsetY(0.0f)
	, _hasWeightFromBuild(false), _pointSampleX(1), _pointSampleY(1)
{
	_type = ObjectType_RANGEIMAGE;
	_mat.set_identity();
	_s2hMat.set_identity();
	_cameraInParam.set_param(0.0, 0.0, 0.0, 0.0);
	_aiWeightMap = { 1.0f, 1.5f, 0.3f, 0.1f }; // 默认AI权重映射
}

RangeImage::RangeImage(RangeImage&& from)
	: Cloud(std::move(from))
	, _width(from._width)
	, _height(from._height)
	, _offsetX(from._offsetX)
	, _offsetY(from._offsetY)
	, _cameraInParam(std::move(from._cameraInParam))
	, _mat(std::move(from._mat))
	, _vUVs(std::move(from._vUVs))
	, _refPts(std::move(from._refPts))
	, _aiInfo(std::move(from._aiInfo))
	, _aiWeightMap(std::move(from._aiWeightMap))
	, _pointRegWeight(std::move(from._pointRegWeight))
	, _s2hMat(std::move(from._s2hMat))
	, _hasWeightFromBuild(from._hasWeightFromBuild)
	, _weightFromBuild(std::move(from._weightFromBuild))
	, _pointSampleX(from._pointSampleX)
	, _pointSampleY(from._pointSampleY)
{
	_type = ObjectType_RANGEIMAGE;
}

RangeImage& RangeImage::operator=(RangeImage&& from)
{
	if (this != &from)
	{
		Cloud::operator=(std::move(from));
		_width = from._width;
		_height = from._height;
		_offsetX = from._offsetX;
		_offsetY = from._offsetY;
		_cameraInParam = std::move(from._cameraInParam);
		_mat = std::move(from._mat);
		_vUVs = std::move(from._vUVs);
		_refPts = std::move(from._refPts);
		_aiInfo = std::move(from._aiInfo);
		_aiWeightMap = std::move(from._aiWeightMap);
		_pointRegWeight = std::move(from._pointRegWeight);
		_s2hMat = std::move(from._s2hMat);
		_hasWeightFromBuild = from._hasWeightFromBuild;
		_weightFromBuild = std::move(from._weightFromBuild);
		_pointSampleX = from._pointSampleX;
		_pointSampleY = from._pointSampleY;
		_type = ObjectType_RANGEIMAGE;
	}
	return *this;
}

//////////////////////////////////////////////////////序列化相关函数（已排除）
// 以下函数用于序列化/反序列化 RangeImage 数据
// void RangeImage::UVCoord::read_archive(ReadAble& is)
// {
//     // 从序列化流读取 UVCoord 数据
//     // 读取顺序：u, v
//     (void)is; // 避免未使用参数警告
// }
//
// void RangeImage::UVCoord::write_archive(WriteAble& os) const
// {
//     // 向序列化流写入 UVCoord 数据
//     // 写入顺序：u, v
//     (void)os; // 避免未使用参数警告
// }
//
// void RangeImage::read_archive(ReadAble& is)
// {
//     // 从序列化流读取 RangeImage 数据
//     // 读取顺序：
//     //   1. BaseData 成员（通过 read_basedata）
//     //   2. Cloud 成员（顶点坐标、法向量、颜色、标志位等）
//     //   3. RangeImage 特有成员：
//     //      - _width, _height
//     //      - _offsetX, _offsetY
//     //      - _cameraInParam
//     //      - _mat, _s2hMat
//     //      - _vUVs
//     //      - _refPts
//     //      - _aiInfo, _aiWeightMap
//     //      - _pointRegWeight
//     //      - _hasWeightFromBuild, _weightFromBuild
//     //      - _pointSampleX, _pointSampleY
//     (void)is; // 避免未使用参数警告
// }
//
// void RangeImage::write_archive(WriteAble& os) const
// {
//     // 向序列化流写入 RangeImage 数据
//     // 写入顺序：
//     //   1. BaseData 成员（通过 write_basedata）
//     //   2. Cloud 成员（顶点坐标、法向量、颜色、标志位等）
//     //   3. RangeImage 特有成员：
//     //      - _width, _height
//     //      - _offsetX, _offsetY
//     //      - _cameraInParam
//     //      - _mat, _s2hMat
//     //      - _vUVs
//     //      - _refPts
//     //      - _aiInfo, _aiWeightMap
//     //      - _pointRegWeight
//     //      - _hasWeightFromBuild, _weightFromBuild
//     //      - _pointSampleX, _pointSampleY
//     (void)os; // 避免未使用参数警告
// }
//
// // 数据存储相关函数（已排除）
// int RangeImage::swap_out_data()
// {
//     // 将数据保存到硬盘（swap机制）
//     // 需要保存所有 RangeImage 特有的数据成员
//     return 0;
// }
//
// int RangeImage::swap_in_data()
// {
//     // 从硬盘读取数据到内存（swap机制）
//     // 需要恢复所有 RangeImage 特有的数据成员
//     return 0;
// }

//////////////////////////////////////////////按照图的方式初始化
bool RangeImage::init_point_image(int height, int width, const std::vector<Eigen::Vector3f>& pointImage,
	const std::vector<Eigen::Vector3f>& normalImage, const std::vector<Eigen::Vector3f>& colorImage, bool delBadPoint)
{
	if (height <= 0 || width <= 0)
	{
		return false;
	}

	_height = height;
	_width = width;
	const size_t totalSize = static_cast<size_t>(height * width);

	if (pointImage.size() != totalSize)
	{
		return false;
	}

	// 清空现有数据
	clear();

	// 初始化点坐标和UV
	_vCoords.reserve(totalSize);
	_vUVs.reserve(totalSize);

	for (int u = 0; u < height; ++u)
	{
		for (int v = 0; v < width; ++v)
		{
			size_t idx = static_cast<size_t>(u * width + v);
			const Eigen::Vector3f& pt = pointImage[idx];

			// 检查点是否有效（不是 (0,0,0)）
			bool isValid = (std::abs(pt[0]) > 1e-5 || std::abs(pt[1]) > 1e-5 || std::abs(pt[2]) > 1e-5);

			if (isValid)
			{
				_vCoords.push_back(pt);
				_vUVs.push_back(UVCoord(u, v));
			}
			else if (!delBadPoint)
			{
				// 即使点无效，也保留（用于保持图像结构）
				_vCoords.push_back(pt);
				_vUVs.push_back(UVCoord(u, v));
			}
		}
	}

	// 初始化法向量
	if (!normalImage.empty() && normalImage.size() == totalSize)
	{
		enable_vNormal();
		_vNrvs.reserve(_vCoords.size());
		for (int u = 0; u < height; ++u)
		{
			for (int v = 0; v < width; ++v)
			{
				size_t idx = static_cast<size_t>(u * width + v);
				const Eigen::Vector3f& pt = pointImage[idx];
				bool isValid = (std::abs(pt[0]) > 1e-5 || std::abs(pt[1]) > 1e-5 || std::abs(pt[2]) > 1e-5);

				if (isValid || !delBadPoint)
				{
					_vNrvs.push_back(normalImage[idx]);
				}
			}
		}
	}

	// 初始化颜色
	if (!colorImage.empty() && colorImage.size() == totalSize)
	{
		enable_vColor();
		_vColors.reserve(_vCoords.size());
		for (int u = 0; u < height; ++u)
		{
			for (int v = 0; v < width; ++v)
			{
				size_t idx = static_cast<size_t>(u * width + v);
				const Eigen::Vector3f& pt = pointImage[idx];
				bool isValid = (std::abs(pt[0]) > 1e-5 || std::abs(pt[1]) > 1e-5 || std::abs(pt[2]) > 1e-5);

				if (isValid || !delBadPoint)
				{
					_vColors.push_back(colorImage[idx]);
				}
			}
		}
	}

	return true;
}

void RangeImage::init_point_image(int height, int width, const std::vector<Eigen::Vector3f>& pointImage)
{
	init_point_image(height, width, pointImage, std::vector<Eigen::Vector3f>(), std::vector<Eigen::Vector3f>(), false);
}

void RangeImage::get_point_image(std::vector<Eigen::Vector3f>& pointImage) const
{
	pointImage.clear();
	pointImage.resize(static_cast<size_t>(_height * _width), Eigen::Vector3f::Zero());

	for (size_t i = 0; i < _vUVs.size() && i < get_vn(); ++i)
	{
		const auto& uv = _vUVs[i];
		if (uv.u >= 0 && uv.u < _height && uv.v >= 0 && uv.v < _width)
		{
			size_t idx = static_cast<size_t>(uv.u * _width + uv.v);
			pointImage[idx] = get_vCoord(i);
		}
	}
}

void RangeImage::get_global_point_image(std::vector<Eigen::Vector3f>& pointImage) const
{
	get_point_image(pointImage);
	for (auto& pt : pointImage)
	{
		pt = _mat * pt;
	}
}

void RangeImage::get_normal_image(std::vector<Eigen::Vector3f>& normalImage) const
{
	normalImage.clear();
	normalImage.resize(static_cast<size_t>(_height * _width), Eigen::Vector3f::Zero());

	if (!is_enable_vNormal())
	{
		return;
	}

	for (size_t i = 0; i < _vUVs.size() && i < get_vn() && i < _vNrvs.size(); ++i)
	{
		const auto& uv = _vUVs[i];
		if (uv.u >= 0 && uv.u < _height && uv.v >= 0 && uv.v < _width)
		{
			size_t idx = static_cast<size_t>(uv.u * _width + uv.v);
			normalImage[idx] = _vNrvs[i];
		}
	}
}

void RangeImage::get_global_normal_image(std::vector<Eigen::Vector3f>& normalImage) const
{
	get_normal_image(normalImage);
	for (auto& nrv : normalImage)
	{
		nrv = _mat.transform_normal(nrv);
	}
}

void RangeImage::get_color_image(std::vector<Eigen::Vector3f>& colorImage) const
{
	colorImage.clear();
	colorImage.resize(static_cast<size_t>(_height * _width), Eigen::Vector3f::Zero());

	if (!is_enable_vColor())
	{
		return;
	}

	for (size_t i = 0; i < _vUVs.size() && i < get_vn() && i < _vColors.size(); ++i)
	{
		const auto& uv = _vUVs[i];
		if (uv.u >= 0 && uv.u < _height && uv.v >= 0 && uv.v < _width)
		{
			size_t idx = static_cast<size_t>(uv.u * _width + uv.v);
			colorImage[idx] = _vColors[i];
		}
	}
}

///////////////////////////////////////////////////////////////////内存管理
void RangeImage::clear()
{
	Cloud::clear();
	_vUVs.clear();
	_refPts.clear();
	_aiInfo.clear();
	_pointRegWeight.clear();
	enable_vWeight(false); // 禁用权重
	_mat.set_identity();
	_s2hMat.set_identity();
	_cameraInParam.set_param(0.0, 0.0, 0.0, 0.0);
	_offsetX = 0.0f;
	_offsetY = 0.0f;
	_height = 0;
	_width = 0;
	_pointSampleX = 1;
	_pointSampleY = 1;
	_aiWeightMap = { 1.0f, 1.5f, 0.3f, 0.1f }; // 重置默认权重
}

void RangeImage::squeeze(bool disable_flag)
{
	if (disable_flag)
	{
		enable_vWeight(false); // 禁用权重
	}

	Cloud::squeeze(disable_flag);

	size_t newVn = get_vn();
	if (_vUVs.size() > newVn)
	{
		_vUVs.resize(newVn);
	}
	if (_aiInfo.size() > newVn)
	{
		_aiInfo.resize(newVn);
	}
	if (_pointRegWeight.size() > newVn)
	{
		_pointRegWeight.resize(newVn);
	}
	if (_hasWeightFromBuild && _weightFromBuild.size() > newVn)
	{
		_weightFromBuild.resize(newVn);
	}
}

/////////////////////////////////////////////////////////////////operator
void RangeImage::create_vertices_index_map(Eigen::MatrixXi& map) const
{
	Ad_Ensure(_height > 0 && _width > 0);
	map = Eigen::MatrixXi::Constant(_height, _width, -1);

	if (_vUVs.size() != get_vn())
	{
		return;
	}

	for (size_t idx = 0; idx < get_vn(); ++idx)
	{
		if (is_enable_vFlag() && get_vFlags()[idx].Deleted)
		{
			continue;
		}

		const auto& uv = _vUVs[idx];
		if (uv.u >= 0 && uv.u < _height && uv.v >= 0 && uv.v < _width)
		{
			map(uv.u, uv.v) = static_cast<int>(idx);
		}
	}
}

void RangeImage::convert_to_quad(const Eigen::MatrixXi& map, std::vector<Eigen::Vector4i>& facePtIdx) const
{
	facePtIdx.clear();
	if (_height <= 1 || _width <= 1)
	{
		return;
	}

	Ad_Ensure(map.rows() == _height && map.cols() == _width);

	for (int u = 0; u < _height - 1; ++u)
	{
		for (int v = 0; v < _width - 1; ++v)
		{
			const int id0 = map(u, v);
			const int id1 = map(u, v + 1);
			const int id2 = map(u + 1, v + 1);
			const int id3 = map(u + 1, v);

			if (id0 < 0 || id1 < 0 || id2 < 0 || id3 < 0)
			{
				continue;
			}

			// 检查点是否有效
			if (is_enable_vFlag())
			{
				const auto& flags = get_vFlags();
				if (id0 >= static_cast<int>(flags.size()) || flags[id0].Deleted ||
					id1 >= static_cast<int>(flags.size()) || flags[id1].Deleted ||
					id2 >= static_cast<int>(flags.size()) || flags[id2].Deleted ||
					id3 >= static_cast<int>(flags.size()) || flags[id3].Deleted)
				{
					continue;
				}
			}

			// 检查点坐标是否有效（不是 (0,0,0)）
			const Eigen::Vector3f& pt0 = get_vCoord(static_cast<size_t>(id0));
			const Eigen::Vector3f& pt1 = get_vCoord(static_cast<size_t>(id1));
			const Eigen::Vector3f& pt2 = get_vCoord(static_cast<size_t>(id2));
			const Eigen::Vector3f& pt3 = get_vCoord(static_cast<size_t>(id3));

			bool valid0 = (std::abs(pt0[0]) > 1e-5 || std::abs(pt0[1]) > 1e-5 || std::abs(pt0[2]) > 1e-5);
			bool valid1 = (std::abs(pt1[0]) > 1e-5 || std::abs(pt1[1]) > 1e-5 || std::abs(pt1[2]) > 1e-5);
			bool valid2 = (std::abs(pt2[0]) > 1e-5 || std::abs(pt2[1]) > 1e-5 || std::abs(pt2[2]) > 1e-5);
			bool valid3 = (std::abs(pt3[0]) > 1e-5 || std::abs(pt3[1]) > 1e-5 || std::abs(pt3[2]) > 1e-5);

			if (valid0 && valid1 && valid2 && valid3)
			{
				facePtIdx.emplace_back(id0, id1, id2, id3);
			}
		}
	}
}

void RangeImage::get_global_boundBox(Eigen::Vector3f& boxMin, Eigen::Vector3f& boxMax) const
{
	boxMin.setZero();
	boxMax.setZero();

	bool first = true;
	for (size_t i = 0; i < get_vn(); ++i)
	{
		if (is_enable_vFlag() && get_vFlags()[i].Deleted)
		{
			continue;
		}

		const Eigen::Vector3f& pt = get_vCoord(i);
		// 检查点是否有效
		if (std::abs(pt[0]) < 1e-5 && std::abs(pt[1]) < 1e-5 && std::abs(pt[2]) < 1e-5)
		{
			continue;
		}

		Eigen::Vector3f gPt = _mat * pt;

		if (first)
		{
			boxMin = boxMax = gPt;
			first = false;
		}
		else
		{
			for (int k = 0; k < 3; ++k)
			{
				if (gPt[k] > boxMax[k]) boxMax[k] = gPt[k];
				if (gPt[k] < boxMin[k]) boxMin[k] = gPt[k];
			}
		}
	}
}

///模型经过一个刚体变换
void RangeImage::rigid_transformation(const RigidMatrix& mat)
{
	// 变换顶点坐标
	Cloud::rigid_transformation(mat);

	// 变换顶点法向
	if (is_enable_vNormal())
	{
		for (auto& vnrv : _vNrvs)
		{
			vnrv = mat.transform_normal(vnrv);
		}
	}

	// 变换标志点
	for (auto& refPt : _refPts)
	{
		refPt.coord = mat * refPt.coord;
		refPt.nrv = mat.transform_normal(refPt.nrv);
	}

	// 更新刚体变换矩阵
	_mat = mat * _mat;
}

///验证数据是否合法
bool RangeImage::is_legal() const
{
	// 检查基本数据
	if (_height < 0 || _width < 0)
	{
		return false;
	}

	// 检查 UV 坐标数量
	if (_vUVs.size() != get_vn())
	{
		return false;
	}

	// 检查 UV 坐标范围
	for (const auto& uv : _vUVs)
	{
		if (uv.u < 0 || uv.u >= _height || uv.v < 0 || uv.v >= _width)
		{
			return false;
		}
	}

	// 调用基类检查
	return Cloud::is_legal();
}

///修补不合法数据
void RangeImage::repair_illegal()
{
	// 调用基类修复
	Cloud::repair_illegal();

	// 修复 UV 坐标
	if (_vUVs.size() != get_vn())
	{
		_vUVs.resize(get_vn(), UVCoord(0, 0));
	}

	// 修复 UV 坐标范围
	for (auto& uv : _vUVs)
	{
		if (uv.u < 0) uv.u = 0;
		if (uv.u >= _height) uv.u = _height - 1;
		if (uv.v < 0) uv.v = 0;
		if (uv.v >= _width) uv.v = _width - 1;
	}
}

///更新点的法向量
void RangeImage::update_VNrv(const Eigen::MatrixXi& map, int range, int validThres, float depthThres)
{
	if (!is_enable_vNormal())
	{
		enable_vNormal();
	}

	compute_VNrv(map, range, validThres, depthThres, _vNrvs);
}

///得到点的法向量
void RangeImage::compute_VNrv(const Eigen::MatrixXi& map, int range, int validThres, float depthThres,
	std::vector<Eigen::Vector3f>& vNrvs) const
{
	vNrvs.assign(get_vn(), Eigen::Vector3f::Zero());

	Ad_Ensure(map.rows() == _height && map.cols() == _width);

	// 对每个有效点，计算其邻域点的法向
	for (int u = 0; u < _height; ++u)
	{
		for (int v = 0; v < _width; ++v)
		{
			int vid = map(u, v);
			if (vid < 0 || vid >= static_cast<int>(get_vn()))
			{
				continue;
			}

			// 检查点是否有效
			if (is_enable_vFlag() && get_vFlags()[static_cast<size_t>(vid)].Deleted)
			{
				continue;
			}

			const Eigen::Vector3f& centerPt = get_vCoord(static_cast<size_t>(vid));
			if (std::abs(centerPt[0]) < 1e-5 && std::abs(centerPt[1]) < 1e-5 && std::abs(centerPt[2]) < 1e-5)
			{
				continue;
			}

			// 收集邻域点
			std::vector<Eigen::Vector3f> neighbors;
			std::vector<float> weights;

			// 检查 range x range 邻域
			for (int du = -range; du <= range; ++du)
			{
				for (int dv = -range; dv <= range; ++dv)
				{
					int nu = u + du;
					int nv = v + dv;
					if (nu >= 0 && nu < _height && nv >= 0 && nv < _width)
					{
						int nvid = map(nu, nv);
						if (nvid >= 0 && nvid < static_cast<int>(get_vn()))
						{
							if (is_enable_vFlag() && get_vFlags()[static_cast<size_t>(nvid)].Deleted)
							{
								continue;
							}

							const Eigen::Vector3f& npt = get_vCoord(static_cast<size_t>(nvid));
							if (std::abs(npt[0]) < 1e-5 && std::abs(npt[1]) < 1e-5 && std::abs(npt[2]) < 1e-5)
							{
								continue;
							}

							// 检查深度差异
							if (std::abs(centerPt[2] - npt[2]) > depthThres)
							{
								continue;
							}

							neighbors.push_back(npt);
							weights.push_back(1.0f);
						}
					}
				}
			}

			// 如果邻域点足够，计算法向
			if (neighbors.size() >= static_cast<size_t>(validThres))
			{
				Eigen::Vector3f center, normal;
				compute_normal(neighbors, weights, center, normal);
				vNrvs[static_cast<size_t>(vid)] = normal;
			}
			else
			{
				vNrvs[static_cast<size_t>(vid)] = Eigen::Vector3f(0, 0, 1); // 默认法向
			}
		}
	}
}

///从图片计算颜色
bool RangeImage::init_color_attrib_from_image(
	const unsigned char* pData,
	int width, int height,
	CameraInParam cam, RigidMatrix cloudCoordToTextureCoord)
{
	if (!pData || width <= 0 || height <= 0)
	{
		return false;
	}

	enable_vColor();
	_vColors.resize(get_vn(), Eigen::Vector3f::Zero());

	// 遍历所有点，从纹理图像中采样颜色
	for (size_t i = 0; i < get_vn(); ++i)
	{
		const Eigen::Vector3f& pt = get_vCoord(i);
		if (std::abs(pt[0]) < 1e-5 && std::abs(pt[1]) < 1e-5 && std::abs(pt[2]) < 1e-5)
		{
			continue;
		}

		// 将点从点云坐标系变换到纹理坐标系
		Eigen::Vector3f texturePt = cloudCoordToTextureCoord * pt;

		// 投影到图像平面
		double fx = cam.get_fx();
		double fy = cam.get_fy();
		double cx = cam.get_cx();
		double cy = cam.get_cy();

		if (std::abs(texturePt[2]) < 1e-5)
		{
			continue;
		}

		double u = (texturePt[0] / texturePt[2]) * fx + cx;
		double v = (texturePt[1] / texturePt[2]) * fy + cy;

		// 检查是否在图像范围内
		int imgU = static_cast<int>(std::round(v));
		int imgV = static_cast<int>(std::round(u));

		if (imgU >= 0 && imgU < height && imgV >= 0 && imgV < width)
		{
			// BGR格式，行优先
			size_t pixelIdx = static_cast<size_t>(imgU * width * 3 + imgV * 3);
			_vColors[i] = Eigen::Vector3f(
				pData[pixelIdx + 2] / 255.0f,  // R
				pData[pixelIdx + 1] / 255.0f,  // G
				pData[pixelIdx + 0] / 255.0f   // B
			);
		}
	}

	return true;
}

///从已有PointImage数据构造数据
RangeImage RangeImage::from_point_image(const float* cloud, int cloudStride,
	const float* normal, int normalStride,
	const float* color, int colorStride,
	int pointNum,
	CameraInParam cameraInfo,
	int width,
	int height,
	float offsetX,
	float offsetY,
	bool rowMajor)
{
	RangeImage img;
	img.set_size(height, width);
	img.set_offset(offsetY, offsetX);
	img.set_cameraInParam(cameraInfo);

	img.reserve_vn(static_cast<size_t>(pointNum));

	// 根据 rowMajor 决定遍历顺序
	if (rowMajor)
	{
		// 行优先：先遍历行（u），再遍历列（v）
		for (int u = 0; u < height; ++u)
		{
			for (int v = 0; v < width; ++v)
			{
				int idx = u * width + v;
				if (idx >= pointNum) break;

				const float* ptData = reinterpret_cast<const float*>(
					reinterpret_cast<const char*>(cloud) + idx * cloudStride);
				Eigen::Vector3f pt(ptData[0], ptData[1], ptData[2]);

				// 检查点是否有效
				if (std::abs(pt[0]) > 1e-5 || std::abs(pt[1]) > 1e-5 || std::abs(pt[2]) > 1e-5)
				{
					size_t vid = img.add_vCoord_and_vUV(pt, UVCoord(u, v));

					// 添加法向量
					if (normal)
					{
						const float* nData = reinterpret_cast<const float*>(
							reinterpret_cast<const char*>(normal) + idx * normalStride);
						Eigen::Vector3f nrv(nData[0], nData[1], nData[2]);
						img.enable_vNormal();
						if (img._vNrvs.size() <= vid)
						{
							img._vNrvs.resize(vid + 1);
						}
						img._vNrvs[vid] = nrv;
					}

					// 添加颜色
					if (color)
					{
						const float* cData = reinterpret_cast<const float*>(
							reinterpret_cast<const char*>(color) + idx * colorStride);
						Eigen::Vector3f clr(cData[0], cData[1], cData[2]);
						img.enable_vColor();
						if (img._vColors.size() <= vid)
						{
							img._vColors.resize(vid + 1);
						}
						img._vColors[vid] = clr;
					}
				}
			}
		}
	}
	else
	{
		// 列优先：先遍历列（v），再遍历行（u）
		for (int v = 0; v < width; ++v)
		{
			for (int u = 0; u < height; ++u)
			{
				int idx = v * height + u;
				if (idx >= pointNum) break;

				const float* ptData = reinterpret_cast<const float*>(
					reinterpret_cast<const char*>(cloud) + idx * cloudStride);
				Eigen::Vector3f pt(ptData[0], ptData[1], ptData[2]);

				// 检查点是否有效
				if (std::abs(pt[0]) > 1e-5 || std::abs(pt[1]) > 1e-5 || std::abs(pt[2]) > 1e-5)
				{
					size_t vid = img.add_vCoord_and_vUV(pt, UVCoord(u, v));

					// 添加法向量
					if (normal)
					{
						const float* nData = reinterpret_cast<const float*>(
							reinterpret_cast<const char*>(normal) + idx * normalStride);
						Eigen::Vector3f nrv(nData[0], nData[1], nData[2]);
						img.enable_vNormal();
						if (img._vNrvs.size() <= vid)
						{
							img._vNrvs.resize(vid + 1);
						}
						img._vNrvs[vid] = nrv;
					}

					// 添加颜色
					if (color)
					{
						const float* cData = reinterpret_cast<const float*>(
							reinterpret_cast<const char*>(color) + idx * colorStride);
						Eigen::Vector3f clr(cData[0], cData[1], cData[2]);
						img.enable_vColor();
						if (img._vColors.size() <= vid)
						{
							img._vColors.resize(vid + 1);
						}
						img._vColors[vid] = clr;
					}
				}
			}
		}
	}

	return img;
}

///检查UV坐标误差
void RangeImage::check_uv(double& maxError, double& minErr, double& avgErr, const RangeImage& img)
{
	maxError = 0.0;
	minErr = std::numeric_limits<double>::max();
	avgErr = 0.0;
	int count = 0;

	double fx = img._cameraInParam.get_fx();
	double fy = img._cameraInParam.get_fy();
	double cx = img._cameraInParam.get_cx();
	double cy = img._cameraInParam.get_cy();

	for (size_t i = 0; i < img.get_vn(); ++i)
	{
		const Eigen::Vector3f& pt = img.get_vCoord(i);
		if (std::abs(pt[0]) < 1e-5 && std::abs(pt[1]) < 1e-5 && std::abs(pt[2]) < 1e-5)
		{
			continue;
		}

		const auto& uv = img._vUVs[i];
		if (std::abs(pt[2]) < 1e-5)
		{
			continue;
		}

		// 计算期望的UV坐标
		double expectedV = (pt[0] / pt[2]) * fx + cx - img._offsetX;
		double expectedU = (pt[1] / pt[2]) * fy + cy - img._offsetY;

		// 计算误差
		double errorV = std::abs(expectedV - uv.v);
		double errorU = std::abs(expectedU - uv.u);
		double error = std::max(errorV, errorU);

		if (error > maxError) maxError = error;
		if (error < minErr) minErr = error;
		avgErr += error;
		++count;
	}

	if (count > 0)
	{
		avgErr /= count;
	}
	else
	{
		minErr = 0.0;
	}
}

///移除无效点
void RangeImage::remove_unvalid_points(double zThreshold, double uvThreshold, RangeImage& img)
{
	if (!img.is_enable_vFlag())
	{
		img.enable_vFlag();
	}

	auto& flags = img.get_vFlags();
	double fx = img._cameraInParam.get_fx();
	double fy = img._cameraInParam.get_fy();
	double cx = img._cameraInParam.get_cx();
	double cy = img._cameraInParam.get_cy();

	for (size_t i = 0; i < img.get_vn(); ++i)
	{
		const Eigen::Vector3f& pt = img.get_vCoord(i);
		const auto& uv = img._vUVs[i];

		// 检查Z值
		if (pt[2] < zThreshold)
		{
			VertexFlag flag = img.get_vFlag(i);
			flag.Deleted = true;
			img.set_vFlag(i, flag);
			continue;
		}

		// 检查UV误差
		if (std::abs(pt[2]) > 1e-5)
		{
			double expectedV = (pt[0] / pt[2]) * fx + cx - img._offsetX;
			double expectedU = (pt[1] / pt[2]) * fy + cy - img._offsetY;

			double errorV = std::abs(expectedV - uv.v);
			double errorU = std::abs(expectedU - uv.u);
			double error = std::max(errorV, errorU);

			if (error > uvThreshold)
			{
				VertexFlag flag = img.get_vFlag(i);
				flag.Deleted = true;
				img.set_vFlag(i, flag);
			}
		}
	}
}

///高斯模糊深度和法向量
bool RangeImage::gaussian_blur_depth_and_normal(const Eigen::MatrixXi& rmap, double sigma, int window)
{
	if (window <= 0 || sigma <= 0.0)
	{
		return false;
	}

	Ad_Ensure(rmap.rows() == _height && rmap.cols() == _width);

	// 计算高斯核
	std::vector<double> kernel;
	int halfWindow = window / 2;
	double sum = 0.0;
	for (int i = -halfWindow; i <= halfWindow; ++i)
	{
		for (int j = -halfWindow; j <= halfWindow; ++j)
		{
			double weight = std::exp(-(i * i + j * j) / (2.0 * sigma * sigma));
			kernel.push_back(weight);
			sum += weight;
		}
	}

	// 归一化
	for (auto& w : kernel)
	{
		w /= sum;
	}

	// 创建临时缓冲区
	std::vector<Eigen::Vector3f> blurredCoords(get_vn());
	std::vector<Eigen::Vector3f> blurredNrvs;
	if (is_enable_vNormal())
	{
		blurredNrvs.resize(get_vn());
	}

	// 对每个点进行高斯模糊
	for (int u = 0; u < _height; ++u)
	{
		for (int v = 0; v < _width; ++v)
		{
			int vid = rmap(u, v);
			if (vid < 0 || vid >= static_cast<int>(get_vn()))
			{
				continue;
			}

			Eigen::Vector3f sumCoord = Eigen::Vector3f::Zero();
			Eigen::Vector3f sumNrv = Eigen::Vector3f::Zero();
			double weightSum = 0.0;

			int kernelIdx = 0;
			for (int du = -halfWindow; du <= halfWindow; ++du)
			{
				for (int dv = -halfWindow; dv <= halfWindow; ++dv, ++kernelIdx)
				{
					int nu = u + du;
					int nv = v + dv;
					if (nu >= 0 && nu < _height && nv >= 0 && nv < _width)
					{
						int nvid = rmap(nu, nv);
						if (nvid >= 0 && nvid < static_cast<int>(get_vn()))
						{
							const Eigen::Vector3f& npt = get_vCoord(static_cast<size_t>(nvid));
							if (std::abs(npt[0]) > 1e-5 || std::abs(npt[1]) > 1e-5 || std::abs(npt[2]) > 1e-5)
							{
								double w = kernel[kernelIdx];
								sumCoord += npt * w;
								weightSum += w;

								if (is_enable_vNormal() && static_cast<size_t>(nvid) < _vNrvs.size())
								{
									sumNrv += _vNrvs[static_cast<size_t>(nvid)] * w;
								}
							}
						}
					}
				}
			}

			if (weightSum > 1e-10)
			{
				blurredCoords[static_cast<size_t>(vid)] = sumCoord / weightSum;
				if (is_enable_vNormal() && static_cast<size_t>(vid) < blurredNrvs.size())
				{
					blurredNrvs[static_cast<size_t>(vid)] = sumNrv / weightSum;
					blurredNrvs[static_cast<size_t>(vid)].normalize();
				}
			}
			else
			{
				blurredCoords[static_cast<size_t>(vid)] = get_vCoord(static_cast<size_t>(vid));
				if (is_enable_vNormal() && static_cast<size_t>(vid) < blurredNrvs.size())
				{
					blurredNrvs[static_cast<size_t>(vid)] = _vNrvs[static_cast<size_t>(vid)];
				}
			}
		}
	}

	// 更新坐标和法向量
	_vCoords = blurredCoords;
	if (is_enable_vNormal())
	{
		_vNrvs = blurredNrvs;
	}

	return true;
}

//重建相关的权重
void RangeImage::enable_vWeight(bool enable)
{
	if (enable)
	{
		if (!_hasWeightFromBuild)
		{
			_hasWeightFromBuild = true;
			_weightFromBuild.resize(get_vn(), 0.0f);
		}
	}
	else
	{
		if (_hasWeightFromBuild)
		{
			_hasWeightFromBuild = false;
			std::vector<float>().swap(_weightFromBuild);
		}
	}
}

int RangeImage_convert_to_PointImage(const RangeImage& range, PointImage& point)
{
	point.clear();
	point.set_rt(range.get_rigidMatrix());
	point.set_camPar(range.get_cameraInParam());
	point.set_sampleX(range.point_sample_X());
	point.set_sampleY(range.point_sample_Y());
	point.set_leftupcoor(Eigen::Vector2f(-0.5f, -0.5f));

	point.set_id(range.get_id());

	point.ini(range.get_width(), range.get_height());

	std::vector<Eigen::Vector3f> vCoords;
	range.get_vCoords(vCoords);
	point.set_vCoords(vCoords);

	if (range.is_enable_vNormal())
	{
		std::vector<Eigen::Vector3f> vNrvs;
		range.get_vNrvs(vNrvs);
		point.set_vNrvs(vNrvs);
	}

	if (range.is_enable_vColor())
	{
		std::vector<Eigen::Vector3f> vColors;
		range.get_vColors(vColors);
		point.set_vColors(vColors);
	}

	// ZhouDev1204: Always enable vWeight for PointImage, as fusion_all_frames_parallel_teeth requires it.
	// If source RangeImage has weights, copy them; otherwise, default to 1.0 for all valid points.
	point.enable_vWeight();
	if (range.has_vWeight())
	{
		for (size_t i = 0; i < range.get_vn(); ++i)
		{
			point.set_vWeight(i, range.get_point_weight(i));
		}
	}
	else
	{
		// Default weight = 1.0 for valid points (non-zero z coordinate)
		for (size_t i = 0; i < point.get_vn(); ++i)
		{
			const Eigen::Vector3f& pt = point.get_vCoord(i);
			if (std::fabs(pt(2)) > 1e-6)
			{
				point.set_vWeight(i, 1.0f);
			}
			else
			{
				point.set_vWeight(i, 0.0f); // Invalid point
			}
		}
	}

	return 0;
}

int PointImage_convert_to_RangeImage(const PointImage& point, RangeImage& range)
{
	LogDebug("Entering PointImage_convert_to_RangeImage");
	range.clear();
	range.set_rigidMatrix(point.get_rt());
	range.set_cameraInParam(point.get_camPar());
	range.set_size(point.get_image_height(), point.get_image_width());
	range.set_offset(0.0f, 0.0f);

	std::vector<Eigen::Vector3f> vCoords;
	point.get_vCoords(vCoords);
	
	if (vCoords.empty()) {
		LogWarn("PointImage_convert_to_RangeImage: vCoords is EMPTY!");
	}

#if defined(_DEBUG_RANGEIMAGE)
	bool allZero = true;
	for (const auto& pt : vCoords)
	{
		if (std::abs(pt[0]) > 1e-6 || std::abs(pt[1]) > 1e-6 || std::abs(pt[2]) > 1e-6)
		{
			allZero = false;
			break;
		}
	}

	// 方便调试查看数据
	if (!vCoords.empty())
	{
		int h = point.get_image_height();
		int w = point.get_image_width();
		if (vCoords.size() == static_cast<size_t>(h * w))
		{
			cv::Mat debugMat(h, w, CV_32FC3, (void*)vCoords.data());
		}
		else
		{
			cv::Mat debugMat(static_cast<int>(vCoords.size()), 1, CV_32FC3, (void*)vCoords.data());
		}
	}

	if (allZero && !vCoords.empty())
	{
		LogWarn("PointImage_convert_to_RangeImage: vCoords are all [0,0,0], data may be invalid");
		// 不再 return -1，继续执行以避免调用者崩溃
	}
#endif

	range.set_vCoords(vCoords);

	if (point.is_enable_vNormal())
	{
		std::vector<Eigen::Vector3f> vNrvs;
		point.get_vNrvs(vNrvs);

#if defined(_DEBUG_RANGEIMAGE)
		// 方便调试查看法向量数据
		if (!vNrvs.empty())
		{
			int h = point.get_image_height();
			int w = point.get_image_width();
			if (vNrvs.size() == static_cast<size_t>(h * w))
			{
				cv::Mat debugNrvMat(h, w, CV_32FC3, (void*)vNrvs.data());
			}
			else
			{
				cv::Mat debugNrvMat(static_cast<int>(vNrvs.size()), 1, CV_32FC3, (void*)vNrvs.data());
			}
		}
#endif

		range.set_vNrvs(vNrvs);
	}

	if (point.is_enable_vColor())
	{
		std::vector<Eigen::Vector3f> vColors;
		point.get_vColors(vColors);
		range.set_vColors(vColors);
	}

	int width = point.get_image_width();
	int height = point.get_image_height();
	std::vector<RangeImage::UVCoord> vUVs;
	vUVs.reserve(point.get_vn());

	for (int y = 0; y < height; ++y)
	{
		for (int x = 0; x < width; ++x)
		{
			vUVs.emplace_back(y, x);
		}
	}
	range.set_vUVs(vUVs);

	// Copy VertexFlags (AI Info) if enabled
	if (point.is_enable_vFlag())
	{
		range.enable_vFlag();
		std::vector<VertexFlag> vFlags;
		point.get_vFlags(vFlags);
		range.set_vFlags(vFlags);
	}

	range.set_id(point.get_id());

	return 0;
}