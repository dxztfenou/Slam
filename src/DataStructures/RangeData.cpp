#include "RangeData.h"
#include "RigidMatrix.h"
#include "Traits.h"
#include "geometryTool.h"
#include <algorithm>
#include <cmath>
#include <cstring>
#include <sstream>
#include "PointImage.h"
#include "RangeImage.h"

/////////////////////////////////////////构造函数和析构函数
RangeData::RangeData()
	: _height(0), _width(0), _hasFNrv(false), _meadistance(0.0), _sampleDist(0)
	, _fx(0.0), _fy(0.0), _cx(0.0), _cy(0.0)
{
	_type = ObjectType_RANGEDATA;
	_rigidMatrix.set_identity();
	_host_camera_matrix.set_identity();
	_slave_camera_matrix.set_identity();
	_cameraDir = Eigen::Vector3d(0, 0, 1);
}

RangeData::RangeData(RangeData&& from) NOEXCEPT
	: Cloud(std::move(from))
	, _height(from._height)
	, _width(from._width)
	, _vUVs(std::move(from._vUVs))
	, _cellFlags(std::move(from._cellFlags))
	, _rigidMatrix(std::move(from._rigidMatrix))
	, _refPts(std::move(from._refPts))
	, _host_camera_matrix(std::move(from._host_camera_matrix))
	, _slave_camera_matrix(std::move(from._slave_camera_matrix))
	, _hasFNrv(from._hasFNrv)
	, _FNrvs(std::move(from._FNrvs))
	, _cameraDir(std::move(from._cameraDir))
	, _meadistance(from._meadistance)
	, _sampleDist(from._sampleDist)
	, _fx(from._fx)
	, _fy(from._fy)
	, _cx(from._cx)
	, _cy(from._cy)
{
	_type = ObjectType_RANGEDATA;
}

RangeData& RangeData::operator=(RangeData&& from)
{
	if (this != &from)
	{
		Cloud::operator=(std::move(from));
		_height = from._height;
		_width = from._width;
		_vUVs = std::move(from._vUVs);
		_cellFlags = std::move(from._cellFlags);
		_rigidMatrix = std::move(from._rigidMatrix);
		_refPts = std::move(from._refPts);
		_host_camera_matrix = std::move(from._host_camera_matrix);
		_slave_camera_matrix = std::move(from._slave_camera_matrix);
		_hasFNrv = from._hasFNrv;
		_FNrvs = std::move(from._FNrvs);
		_cameraDir = std::move(from._cameraDir);
		_meadistance = from._meadistance;
		_sampleDist = from._sampleDist;
		_fx = from._fx;
		_fy = from._fy;
		_cx = from._cx;
		_cy = from._cy;
		_type = ObjectType_RANGEDATA;
	}
	return *this;
}

//////////////////////////////////////////////////////序列化/数据存储相关函数（已排除）
// 以下 swap_out_data / swap_in_data 原本用于硬盘与内存之间的数据交换。
// 由于序列化和数据存储功能已整体排除，保留原始实现作为注释以供参考。
/*
int RangeData::swap_out_data()
{
	if (!_isInMemory)
	{
		return 0; // 数据已在硬盘
	}

	// TODO: 序列化相关功能暂不实现
	// 需要写入: _vUVs, _cellFlags, _rigidMatrix, _refPts, _host_camera_matrix,
	// _slave_camera_matrix, _FNrvs, _cameraDir, _meadistance, _sampleDist, 相机内参
	// 以及 Cloud 基类的数据

	_isInMemory = false;
	return 0;
}

int RangeData::swap_in_data()
{
	if (_isInMemory)
	{
		return 0; // 数据已在内存
	}

	// TODO: 序列化相关功能暂不实现
	// 需要从临时文件读取数据

	_isInMemory = true;
	return 0;
}
*/

///////////////////////////////////////////////////////////////////内存管理
void RangeData::clear()
{
	Cloud::clear();
	_vUVs.clear();
	_cellFlags.clear();
	_refPts.clear();
	disable_FNormal();
	_rigidMatrix.set_identity();
	_host_camera_matrix.set_identity();
	_slave_camera_matrix.set_identity();
	_cameraDir = Eigen::Vector3d(0, 0, 1);
	_meadistance = 0.0;
	_sampleDist = 0;
	_height = 0;
	_width = 0;
	_fx = _fy = _cx = _cy = 0.0;
}

void RangeData::squeeze(bool disable_flag)
{
	if (disable_flag)
	{
		disable_FNormal();
	}

	// 调用基类的 squeeze
	Cloud::squeeze(disable_flag);

	// 根据基类 squeeze 后的点数，调整相关 vector 的大小
	size_t newVn = get_vn();
	if (_vUVs.size() > newVn)
	{
		_vUVs.resize(newVn);
	}
	if (_cellFlags.size() > newVn)
	{
		_cellFlags.resize(newVn);
	}
	if (_hasFNrv && _FNrvs.size() > newVn)
	{
		_FNrvs.resize(newVn);
	}
}

void RangeData::shrink_to_fit()
{
	Cloud::shrink_to_fit_vn();
	_vUVs.shrink_to_fit();
	_cellFlags.shrink_to_fit();
	if (_hasFNrv)
	{
		_FNrvs.shrink_to_fit();
	}
	_refPts.shrink_to_fit();
}

void RangeData::get_squeeze_map(std::vector<int>& res)
{
	res.clear();
	if (!is_enable_vFlag())
	{
		return;
	}

	const auto& flags = get_vFlags();
	res.reserve(get_vn());
	int newId = 0;
	for (size_t i = 0; i < get_vn(); ++i)
	{
		if (flags[i].Deleted)
		{
			res.push_back(-1);
		}
		else
		{
			res.push_back(newId++);
		}
	}
}

///////////////////////////////////////////////////////////////////operator
void RangeData::delete_isolate_vertices(const Eigen::MatrixXi& map)
{
	if (!is_enable_vFlag())
	{
		enable_vFlag();
	}

	Ad_Ensure(map.rows() == _height && map.cols() == _width);

	// 标记所有顶点为删除
	for (size_t i = 0; i < get_vn(); ++i)
	{
		VertexFlag flag = get_vFlag(i);
		flag.Deleted = true;
		set_vFlag(i, flag);
	}

	// 遍历 map，标记有效的顶点
	for (int u = 0; u < _height; ++u)
	{
		for (int v = 0; v < _width; ++v)
		{
			int vid = map(u, v);
			if (vid >= 0 && vid < static_cast<int>(get_vn()))
			{
				VertexFlag flag = get_vFlag(vid);
				flag.Deleted = false;
				set_vFlag(vid, flag);
			}
		}
	}
}

void RangeData::delete_vertex_and_cell(int id, const Eigen::MatrixXi& map)
{
	if (!is_enable_vFlag())
	{
		enable_vFlag();
	}

	if (id < 0 || id >= static_cast<int>(get_vn()))
	{
		return;
	}

	VertexFlag flag = get_vFlag(id);
	flag.Deleted = true;
	set_vFlag(id, flag);

	// 删除相关的 cell
	if (id < static_cast<int>(_vUVs.size()))
	{
		const auto& uv = _vUVs[id];
		if (uv.u >= 0 && uv.u < _height - 1 && uv.v >= 0 && uv.v < _width - 1)
		{
			// 标记以该点为顶点的 cell 为无效
			const int id0 = map(uv.u, uv.v);
			const int id1 = map(uv.u, uv.v + 1);
			const int id2 = map(uv.u + 1, uv.v + 1);
			const int id3 = map(uv.u + 1, uv.v);

			if (id0 >= 0 && id0 < static_cast<int>(get_vn())) _cellFlags[id0] = 0;
			if (id1 >= 0 && id1 < static_cast<int>(get_vn())) _cellFlags[id1] = 0;
			if (id2 >= 0 && id2 < static_cast<int>(get_vn())) _cellFlags[id2] = 0;
			if (id3 >= 0 && id3 < static_cast<int>(get_vn())) _cellFlags[id3] = 0;
		}
	}
}

void RangeData::delete_vertex_and_cell_ex(int id, const UVSearch* uv)
{
	// TODO: 需要 UVSearch 类的定义
	// 暂时留空
}

void RangeData::delete_isolate_vertices_ex(const UVSearch* uv, const Eigen::MatrixXi* cell)
{
	// TODO: 需要 UVSearch 类的定义
	// 暂时留空
}

///////////////////////////////////////////////////////////////////Cell相关操作
namespace
{
	inline bool is_valid_vertex(const Cloud& cloud, size_t vid)
	{
		if (!cloud.is_enable_vFlag())
		{
			return true;
		}
		const auto& flags = cloud.get_vFlags();
		return flags.size() > vid && !flags[vid].Deleted;
	}
}

void RangeData::build_cellFlag(const Eigen::MatrixXi& map)
{
	const size_t vn = get_vn();
	if (_cellFlags.size() != vn)
	{
		_cellFlags.assign(vn, 0);
	}
	else
	{
		std::fill(_cellFlags.begin(), _cellFlags.end(), 0);
	}

	if (_vUVs.size() != vn || _height <= 1 || _width <= 1)
	{
		return;
	}

	Ad_Ensure(map.rows() == _height && map.cols() == _width);

	for (size_t idx = 0; idx < vn; ++idx)
	{
		const auto& uv = _vUVs[idx];
		if (uv.u < 0 || uv.v < 0 ||
			uv.u >= _height - 1 || uv.v >= _width - 1)
		{
			continue;
		}

		const int id0 = map(uv.u, uv.v);
		const int id1 = map(uv.u, uv.v + 1);
		const int id2 = map(uv.u + 1, uv.v + 1);
		const int id3 = map(uv.u + 1, uv.v);

		if (id0 < 0 || id1 < 0 || id2 < 0 || id3 < 0)
		{
			continue;
		}

		if (!is_valid_vertex(*this, id0) ||
			!is_valid_vertex(*this, id1) ||
			!is_valid_vertex(*this, id2) ||
			!is_valid_vertex(*this, id3))
		{
			continue;
		}

		_cellFlags[idx] = 1;
	}
}

void RangeData::create_vertices_index_map(Eigen::MatrixXi& map) const
{
	Ad_Ensure(_height > 0 && _width > 0);
	map = Eigen::MatrixXi::Constant(_height, _width, -1);

	if (_vUVs.size() != get_vn())
	{
		return;
	}

	for (size_t idx = 0; idx < get_vn(); ++idx)
	{
		if (!is_valid_vertex(*this, idx))
		{
			continue;
		}

		const auto& uv = _vUVs[idx];
		if (uv.u < 0 || uv.v < 0 ||
			uv.u >= _height || uv.v >= _width)
		{
			continue;
		}

		map(uv.u, uv.v) = static_cast<int>(idx);
	}
}

void RangeData::create_cell_pids(const Eigen::MatrixXi& uv_map, Eigen::MatrixXi& cid) const
{
	const size_t vn = get_vn();
	cid = Eigen::MatrixXi::Constant(3, static_cast<int>(vn), -1);

	if (_vUVs.size() != vn || _cellFlags.size() != vn)
	{
		return;
	}

	Ad_Ensure(uv_map.rows() == _height && uv_map.cols() == _width);

	for (size_t idx = 0; idx < vn; ++idx)
	{
		if (_cellFlags[idx] == 0)
		{
			continue;
		}

		const auto& uv = _vUVs[idx];
		if (uv.u < 0 || uv.v < 0 ||
			uv.u >= _height - 1 || uv.v >= _width - 1)
		{
			continue;
		}

		const int id1 = uv_map(uv.u, uv.v + 1);
		const int id2 = uv_map(uv.u + 1, uv.v + 1);
		const int id3 = uv_map(uv.u + 1, uv.v);

		if (id1 < 0 || id2 < 0 || id3 < 0)
		{
			continue;
		}

		if (!is_valid_vertex(*this, id1) ||
			!is_valid_vertex(*this, id2) ||
			!is_valid_vertex(*this, id3))
		{
			continue;
		}

		cid(0, static_cast<int>(idx)) = id1;
		cid(1, static_cast<int>(idx)) = id2;
		cid(2, static_cast<int>(idx)) = id3;
	}
}

void RangeData::convert_to_quad(const Eigen::MatrixXi& map, std::vector<Eigen::Vector4i>& facePtIdx) const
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

			if (!is_valid_vertex(*this, static_cast<size_t>(id0)) ||
				!is_valid_vertex(*this, static_cast<size_t>(id1)) ||
				!is_valid_vertex(*this, static_cast<size_t>(id2)) ||
				!is_valid_vertex(*this, static_cast<size_t>(id3)))
			{
				continue;
			}

			facePtIdx.emplace_back(id0, id1, id2, id3);
		}
	}
}

void RangeData::convert_to_quad_reserve(const Eigen::MatrixXi& map, std::vector<Eigen::Vector4i>& facePtIdx) const
{
	if (_height <= 1 || _width <= 1)
	{
		facePtIdx.clear();
		return;
	}

	Ad_Ensure(map.rows() == _height && map.cols() == _width);

	const int cellRows = _height - 1;
	const int cellCols = _width - 1;
	facePtIdx.resize(static_cast<size_t>(cellRows * cellCols));

	size_t idx = 0;
	for (int u = 0; u < cellRows; ++u)
	{
		for (int v = 0; v < cellCols; ++v, ++idx)
		{
			Eigen::Vector4i quad(-1, -1, -1, -1);

			const int id0 = map(u, v);
			const int id1 = map(u, v + 1);
			const int id2 = map(u + 1, v + 1);
			const int id3 = map(u + 1, v);

			if (id0 >= 0 && id1 >= 0 && id2 >= 0 && id3 >= 0 &&
				is_valid_vertex(*this, static_cast<size_t>(id0)) &&
				is_valid_vertex(*this, static_cast<size_t>(id1)) &&
				is_valid_vertex(*this, static_cast<size_t>(id2)) &&
				is_valid_vertex(*this, static_cast<size_t>(id3)))
			{
				quad << id0, id1, id2, id3;
			}

			facePtIdx[idx] = quad;
		}
	}
}

///模型经过一个刚体变换
void RangeData::rigid_transformation(const RigidMatrix& mat)
{
	// 变换顶点坐标
	Cloud::rigid_transformation(mat);

	// 变换面法向
	if (_hasFNrv)
	{
		for (auto& fnrv : _FNrvs)
		{
			fnrv = mat.transform_normal(fnrv);
		}
	}

	// 变换顶点法向（从基类继承）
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
	_rigidMatrix = mat * _rigidMatrix;
}

///更新点的法向量
void RangeData::update_VNrv(const Eigen::MatrixXi& map)
{
	if (!is_enable_vNormal())
	{
		enable_vNormal();
	}

	compute_VNrv(map, _vNrvs);
}

///得到点的法向量
void RangeData::compute_VNrv(const Eigen::MatrixXi& map, std::vector<Eigen::Vector3f>& vNrvs) const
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

			// 收集邻域点
			std::vector<Eigen::Vector3f> neighbors;
			std::vector<float> weights;

			// 检查 3x3 邻域
			for (int du = -1; du <= 1; ++du)
			{
				for (int dv = -1; dv <= 1; ++dv)
				{
					int nu = u + du;
					int nv = v + dv;
					if (nu >= 0 && nu < _height && nv >= 0 && nv < _width)
					{
						int nvid = map(nu, nv);
						if (nvid >= 0 && nvid < static_cast<int>(get_vn()))
						{
							if (!is_enable_vFlag() || !get_vFlags()[nvid].Deleted)
							{
								neighbors.push_back(get_vCoord(nvid));
								weights.push_back(1.0f);
							}
						}
					}
				}
			}

			// 如果邻域点足够，计算法向
			if (neighbors.size() >= 3)
			{
				Eigen::Vector3f center, normal;
				compute_normal(neighbors, weights, center, normal);
				vNrvs[vid] = normal;
			}
			else
			{
				vNrvs[vid] = Eigen::Vector3f(0, 0, 1); // 默认法向
			}
		}
	}
}

void RangeData::update_VNrv_ex(const UVSearch* uv, const Eigen::MatrixXi* cell)
{
	// TODO: 需要 UVSearch 类的定义
	// 暂时留空
}

void RangeData::compute_VNrv_ex(const UVSearch* uv, const Eigen::MatrixXi* cell, std::vector<Eigen::Vector3f>& vNrvs) const
{
	// TODO: 需要 UVSearch 类的定义
	// 暂时留空
}

///更新面的法向量
void RangeData::update_FNrv(const Eigen::MatrixXi& map)
{
	if (!is_enable_FNormal())
	{
		enable_FNormal();
	}

	compute_FNrv(map, _FNrvs);
}

///得到面的法向量
void RangeData::compute_FNrv(const Eigen::MatrixXi& map, std::vector<Eigen::Vector3f>& FNrvs) const
{
	FNrvs.clear();
	FNrvs.resize(get_vn(), Eigen::Vector3f(0, 0, -1));

	if (_height <= 1 || _width <= 1)
	{
		return;
	}

	Ad_Ensure(map.rows() == _height && map.cols() == _width);

	// 对每个 cell，计算其法向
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

			if (id0 >= static_cast<int>(get_vn()) || id1 >= static_cast<int>(get_vn()) ||
				id2 >= static_cast<int>(get_vn()) || id3 >= static_cast<int>(get_vn()))
			{
				continue;
			}

			// 检查点是否有效
			if (is_enable_vFlag())
			{
				const auto& flags = get_vFlags();
				if (flags[id0].Deleted || flags[id1].Deleted ||
					flags[id2].Deleted || flags[id3].Deleted)
				{
					continue;
				}
			}

			// 计算四边形的法向（使用两个三角形）
			Eigen::Vector3f v0 = get_vCoord(id0);
			Eigen::Vector3f v1 = get_vCoord(id1);
			Eigen::Vector3f v2 = get_vCoord(id2);
			Eigen::Vector3f v3 = get_vCoord(id3);

			// 第一个三角形 (v0, v1, v2)
			Eigen::Vector3f edge1 = v1 - v0;
			Eigen::Vector3f edge2 = v2 - v0;
			Eigen::Vector3f normal1 = edge1.cross(edge2);

			// 第二个三角形 (v0, v2, v3)
			Eigen::Vector3f edge3 = v2 - v0;
			Eigen::Vector3f edge4 = v3 - v0;
			Eigen::Vector3f normal2 = edge3.cross(edge4);

			// 平均法向
			Eigen::Vector3f normal = normal1 + normal2;
			double norm = normal.norm();
			if (norm > 1e-10)
			{
				normal /= norm;
			}
			else
			{
				normal = Eigen::Vector3f(0, 0, 1);
			}

			// 将法向赋给 cell 的第一个顶点（id0）
			if (id0 < static_cast<int>(FNrvs.size()))
			{
				FNrvs[id0] = normal;
			}
		}
	}
}

void RangeData::update_FNrv_ex(const UVSearch* uv, const Eigen::MatrixXi* cell)
{
	// TODO: 需要 UVSearch 类的定义
	// 暂时留空
}

void RangeData::compute_FNrv_ex(const UVSearch* uv, const Eigen::MatrixXi* cell, std::vector<Eigen::Vector3f>& FNrvs) const
{
	// TODO: 需要 UVSearch 类的定义
	// 暂时留空
}

///验证数据是否合法
bool RangeData::is_legal() const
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

	// 检查 cell flags 数量
	if (_cellFlags.size() != get_vn())
	{
		return false;
	}

	// 检查面法向数量
	if (_hasFNrv && _FNrvs.size() != get_vn())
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
void RangeData::repair_illegal()
{
	// 调用基类修复
	Cloud::repair_illegal();

	// 修复 UV 坐标
	if (_vUVs.size() != get_vn())
	{
		_vUVs.resize(get_vn(), UVCoord(0, 0));
	}

	// 修复 cell flags
	if (_cellFlags.size() != get_vn())
	{
		_cellFlags.resize(get_vn(), 0);
	}

	// 修复面法向
	if (_hasFNrv && _FNrvs.size() != get_vn())
	{
		_FNrvs.resize(get_vn(), Eigen::Vector3f(0, 0, -1));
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

///根据主从相机参数，计算从相机相对于主相机的位置
Eigen::Vector3f RangeData::get_slave_carama_position() const
{
	// 从相机到主相机的变换 = host_camera_matrix * slave_camera_matrix^(-1)
	RigidMatrix slaveToHost = _host_camera_matrix * _slave_camera_matrix.inverse();
	Eigen::Vector3f origin(0, 0, 0);
	return slaveToHost * origin;
}

///计算重心
Eigen::Vector3f RangeData::get_barycenter() const
{
	Eigen::Vector3f center = Eigen::Vector3f::Zero();
	size_t count = 0;

	for (size_t i = 0; i < get_vn(); ++i)
	{
		if (!is_enable_vFlag() || !get_vFlags()[i].Deleted)
		{
			center += get_vCoord(i);
			++count;
		}
	}

	if (count > 0)
	{
		center /= static_cast<double>(count);
	}

	return center;
}

std::string RangeData::print_self(char line_end) const
{
	std::ostringstream oss;
	oss << "RangeData:" << line_end;
	oss << "  Vertices: " << get_vn() << line_end;
	oss << "  Height: " << _height << ", Width: " << _width << line_end;
	oss << "  Has Face Normal: " << (_hasFNrv ? "Yes" : "No") << line_end;
	oss << "  Reference Points: " << _refPts.size() << line_end;
	oss << "  Sample Distance: " << _sampleDist << line_end;
	oss << "  Mean Distance: " << _meadistance << line_end;
	return oss.str();
}

RetVal RangeData::self_valid_check() const
{
	if (!is_legal())
	{
		return RetVal_ILLEGAL_INPUT;
	}

	// 检查 UV 坐标与点数的匹配
	if (_vUVs.size() != get_vn())
	{
		return RetVal_ILLEGAL_INPUT;
	}

	// 检查 cell flags 与点数的匹配
	if (_cellFlags.size() != get_vn())
	{
		return RetVal_ILLEGAL_INPUT;
	}

	return RetVal_OK;
}

//////////////////////////////////////////////////////序列化相关函数（已排除）
// 以下函数用于文件/Archive 读写，因序列化功能暂不支持，保留原始实现为注释。
/*
int RangeData::write_file_header(std::ostream& ofs, LODType lod) const
{
	// TODO: 序列化相关功能暂不实现
	return 0;
}
int RangeData::write_file_data(std::ostream& ofs) const
{
	// TODO: 序列化相关功能暂不实现
	return 0;
}
int RangeData::read_file_header(std::istream& ifs)
{
	// TODO: 序列化相关功能暂不实现
	return 0;
}
int RangeData::read_file_data(std::istream& ifs)
{
	// TODO: 序列化相关功能暂不实现
	return 0;
}
int RangeData::write_level_header(std::ostream& ofs, LODType lod, size_t level) const
{
	// TODO: 序列化相关功能暂不实现
	return 0;
}
int RangeData::read_level_header(std::istream& ifs)
{
	// TODO: 序列化相关功能暂不实现
	return 0;
}

void RangeData::read_archive(ReadAble& is)
{
	// TODO: 序列化相关功能暂不实现
}
void RangeData::write_archive(WriteAble& os) const
{
	// TODO: 序列化相关功能暂不实现
}
void RangeData::get_archive_version(ReadAble& is, char& major, char& minor)
{
	// TODO: 序列化相关功能暂不实现
	major = minor = 0;
}
void RangeData::get_archive_info(ReadAble& is, RangeDataArchiveInfo& info)
{
	// TODO: 序列化相关功能暂不实现
}
void RangeData::write_archive_plain(WriteAble& os, unsigned long long& ref_pos, unsigned long long& rt_pos) const
{
	// TODO: 序列化相关功能暂不实现
}
void RangeData::read_archive_plain(ReadAble& is)
{
	// TODO: 序列化相关功能暂不实现
}
void RangeData::read_archive_v43(ReadAble& is, int sample_level)
{
	// TODO: 序列化相关功能暂不实现
}
void RangeData::set_write_full(bool v)
{
	// TODO: 序列化相关功能暂不实现
}
int RangeData::read_archive_full(ReadAble& is)
{
	// TODO: 序列化相关功能暂不实现
	return 0;
}
bool RangeData::write_archive_full(WriteAble& os) const
{
	// TODO: 序列化相关功能暂不实现
	return false;
}
int RangeData::swap_in_data_old()
{
	// TODO: 序列化相关功能暂不实现
	return 0;
}
void RangeData::read_archive_v30(ReadAble& is)
{
	// TODO: 序列化相关功能暂不实现
}
void RangeData::read_archive_v40(ReadAble& is, int sample_level)
{
	// TODO: 序列化相关功能暂不实现
}
void RangeData::read_archive_v41(ReadAble& is, int sample_level)
{
	// TODO: 序列化相关功能暂不实现
}
void RangeData::read_archive_v42(ReadAble& is, int sample_level)
{
	// TODO: 序列化相关功能暂不实现
}
void RangeData::read_archive_plain_v40(ReadAble& is)
{
	// TODO: 序列化相关功能暂不实现
}
void RangeData::read_archive_plain_v41(ReadAble& is)
{
	// TODO: 序列化相关功能暂不实现
}
void RangeData::read_archive_plain_v42(ReadAble& is)
{
	// TODO: 序列化相关功能暂不实现
}

void RefPtsData::read_archive(ReadAble& is)
{
	// TODO: 序列化相关功能暂不实现
}
void RefPtsData::write_archive(WriteAble& os) const
{
	// TODO: 序列化相关功能暂不实现
}
*/

int PointImage_convert_to_RangeData(const PointImage& i, RangeData& rge)
{
	rge.clear();
	rge.set_size(i.get_image_height(), i.get_image_width());

	// Copy Cloud data
	rge.set_vCoords(i.get_vCoords());
	if (i.is_enable_vNormal()) {
		rge.enable_vNormal();
		rge.set_vNrvs(i.get_vNrvs());
	}
	if (i.is_enable_vColor()) {
		rge.enable_vColor();
		rge.set_vColors(i.get_vColors());
	}
	if (i.is_enable_vFlag()) {
		rge.enable_vFlag();
		rge.set_vFlags(i.get_vFlags());
	}

	// Copy UVs
	std::vector<RangeData::UVCoord> uvs;
	uvs.reserve(i.get_vn());
	for (int y = 0; y < i.get_image_height(); ++y) {
		for (int x = 0; x < i.get_image_width(); ++x) {
			uvs.emplace_back(y, x);
		}
	}
	rge.set_vUVs(uvs);

	// Copy RigidMatrix
	rge.set_rigidMatrix(i.get_rt());

	// Copy Camera Params
	auto cam = i.get_camPar();
	rge.set_camera_param(cam.get_fx(), cam.get_fy(), cam.get_cx(), cam.get_cy());

	// Sample distance
	rge.set_sampleDist(i.get_sampleX());

	return 1;
}

int RangeImage_convert_to_RangeData(const RangeImage& i, RangeData& rge)
{
	rge.clear();
	rge.set_size(i.get_height(), i.get_width());

	// Copy Cloud data
	rge.set_vCoords(i.get_vCoords());
	if (i.is_enable_vNormal()) {
		rge.enable_vNormal();
		rge.set_vNrvs(i.get_vNrvs());
	}
	if (i.is_enable_vColor()) {
		rge.enable_vColor();
		rge.set_vColors(i.get_vColors());
	}
	if (i.is_enable_vFlag()) {
		rge.enable_vFlag();
		rge.set_vFlags(i.get_vFlags());
	}

	// Copy UVs
	const auto& srcUVs = i.get_vUVs();
	std::vector<RangeData::UVCoord> dstUVs;
	dstUVs.reserve(srcUVs.size());
	for (const auto& uv : srcUVs) {
		dstUVs.emplace_back(uv.u, uv.v);
	}
	rge.set_vUVs(dstUVs);

	// Copy RigidMatrix
	rge.set_rigidMatrix(i.get_rigidMatrix());

	// Copy Camera Params
	auto cam = i.get_cameraInParam();
	rge.set_camera_param(cam.get_fx(), cam.get_fy(), cam.get_cx(), cam.get_cy());

	// Copy RefPts
	if (i.is_has_refPts()) {
		rge.set_refPts(i.get_refPts());
	}

	return 1;
}