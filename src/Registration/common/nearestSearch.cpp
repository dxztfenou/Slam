#include "nearestSearch.h"
#include "Traits.h"
#include <algorithm>
#include <cstring>

namespace Sn3DAlgorithm
{
	/////////////////////////////////////////UVSearch 构造函数和析构函数
	UVSearch::UVSearch(const size_t h, const size_t w, size_t pad)
		: _valid(false), _h(h), _w(w), _pad(pad)
	{
		if (_h > 0 && _w > 0)
		{
			_uvMap = Eigen::MatrixXi::Constant(static_cast<int>(_h + 2 * _pad), static_cast<int>(_w + 2 * _pad), -1);
		}
	}

	UVSearch::~UVSearch()
	{
		// 析构函数，使用默认实现即可
	}

	/////////////////////////////////////////UVSearch 成员函数实现
	void UVSearch::set_size(const size_t h, const size_t w, const size_t pad)
	{
		_h = h;
		_w = w;
		_pad = pad;
		_valid = false;

		if (_h > 0 && _w > 0)
		{
			_uvMap = Eigen::MatrixXi::Constant(static_cast<int>(_h + 2 * _pad), static_cast<int>(_w + 2 * _pad), -1);
		}
		else
		{
			_uvMap = Eigen::MatrixXi();
		}
	}

	bool UVSearch::create_map()
	{
		if (_h == 0 || _w == 0 || _uvs.empty())
		{
			_valid = false;
			return false;
		}

		// 重置映射表
		_uvMap = Eigen::MatrixXi::Constant(static_cast<int>(_h + 2 * _pad), static_cast<int>(_w + 2 * _pad), -1);

		// 遍历所有顶点，建立 UV 到顶点 ID 的映射
		size_t v_num = _uvs.size() / 2;
		for (size_t vid = 0; vid < v_num; ++vid)
		{
			size_t u = _uvs[vid * 2];
			size_t v = _uvs[vid * 2 + 1];

			// 检查 UV 坐标是否在有效范围内（考虑 pad）
			if (u < _pad || u >= _h + _pad || v < _pad || v >= _w + _pad)
			{
				_valid = false;
				return false;
			}

			// 如果该位置已经有映射，说明有重复的 UV 坐标
			if (_uvMap(static_cast<int>(u), static_cast<int>(v)) >= 0)
			{
				_valid = false;
				return false;
			}

			_uvMap(static_cast<int>(u), static_cast<int>(v)) = static_cast<int>(vid);
		}

		_valid = true;
		return true;
	}

	int UVSearch::build_4nb(Eigen::MatrixXi& neighbor)
	{
		if (!_valid || _h == 0 || _w == 0)
		{
			return -1;
		}

		// 4邻域偏移：上、右、下、左（逆时针）
		int du[4] = { -1, 0, 1, 0 };
		int dv[4] = { 0, 1, 0, -1 };

		// 计算顶点数量
		size_t v_num = _uvs.size() / 2;
		neighbor = Eigen::MatrixXi::Constant(4, static_cast<int>(v_num), -1);

		for (size_t vid = 0; vid < v_num; ++vid)
		{
			size_t u = _uvs[vid * 2];
			size_t v = _uvs[vid * 2 + 1];

			// 检查每个4邻域方向
			for (int nb = 0; nb < 4; ++nb)
			{
				size_t nu = u + du[nb];
				size_t nv = v + dv[nb];

				// 检查是否在有效范围内
				if (nu >= _pad && nu < _h + _pad && nv >= _pad && nv < _w + _pad)
				{
					int nid = _uvMap(static_cast<int>(nu), static_cast<int>(nv));
					if (nid >= 0)
					{
						neighbor(nb, static_cast<int>(vid)) = nid;
					}
				}
			}
		}

		return 0;
	}

	int UVSearch::build_8nb(Eigen::MatrixXi& neighbor)
	{
		if (!_valid || _h == 0 || _w == 0)
		{
			return -1;
		}

		// 8邻域偏移：上、右上、右、右下、下、左下、左、左上（逆时针）
		int du[8] = { -1, -1, 0, 1, 1, 1, 0, -1 };
		int dv[8] = { 0, 1, 1, 1, 0, -1, -1, -1 };

		// 计算顶点数量
		size_t v_num = _uvs.size() / 2;
		neighbor = Eigen::MatrixXi::Constant(8, static_cast<int>(v_num), -1);

		for (size_t vid = 0; vid < v_num; ++vid)
		{
			size_t u = _uvs[vid * 2];
			size_t v = _uvs[vid * 2 + 1];

			// 检查每个8邻域方向
			for (int nb = 0; nb < 8; ++nb)
			{
				size_t nu = u + du[nb];
				size_t nv = v + dv[nb];

				// 检查是否在有效范围内
				if (nu >= _pad && nu < _h + _pad && nv >= _pad && nv < _w + _pad)
				{
					int nid = _uvMap(static_cast<int>(nu), static_cast<int>(nv));
					if (nid >= 0)
					{
						neighbor(nb, static_cast<int>(vid)) = nid;
					}
				}
			}
		}

		return 0;
	}

	int UVSearch::build_cell(Eigen::MatrixXi& cellId)
	{
		if (!_valid || _h == 0 || _w == 0)
		{
			return -1;
		}

		// 计算顶点数量
		size_t v_num = _uvs.size() / 2;
		
		// cell 由四个点组成：(u,v), (u,v+1), (u+1,v+1), (u+1,v)
		// 输出格式：每列代表一个 cell，包含3个点的ID（第4个点就是当前点）
		cellId = Eigen::MatrixXi::Constant(3, static_cast<int>(v_num), -1);

		for (size_t vid = 0; vid < v_num; ++vid)
		{
			size_t u = _uvs[vid * 2];
			size_t v = _uvs[vid * 2 + 1];

			// 检查 cell 的四个顶点是否都存在
			// 当前点：(u, v)
			// 其他三个点：(u, v+1), (u+1, v+1), (u+1, v)
			size_t u1 = u;
			size_t v1 = v + 1;
			size_t u2 = u + 1;
			size_t v2 = v + 1;
			size_t u3 = u + 1;
			size_t v3 = v;

			// 检查所有点是否在有效范围内
			if (u1 >= _pad && u1 < _h + _pad && v1 >= _pad && v1 < _w + _pad &&
				u2 >= _pad && u2 < _h + _pad && v2 >= _pad && v2 < _w + _pad &&
				u3 >= _pad && u3 < _h + _pad && v3 >= _pad && v3 < _w + _pad)
			{
				int id1 = _uvMap(static_cast<int>(u1), static_cast<int>(v1));
				int id2 = _uvMap(static_cast<int>(u2), static_cast<int>(v2));
				int id3 = _uvMap(static_cast<int>(u3), static_cast<int>(v3));

				// 如果所有点都存在，则构建 cell
				if (id1 >= 0 && id2 >= 0 && id3 >= 0)
				{
					cellId(0, static_cast<int>(vid)) = id1;
					cellId(1, static_cast<int>(vid)) = id2;
					cellId(2, static_cast<int>(vid)) = id3;
				}
			}
		}

		return 0;
	}

}//namespace

