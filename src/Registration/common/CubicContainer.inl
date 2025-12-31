#ifndef ALGORITHM_CUBIC_CONTAINER_INH
#define ALGORITHM_CUBIC_CONTAINER_INH
#include "memory.h"

	inline std::vector<CubinIndex_t> CubinIndex_t::six_neighbor() const
	{
		return{ CubinIndex_t(id1 - 1, id2, id3),
			CubinIndex_t(id1 + 1, id2, id3),
			CubinIndex_t(id1, id2 - 1, id3),
			CubinIndex_t(id1, id2 + 1, id3),
			CubinIndex_t(id1, id2, id3 - 1),
			CubinIndex_t(id1, id2, id3 + 1)};
	}

	inline std::vector<CubinIndex_t> CubinIndex_t::twenty_six_neighbor() const
	{
		return{ CubinIndex_t(id1 - 1, id2, id3),
			CubinIndex_t(id1 + 1, id2, id3),
			CubinIndex_t(id1, id2 - 1, id3),
			CubinIndex_t(id1, id2 + 1, id3),
			CubinIndex_t(id1, id2, id3 - 1),
			CubinIndex_t(id1, id2, id3 + 1),

			CubinIndex_t(id1 + 1, id2 + 1, id3),
			CubinIndex_t(id1 + 1, id2 - 1, id3),
			CubinIndex_t(id1 - 1, id2 + 1, id3),
			CubinIndex_t(id1 - 1, id2 - 1, id3),
			CubinIndex_t(id1, id2 + 1, id3 + 1),
			CubinIndex_t(id1, id2 + 1, id3 - 1),
			CubinIndex_t(id1, id2 - 1, id3 + 1),
			CubinIndex_t(id1, id2 - 1, id3 - 1),
			CubinIndex_t(id1 + 1, id2, id3 + 1),
			CubinIndex_t(id1 + 1, id2, id3 - 1),
			CubinIndex_t(id1 - 1, id2, id3 + 1),
			CubinIndex_t(id1 - 1, id2, id3 - 1),

			CubinIndex_t(id1 + 1, id2 + 1, id3 + 1),
			CubinIndex_t(id1 + 1, id2 + 1, id3 - 1),
			CubinIndex_t(id1 + 1, id2 - 1, id3 + 1),
			CubinIndex_t(id1 + 1, id2 - 1, id3 - 1),
			CubinIndex_t(id1 - 1, id2 + 1, id3 + 1),
			CubinIndex_t(id1 - 1, id2 + 1, id3 - 1),
			CubinIndex_t(id1 - 1, id2 - 1, id3 + 1),
			CubinIndex_t(id1 - 1, id2 - 1, id3 - 1)
		};
	}

	template <typename Value, typename DataScalar, bool check>
	CubinContainer_FixedElement_NoIndex<Value, DataScalar, check>::~CubinContainer_FixedElement_NoIndex()
	{

	}
	template <typename Value, typename DataScalar, bool check>
	CubinContainerError_e CubinContainer_FixedElement_NoIndex<Value, DataScalar, check>::initialize(DataScalar minX, DataScalar minY, DataScalar minZ, DataScalar maxX, DataScalar maxY, DataScalar maxZ, DataScalar dim, uint64_t LimitMemory)
	{
		if (maxX< minX || maxY < minY || maxZ < minZ)
		{
			return CubinContainerError_e::ILLEGAL_INPUT;
		}
		auto dx = maxX - minX;
		auto dy = maxY - minY;
		auto dz = maxZ - minZ;
		if (dim <= 0)
		{
			return  CubinContainerError_e::ILLEGAL_INPUT;
		}
		uint64_t t1 = uint64_t(dx / dim + 1);
		uint64_t t2 = uint64_t(dy / dim + 1);
		uint64_t t3 = uint64_t(dz / dim + 1);
		auto total = t1 * t2 * t3;
		if (LimitMemory > 0)
		{
			if (total * value_type_size() >= LimitMemory)
			{
				return CubinContainerError_e::LIMIT_SIZE_REACHED;
			}
		}
		//m_data.clear();
		m_data.resize(total);
		if (m_data.size() != total)
		{
			return CubinContainerError_e::NOT_ENOUGH_MEMORY;
		}
		m_sz.id1 = t1;
		m_sz.id2 = t2;
		m_sz.id3 = t3;
		m_dataSize = total;
		m_min[0] = minX;
		m_min[1] = minY;
		m_min[2] = minZ;
		m_max[0] = maxX;
		m_max[1] = maxY;
		m_max[2] = maxZ;
		m_dim = dim;
		m_rDim = DataScalar(1.0) / dim;
		return CubinContainerError_e::SUCCESS;
	}

	template <typename Value, typename DataScalar, bool check>
	CubinContainerError_e CubinContainer_FixedElement_NoIndex<Value, DataScalar, check>::initialize(const DataScalar* minP, const DataScalar* maxP, DataScalar dim, uint64_t LimitMemory)
	{
		return initialize(minP[0], minP[1], minP[2], maxP[0], maxP[1], maxP[2], dim, LimitMemory);
	}

	template <typename Value, typename DataScalar, bool check>
	Value* CubinContainer_FixedElement_NoIndex<Value, DataScalar, check>::data_pointer()
	{
		if (m_data.size() > 0)
			return &m_data.front();
		return nullptr;
	}
	template <typename Value, typename DataScalar, bool check>
	const Value* CubinContainer_FixedElement_NoIndex<Value, DataScalar, check>::const_data_pointer() const
	{
		if (m_data.size() > 0)
			return &m_data.front();
		return nullptr;
	}
	template <typename Value, typename DataScalar, bool check>
	uint64_t CubinContainer_FixedElement_NoIndex<Value, DataScalar, check>::data_size() const
	{
		return m_dataSize;
	}
	template <typename Value, typename DataScalar, bool check>
	Value* CubinContainer_FixedElement_NoIndex<Value, DataScalar, check>::get_data(CubinIndex_t index)
	{
		auto idx = index.id1 * m_sz.id2 * m_sz.id3 + index.id2 * m_sz.id3 + index.id3;
		if (!check)
		{
			return &m_data[idx];
		}
		if (m_data.empty())
			return nullptr;
		if (index.id1 >= m_sz.id1 || index.id2 >= m_sz.id2 || index.id3 >= m_sz.id3)
		{
			return nullptr;
		}
		return &m_data[idx];
	}
	template <typename Value, typename DataScalar, bool check>
	const Value* CubinContainer_FixedElement_NoIndex<Value, DataScalar, check>::get_data(CubinIndex_t index) const
	{
		auto idx = index.id1 * m_sz.id2 * m_sz.id3 + index.id2 * m_sz.id3 + index.id3;
		if (!check)
		{
			return &m_data[idx];
		}
		if (m_data.empty())
			return nullptr;
		if (index.id1 >= m_sz.id1 || index.id2 >= m_sz.id2 || index.id3 >= m_sz.id3)
		{
			return nullptr;
		}
		return &m_data[idx];
	}
	template <typename Value, typename DataScalar, bool check>
	Value* CubinContainer_FixedElement_NoIndex<Value, DataScalar, check>::get_data(uint64_t idx)
	{
		if (!check)
			return &m_data[idx];
		if (idx >= m_dataSize)
			return nullptr;
		return &m_data[idx];
	}
	template <typename Value, typename DataScalar, bool check>
	const Value* CubinContainer_FixedElement_NoIndex<Value, DataScalar, check>::get_data(uint64_t idx) const
	{
		if (!check)
			return &m_data[idx];
		if (idx >= m_dataSize)
			return nullptr;
		return &m_data[idx];
	}
	template <typename Value, typename DataScalar, bool check>
	Value* CubinContainer_FixedElement_NoIndex<Value, DataScalar, check>::get_data(DataScalar x, DataScalar y, DataScalar z)
	{
		return get_data(calculate_index(x, y, z));
	}
	template <typename Value, typename DataScalar, bool check>
	const Value* CubinContainer_FixedElement_NoIndex<Value, DataScalar, check>::get_data(DataScalar x, DataScalar y, DataScalar z) const
	{
		return get_data(calculate_index(x, y, z));
	}

	template <typename Value, typename DataScalar, bool check>
	bool CubinContainer_FixedElement_NoIndex<Value, DataScalar, check>::is_valid_idx(CubinIndex_t index) const
	{
		if (index.id1 >= m_sz.id1 || index.id2 >= m_sz.id2 || index.id3 >= m_sz.id3)
		{
			return false;
		}
		return true;
	}

	template <typename Value, typename DataScalar, bool check>
	bool CubinContainer_FixedElement_NoIndex<Value, DataScalar, check>::calculate_center(CubinIndex_t index, DataScalar& x, DataScalar& y, DataScalar& z) const
	{
		if (check)
		{
			if (!is_valid_idx(index))
				return false;
		}
		
		x = (index.id1 + DataScalar(0.5)) * m_dim + m_min[0];
		y = (index.id2 + DataScalar(0.5)) * m_dim + m_min[1];
		z = (index.id3 + DataScalar(0.5)) * m_dim + m_min[2];

		return true;
	}

	template <typename Value, typename DataScalar, bool check>
	CubinIndex_t CubinContainer_FixedElement_NoIndex<Value, DataScalar, check>::calculate_index(DataScalar x, DataScalar y, DataScalar z) const
	{
		if (x < m_min[0] || y < m_min[1] || z < m_min[2])
			return m_sz;//unvalid index
		uint64_t id1 = uint64_t((x - m_min[0]) * m_rDim);
		uint64_t id2 = uint64_t((y - m_min[1]) * m_rDim);
		uint64_t id3 = uint64_t((z - m_min[2]) * m_rDim);
		return CubinIndex_t(id1, id2, id3);
	}

	template <typename Value, typename DataScalar, bool check>
	CubinIndex_t CubinContainer_FixedElement_NoIndex<Value, DataScalar, check>::calculate_index(const DataScalar* p) const
	{
		return calculate_index(p[0], p[1], p[2]);
	}

	template <typename Value, typename DataScalar, bool check>
	CubinIndex_t CubinContainer_FixedElement_NoIndex<Value, DataScalar, check>::calculate_index(uint64_t idx) const
	{
		CubinIndex_t ret;
		if (check)
		{
			if (idx >= m_dataSize)
				return m_sz;
		}
		ret.id1 = idx / m_sz.id2 / m_sz.id3;
		ret.id2 = (idx - ret.id1 * m_sz.id2 * m_sz.id3) / m_sz.id3;
		ret.id3 = idx % m_sz.id3;
		return ret;
	}

	template <typename Value, typename DataScalar, bool check>
	uint64_t CubinContainer_FixedElement_NoIndex<Value, DataScalar, check>::to_idx(CubinIndex_t index) const
	{
		auto idx = index.id1 * m_sz.id2 * m_sz.id3 + index.id2 * m_sz.id3 + index.id3;
		if (!check)
		{
			return idx;
		}
		if (index.id1 >= m_sz.id1 || index.id2 >= m_sz.id2 || index.id3 >= m_sz.id3)
		{
			return m_dataSize;
		}
		return idx;
	}

	template <typename Value, typename DataScalar, bool check>
	CubinIndexCalculator<DataScalar> CubinContainer_FixedElement_NoIndex<Value, DataScalar, check>::get_index_calculator() const
	{
		return CubinIndexCalculator<DataScalar>(m_sz, m_min, m_rDim);
	}

	template <typename Value, typename DataScalar, bool check>
	void CubinContainer_FixedElement_NoIndex<Value, DataScalar, check>::set_zero()
	{
		if (m_data.empty())
			return;
		memset(&m_data.front(), 0, value_type_size() * m_dataSize);
	}
	template <typename Value, typename DataScalar, bool check>
	void CubinContainer_FixedElement_NoIndex<Value, DataScalar, check>::release()
	{
		std::vector<Value> tmp;
		std::swap(tmp, m_data);
		m_dataSize = 0;
		m_sz = CubinSize_t();
	}
	template <typename Value, typename DataScalar, bool check>
	uint64_t CubinContainer_FixedElement_NoIndex<Value, DataScalar, check>::value_type_size()
	{
		return sizeof(Value);
	}


	template <typename DataScalar, bool check>
	CubinContainer_FixedElement_NoIndex<bool, DataScalar, check>::~CubinContainer_FixedElement_NoIndex()
	{

	}

	template <typename DataScalar, bool check>
	CubinContainerError_e CubinContainer_FixedElement_NoIndex<bool, DataScalar, check>::initialize(DataScalar minX, DataScalar minY, DataScalar minZ, DataScalar maxX, DataScalar maxY, DataScalar maxZ, DataScalar dim, uint64_t LimitMemory)
	{
		if (maxX< minX || maxY < minY || maxZ < minZ)
		{
			return CubinContainerError_e::ILLEGAL_INPUT;
		}
		auto dx = maxX - minX;
		auto dy = maxY - minY;
		auto dz = maxZ - minZ;
		if (dim <= 0)
		{
			return  CubinContainerError_e::ILLEGAL_INPUT;
		}
		uint64_t t1 = dx / dim + 1;
		uint64_t t2 = dy / dim + 1;
		uint64_t t3 = dz / dim + 1;
		auto total = t1 * t2 * t3;
		if (LimitMemory > 0)
		{
			if (total / 8 >= LimitMemory)
			{
				return CubinContainerError_e::LIMIT_SIZE_REACHED;
			}
		}
		auto sz = total / 8 + 1;
		m_data.resize(sz);
		if (m_data.size() != sz)
		{
			return CubinContainerError_e::NOT_ENOUGH_MEMORY;
		}
		m_sz.id1 = t1;
		m_sz.id2 = t2;
		m_sz.id3 = t3;
		m_dataSize = total;
		m_min[0] = minX;
		m_min[1] = minY;
		m_min[2] = minZ;
		m_max[0] = maxX;
		m_max[1] = maxY;
		m_max[2] = maxZ;
		m_dim = dim;
		m_rDim = 1.0 / dim;
		return CubinContainerError_e::SUCCESS;
	}

	template <typename DataScalar, bool check>
	CubinContainerError_e CubinContainer_FixedElement_NoIndex<bool, DataScalar, check>::initialize(const DataScalar* minP, const DataScalar* maxP, DataScalar dim, uint64_t LimitMemory)
	{
		return initialize(minP[0], minP[1], minP[2], maxP[0], maxP[1], maxP[2], dim, LimitMemory);
	}

	template <typename DataScalar, bool check>
	uint64_t CubinContainer_FixedElement_NoIndex<bool, DataScalar, check>::data_size() const
	{
		return m_dataSize;
	}

	template <typename DataScalar, bool check>
	bool CubinContainer_FixedElement_NoIndex<bool, DataScalar, check>::get_data(CubinIndex_t index) const
	{
		auto idx = index.id1 * m_sz.id2 * m_sz.id3 + index.id2 * m_sz.id3 + index.id3;
		if (!check)
		{
			return m_data[idx / 8] & (1 << (idx % 8));
		}
		if (m_data.empty())
			return false;
		if (index.id1 >= m_sz.id1 || index.id2 >= m_sz.id2 || index.id3 >= m_sz.id3)
		{
			return false;
		}
		return m_data[idx / 8] & (1 << (idx % 8));
	}

	template <typename DataScalar, bool check>
	bool CubinContainer_FixedElement_NoIndex<bool, DataScalar, check>::get_data(uint64_t idx) const
	{
		if (!check)
			return m_data[idx / 8] & (1 << (idx % 8));
		if (idx >= m_dataSize)
			return false;
		return m_data[idx / 8] & (1 << (idx % 8));
	}

	template <typename DataScalar, bool check>
	bool CubinContainer_FixedElement_NoIndex<bool, DataScalar, check>::get_data(DataScalar x, DataScalar y, DataScalar z) const
	{
		return get_data(calculate_index(x, y, z));
	}

	template <typename DataScalar, bool check>
	void CubinContainer_FixedElement_NoIndex<bool, DataScalar, check>::set_data(CubinIndex_t index, bool b)
	{
		auto idx = index.id1 * m_sz.id2 * m_sz.id3 + index.id2 * m_sz.id3 + index.id3;
		if (!check)
		{
			char& c = m_data[idx / 8];
			if (b)
				c = c | (1 << (idx % 8));
			else
				c = c & (! (1 << (idx % 8)));
			return;
		}
		if (m_data.empty())
			return;
		if (index.id1 >= m_sz.id1 || index.id2 >= m_sz.id2 || index.id3 >= m_sz.id3)
		{
			return;
		}
		char& c = m_data[idx / 8];
		if (b)
			c = c | (1 << (idx % 8));
		else
			c = c & (!(1 << (idx % 8)));
	}

	template <typename DataScalar, bool check>
	void CubinContainer_FixedElement_NoIndex<bool, DataScalar, check>::set_data(uint64_t idx, bool b)
	{
		if (!check)
		{
			char& c = m_data[idx / 8];
			if (b)
				c = c | (1 << (idx % 8));
			else
				c = c & (!(1 << (idx % 8)));
			return;
		}
		if (idx >= m_dataSize)
			return;
		char& c = m_data[idx / 8];
		if (b)
			c = c | (1 << (idx % 8));
		else
			c = c & (!(1 << (idx % 8)));
	}

	template <typename DataScalar, bool check>
	void CubinContainer_FixedElement_NoIndex<bool, DataScalar, check>::set_data(DataScalar x, DataScalar y, DataScalar z, bool b)
	{
		set_data(calculate_index(x, y, z));
	}

	template <typename DataScalar, bool check>
	bool CubinContainer_FixedElement_NoIndex<bool, DataScalar, check>::is_valid_idx(CubinIndex_t index) const
	{
		if (index.id1 >= m_sz.id1 || index.id2 >= m_sz.id2 || index.id3 >= m_sz.id3)
		{
			return false;
		}
		return true;
	}

	template <typename DataScalar, bool check>
	bool CubinContainer_FixedElement_NoIndex<bool, DataScalar, check>::calculate_center(CubinIndex_t index, DataScalar& x, DataScalar& y, DataScalar& z) const
	{
		if (check)
		{
			if (!is_valid_idx(index))
				return false;
		}

		x = (index.id1 + DataScalar(0.5)) * m_dim + m_min[0];
		y = (index.id2 + DataScalar(0.5)) * m_dim + m_min[1];
		z = (index.id3 + DataScalar(0.5)) * m_dim + m_min[2];

		return true;
	}

	template <typename DataScalar, bool check>
	CubinIndex_t CubinContainer_FixedElement_NoIndex<bool, DataScalar, check>::calculate_index(DataScalar x, DataScalar y, DataScalar z) const
	{
		if (x < m_min[0] || y < m_min[1] || z < m_min[2])
			return m_sz;//unvalid index
		uint64_t id1 = (x - m_min[0]) * m_rDim;
		uint64_t id2 = (y - m_min[1]) * m_rDim;
		uint64_t id3 = (z - m_min[2]) * m_rDim;
		return CubinIndex_t(id1, id2, id3);
	}

	template <typename DataScalar, bool check>
	CubinIndex_t CubinContainer_FixedElement_NoIndex<bool, DataScalar, check>::calculate_index(const DataScalar* p) const
	{
		return calculate_index(p[0], p[1], p[2]);
	}

	template <typename DataScalar, bool check>
	CubinIndex_t CubinContainer_FixedElement_NoIndex<bool, DataScalar, check>::calculate_index(uint64_t idx) const
	{
		CubinIndex_t ret;
		if (check)
		{
			if (idx >= m_dataSize)
				return m_sz;
		}
		ret.id1 = idx / m_sz.id2 / m_sz.id3;
		ret.id2 = (idx - ret.id1 * m_sz.id2 * m_sz.id3) / m_sz.id3;
		ret.id3 = idx % m_sz.id3;
		return ret;
	}

	template <typename DataScalar, bool check>
	uint64_t CubinContainer_FixedElement_NoIndex<bool, DataScalar, check>::to_idx(CubinIndex_t index) const
	{
		auto idx = index.id1 * m_sz.id2 * m_sz.id3 + index.id2 * m_sz.id3 + index.id3;
		if (!check)
		{
			return idx;
		}
		if (index.id1 >= m_sz.id1 || index.id2 >= m_sz.id2 || index.id3 >= m_sz.id3)
		{
			return m_dataSize;
		}
		return idx;
	}
	template <typename DataScalar, bool check>
	CubinIndexCalculator<DataScalar> CubinContainer_FixedElement_NoIndex<bool, DataScalar, check>::get_index_calculator() const
	{
		return CubinIndexCalculator<DataScalar>(m_sz, m_min, m_rDim);
	}

	template <typename DataScalar, bool check>
	void CubinContainer_FixedElement_NoIndex<bool, DataScalar, check>::set_zero()
	{
		if (m_data.empty())
			return;
		memset(&m_data[0], 0, m_data.size());
	}

	template <typename DataScalar, bool check>
	void CubinContainer_FixedElement_NoIndex<bool, DataScalar, check>::release()
	{
		std::vector<char> tmp;
		std::swap(tmp, m_data);
		m_dataSize = 0;
		m_sz = CubinSize_t();
	}

	template <typename DataScalar>
	CubinIndexCalculator<DataScalar>::CubinIndexCalculator(CubinSize_t sz, const DataScalar* pmin, DataScalar rDim)
		:m_sz(sz), m_rDim(rDim)
	{
		m_dim = 1.0 / m_rDim;
		for (int i = 0; i < 3; ++i)
			m_min[i] = pmin[i];
		m_dataSize = m_sz.id1 * m_sz.id2 * m_sz.id3;
	}

	template <typename DataScalar>
	CubinIndexCalculator<DataScalar>::CubinIndexCalculator(const DataScalar* pmin, const DataScalar* pMax, DataScalar r)
	{
		auto maxX = pMax[0];
		auto maxY = pMax[1];
		auto maxZ = pMax[2];
		auto minX = pmin[0];
		auto minY = pmin[1];
		auto minZ = pmin[2];
		if (maxX < minX || maxY < minY || maxZ < minZ)
		{
			m_dim = m_rDim = 1.0;
			m_dataSize = 0;
			m_sz.id1 = m_sz.id2 = m_sz.id3 = 0;
			for (int i = 0; i < 3; ++i)
				m_min[i] = pmin[i];
			return;
		}
		auto dx = maxX - minX;
		auto dy = maxY - minY;
		auto dz = maxZ - minZ;
		if (r <= 0)
		{
			m_dim = m_rDim = 1.0;
			m_dataSize = 0;
			m_sz.id1 = m_sz.id2 = m_sz.id3 = 0;
			for (int i = 0; i < 3; ++i)
				m_min[i] = pmin[i];
			return;
		}
		uint64_t t1 = static_cast<uint64_t>(dx / r) + 1;
		uint64_t t2 = static_cast<uint64_t>(dy / r) + 1;
		uint64_t t3 = static_cast<uint64_t>(dz / r) + 1;
		auto total = t1 * t2 * t3;

		m_sz.id1 = t1;
		m_sz.id2 = t2;
		m_sz.id3 = t3;

		m_dim = r;
		m_rDim = DataScalar(1.0) / r;
		for (int i = 0; i < 3; ++i)
			m_min[i] = pmin[i];
		m_dataSize = m_sz.id1 * m_sz.id2 * m_sz.id3;
	}

	template <typename DataScalar>
	bool CubinIndexCalculator<DataScalar>::calculate_center(CubinIndex_t index, DataScalar& x, DataScalar& y, DataScalar& z) const
	{
		{
			if (!is_valid_idx(index))
				return false;
		}

		x = (index.id1 + DataScalar(0.5)) * m_dim + m_min[0];
		y = (index.id2 + DataScalar(0.5)) * m_dim + m_min[1];
		z = (index.id3 + DataScalar(0.5)) * m_dim + m_min[2];

		return true;
	}

	template <typename DataScalar>
	bool CubinIndexCalculator<DataScalar>::calculate_center(CubinIndex_t index, DataScalar* p) const
	{
		return calculate_center(index, p[0], p[1], p[2]);
	}


	//id转换
	template <typename DataScalar>
	CubinIndex_t CubinIndexCalculator<DataScalar>::calculate_index(DataScalar x, DataScalar y, DataScalar z) const
	{
		if (x < m_min[0] || y < m_min[1] || z < m_min[2])
			return m_sz;//unvalid index
		uint64_t id1 = static_cast<uint64_t>((x - m_min[0]) * m_rDim);
		uint64_t id2 = static_cast<uint64_t>((y - m_min[1]) * m_rDim);
		uint64_t id3 = static_cast<uint64_t>((z - m_min[2]) * m_rDim);
		return CubinIndex_t(id1, id2, id3);
	}
	template <typename DataScalar>
	CubinIndex_t CubinIndexCalculator<DataScalar>::calculate_index(const DataScalar* p) const
	{
		return calculate_index(p[0], p[1], p[2]);
	}
	template <typename DataScalar>
	CubinIndex_t CubinIndexCalculator<DataScalar>::calculate_index(uint64_t idx) const
	{
		CubinIndex_t ret;
		{
			if (idx >= m_dataSize)
				return m_sz;
		}
		ret.id1 = idx / m_sz.id2 / m_sz.id3;
		ret.id2 = (idx - ret.id1 * m_sz.id2 * m_sz.id3) / m_sz.id3;
		ret.id3 = idx % m_sz.id3;
		return ret;
	}

	template <typename DataScalar>
	uint64_t CubinIndexCalculator<DataScalar>::calculate_index(const DataScalar* v, int idx) const
	{
		if (v[idx] < m_min[idx])
			return (&m_sz.id1)[idx];//unvalid index
		auto id = uint64_t((v[idx] - m_min[idx]) * m_rDim);
		return id;
	}

	template <typename DataScalar>
	uint64_t CubinIndexCalculator<DataScalar>::to_idx(CubinIndex_t index) const
	{
		auto idx = index.id1 * m_sz.id2 * m_sz.id3 + index.id2 * m_sz.id3 + index.id3;
		if (index.id1 >= m_sz.id1 || index.id2 >= m_sz.id2 || index.id3 >= m_sz.id3)
		{
			return m_dataSize;
		}
		return idx;
	}
	template <typename DataScalar>
	uint64_t CubinIndexCalculator<DataScalar>::xy_id(CubinIndex_t index) const
	{
		auto idx = index.id1 * m_sz.id2 + index.id2;
		if (index.id1 >= m_sz.id1 || index.id2 >= m_sz.id2)
		{
			return m_dataSize;
		}
		return idx;
	}
	template <typename DataScalar>
	bool CubinIndexCalculator<DataScalar>::is_valid_idx(CubinIndex_t index) const
	{
		if (index.id1 >= m_sz.id1 || index.id2 >= m_sz.id2 || index.id3 >= m_sz.id3)
		{
			return false;
		}
		return true;
	}

#endif
