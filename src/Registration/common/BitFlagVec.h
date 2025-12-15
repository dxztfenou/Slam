/***************************************************
* 用来替代std::vector<bool>。出于性能考虑
***************************************************/
#ifndef ALGORITHM_COMMON_BIT_FLAG_VEC_H
#define ALGORITHM_COMMON_BIT_FLAG_VEC_H

#include "../memory/MemFunc.h"
#include <stdint.h>
#include "Traits.h"

class BitFlagVec
{
public:
	typedef uint32_t Value;//must be one of unsigned int
	BitFlagVec() = default;
	BitFlagVec(const BitFlagVec& other) = default;
	BitFlagVec& operator=(const BitFlagVec& other) = default;
	
	//todo 当vs2013不再使用时，使用=default
	BitFlagVec(BitFlagVec&& other);
	BitFlagVec& operator=(BitFlagVec&& other);

	// added for debug archive trace
	void read_archive(ReadAble& is);
	void write_archive(WriteAble& os) const;

	bool operator[](unsigned long long pos) const { return flag(pos); }

	bool resize(unsigned long long num, bool newUseZero = false);
	bool set_flag(unsigned long long pos, bool flag);
	bool flag(unsigned long long pos) const;
	const sn_vector<uint32_t>& raw_data() const { return _buf; }
	sn_vector<uint32_t>& ref_raw_data() { return _buf; }
	unsigned long long size() const { return _sz; }
	bool assign(unsigned long long num, bool v);

	void clear() { _sz = 0; }

private:
	sn_vector<uint32_t> _buf;
	unsigned long long _sz = 0;
};

inline BitFlagVec::BitFlagVec(BitFlagVec&& other)
{
	*this = std::move(other);
	return;
}

inline BitFlagVec& BitFlagVec::operator=(BitFlagVec&& other)
{
	_buf = std::move(other._buf);
	_sz = other._sz;
	other._sz = 0;
	return *this;
}

inline bool BitFlagVec::resize(unsigned long long num, bool newUseZero)
{
	if (num < _sz)
	{
		_sz = num;
		return true;
	}
	auto dim = (num + 31) / 32;
	auto lastSize = _buf.size();
	_buf.resize(dim);
	if (_buf.size() != dim)
	{
		clear();
		return false;
	}
	if(newUseZero)
	{
		for (auto k = lastSize; k < _buf.size(); ++k)
			_buf[k] = 0;
	}
	_sz = num;
	return true;
}

inline bool BitFlagVec::set_flag(unsigned long long pos, bool flag)
{
	if (pos >= _sz)
	{
		//printf("BitFlagVec::set_flag fatal error\n");
		return false;
	}
	auto& d = _buf[pos / 32];
	if (flag)
		d |= 1ull << (pos % 32);
	else
		d &= ~(1ull << (pos % 32));

	return true;
}

inline bool BitFlagVec::flag(unsigned long long pos) const
{
	if (pos >= _sz)
	{
		//printf("BitFlagVec::set_flag fatal error\n");
		return false;
	}
	auto& d = _buf[pos / 32];
	return d & (1ull << (pos % 32));
}

inline bool BitFlagVec::assign(unsigned long long num, bool v)
{
	if (!resize(num))
		return false;
	int iv = 0;
	if (v)
		iv = 255;
	std::memset(_buf.data(), iv, _buf.size() * sizeof(Value));
	return true;
}

#endif
