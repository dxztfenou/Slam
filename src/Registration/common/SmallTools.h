#ifndef ALGORITHM_RAII_HELPER_H
#define ALGORITHM_RAII_HELPER_H

#include <functional>
#include <algorithm>
#include <limits>
#include <memory>

	
	class RAIIHelper
	{
	public:
		RAIIHelper(std::function<void(void)> exitFunc)
		{
			_func = exitFunc;
		}
		RAIIHelper(const RAIIHelper& other) = delete;
		RAIIHelper(RAIIHelper&& other) = delete;
		
		~RAIIHelper() { if (_func) _func(); }

	private:
		std::function<void(void)> _func;
	};

	class IDeleteAble
	{
	public:
		virtual ~IDeleteAble(){}
		template<typename T>T* force_cast() { return reinterpret_cast<T*>(this); }
		template<typename T>const T* force_cast() const { return reinterpret_cast<T*>(this); }
		template<typename T>T* dyn_cast() { return dynamic_cast<T*>(this); }
		template<typename T>const T* dyn_cast() const { return dynamic_cast<T*>(this); }
	};
	template<typename T>
	class DynamicSrcUseIDeleteAble : public IDeleteAble
	{
	public:
		DynamicSrcUseIDeleteAble(T*p): _data(p){}
		~DynamicSrcUseIDeleteAble() { delete _data; }
		T* ptr() { return _data; }
		const T* ptr() const{ return _data; }
	private:
		T* _data = nullptr;
	};
	
	class IArchiveAble: public IDeleteAble
	{
	public:
		// added for debug archive trace
	};

	template<typename  ScalarT>
	void point_cloud_min_max(ScalarT* pmin, ScalarT* pmax, const ScalarT* ps, uint64_t pointSize, uint64_t strideInBytes = 0)
	{
		for (int k = 0; k < 3; ++k)
		{
			pmin[k] = std::numeric_limits<ScalarT>::max();
			pmax[k] = std::numeric_limits<ScalarT>::min();
		}
		if (strideInBytes == 0)
			strideInBytes = sizeof(ScalarT) * 3;
		if (pointSize < 0)
			return;
		const unsigned char* pp = (const unsigned char*)ps;
		for(uint64_t i = 0; i < pointSize; ++i)
		{
			auto cp = (const ScalarT*)(pp + strideInBytes * i);
			for (int k = 0; k < 3; ++k)
			{
				pmin[k] = std::min(cp[k], pmin[k]);
				pmax[k] = std::max(cp[k], pmax[k]);
			}
		}
		return;
	}
	
	template<typename  ScalarT>
	void point3_offset(ScalarT* p, ScalarT off)
	{
		for (int k = 0; k < 3; ++k)
			p[k] += off;
	}

	template<typename  ScalarT>
	void align_to_grid(ScalarT* pmin, ScalarT* pmax, ScalarT r)
	{
		for (int i = 0; i < 3; ++i)
		{
			auto k = pmin[i] / r;
			int ik = (int)k;
			if ((ScalarT)ik > k)
				ik--;
			pmin[i] = ik * r;
		}
		for (int i = 0; i < 3; ++i)
		{
			auto k = pmax[i] / r;
			int ik = (int)k;
			if ((ScalarT)ik < k)
				ik++;
			pmax[i] = ik * r;
		}
		return;
	}
	
	template<typename T>
	void shared_ptr_deep_copy(std::shared_ptr<T>& dst, const std::shared_ptr<T>& src)
	{
		if (!src)
			dst = nullptr;
		else
			dst.reset(new T(*src));
	}
	

#endif
