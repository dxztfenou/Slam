#ifndef ALGORITHM_REGISTRATION_BUFFER_H
#define ALGORITHM_REGISTRATION_BUFFER_H

#include <common/memory/MemFunc.h>
#include <memory>
#include <RegistrationDefines.h>

namespace Registration
{
	class BaseBuf
	{
	public:
		virtual ~BaseBuf(){}
		virtual void clear(int id) = 0;
		virtual BaseBuf* deep_copy() = 0;
	};
	
	class Buffer
	{
	public:
		typedef std::shared_ptr<BaseBuf> PTR;
		void add_buffer(BaseBuf*);
		template<typename T> T* get_first_buf();
		std::vector<std::shared_ptr<BaseBuf>> datas() const;
		void clear();
		bool clear(int id);
		Buffer* deep_copy();

	private:
		std::vector<std::shared_ptr<BaseBuf>> _buffer;
	};

	template <typename T>
	T* Buffer::get_first_buf()
	{
		for (auto& t : _buffer)
		{
			T* p = dynamic_cast<T*>(t.get());
			if (p)
				return p;
		}
		auto ret = new T();
		_buffer.push_back(std::shared_ptr<BaseBuf>(ret));
		return ret;
	}

}

#endif 
