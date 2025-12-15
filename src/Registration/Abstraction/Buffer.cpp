#include "Buffer.h"

namespace Registration
{
	std::vector<std::shared_ptr<BaseBuf>> Buffer::datas() const
	{
		return _buffer;
	}

	void Buffer::clear()
	{
		_buffer.clear();
	}

	bool Buffer::clear(int id)
	{
		for (auto& buf : _buffer)
			buf->clear(id);
		return true;
	}

	Buffer* Buffer::deep_copy()
	{
		Buffer* other = new Buffer();
		for(auto& t : this->_buffer)
		{
			other->_buffer.push_back(std::shared_ptr<BaseBuf>(t->deep_copy()));
		}
		return other;
	}

	void Buffer::add_buffer(BaseBuf* p)
	{
		_buffer.push_back(PTR(p));
	}

}
