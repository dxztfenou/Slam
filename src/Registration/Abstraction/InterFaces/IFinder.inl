#include <memory>



// 定义buffer
class FinderBuffer
{
public:
	class Base
	{
	public:
		virtual ~Base(){}
	};
	template<typename T>
	class DataCap : public Base
	{
	public:
		T data;
	};

public:
	FinderBuffer(){}
	virtual ~FinderBuffer(){}

	template<typename T>
	T* alloc(int id)
	{
		if (id >= m_buf.size())
			m_buf.resize(id * 2 + 1);
		if (!m_buf[id])
			m_buf[id].reset(new DataCap<T>());
		return get_buf<T>(id);
	}

	template<typename T>
	T* get_buf(int id)
	{
		if (id >= m_buf.size())
			return nullptr;
		if (!m_buf[id])
			return nullptr;
		DataCap<T>* p;
		if(_static_cast)
			p = static_cast<DataCap<T>*>(m_buf[id].get());
		else
			p = dynamic_cast<DataCap<T>*>(m_buf[id].get());
		if (!p)
			return nullptr;
		return &p->data;
	}

	void use_static_case(bool b = true) { _static_cast = b; }

private:
	bool _static_cast = false;
	std::vector<std::shared_ptr<Base>> m_buf;

private:
	FinderBuffer(const FinderBuffer& other);
	FinderBuffer& operator=(const FinderBuffer& other);
};
