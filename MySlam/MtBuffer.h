#pragma once

template<class T>
class MtBuffer
{
	typedef std::unique_lock<std::mutex> scopeLock;
public:
	MtBuffer(int bufferSize = 0) :_size(bufferSize) { }

	MtBuffer(const MtBuffer<T>& anotherBuf) { _size = anotherBuf._size; }

	~MtBuffer() {};

	MtBuffer ini(const int bufferSize) { _size = bufferSize; }

	unsigned int get_size() { return _size; }

	unsigned int get_data_size() { return _data.size(); }

	bool tryput()
	{
		scopeLock lock(_mutex);
		if (_data.size() < _size)
		{
			return true;
		}
		else
		{
			return false;
		}
	}

	bool put(T* m, bool waitfull = true)
	{
		scopeLock lock(_mutex);

		if (_data.size() == _size && !waitfull)
		{
			return false;
		}

		while (_data.size() == _size)
		{
			_fullcond.wait(lock);
		}

		_data.push(m);

		_emptycond.notify_one();

		return true;
	}

	bool tryget()
	{
		scopeLock lock(_mutex);
		if (_data.size())
		{
			return true;
		}
		else
		{
			return false;
		}
	}

	T* get(bool waitempty = true, int timeout = 60)
	{
		scopeLock lock(_mutex);
		if (_data.empty())
		{
			if (!waitempty)
			{
				return NULL;
			}
			else
			{
				++_size;
				_fullcond.notify_one();

				bool newdata = _emptycond.timed_wait(lock, waitduration);*/

				_emptycond.wait(lock);
				--_size;
			}
		}

		if (_data.size() == 0)
		{
			return NULL;
		}

		T* result = _data.front();
		_data.pop();
		_fullcond.notify_one(); //<取走一个数据后，告诉put线程，可以开始往buffer中塞入一帧数据
		return result;
	}



protected:
	std::condition_variable _fullcond;///<该变量用于当buffer是否已满的条件判断。
	std::condition_variable _emptycond;///<用于判断buffer是否已空的条件变量

	std::mutex _mutex;

	std::queue<T*> _data;

	unsigned int _size;
};
