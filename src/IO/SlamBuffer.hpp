#pragma once
#include <mutex>
#include <queue>
template<class T>
class SlamBuffer
{
    typedef std::unique_lock<std::mutex> ScopeLock;
public:
    SlamBuffer(int bufferSize = 0);
    SlamBuffer(const SlamBuffer<T>& anotherBuf);

    void ini(const int bufferSize);

    bool tryput();
    bool put(std::shared_ptr<T> m, bool waitfull = true);

    bool tryget();
    std::shared_ptr<T> get(bool waitempty = true, int timeout = 60);

    unsigned int get_size();
    unsigned int get_data_size();

    void clear();
    void clear(std::queue<std::shared_ptr<T>>& empty);
    void clearExcept(std::shared_ptr<T> data);

protected:
    unsigned int _size;

    std::condition_variable _fullcond;
    std::condition_variable _emptycond;

    std::mutex _mutex;
    std::queue<std::shared_ptr<T>> _data;
};

template <class T>
SlamBuffer<T>::SlamBuffer(int bufferSize) :_size(bufferSize) { }

template<class T>
SlamBuffer<T>::SlamBuffer(const SlamBuffer<T>& anotherBuf)
{
    _size = anotherBuf._size;
}

template<class T>
void SlamBuffer<T>::ini(const int bufferSize)
{
    _size = bufferSize;
}

template<class T>
bool SlamBuffer<T>::tryput()
{
    ScopeLock lock(_mutex);
    return (_data.size() < _size);
}

template<class T>
bool SlamBuffer<T>::put(std::shared_ptr<T> m, bool waitfull)
{
    ScopeLock lock(_mutex);
    if (_data.size() == _size && !waitfull) {
        return false;
    }

    while (_data.size() == _size) {
        _fullcond.wait(lock);
    }

    _data.push(m);
    _emptycond.notify_one();

    return true;
}

template<class T>
bool SlamBuffer<T>::tryget()
{
    ScopeLock lock(_mutex);
    return (!_data.empty());
}

template<class T>
inline std::shared_ptr<T> SlamBuffer<T>::get(bool waitempty, int timeout)
{
    ScopeLock lock(_mutex);
    if (_data.empty()) {
        if (!waitempty) {
            return nullptr;
        }
        else {
            ++_size;
            _fullcond.notify_one();
            _emptycond.wait(lock);
            --_size;
        }
    }

    if (_data.size() == 0) {
        return nullptr;
    }

    auto result = _data.front();
    _data.pop();
    _fullcond.notify_one();

    return result;
}

template<class T>
unsigned int SlamBuffer<T>::get_size()
{
    return _size;
}

template<class T>
unsigned int SlamBuffer<T>::get_data_size()
{
    ScopeLock lock(_mutex);
    return _data.size();
}

template<class T>
void SlamBuffer<T>::clear()
{
    ScopeLock lock(_mutex);
    std::queue<std::shared_ptr<T>> empty;
    std::swap(empty, _data);
}

template<class T>
void SlamBuffer<T>::clear(std::queue<std::shared_ptr<T>>& empty)
{
    ScopeLock lock(_mutex);
    std::swap(empty, _data);
}

template<class T>
void SlamBuffer<T>::clearExcept(std::shared_ptr<T> data)
{
    ScopeLock lock(_mutex);
    bool isHasExcept(false);
    while (!_data.empty()) {
        if (_data.front() == data) {
            isHasExcept = true;
        }
        _data.pop();
    }

    if (isHasExcept) {
        _data.push(data);
    }
}
