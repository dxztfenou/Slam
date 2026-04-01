#pragma once
#include <cassert>
#include <mutex>
#include <thread>
#include <vector>
#include <queue>
#include <cstdint>
#include <iostream>
#include <fstream>
#include <condition_variable>
#include <tbb\spin_mutex.h>

template <class LeafNode>
class leafPool
{
private:
	unsigned int _blockSize;///<叶子节点块大小
	int _leafAddNodeNum;  ///<当前叶子空间不足时新增的叶子节点树
	unsigned int _blockSizeExponential; ///_blockSize 以2为底的指数
	unsigned int _constNum; ///索引叶子块时参与位运算的常数
	mutable std::vector<LeafNode*> _leafPool;
	mutable unsigned int _currentBlockCount;///<当前已经使用了多少的子块
	mutable uint64_t _currentSize;///<当前子节点的大小
	mutable tbb::spin_mutex _poolLock;
	std::thread* _resizeThread = nullptr;
	mutable std::condition_variable _resizeNotify;
	std::mutex _lock;
	bool _endThread = false;
	int _resizeThre;
	bool _isInit = false;

public:
	leafPool();
	leafPool(const leafPool& from);
	~leafPool();

	leafPool& operator= (const leafPool<LeafNode>& from);
	void init(unsigned blockSizeExponential = 20, unsigned addSizeExponential = 20);

	LeafNode& operator[](uint64_t i) const;
	LeafNode& operator[](uint64_t i);

	///<获取已经开辟叶子节点的个数
	uint64_t get_leaf_Num_alloc();

	void start_resize_thread();

	//<get_LeafNode 不因缓存不足申请内存
	LeafNode& get_LeafNode(uint64_t i);

	uint64_t size() const;

	void clear() const;

	void reset_contents() const;

	void resize(uint64_t new_size) const;

	void set_resize_threshold(const int resizeThre) { _resizeThre = resizeThre; }
	unsigned int get_block_size() { return _blockSize; }
	unsigned int get_block_count() { return _currentBlockCount; }
	const std::vector<LeafNode*>& get_leafpool() { return _leafPool; }

	bool ini_pool_mem(uint64_t leafCount);

	bool free_pool(const size_t& blockId);

	bool get_pool_id(const size_t& leafId, size_t& blockId, size_t& index) const;

	bool mem_recycle(const std::vector<std::pair<size_t, size_t>>& emptyBeginAndLength,
		std::vector<std::tuple<size_t, size_t, size_t>>& oriId2updatedIdAndLength);

	bool output_binary(std::ofstream& output);
	bool readIn_binary(std::ifstream& input);
};

template <class LeafNode>
leafPool<LeafNode>::leafPool()
{
	clear();
	_leafPool.resize(4096, NULL);
	_currentSize = 0;
	_currentBlockCount = 0;
	_isInit = false;
}

template <class LeafNode>
leafPool<LeafNode>::leafPool(const leafPool& from)
{
	clear();
	_currentBlockCount = from._currentBlockCount;
	_currentSize = from._currentSize;
	if (_currentSize = 0) {
		return;
	}
		
	int blockNum = int(_currentSize / uint64_t(_blockSize)) + 1;
	for (int blockId = 0; blockId < blockNum; ++blockId) {
		if (!from._leafPool[blockId]) {
			//clear();
			return;
		}

		_leafPool[blockId] = new LeafNode[_blockSize];
		//LeafNode可能有指针成员，不能直接浅拷贝
		//memcpy(&_leafPool[blockId][0], &from._leafPool[blockId][0], sizeof(LeafNode)*_blockSize);
		for (int iter = 0; iter < _blockSize; ++iter) {
			_leafPool[blockId][iter] = from._leafPool[blockId][iter];
		}
	}
}

template <class LeafNode>
leafPool<LeafNode>::~leafPool()
{
	_endThread = true;
	_poolLock.lock();
	_resizeNotify.notify_one();
	_poolLock.unlock();
	if (_resizeThread != nullptr)
	{
		_resizeThread->join();
		delete _resizeThread;
		_resizeThread = nullptr;
	}
	std::unique_lock<std::mutex> threadlock(_lock);
	clear();
}

template <class LeafNode>
leafPool<LeafNode>& leafPool<LeafNode>::operator= (const leafPool<LeafNode>& from)
{
	clear();
	if (this != &from)
	{
		_currentBlockCount = from._currentBlockCount;
		_currentSize = from._currentSize;
		if (_currentSize)
		{
			int blockNum = int(_currentSize / uint64_t(_blockSize)) + 1;
			for (int blockId = 0; blockId < blockNum; ++blockId)
			{
				if (!from._leafPool[blockId])
				{
					//clear();
					return *this;
				}
				_leafPool[blockId] = new LeafNode[_blockSize];
				//LeafNode可能有指针成员，不能直接浅拷贝
				//memcpy(&_leafPool[blockId][0], &from._leafPool[blockId][0], sizeof(LeafNode)*_blockSize);
				for (unsigned int iter = 0; iter < _blockSize; ++iter)
					_leafPool[blockId][iter] = from._leafPool[blockId][iter];
			}
		}
	}
	return *this;
}

template <class LeafNode>
void leafPool<LeafNode>::init(unsigned blockSizeExponential, unsigned addSizeExponential)
{
	_blockSizeExponential = blockSizeExponential;
	_blockSize = 1 << _blockSizeExponential;
	_leafAddNodeNum = 1 << addSizeExponential;
	_constNum = (1 << _blockSizeExponential) - 1;
	_resizeThre = 1 << (addSizeExponential - 2);
	_isInit = true;
}

template <class LeafNode>
LeafNode& leafPool<LeafNode>::operator[](uint64_t i) const
{
	if ((size() - i) < _resizeThre)
	{
		_resizeNotify.notify_one();
	}

	if (i >= size())
	{

		_poolLock.lock();
		while (i >= size())
		{
			_resizeNotify.notify_one();
			std::this_thread::sleep_for(std::chrono::milliseconds(1));
		}
		_poolLock.unlock();
	}
	try
	{
		size_t block;// = i >> _blockSizeExponential;
		size_t index;// = i & _constNum;
		get_pool_id(i, block, index);
		return _leafPool[block][index];
	}
	catch (...) {
		std::cerr << "unknown exception" << std::endl;
		throw;
	}
}

template <class LeafNode>
LeafNode& leafPool<LeafNode>::operator[](uint64_t i)
{
	start_resize_thread();
	// 1. 将 this 转为 const 指针，调用 const 版本 operator[]
	// 2. 用 const_cast 移除返回值的 const 限定（仅非 const 对象调用，安全）
	return const_cast<LeafNode&>(
		static_cast<const leafPool<LeafNode>*>(this)->operator[](i)
		);
}

template <class LeafNode>
uint64_t leafPool<LeafNode>::get_leaf_Num_alloc()
{
	return (uint64_t)(_blockSize) * ((uint64_t)(_currentBlockCount));
}

template <class LeafNode>
bool leafPool<LeafNode>::output_binary(std::ofstream& output)
{
	if (output.fail())
	{
		std::cout << "leafPool output binary fail" << std::endl;
		return false;
	}
	output.write((char*)(&_currentSize), sizeof(uint64_t));
	for (int blockId = 0; blockId < _currentBlockCount; ++blockId)
	{
		output.write((char*)(&_leafPool[blockId][0]), sizeof(LeafNode) * _blockSize);
	}
	return true;
}

template <class LeafNode>
bool leafPool<LeafNode>::readIn_binary(std::ifstream& input)
{
	if (input.fail())
	{
		std::cout << "leafPool input binary fail " << std::endl;
		return false;
	}
	clear();
	uint64_t currentSizeCopy(0);
	input.read((char*)(&currentSizeCopy), sizeof(uint64_t));
	resize(currentSizeCopy);
	for (int blockId = 0; blockId < _currentBlockCount; ++blockId)
	{
		input.read((char*)(&_leafPool[blockId][0]), sizeof(LeafNode) * _blockSize);
	}
	return true;
}

template <class LeafNode>
LeafNode& leafPool<LeafNode>::get_LeafNode(uint64_t i)
{
	if (i >= size())
	{

		_poolLock.lock();
		while (i >= size())
		{
			_resizeNotify.notify_one();
			std::this_thread::sleep_for(std::chrono::milliseconds(1));
		}
		_poolLock.unlock();
	}
	try
	{
		size_t block;// = i >> _blockSizeExponential;
		size_t index;// = i & _constNum;
		get_pool_id(i, block, index);
		return _leafPool[block][index];
	}
	catch (...) {
		std::cerr << "unknown exception" << std::endl;
		throw;
	}
}

template <class LeafNode>
uint64_t leafPool<LeafNode>::size() const
{
	return _currentSize;
}

template <class LeafNode>
void leafPool<LeafNode>::clear() const
{
	try
	{
		int  size = _leafPool.size();
		for (int i = 0; i < size; i++)
		{
			if (_leafPool[i] != NULL)
			{
				delete[] _leafPool[i];
				_leafPool[i] = NULL;
			}
		}
		_currentSize = 0;
		_currentBlockCount = 0;
	}
	catch (std::bad_alloc&) {
		std::cout << "caught bad dealloc exception" << std::endl;
	}
	catch (...) {
		std::cerr << "unknown exception" << std::endl;
	}
}

template <class LeafNode>
void leafPool<LeafNode>::reset_contents() const
{
	try
	{
		for (unsigned int i = 0; i < _currentBlockCount; ++i)
		{
			if (_leafPool[i] != NULL)
			{
				for (unsigned int j = 0; j < _blockSize; ++j)
				{
					_leafPool[i][j] = LeafNode();
				}
			}
		}
		_currentSize = (uint64_t)(_blockSize) * ((uint64_t)(_currentBlockCount));
	}
	catch (...) {
		std::cerr << "unknown exception in reset_contents" << std::endl;
	}
}

template <class LeafNode>
void leafPool<LeafNode>::resize(uint64_t new_size) const
{
	if (new_size == _currentSize)
	{
		return;
	}

	if (new_size == 0)
	{
		clear();

		return;
	}
	//////////////////////////////////////////////////////////////////////////
	unsigned int blockCount = static_cast<unsigned int>((new_size - 1) / _blockSize + 1);
	if (new_size < _currentSize)
	{
		try
		{
			for (unsigned int i = blockCount; i < _leafPool.size(); ++i)
			{
				if (_leafPool[i] != NULL)
				{
					delete[]_leafPool[i];
					_leafPool[i] = NULL;
				}
			}
			_currentSize = new_size;
			_currentBlockCount = blockCount;
		}
		catch (std::bad_alloc&) {
			std::cout << "caught bad dealloc exception" << std::endl;
		}
		catch (...) {
			std::cerr << "unknown exception" << std::endl;
		}

		return;
	}
	else
	{
		try
		{
			for (unsigned int i = _currentBlockCount; i < blockCount; ++i)
			{
				assert(_leafPool[i] == NULL);

				_leafPool[i] = new LeafNode[_blockSize];
				std::cout << "################leaf pool new " << _blockSize << " node" << std::endl;
			}
			_currentSize = new_size;
			_currentBlockCount = blockCount;
		}
		catch (std::bad_alloc& a) {

			std::cout << " clear data " << std::endl;
			for (unsigned int i = _currentBlockCount; i < blockCount; ++i)
			{
				if (_leafPool[i] != NULL)
				{
					delete[] _leafPool[i];
					_leafPool[i] = NULL;
				}
			}
			std::cout << "caught bad alloc exception" << std::endl;

			throw a;
		}
		catch (...) {
			std::cerr << "unknown exception" << std::endl;
			throw;
		}
	}
}

template <class LeafNode>
void leafPool<LeafNode>::start_resize_thread()
{
	if (_resizeThread != nullptr)
		return;
	_poolLock.lock();
	if (_resizeThread != nullptr)
	{
		_poolLock.unlock();
		return;
	}
	_resizeThread = new std::thread([this]() {

		while (true)
		{
			if (_endThread)
				break;
			std::unique_lock<std::mutex> threadlock(_lock);
			_resizeNotify.wait(threadlock);

			//Ad_Printf("!!!!!!!!!!!!!!!!!!!!!!!remalloc leaf from %lu to %lu \n ", size(), size() + _leafAddNodeNum);
			resize(size() + _leafAddNodeNum);
		}

		});
	_poolLock.unlock();
}

template <class LeafNode>
bool leafPool<LeafNode>::ini_pool_mem(uint64_t leafCount)
{
	if (_isInit != true)
		init();
	if (_currentSize != 0)
		clear();
	this->resize(leafCount);
	return true;
}

template <class LeafNode>
bool leafPool<LeafNode>::free_pool(const size_t& blockId)
{
	if (blockId >= _currentBlockCount)
		return false;
	if (_leafPool[blockId] != nullptr)
	{
		delete[]_leafPool[blockId];
		_leafPool[blockId] = nullptr;
	}
	return true;
}

template <class LeafNode>
bool leafPool<LeafNode>::get_pool_id(const size_t& leafId, size_t& blockId, size_t& index) const
{
	blockId = leafId >> _blockSizeExponential;
	index = leafId & _constNum;
	return true;
}

template <class LeafNode>
bool leafPool<LeafNode>::mem_recycle(const std::vector<std::pair<size_t, size_t>>& emptyBeginAndLength,
	std::vector<std::tuple<size_t, size_t, size_t>>& oriId2updatedIdAndLength)
{
	oriId2updatedIdAndLength.clear();
	_poolLock.lock();
	auto emptyBeginAndLengthSorted = emptyBeginAndLength;
	sort(emptyBeginAndLengthSorted.begin(), emptyBeginAndLengthSorted.end(), [](std::pair<size_t, size_t>& a, std::pair<size_t, size_t>& b) {
		return a.first > b.first;
		});
	std::queue <std::pair<size_t, size_t>> validLength;

	for (size_t i = 1; i < emptyBeginAndLengthSorted.size(); ++i)
	{
		auto endId = emptyBeginAndLengthSorted[i].first +
			emptyBeginAndLengthSorted[i].second;
		validLength.push(std::make_pair(endId, emptyBeginAndLengthSorted[i - 1].first - endId));
	}

	while (!emptyBeginAndLengthSorted.empty() && !validLength.empty())
	{
		int i = 0;
		auto& backEnd = emptyBeginAndLengthSorted.back();
		bool breakFlag = false;
		while (!validLength.empty() && backEnd.second > 0)
		{
			auto& validFroneEnd = validLength.front();
			if (validFroneEnd.second <= backEnd.second)
			{
				const size_t& dstBegin = backEnd.first;
				const size_t& dstEnd = dstBegin + backEnd.second;
				size_t blockBegin = dstBegin >> _blockSizeExponential;
				size_t blockEnd = dstEnd >> _blockSizeExponential;
				if (blockEnd != blockBegin)
				{
					breakFlag = true;
					break;
				}
				const size_t i = dstEnd - validFroneEnd.second;
				size_t index = i & _constNum;
				LeafNode* addBegin = &_leafPool[blockEnd][index];
				LeafNode* srcBegin =
					&_leafPool[validFroneEnd.first >> _blockSizeExponential][validFroneEnd.first & _constNum];
				/*note: leafnode might contain pointer member*/
				for (int iter = 0; iter < validFroneEnd.second; ++iter)
					addBegin[iter] = srcBegin[iter];
				oriId2updatedIdAndLength.push_back(std::make_tuple(validFroneEnd.first, i, validFroneEnd.second));
				backEnd.second -= validFroneEnd.second;
				validLength.pop();
			}
			else
			{
				const size_t& srcBegin = validFroneEnd.first;
				const size_t& srcEnd = srcBegin + validFroneEnd.second;
				size_t blockBegin = srcBegin >> _blockSizeExponential;
				size_t blockEnd = srcEnd >> _blockSizeExponential;
				if (blockEnd != blockBegin)
				{
					breakFlag = true;
					break;
				}
				const size_t i = srcEnd - backEnd.second;
				size_t index = i & _constNum;

				LeafNode* addBegin = &_leafPool[backEnd.first >> _blockSizeExponential][backEnd.first & _constNum];
				LeafNode* cpyBegin =
					&_leafPool[srcEnd][index];
				/*note: leafnode might contain pointer member*/
				for (int iter = 0; iter < backEnd.second; ++iter)
					addBegin[iter] = cpyBegin[iter];
				oriId2updatedIdAndLength.push_back(std::make_tuple(i, backEnd.first, backEnd.second));
				validFroneEnd.second -= backEnd.second;
				backEnd.second = 0;
			}

		}
		if (breakFlag)
			break;
		if (backEnd.second < 1)
			emptyBeginAndLengthSorted.pop_back();
	}

	_poolLock.unlock();
	return true;
}
