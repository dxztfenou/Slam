/***********************************************
* \brief 实现了一个轻量级的类似OpenMp和tbb的并行API。
* \目的：解决tbb无法获取无法想OpenMp一样方便获取id；
*       后台线程一直存在，几乎没有线程启动和终止开销（OMP、tbb也能做到）
***********************************************/
#pragma once
#ifndef ALGORITHM_REGISTRATION_PARALLEL_H
#define ALGORITHM_REGISTRATION_PARALLEL_H

#include <functional>
#include <stdint.h>
#include <vector>
#include <memory>
#include <thread>
#include <atomic>
#include <mutex>
#include <condition_variable>
#include "Traits.h" 

namespace ParallelInternal
{
	using IDeleteAble = std::thread;
	class WaitCondition
	{
	public:
		WaitCondition(){}
		WaitCondition(const WaitCondition&) = delete;
		WaitCondition(WaitCondition&&) = delete;
		WaitCondition& operator=(const WaitCondition&) = delete;
		WaitCondition& operator=(WaitCondition&&) = delete;
		void wait(std::unique_lock<std::mutex>& lck);
		/////////////原来无此函数. std::function<void(void)>  ->std::function<bool(void)> 
		void wait(std::unique_lock<std::mutex>& lck, std::function<bool(void)> func);
		void wait();
		void lock_do_wait(std::function<void(void)> func);
		void notify_all();
		void notify_one();
		std::mutex& mtx() { return _mtx; }

	private:
		std::condition_variable _cv;
		std::mutex _mtx;
		unsigned long long t = 0;
	};
	class NumCondition
	{
	public:
		void wait(int n);
		void reset();
		void add();

	private:
		int _n = 0;
		std::condition_variable _cv;
		std::mutex _mtx;
	};
	class Semaphore
	{
	public:
		void acquire();
		bool acquire_with_interrupt(std::function<bool(void)> func);
		void release(bool notifyALl = false);
		void root_reset(int n);
		void notify_all();

	private:
		int _total = 0;
		int _used = 0;
		std::condition_variable _cv;
		std::mutex _mtx;
	};
	class SemaphoreLock
	{
	public:
		SemaphoreLock(Semaphore& sem);
		~SemaphoreLock();
		SemaphoreLock(const SemaphoreLock&) = delete;
		SemaphoreLock(SemaphoreLock&&) = delete;
	private:
		Semaphore* _p;
	};
}


class Parallel
{
public:
	//初始化并行对象，分配计算核心数
	Parallel(int threadNum = 1);
	//析构
	~Parallel();
	// 无buffer id版本，func两个参数分表表示start，end，去接为 [start,end)。start参数是起始id，一般为0。end是终止id，一般是size。dim和粒度大小有关，请直接看源码
	void process(std::function<void(uint64_t, uint64_t)> func, uint64_t start, uint64_t end, uint64_t dim = 0);
	// 有buffer id版本。大部分参数通process。func第三个参数为buffer id
	void process_with_buffer_id(std::function<void(uint64_t, uint64_t, int)> func, uint64_t start, uint64_t end, uint64_t dim = 0);
	// 停止。阻塞调用方	
	void stop();
	// 构造时传入的线程数量
	int process_num() const;
	// 改变线程数。be carefull
	int change_process_num(int newNum);

	// 是否使用全局线程数限制
	void set_use_global_limit(bool v);

	// cpu 线程数
	static int sys_thread_num();

	// 设置线程数上限（全局），<= 0 表示无效。线程安全，可以动态调整
	static void set_global_max_thread_usage(int n = 0);

	// set_global_max_thread_usages设置了无效数，或者大于等于cpu线程数，则返回true。否则false
	static bool is_global_thread_no_limit();

private:
	bool deal(int bufferId);
	void run(int bufferId);
	void sleep();
	void awake_all();
	//禁用掉拷贝
	Parallel(const Parallel&) = delete;
	Parallel(Parallel&&) = delete;
	Parallel& operator=(const Parallel&) = delete;
	Parallel& operator=(Parallel&&) = delete;

private:
	std::vector<std::thread> _threads;
	std::function<void(uint64_t, uint64_t, int)> _func = nullptr;
	uint64_t _start = 0, _end = 0, _dim = 0;
	std::atomic<bool> _stoped;
	std::mutex _dealing;
	std::atomic<int> _currentIdx;
	ParallelInternal::NumCondition _numCon;
	ParallelInternal::WaitCondition _cvThread;
	bool _useGlobalLimit = true;
	std::atomic<uint64_t> _done_number;
	std::atomic<bool> _interrupt;
};


#endif // ALGORITHM_REGISTRATION_PARALLEL_H