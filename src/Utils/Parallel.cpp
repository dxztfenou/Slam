/**************************************************
*  Parallel.cpp
**************************************************/
#include "Parallel.h"
#include <algorithm>
#include <cassert>
#include <chrono>
using namespace std;


/*================================================*
 *  ParallelInternal 工具实现（与原先一致）
 *================================================*/
namespace ParallelInternal {

/*-------------- WaitCondition ------------------*/
void WaitCondition::wait(unique_lock<mutex>& lck) { _cv.wait(lck); }
void WaitCondition::wait() {
    unique_lock<mutex> lck(_mtx);
    _cv.wait(lck);
}

void WaitCondition::wait(std::unique_lock<std::mutex>& lck, std::function<bool(void)> func) 
{
	_cv.wait(lck, func);
}
	
void WaitCondition::lock_do_wait(function<void(void)> func) {
    unique_lock<mutex> lck(_mtx);
    func();
    _cv.wait(lck);
}
void WaitCondition::notify_all() { _cv.notify_all(); }
void WaitCondition::notify_one() { _cv.notify_one(); }

/*-------------- NumCondition ------------------*/
void NumCondition::wait(int n) {
    unique_lock<mutex> lck(_mtx);
    _cv.wait(lck, [this, n] { return _n >= n; });
}
void NumCondition::reset() {
    lock_guard<mutex> lck(_mtx);
    _n = 0;
}
void NumCondition::add() {
    {
        lock_guard<mutex> lck(_mtx);
        ++_n;
    }
    _cv.notify_all();
}

/*-------------- Semaphore ------------------*/
void Semaphore::acquire() {
    unique_lock<mutex> lck(_mtx);
    _cv.wait(lck, [this] { return _used < _total; });
    ++_used;
}
bool Semaphore::acquire_with_interrupt(function<bool(void)> pred) {
    unique_lock<mutex> lck(_mtx);
    while (_used >= _total) {
        if (pred && pred()) return false;
        _cv.wait(lck);
    }
    ++_used;
    return true;
}
void Semaphore::release(bool notifyAll) {
    {
        lock_guard<mutex> lck(_mtx);
        if (_used > 0) --_used;
    }
    if (notifyAll) _cv.notify_all();
    else            _cv.notify_one();
}
void Semaphore::root_reset(int n) {
    lock_guard<mutex> lck(_mtx);
    _total = n;
    _used  = 0;
    _cv.notify_all();
}
void Semaphore::notify_all() { _cv.notify_all(); }

/*-------------- SemaphoreLock ------------------*/
SemaphoreLock::SemaphoreLock(Semaphore& sem) : _p(&sem) { _p->acquire(); }
SemaphoreLock::~SemaphoreLock() { if (_p) _p->release(); }

} // namespace ParallelInternal


/*================================================*
 *  Parallel 类实现
 *================================================*/
namespace {

/*------- 全局线程数上限 -------*/
static atomic<int> gMaxThreadUsage(0);

/*------- 工具：区间划分 -------*/
vector<pair<uint64_t,uint64_t>>
splitRange(uint64_t start, uint64_t end, uint64_t n) {
    if (n == 0) n = 1;
    uint64_t total = end - start;
    uint64_t step  = total / n;
    uint64_t rem   = total % n;
    vector<pair<uint64_t,uint64_t>> ret;
    uint64_t cur = start;
    for (uint64_t i = 0; i < n; ++i) {
        uint64_t next = cur + step + (i < rem ? 1 : 0);
        ret.emplace_back(cur, next);
        cur = next;
    }
    return ret;
}

} // unnamed namespace


/*-------------- 构造/析构 --------------*/
Parallel::Parallel(int threadNum)
    : _stoped(false), _currentIdx(0), _done_number(0), _interrupt(false)
{
    change_process_num(threadNum);
}

Parallel::~Parallel() {
    stop();
}

/*-------------- 线程数相关（静态）--------------*/
int Parallel::sys_thread_num() {
    return static_cast<int>(thread::hardware_concurrency());
}
void Parallel::set_global_max_thread_usage(int n) {
    gMaxThreadUsage.store(n);
}
bool Parallel::is_global_thread_no_limit() {
    int cpu = sys_thread_num();
    int g   = gMaxThreadUsage.load();
    return g <= 0 || g >= cpu;
}

/*-------------- 线程数相关（实例）--------------*/
int Parallel::process_num() const {
    return static_cast<int>(_threads.size());
}

int Parallel::change_process_num(int newNum) {
    stop();   // 先停掉旧线程
    if (newNum <= 0) newNum = 1;
    if (_useGlobalLimit) {
        int g = gMaxThreadUsage.load();
        if (g > 0) newNum = min(newNum, g);
    }
    int cpu = sys_thread_num();
    if (cpu > 0) newNum = min(newNum, cpu);

    _threads.clear();
    _threads.reserve(newNum);
    for (int i = 0; i < newNum; ++i)
        _threads.emplace_back(&Parallel::run, this, i);
    return newNum;
}

/*-------------- 任务分发 --------------*/
void Parallel::process(function<void(uint64_t,uint64_t)> func,
                       uint64_t start, uint64_t end, uint64_t dim) {
    process_with_buffer_id(
        [func](uint64_t s,uint64_t e,int){ func(s,e); },
        start, end, dim);
}

void Parallel::process_with_buffer_id(function<void(uint64_t,uint64_t,int)> func,
                                      uint64_t start, uint64_t end,
                                      uint64_t dim) {
    if (_stoped.load()) return;

    unique_lock<mutex> lck(_dealing);   // 任务级互斥
    _func = func;
    _start = start;
    _end   = end;
    _dim   = dim;
    _done_number.store(0);
    _interrupt.store(false);
    _currentIdx.store(0);
    _numCon.reset();

    awake_all();             // 唤醒所有工作线程
    _numCon.wait(process_num());  // 等全部线程干完活
}

/*-------------- 线程主循环 --------------*/
bool Parallel::deal(int bufferId) {
    uint64_t idx = _currentIdx.fetch_add(1);
    if (idx >= process_num()) return false;

    auto ranges = splitRange(_start, _end, process_num());
    auto range = ranges[idx];
    uint64_t s = range.first;
    uint64_t e = range.second;

    if (_dim > 1) {
        for (uint64_t i = s; i < e; i += _dim) {
            uint64_t nxt = min(i + _dim, e);
            _func(i, nxt, bufferId);
        }
    } else {
        _func(s, e, bufferId);
    }
    _done_number.fetch_add(e - s);
    return true;
}

void Parallel::run(int bufferId) {
    while (!_stoped.load()) {
        _cvThread.lock_do_wait([this] { return !_stoped.load(); });
        while (deal(bufferId)) { }
        _numCon.add();   // 告诉主线程“我干完了”
    }
}

/*-------------- 控制 --------------*/
void Parallel::stop() {
    _stoped.store(true);
    awake_all();                 // 让线程从条件变量返回
    for (auto& t : _threads) if (t.joinable()) t.join();
    _threads.clear();
}

void Parallel::set_use_global_limit(bool v) {
    _useGlobalLimit = v;
}

/*-------------- 内部工具 --------------*/
void Parallel::awake_all() {
    _cvThread.notify_all();
}