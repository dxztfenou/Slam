#pragma once
#include <queue>
#include <mutex>
#include <condition_variable>
#include <stdexcept>
#include <cstddef>

template <class Type>
class SynchronizedQueue {
public:
    SynchronizedQueue() = default;

    SynchronizedQueue(const SynchronizedQueue&) = delete;
    SynchronizedQueue& operator=(const SynchronizedQueue&) = delete;

    SynchronizedQueue(SynchronizedQueue&&) noexcept = default;
    SynchronizedQueue& operator=(SynchronizedQueue&&) noexcept = default;

    ~SynchronizedQueue() = default;

    bool PushBackEv(const Type& ev) {
        std::lock_guard<std::mutex> lock(mtx_);
        queue_.push(ev);
        cv_.notify_one();
        return true;
    }

    bool PopFrontEv(Type& ev) {
        std::unique_lock<std::mutex> lock(mtx_);
        cv_.wait(lock, [this] { return !queue_.empty(); });
        ev = queue_.front();
        queue_.pop();
        return true;
    }

    void ClearAll() {
        std::lock_guard<std::mutex> lock(mtx_);
        std::queue<Type> empty_queue;
        std::swap(queue_, empty_queue);
    }

    size_t Size() {
        std::lock_guard<std::mutex> lock(mtx_);
        return queue_.size();
    }

private:
    std::queue<Type> queue_;               // 底层存储队列
    mutable std::mutex mtx_;               // 互斥锁（保证线程安全）
    std::condition_variable cv_;           // 条件变量（用于等待/通知）
};
