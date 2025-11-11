#include <mutex>
#include <condition_variable>

class Semaphore {
private:
    std::mutex mtx;
    std::condition_variable cv;
    int count;  // 信号量计数

public:
    Semaphore(int initial_count = 0) : count(initial_count) {}

    // 对应 post()：计数 +1，唤醒等待线程
    void post() {
        std::lock_guard<std::mutex> lock(mtx);
        count++;
        cv.notify_one();
    }

    // 对应 wait()：计数 -1，若为 0 则阻塞
    void wait() {
        std::unique_lock<std::mutex> lock(mtx);
        cv.wait(lock, [this] { return count > 0; });  // 等待计数 >0
        count--;
    }

    // 对应 try_wait()：尝试获取，不阻塞
    bool try_wait() {
        std::lock_guard<std::mutex> lock(mtx);
        if (count > 0) {
            count--;
            return true;
        }
        return false;
    }
};