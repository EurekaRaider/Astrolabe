#pragma once

#include <condition_variable>
#include <cstddef>
#include <functional>
#include <future>
#include <memory>
#include <mutex>
#include <queue>
#include <thread>
#include <type_traits>
#include <utility>
#include <vector>

namespace astrolabe {

class ThreadPool {
public:
    explicit ThreadPool(std::size_t num_threads = 0);
    ~ThreadPool();

    ThreadPool(const ThreadPool&) = delete;
    ThreadPool& operator=(const ThreadPool&) = delete;

    template <typename Fn, typename... Args>
    [[nodiscard]] auto submit(Fn&& fn, Args&&... args)
        -> std::future<std::invoke_result_t<Fn, Args...>> {
        using R = std::invoke_result_t<Fn, Args...>;
        auto task = std::make_shared<std::packaged_task<R()>>(
            [f = std::forward<Fn>(fn),
             ... a = std::forward<Args>(args)]() mutable -> R {
                return std::invoke(std::move(f), std::move(a)...);
            });
        std::future<R> fut = task->get_future();
        enqueue([task = std::move(task)]() { (*task)(); });
        return fut;
    }

    [[nodiscard]] std::size_t worker_count() const noexcept { return workers_.size(); }

private:
    void enqueue(std::function<void()> job);
    void worker_loop();
    void shutdown_and_join() noexcept;

    std::vector<std::thread> workers_; // Written only in ctor, joined in shutdown_and_join().
    std::mutex mu_;                    // Guards tasks_ and stop_.
    std::condition_variable cv_;       // Signaled on enqueue() and shutdown_and_join().
    std::queue<std::function<void()>> tasks_;
    bool stop_{false};
};

} // namespace astrolabe
