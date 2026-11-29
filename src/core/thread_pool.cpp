#include <astrolabe/core/thread_pool.hpp>

#include <algorithm>
#include <utility>

namespace astrolabe {

ThreadPool::ThreadPool(std::size_t num_threads) {
    if (num_threads == 0) {
        num_threads = std::max<std::size_t>(2, std::thread::hardware_concurrency());
    }
    workers_.reserve(num_threads);
    try {
        for (std::size_t i = 0; i < num_threads; ++i) {
            workers_.emplace_back([this]() { worker_loop(); });
        }
    } catch (...) {
        // Stop and join any workers already launched so unwinding never calls std::terminate().
        shutdown_and_join();
        throw;
    }
}

ThreadPool::~ThreadPool() {
    shutdown_and_join();
}

void ThreadPool::shutdown_and_join() noexcept {
    {
        std::lock_guard<std::mutex> lock(mu_);
        stop_ = true;
    }
    cv_.notify_all();
    for (auto& t : workers_) {
        if (t.joinable()) {
            t.join();
        }
    }
}

void ThreadPool::enqueue(std::function<void()> job) {
    {
        std::lock_guard<std::mutex> lock(mu_);
        if (stop_) {
            return;
        }
        tasks_.push(std::move(job));
    }
    cv_.notify_one();
}

void ThreadPool::worker_loop() {
    while (true) {
        std::function<void()> job;
        {
            std::unique_lock<std::mutex> lock(mu_);
            cv_.wait(lock, [this]() { return stop_ || !tasks_.empty(); });
            if (stop_ && tasks_.empty()) {
                return;
            }
            job = std::move(tasks_.front());
            tasks_.pop();
        }
        job();
    }
}

} // namespace astrolabe
