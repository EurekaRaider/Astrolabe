#include <astrolabe/core/async_logger.hpp>
#include <astrolabe/core/string_utils.hpp>

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <string>
#include <string_view>
#include <system_error>
#include <utility>

namespace astrolabe {

namespace {

[[nodiscard]] std::tm to_utc_tm(std::time_t tt) noexcept {
    std::tm out{};
#ifdef _WIN32
    gmtime_s(&out, &tt);
#else
    gmtime_r(&tt, &out);
#endif
    return out;
}

[[nodiscard]] std::string format_timestamp_us(std::chrono::system_clock::time_point tp) {
    const auto secs = std::chrono::time_point_cast<std::chrono::seconds>(tp);
    auto us = std::chrono::duration_cast<std::chrono::microseconds>(tp - secs).count();
    if (us < 0) us = 0;
    const std::time_t tt = std::chrono::system_clock::to_time_t(secs);
    const std::tm u = to_utc_tm(tt);
    char buf[32];
    std::snprintf(buf, sizeof(buf), "%04d-%02d-%02dT%02d:%02d:%02d.%06lldZ",
                  u.tm_year + 1900, u.tm_mon + 1, u.tm_mday,
                  u.tm_hour, u.tm_min, u.tm_sec,
                  static_cast<long long>(us));
    return std::string(buf);
}

} // namespace

AsyncLogger& AsyncLogger::global() {
    static AsyncLogger instance("./logs");
    return instance;
}

AsyncLogger::AsyncLogger(std::string log_dir,
                         std::chrono::seconds rotation_interval_s,
                         std::size_t max_queue_entries,
                         std::size_t max_retained_files,
                         ClockFn clock_fn)
    : rotation_interval_s_(rotation_interval_s.count() > 0 ? rotation_interval_s
                                                           : std::chrono::hours(24)),
      max_queue_entries_(max_queue_entries > 0 ? max_queue_entries : 1024),
      max_retained_files_(max_retained_files),
      clock_fn_(std::move(clock_fn)),
      log_dir_(std::move(log_dir)) {}

AsyncLogger::~AsyncLogger() {
    (void)set_enabled(false);
    std::lock_guard<std::mutex> life_lock(lifecycle_mu_);
    {
        std::lock_guard<std::mutex> lock(mu_);
        stop_thread_ = true;
    }
    cv_.notify_all();
    if (writer_thread_.joinable()) {
        writer_thread_.join();
    }
}

std::chrono::system_clock::time_point AsyncLogger::now() const {
    return clock_fn_ ? clock_fn_() : std::chrono::system_clock::now();
}

std::string AsyncLogger::level_to_string(LogLevel lvl) {
    switch (lvl) {
    case LogLevel::Debug: return "DEBUG";
    case LogLevel::Info: return "INFO";
    case LogLevel::Warn: return "WARN";
    case LogLevel::Error: return "ERROR";
    }
    return "INFO";
}

Result<LogLevel> AsyncLogger::parse_level(std::string_view text) {
    struct LevelAlias {
        std::string_view name;
        LogLevel level;
    };
    static constexpr std::array<LevelAlias, 8> kAliases{{
        {"DEBUG", LogLevel::Debug}, {"DBG", LogLevel::Debug},
        {"INFO", LogLevel::Info},   {"INF", LogLevel::Info},
        {"WARN", LogLevel::Warn},   {"WARNING", LogLevel::Warn},
        {"ERROR", LogLevel::Error}, {"ERR", LogLevel::Error},
    }};
    const std::string up = to_upper(trim(text));
    for (const auto& entry : kAliases) {
        if (up == entry.name) return entry.level;
    }
    return make_error(ErrorCode::InvalidArgument, "Unknown log level: " + std::string(text));
}

Result<void> AsyncLogger::set_directory(const std::string& dir) {
    if (trim_view(dir).empty()) {
        return make_error(ErrorCode::InvalidArgument, "Log directory cannot be empty");
    }
    for (unsigned char ch : dir) {
        if (ch < 0x20u || ch == 0x7Fu) {
            return make_error(ErrorCode::InvalidArgument,
                              "Log directory cannot contain control characters");
        }
    }
    std::lock_guard<std::mutex> lock(mu_);
    if (dir != log_dir_) {
        log_dir_ = dir;
        if (!file_is_open_) {
            active_date_tag_.clear();
        }
    }
    force_rotate_pending_ = true;
    worker_idle_ = false;
    cv_.notify_one();
    return {};
}

Result<void> AsyncLogger::set_enabled(bool enable) {
    std::lock_guard<std::mutex> life_lock(lifecycle_mu_);
    if (enable) {
        std::string dir_copy;
        {
            std::lock_guard<std::mutex> lock(mu_);
            dir_copy = log_dir_;
        }
        std::error_code ec;
        std::filesystem::create_directories(dir_copy, ec);
        if (ec) {
            return make_error(ErrorCode::StorageError,
                              "Failed to create log directory '" + dir_copy + "': " + ec.message());
        }
        {
            std::lock_guard<std::mutex> lock(mu_);
            close_file_requested_ = false;
            if (!writer_thread_.joinable()) {
                stop_thread_ = false;
                writer_thread_ = std::thread([this]() { writer_loop(); });
            }
            enabled_.store(true, std::memory_order_release);
        }
        cv_.notify_all();
        return {};
    }

    std::unique_lock<std::mutex> lock(mu_);
    enabled_.store(false, std::memory_order_release);
    if (writer_thread_.joinable()) {
        close_file_requested_ = true;
        worker_idle_ = false;
        cv_.notify_all();
        flush_cv_.wait(lock, [this]() {
            return queue_.empty() && !force_rotate_pending_ &&
                   !close_file_requested_ && worker_idle_;
        });
    } else {
        file_is_open_ = false;
        active_file_path_.clear();
    }
    return {};
}

void AsyncLogger::force_rotate() {
    std::lock_guard<std::mutex> lock(mu_);
    force_rotate_pending_ = true;
    worker_idle_ = false;
    cv_.notify_one();
}

void AsyncLogger::flush() {
    std::unique_lock<std::mutex> lock(mu_);
    if (!writer_thread_.joinable()) return;
    cv_.notify_one();
    flush_cv_.wait(lock, [this]() {
        return queue_.empty() && !force_rotate_pending_ && worker_idle_;
    });
}

void AsyncLogger::log(LogLevel lvl, std::string_view category, std::string_view message) {
    if (!enabled_.load(std::memory_order_relaxed)) return;
    if (static_cast<std::uint8_t>(lvl) < level_.load(std::memory_order_relaxed)) return;

    Entry e{now(), lvl, std::string(category), std::string(message)};
    {
        std::lock_guard<std::mutex> lock(mu_);
        if (!enabled_.load(std::memory_order_relaxed)) return;
        if (queue_.size() >= max_queue_entries_) {
            dropped_count_.fetch_add(1, std::memory_order_relaxed);
            return;
        }
        queue_.push_back(std::move(e));
        worker_idle_ = false;
    }
    cv_.notify_one();
}

LoggerStats AsyncLogger::stats() const {
    std::lock_guard<std::mutex> lock(mu_);
    LoggerStats s;
    s.enabled = enabled_.load(std::memory_order_relaxed);
    s.level = level();
    s.directory = log_dir_;
    s.active_file = active_file_path_;
    s.written_count = written_count_.load(std::memory_order_relaxed);
    s.dropped_count = dropped_count_.load(std::memory_order_relaxed);
    s.rotation_count = rotation_count_.load(std::memory_order_relaxed);
    return s;
}

void AsyncLogger::write_single_entry(const Entry& entry,
                                     std::string_view ts_str,
                                     std::ofstream& ofs,
                                     std::string& opened_path,
                                     bool& state_valid) {
    if (!ofs.is_open()) {
        dropped_count_.fetch_add(1, std::memory_order_relaxed);
        return;
    }
    ofs << ts_str << " [" << level_to_string(entry.level)
        << "] [" << entry.category << "] " << entry.message << '\n';
    if (ofs) {
        written_count_.fetch_add(1, std::memory_order_relaxed);
        return;
    }
    ofs.clear();
    ofs.close();
    opened_path.clear();
    state_valid = false;
    {
        std::lock_guard<std::mutex> lock(mu_);
        file_is_open_ = false;
        active_file_path_.clear();
    }
    dropped_count_.fetch_add(1, std::memory_order_relaxed);
}

void AsyncLogger::write_log_batch(const std::deque<Entry>& batch,
                                  bool& force_rot,
                                  std::ofstream& ofs,
                                  std::string& opened_path,
                                  std::size_t& processed_out) {
    CachedStreamState cached;
    processed_out = 0;
    for (const auto& entry : batch) {
        const std::string ts_str = format_timestamp_us(entry.ts);
        const std::string_view entry_date(ts_str.data(), 10);
        ensure_entry_stream(entry.ts, entry_date, force_rot, cached, ofs, opened_path);
        write_single_entry(entry, ts_str, ofs, opened_path, cached.valid);
        ++processed_out;
    }
    if (ofs.is_open()) ofs.flush();
}

bool AsyncLogger::dequeue_writer_work(std::deque<Entry>& batch,
                                      bool& force_rot,
                                      bool& do_close) {
    std::unique_lock<std::mutex> lock(mu_);
    if (queue_.empty() && !force_rotate_pending_ && !close_file_requested_) {
        worker_idle_ = true;
        flush_cv_.notify_all();
        cv_.wait(lock, [this]() {
            return stop_thread_ || !queue_.empty() ||
                   force_rotate_pending_ || close_file_requested_;
        });
    }
    if (stop_thread_ && queue_.empty() && !close_file_requested_) return false;
    worker_idle_ = false;
    batch.swap(queue_);
    force_rot = force_rotate_pending_;
    force_rotate_pending_ = false;
    do_close = close_file_requested_;
    close_file_requested_ = false;
    return true;
}

void AsyncLogger::close_stream_if_disabled(bool do_close,
                                           std::ofstream& ofs,
                                           std::string& opened_path) {
    if (!do_close && enabled_.load(std::memory_order_acquire)) return;
    if (ofs.is_open()) ofs.close();
    opened_path.clear();
    std::lock_guard<std::mutex> lock(mu_);
    if (!enabled_.load(std::memory_order_acquire)) {
        file_is_open_ = false;
        active_file_path_.clear();
    }
}

void AsyncLogger::writer_loop() {
    std::ofstream ofs;
    std::string opened_path;

    while (true) {
        std::deque<Entry> batch;
        bool force_rot = false;
        bool do_close = false;
        if (!dequeue_writer_work(batch, force_rot, do_close)) break;
        std::size_t processed = 0;
        try {
            if (batch.empty() && force_rot && !do_close &&
                enabled_.load(std::memory_order_acquire)) {
                handle_forced_rotation(ofs, opened_path);
            } else if (!batch.empty()) {
                write_log_batch(batch, force_rot, ofs, opened_path, processed);
            }
        } catch (...) {
            // Never allow filesystem or stream exceptions to terminate the background logger thread.
            if (batch.size() > processed) {
                dropped_count_.fetch_add(batch.size() - processed, std::memory_order_relaxed);
            }
        }
        close_stream_if_disabled(do_close, ofs, opened_path);
    }

    if (ofs.is_open()) {
        ofs.flush();
        ofs.close();
    }
}

} // namespace astrolabe
