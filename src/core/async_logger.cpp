#include <astrolabe/core/async_logger.hpp>
#include <astrolabe/core/string_utils.hpp>

#include <algorithm>
#include <cstddef>
#include <cstdio>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <system_error>
#include <utility>
#include <vector>

namespace astrolabe {

namespace {

std::tm to_utc_tm(std::time_t tt) noexcept {
    std::tm out{};
#ifdef _WIN32
    gmtime_s(&out, &tt);
#else
    gmtime_r(&tt, &out);
#endif
    return out;
}

std::string format_date_tag(std::chrono::system_clock::time_point tp) {
    const std::time_t tt = std::chrono::system_clock::to_time_t(tp);
    const std::tm u = to_utc_tm(tt);
    char buf[16];
    std::snprintf(buf, sizeof(buf), "%04d-%02d-%02d",
                  u.tm_year + 1900, u.tm_mon + 1, u.tm_mday);
    return std::string(buf);
}

std::string format_timestamp_us(std::chrono::system_clock::time_point tp) {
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

std::string format_file_suffix(std::chrono::system_clock::time_point tp,
                               std::uint64_t rot_seq,
                               bool include_time) {
    const std::time_t tt = std::chrono::system_clock::to_time_t(tp);
    const std::tm u = to_utc_tm(tt);
    char buf[48];
    if (include_time) {
        std::snprintf(buf, sizeof(buf), "%04d-%02d-%02d_%02d%02d%02d_%06llu",
                      u.tm_year + 1900, u.tm_mon + 1, u.tm_mday,
                      u.tm_hour, u.tm_min, u.tm_sec,
                      static_cast<unsigned long long>(rot_seq));
    } else {
        std::snprintf(buf, sizeof(buf), "%04d-%02d-%02d",
                      u.tm_year + 1900, u.tm_mon + 1, u.tm_mday);
    }
    return std::string(buf);
}

} // namespace

AsyncLogger& AsyncLogger::global() {
    static AsyncLogger instance("./logs");
    return instance;
}

AsyncLogger::AsyncLogger(std::string log_dir,
                         std::chrono::seconds rotation_interval,
                         std::size_t max_queue_entries,
                         std::size_t max_retained_files,
                         ClockFn clock_fn)
    : rotation_interval_(rotation_interval.count() > 0 ? rotation_interval : std::chrono::hours(24)),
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
    const std::string up = to_upper(trim(text));
    if (up == "DEBUG" || up == "DBG") return LogLevel::Debug;
    if (up == "INFO" || up == "INF") return LogLevel::Info;
    if (up == "WARN" || up == "WARNING") return LogLevel::Warn;
    if (up == "ERROR" || up == "ERR") return LogLevel::Error;
    return make_error(ErrorCode::InvalidArgument, "Unknown log level: " + std::string(text));
}

Result<void> AsyncLogger::set_directory(const std::string& dir) {
    if (dir.empty()) {
        return make_error(ErrorCode::InvalidArgument, "Log directory cannot be empty");
    }
    std::lock_guard<std::mutex> lock(mu_);
    log_dir_ = dir;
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
        // Perform blocking filesystem creation outside mu_ so log() callers never contend on I/O.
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
    // Disabling: stop new enqueues, ask writer_loop to flush AND close ofs deterministically.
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
    if (!writer_thread_.joinable()) {
        return;
    }
    cv_.notify_one();
    flush_cv_.wait(lock, [this]() {
        return queue_.empty() && !force_rotate_pending_ && worker_idle_;
    });
}

void AsyncLogger::log(LogLevel lvl, std::string_view category, std::string_view message) {
    if (!enabled_.load(std::memory_order_relaxed)) {
        return;
    }
    if (static_cast<std::uint8_t>(lvl) < level_.load(std::memory_order_relaxed)) {
        return;
    }

    Entry e;
    e.ts = now();
    e.level = lvl;
    e.category.assign(category.begin(), category.end());
    e.message.assign(message.begin(), message.end());

    {
        std::lock_guard<std::mutex> lock(mu_);
        if (!enabled_.load(std::memory_order_relaxed)) {
            return;
        }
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

void AsyncLogger::ensure_dir_and_prune_unlocked(const std::string& log_dir,
                                                std::size_t max_retained_files) {
    namespace fs = std::filesystem;
    std::error_code ec;
    fs::create_directories(log_dir, ec);
    if (max_retained_files == 0 || !fs::exists(log_dir, ec)) {
        return;
    }
    std::vector<fs::path> log_files;
    fs::directory_iterator it(log_dir, ec);
    if (ec) {
        return;
    }
    const fs::directory_iterator end;
    while (it != end) {
        std::error_code entry_ec;
        if (it->is_regular_file(entry_ec) && !entry_ec) {
            const auto name = it->path().filename().string();
            if (name.rfind("astrolabe_", 0) == 0 && it->path().extension() == ".log") {
                log_files.push_back(it->path());
            }
        }
        it.increment(ec);
        if (ec) {
            break;
        }
    }
    if (log_files.size() <= max_retained_files) {
        return;
    }
    std::sort(log_files.begin(), log_files.end());
    const std::size_t to_remove = log_files.size() - max_retained_files;
    for (std::size_t i = 0; i < to_remove; ++i) {
        fs::remove(log_files[i], ec);
    }
}

bool AsyncLogger::prepare_rotation_locked(std::chrono::system_clock::time_point ts,
                                          bool force,
                                          std::string& out_dir,
                                          std::size_t& out_max_retained) {
    const std::string date_tag = format_date_tag(ts);
    const bool elapsed_exceeded =
        file_is_open_ && ((ts - active_file_opened_at_) >= rotation_interval_);
    const bool day_changed = file_is_open_ && (date_tag != active_date_tag_);

    if (file_is_open_ && !force && !elapsed_exceeded && !day_changed) {
        return false;
    }

    const bool was_open = file_is_open_;
    const std::uint64_t rot_seq =
        was_open ? (rotation_count_.fetch_add(1, std::memory_order_relaxed) + 1) : 0;
    const bool need_time_suffix = was_open && (date_tag == active_date_tag_);
    const std::string filename =
        "astrolabe_" + format_file_suffix(ts, rot_seq, need_time_suffix) + ".log";
    active_file_path_ = (std::filesystem::path(log_dir_) / filename).string();
    active_date_tag_ = date_tag;
    active_file_opened_at_ = ts;
    file_is_open_ = true;
    out_dir = log_dir_;
    out_max_retained = max_retained_files_;
    return true;
}

void AsyncLogger::handle_forced_rotation(std::ofstream& ofs, std::string& opened_path) {
    // Capture timestamp BEFORE locking mu_ so external clock_fn_ is never invoked under lock.
    const auto ts = now();
    std::string new_target;
    std::string rot_dir;
    std::size_t rot_keep = 0;
    bool rotated = false;
    {
        std::lock_guard<std::mutex> lock(mu_);
        rotated = prepare_rotation_locked(ts, true, rot_dir, rot_keep);
        new_target = active_file_path_;
    }
    if (rotated) {
        ensure_dir_and_prune_unlocked(rot_dir, rot_keep);
    }
    if (ofs.is_open()) {
        ofs.flush();
        ofs.close();
    }
    ofs.open(new_target, std::ios::out | std::ios::app);
    opened_path = ofs.is_open() ? new_target : std::string{};
    if (!ofs.is_open()) {
        std::lock_guard<std::mutex> lock(mu_);
        file_is_open_ = false;
        active_file_path_.clear();
    } else if (rotated) {
        ensure_dir_and_prune_unlocked(rot_dir, rot_keep);
    }
}

void AsyncLogger::write_log_batch(const std::deque<Entry>& batch,
                                  bool& force_rot,
                                  std::ofstream& ofs,
                                  std::string& opened_path) {
    // Cache active rotation state locally so normal non-rotating batches take only ONE lock.
    std::string cached_target;
    std::string cached_date;
    std::chrono::system_clock::time_point cached_opened_at{};
    bool have_cached = false;

    for (const auto& entry : batch) {
        const std::string ts_str = format_timestamp_us(entry.ts);
        const std::string_view entry_date(ts_str.data(), 10);
        const bool need_check =
            !have_cached || force_rot || (entry_date != cached_date) ||
            ((entry.ts - cached_opened_at) >= rotation_interval_);

        std::string rot_dir;
        std::size_t rot_keep = 0;
        bool rotated = false;
        if (need_check) {
            std::lock_guard<std::mutex> lock(mu_);
            rotated = prepare_rotation_locked(entry.ts, force_rot, rot_dir, rot_keep);
            force_rot = false;
            cached_target = active_file_path_;
            cached_date = active_date_tag_;
            cached_opened_at = active_file_opened_at_;
            have_cached = true;
        }
        if (rotated) {
            ensure_dir_and_prune_unlocked(rot_dir, rot_keep);
        }

        if (cached_target != opened_path || !ofs.is_open()) {
            if (ofs.is_open()) {
                ofs.flush();
                ofs.close();
            }
            ofs.open(cached_target, std::ios::out | std::ios::app);
            opened_path = ofs.is_open() ? cached_target : std::string{};
            if (!ofs.is_open()) {
                have_cached = false;
                std::lock_guard<std::mutex> lock(mu_);
                file_is_open_ = false;
                active_file_path_.clear();
            } else if (rotated) {
                ensure_dir_and_prune_unlocked(rot_dir, rot_keep);
            }
        }

        if (ofs.is_open()) {
            ofs << ts_str << " [" << level_to_string(entry.level)
                << "] [" << entry.category << "] " << entry.message << '\n';
            if (ofs) {
                written_count_.fetch_add(1, std::memory_order_relaxed);
            } else {
                ofs.clear();
                ofs.close();
                opened_path.clear();
                have_cached = false;
                {
                    std::lock_guard<std::mutex> lock(mu_);
                    file_is_open_ = false;
                    active_file_path_.clear();
                }
                dropped_count_.fetch_add(1, std::memory_order_relaxed);
            }
        } else {
            dropped_count_.fetch_add(1, std::memory_order_relaxed);
        }
    }

    if (ofs.is_open()) {
        ofs.flush();
    }
}

void AsyncLogger::writer_loop() {
    std::ofstream ofs;
    std::string opened_path;

    while (true) {
        std::deque<Entry> batch;
        bool force_rot = false;
        bool do_close = false;
        {
            std::unique_lock<std::mutex> lock(mu_);
            if (queue_.empty() && !force_rotate_pending_ && !close_file_requested_) {
                worker_idle_ = true;
                flush_cv_.notify_all();
                cv_.wait(lock, [this]() {
                    return stop_thread_ || !queue_.empty() ||
                           force_rotate_pending_ || close_file_requested_;
                });
            }
            if (stop_thread_ && queue_.empty() && !close_file_requested_) {
                break;
            }
            worker_idle_ = false;
            batch.swap(queue_);
            force_rot = force_rotate_pending_;
            force_rotate_pending_ = false;
            do_close = close_file_requested_;
            close_file_requested_ = false;
        }

        try {
            if (batch.empty() && force_rot && !do_close &&
                enabled_.load(std::memory_order_acquire)) {
                handle_forced_rotation(ofs, opened_path);
            } else if (!batch.empty()) {
                write_log_batch(batch, force_rot, ofs, opened_path);
            }
        } catch (...) {
            // Never allow filesystem or stream exceptions to terminate the background logger thread.
            dropped_count_.fetch_add(batch.size(), std::memory_order_relaxed);
        }

        if (do_close || !enabled_.load(std::memory_order_acquire)) {
            if (ofs.is_open()) {
                ofs.close();
            }
            opened_path.clear();
            std::lock_guard<std::mutex> lock(mu_);
            if (!enabled_.load(std::memory_order_acquire)) {
                file_is_open_ = false;
                active_file_path_.clear();
            }
        }
    }

    if (ofs.is_open()) {
        ofs.flush();
        ofs.close();
    }
}

} // namespace astrolabe
