#include <astrolabe/core/async_logger.hpp>

#include <algorithm>
#include <cctype>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <sstream>

namespace astrolabe {

namespace {

std::tm to_utc_tm(std::time_t tt) {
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
    const std::tm utc = to_utc_tm(tt);
    std::ostringstream oss;
    oss << std::put_time(&utc, "%Y-%m-%d");
    return oss.str();
}

std::string format_timestamp_us(std::chrono::system_clock::time_point tp) {
    const auto secs = std::chrono::time_point_cast<std::chrono::seconds>(tp);
    const auto us = std::chrono::duration_cast<std::chrono::microseconds>(tp - secs).count();
    const std::time_t tt = std::chrono::system_clock::to_time_t(secs);
    const std::tm utc = to_utc_tm(tt);
    std::ostringstream oss;
    oss << std::put_time(&utc, "%Y-%m-%dT%H:%M:%S")
        << '.' << std::setw(6) << std::setfill('0') << (us < 0 ? 0 : us) << 'Z';
    return oss.str();
}

std::string format_file_suffix(std::chrono::system_clock::time_point tp,
                               std::uint64_t rot_seq,
                               bool include_time) {
    const std::time_t tt = std::chrono::system_clock::to_time_t(tp);
    const std::tm utc = to_utc_tm(tt);
    std::ostringstream oss;
    if (include_time) {
        oss << std::put_time(&utc, "%Y-%m-%d_%H%M%S") << "_" << rot_seq;
    } else {
        oss << std::put_time(&utc, "%Y-%m-%d");
    }
    return oss.str();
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
    std::string up;
    up.reserve(text.size());
    for (char c : text) {
        up.push_back(static_cast<char>(std::toupper(static_cast<unsigned char>(c))));
    }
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
    cv_.notify_one();
    return {};
}

Result<void> AsyncLogger::set_enabled(bool enable) {
    std::unique_lock<std::mutex> lock(mu_);
    if (enable) {
        std::error_code ec;
        std::filesystem::create_directories(log_dir_, ec);
        if (ec) {
            return make_error(ErrorCode::StorageError,
                              "Failed to create log directory '" + log_dir_ + "': " + ec.message());
        }
        if (!writer_thread_.joinable()) {
            stop_thread_ = false;
            writer_thread_ = std::thread([this]() { writer_loop(); });
        }
        enabled_.store(true, std::memory_order_release);
        cv_.notify_one();
        return {};
    }

    // Disabling: stop new enqueues, wait for pending entries to flush, close file
    enabled_.store(false, std::memory_order_release);
    cv_.notify_one();
    flush_cv_.wait(lock, [this]() { return queue_.empty() && worker_idle_; });
    file_is_open_ = false;
    active_file_path_.clear();
    return {};
}

void AsyncLogger::force_rotate() {
    std::lock_guard<std::mutex> lock(mu_);
    force_rotate_pending_ = true;
    cv_.notify_one();
}

void AsyncLogger::flush() {
    std::unique_lock<std::mutex> lock(mu_);
    if (!writer_thread_.joinable()) {
        return;
    }
    cv_.notify_one();
    flush_cv_.wait(lock, [this]() { return queue_.empty() && worker_idle_; });
}

void AsyncLogger::log(LogLevel lvl, std::string_view category, std::string_view message) {
    if (!enabled_.load(std::memory_order_relaxed)) {
        return; // Fast-path zero overhead when logging is OFF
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

void AsyncLogger::prune_old_files_locked() {
    if (max_retained_files_ == 0) {
        return;
    }
    namespace fs = std::filesystem;
    std::error_code ec;
    if (!fs::exists(log_dir_, ec)) {
        return;
    }
    std::vector<fs::path> log_files;
    for (const auto& entry : fs::directory_iterator(log_dir_, ec)) {
        if (!entry.is_regular_file()) continue;
        const auto name = entry.path().filename().string();
        if (name.rfind("astrolabe_", 0) == 0 && entry.path().extension() == ".log") {
            log_files.push_back(entry.path());
        }
    }
    if (log_files.size() <= max_retained_files_) {
        return;
    }
    std::sort(log_files.begin(), log_files.end());
    const std::size_t to_remove = log_files.size() - max_retained_files_;
    for (std::size_t i = 0; i < to_remove; ++i) {
        fs::remove(log_files[i], ec);
    }
}

void AsyncLogger::open_or_rotate_locked(std::chrono::system_clock::time_point ts, bool force) {
    const std::string date_tag = format_date_tag(ts);
    const bool elapsed_exceeded =
        file_is_open_ && ((ts - active_file_opened_at_) >= rotation_interval_);
    const bool day_changed = file_is_open_ && (date_tag != active_date_tag_);

    if (file_is_open_ && !force && !elapsed_exceeded && !day_changed) {
        return;
    }

    std::error_code ec;
    std::filesystem::create_directories(log_dir_, ec);

    const bool was_open = file_is_open_;
    const std::uint64_t rot_seq = was_open ? (rotation_count_.fetch_add(1, std::memory_order_relaxed) + 1) : 0;
    const bool need_time_suffix = was_open && (date_tag == active_date_tag_);
    const std::string filename =
        "astrolabe_" + format_file_suffix(ts, rot_seq, need_time_suffix) + ".log";
    active_file_path_ = (std::filesystem::path(log_dir_) / filename).string();
    active_date_tag_ = date_tag;
    active_file_opened_at_ = ts;
    file_is_open_ = true;

    prune_old_files_locked();
}

void AsyncLogger::writer_loop() {
    std::ofstream ofs;
    std::string opened_path;

    while (true) {
        std::deque<Entry> batch;
        bool force_rot = false;
        {
            std::unique_lock<std::mutex> lock(mu_);
            if (queue_.empty() && !force_rotate_pending_) {
                worker_idle_ = true;
                flush_cv_.notify_all();
                cv_.wait(lock, [this]() {
                    return stop_thread_ || !queue_.empty() || force_rotate_pending_;
                });
            }
            if (stop_thread_ && queue_.empty()) {
                break;
            }
            worker_idle_ = false;
            batch.swap(queue_);
            force_rot = force_rotate_pending_;
            force_rotate_pending_ = false;
        }

        if (batch.empty() && !force_rot) {
            continue;
        }

        for (const auto& entry : batch) {
            std::string target_path;
            {
                std::lock_guard<std::mutex> lock(mu_);
                open_or_rotate_locked(entry.ts, force_rot);
                force_rot = false;
                target_path = active_file_path_;
            }

            if (target_path != opened_path || !ofs.is_open()) {
                if (ofs.is_open()) {
                    ofs.flush();
                    ofs.close();
                }
                ofs.open(target_path, std::ios::out | std::ios::app);
                opened_path = target_path;
            }

            if (ofs.is_open()) {
                ofs << format_timestamp_us(entry.ts) << " [" << level_to_string(entry.level)
                    << "] [" << entry.category << "] " << entry.message << '\n';
                written_count_.fetch_add(1, std::memory_order_relaxed);
            }
        }

        if (ofs.is_open()) {
            ofs.flush();
        }

        if (!enabled_.load(std::memory_order_acquire) && ofs.is_open()) {
            ofs.close();
            opened_path.clear();
        }
    }

    if (ofs.is_open()) {
        ofs.flush();
        ofs.close();
    }
}

} // namespace astrolabe
