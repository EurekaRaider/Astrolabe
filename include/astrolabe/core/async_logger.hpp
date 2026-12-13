#pragma once

#include <astrolabe/core/types.hpp>

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <functional>
#include <iosfwd>
#include <mutex>
#include <string>
#include <string_view>
#include <thread>

namespace astrolabe {

enum class LogLevel : std::uint8_t {
    Debug = 0,
    Info = 1,
    Warn = 2,
    Error = 3,
};

struct LoggerStats {
    bool enabled{false};
    LogLevel level{LogLevel::Info};
    std::string directory;
    std::string active_file;
    std::uint64_t written_count{0};
    std::uint64_t dropped_count{0};
    std::uint64_t rotation_count{0};
};

// High-performance asynchronous daily-rotating (24-hour) logger:
//   - Disabled by default: single relaxed atomic load (~0.3 ns) with zero I/O or formatting.
//   - Dynamically toggled ON / OFF at runtime via SCPI (SYSTem:LOG:STATe ON|OFF).
//   - Background writer thread drains a bounded queue so RF/DSP hot threads never block on disk.
//   - Strict 24-hour / calendar-day automatic rotation (astrolabe_YYYY-MM-DD.log) + retention cap.
class AsyncLogger {
public:
    using ClockFn = std::function<std::chrono::system_clock::time_point()>;

    explicit AsyncLogger(std::string log_dir = "./logs",
                         std::chrono::seconds rotation_interval_s = std::chrono::hours(24),
                         std::size_t max_queue_entries = 8192,
                         std::size_t max_retained_files = 14,
                         ClockFn clock_fn = nullptr);
    ~AsyncLogger();

    AsyncLogger(const AsyncLogger&) = delete;
    AsyncLogger& operator=(const AsyncLogger&) = delete;

    // Zero-overhead inline fast path when disabled
    [[nodiscard]] bool is_enabled() const noexcept {
        return enabled_.load(std::memory_order_relaxed);
    }

    [[nodiscard]] Result<void> set_enabled(bool enable);
    [[nodiscard]] Result<void> set_directory(const std::string& dir);
    void set_level(LogLevel lvl) noexcept {
        level_.store(static_cast<std::uint8_t>(lvl), std::memory_order_relaxed);
    }
    [[nodiscard]] LogLevel level() const noexcept {
        return static_cast<LogLevel>(level_.load(std::memory_order_relaxed));
    }

    // Force immediate rotation (also happens automatically every 24 hours / UTC date rollover)
    void force_rotate();
    // Wait until all currently queued messages are flushed to disk
    void flush();

    void log(LogLevel lvl, std::string_view category, std::string_view message);

    [[nodiscard]] LoggerStats stats() const;
    [[nodiscard]] static std::string level_to_string(LogLevel lvl);
    [[nodiscard]] static Result<LogLevel> parse_level(std::string_view text);

    // Global process-wide logger accessor (OFF by default)
    [[nodiscard]] static AsyncLogger& global();

private:
    struct Entry {
        std::chrono::system_clock::time_point ts;
        LogLevel level{LogLevel::Info};
        std::string category;
        std::string message;
    };

    struct CachedStreamState {
        std::string target_path;
        std::string date_tag;
        std::chrono::system_clock::time_point opened_at{};
        bool valid{false};
    };

    void writer_loop();
    [[nodiscard]] bool dequeue_writer_work(std::deque<Entry>& batch,
                                           bool& force_rot,
                                           bool& do_close);
    void handle_forced_rotation(std::ofstream& ofs, std::string& opened_path);
    void write_log_batch(const std::deque<Entry>& batch,
                         bool& force_rot,
                         std::ofstream& ofs,
                         std::string& opened_path);
    void ensure_entry_stream(std::chrono::system_clock::time_point ts,
                             std::string_view entry_date,
                             bool& force_rot,
                             CachedStreamState& cached,
                             std::ofstream& ofs,
                             std::string& opened_path);
    void open_stream_and_prune(const std::string& target_path,
                               const std::string& rot_dir,
                               std::size_t rot_keep,
                               bool rotated,
                               std::ofstream& ofs,
                               std::string& opened_path,
                               bool& state_valid);
    void write_single_entry(const Entry& entry,
                            std::string_view ts_str,
                            std::ofstream& ofs,
                            std::string& opened_path,
                            bool& state_valid);
    void close_stream_if_disabled(bool do_close,
                                  std::ofstream& ofs,
                                  std::string& opened_path);
    [[nodiscard]] bool resolve_rotation_target(std::chrono::system_clock::time_point ts,
                                               bool force,
                                               CachedStreamState& out_state,
                                               std::string& out_dir,
                                               std::size_t& out_max_retained);
    [[nodiscard]] bool prepare_rotation_locked(std::chrono::system_clock::time_point ts,
                                               bool force,
                                               bool disk_has_date_files,
                                               std::uint64_t disk_max_seq,
                                               std::string& out_dir,
                                               std::size_t& out_max_retained);
    static void prune_retained_files_unlocked(const std::string& log_dir,
                                              const std::string& active_file_path,
                                              std::size_t max_retained_files);
    [[nodiscard]] std::chrono::system_clock::time_point now() const;

    // Release/acquire atomic on enabled_ (fast-path log() checks relaxed then re-checks under mu_).
    std::atomic<bool> enabled_{false};
    // Relaxed atomic log level threshold (single-word configuration knob).
    std::atomic<std::uint8_t> level_{static_cast<std::uint8_t>(LogLevel::Info)};
    // Relaxed atomic diagnostic counters updated on writer/producer paths.
    std::atomic<std::uint64_t> written_count_{0};
    std::atomic<std::uint64_t> dropped_count_{0};
    std::atomic<std::uint64_t> rotation_count_{0};

    // Immutable after construction (safe to read concurrently without locks).
    const std::chrono::seconds rotation_interval_s_;
    const std::size_t max_queue_entries_;
    const std::size_t max_retained_files_;
    const ClockFn clock_fn_;

    // Lock hierarchy: lifecycle_mu_ (outer: serializes set_enabled() and ~AsyncLogger() thread
    // lifecycle) -> mu_ (inner: guards queue_, directory/rotation state, and writer coordination).
    mutable std::mutex lifecycle_mu_;
    mutable std::mutex mu_;
    std::condition_variable cv_;       // Wakes writer_thread_ on enqueue/rotate/close/stop.
    std::condition_variable flush_cv_; // Wakes flush()/set_enabled(false) when writer is idle.
    std::deque<Entry> queue_;          // Guarded by mu_.
    std::string log_dir_;              // Guarded by mu_.
    std::string active_file_path_;     // Guarded by mu_.
    std::string active_date_tag_;      // Guarded by mu_.
    std::chrono::system_clock::time_point active_file_opened_at_{}; // Guarded by mu_.
    bool file_is_open_{false};         // Guarded by mu_.
    bool force_rotate_pending_{false}; // Guarded by mu_.
    bool close_file_requested_{false}; // Guarded by mu_.
    bool stop_thread_{false};          // Guarded by mu_.
    bool worker_idle_{true};           // Guarded by mu_.
    std::thread writer_thread_;        // Lifecycle guarded by lifecycle_mu_ (started under mu_).
};

} // namespace astrolabe
