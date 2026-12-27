#pragma once

#include <astrolabe/core/types.hpp>

#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <filesystem>
#include <limits>
#include <optional>
#include <string>
#include <string_view>
#include <thread>
#include <utility>

#ifdef _WIN32
#include <process.h>
#else
#include <unistd.h>
#endif

namespace astrolabe::test {

[[nodiscard]] inline std::filesystem::path unique_temp_path(std::string_view name) {
    static std::atomic<std::uint64_t> seq{0};
    const std::uint64_t id = seq.fetch_add(1, std::memory_order_relaxed);
#ifdef _WIN32
    const auto pid = static_cast<unsigned long>(_getpid());
#else
    const auto pid = static_cast<unsigned long>(::getpid());
#endif
    const std::string suffix = "_" + std::to_string(pid) + "_" + std::to_string(id);
    const std::filesystem::path p(name);
    if (p.has_extension()) {
        return std::filesystem::temp_directory_path() /
               (p.stem().string() + suffix + p.extension().string());
    }
    return std::filesystem::temp_directory_path() / (std::string(name) + suffix);
}

// RAII unique temporary file/directory guard that cleans up SQLite WAL/SHM sidecars on scope exit.
// Declare BEFORE SqliteCalibrationStore / HostEngine so sqlite3_close() completes before removal.
class ScopedTempPath {
public:
    explicit ScopedTempPath(std::string_view name) : path_(unique_temp_path(name)) {}
    ScopedTempPath(const ScopedTempPath&) = delete;
    ScopedTempPath& operator=(const ScopedTempPath&) = delete;
    ScopedTempPath(ScopedTempPath&& other) noexcept : path_(std::exchange(other.path_, {})) {}
    ScopedTempPath& operator=(ScopedTempPath&& other) noexcept {
        if (this != &other) {
            cleanup();
            path_ = std::exchange(other.path_, {});
        }
        return *this;
    }

    ~ScopedTempPath() { cleanup(); }

    [[nodiscard]] const std::filesystem::path& path() const noexcept { return path_; }
    [[nodiscard]] std::string string() const { return path_.string(); }

    void cleanup() const noexcept {
        if (path_.empty()) return;
        try {
            std::error_code ec;
            std::filesystem::remove_all(path_, ec);
            auto wal = path_;
            wal += "-wal";
            std::filesystem::remove(wal, ec);
            auto shm = path_;
            shm += "-shm";
            std::filesystem::remove(shm, ec);
        } catch (...) {
        }
    }

private:
    std::filesystem::path path_;
};

template <typename Pred>
[[nodiscard]] inline bool wait_until(Pred&& pred, int timeout_ms, int poll_ms = 5) {
    const auto deadline =
        std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
    while (!pred()) {
        if (std::chrono::steady_clock::now() >= deadline) {
            return false;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(poll_ms));
    }
    return true;
}

[[nodiscard]] inline double expect_metric(const MeasurementResult& res,
                                          std::string_view name,
                                          const char* file,
                                          int line) {
    if (const auto* m = res.find_metric(name)) {
        return m->value;
    }
    ADD_FAILURE_AT(file, line) << "Missing metric '" << name << "' in standard '" << res.standard
                               << "'";
    return std::numeric_limits<double>::quiet_NaN();
}

[[nodiscard]] inline double expect_metric(const std::optional<MeasurementResult>& res,
                                          std::string_view name,
                                          const char* file,
                                          int line) {
    if (!res.has_value()) {
        ADD_FAILURE_AT(file, line) << "Empty std::optional<MeasurementResult> when reading '"
                                   << name << "'";
        return std::numeric_limits<double>::quiet_NaN();
    }
    return expect_metric(*res, name, file, line);
}

[[nodiscard]] inline double expect_metric(const Result<MeasurementResult>& res,
                                          std::string_view name,
                                          const char* file,
                                          int line) {
    if (!res.has_value()) {
        ADD_FAILURE_AT(file, line) << "Failed Result<MeasurementResult> when reading '" << name
                                   << "': " << res.error().message;
        return std::numeric_limits<double>::quiet_NaN();
    }
    return expect_metric(*res, name, file, line);
}

[[nodiscard]] inline double expect_metric(const MeasurementResult* res,
                                          std::string_view name,
                                          const char* file,
                                          int line) {
    if (!res) {
        ADD_FAILURE_AT(file, line) << "Null MeasurementResult* when reading '" << name << "'";
        return std::numeric_limits<double>::quiet_NaN();
    }
    return expect_metric(*res, name, file, line);
}

} // namespace astrolabe::test

#define ASTROLABE_EXPECT_METRIC(res, name) \
    ::astrolabe::test::expect_metric((res), (name), __FILE__, __LINE__)
