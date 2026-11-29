#pragma once

#include <astrolabe/core/types.hpp>

#include <atomic>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <iostream>
#include <limits>
#include <string>
#include <string_view>
#include <thread>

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

template <typename FailureCounter>
[[nodiscard]] inline double require_metric(const MeasurementResult& res, std::string_view name,
                                           FailureCounter& failures, const char* file, int line) {
    if (const auto* m = res.find_metric(name)) {
        return m->value;
    }
    std::cerr << "[FAIL] " << file << ":" << line << " missing metric '" << name << "'\n";
    ++failures;
    return std::numeric_limits<double>::quiet_NaN();
}

template <typename FailureCounter>
[[nodiscard]] inline double require_metric(const std::optional<MeasurementResult>& res,
                                           std::string_view name, FailureCounter& failures,
                                           const char* file, int line) {
    if (!res.has_value()) {
        std::cerr << "[FAIL] " << file << ":" << line << " empty MeasurementResult for '" << name
                  << "'\n";
        ++failures;
        return std::numeric_limits<double>::quiet_NaN();
    }
    return require_metric(*res, name, failures, file, line);
}

template <typename FailureCounter>
[[nodiscard]] inline double require_metric(const Result<MeasurementResult>& res,
                                           std::string_view name, FailureCounter& failures,
                                           const char* file, int line) {
    if (!res.has_value()) {
        std::cerr << "[FAIL] " << file << ":" << line << " failed Result<MeasurementResult> for '"
                  << name << "': " << res.error().message << "\n";
        ++failures;
        return std::numeric_limits<double>::quiet_NaN();
    }
    return require_metric(*res, name, failures, file, line);
}

template <typename FailureCounter>
[[nodiscard]] inline double require_metric(const MeasurementResult* res, std::string_view name,
                                           FailureCounter& failures, const char* file, int line) {
    if (!res) {
        std::cerr << "[FAIL] " << file << ":" << line << " null MeasurementResult* for '" << name
                  << "'\n";
        ++failures;
        return std::numeric_limits<double>::quiet_NaN();
    }
    return require_metric(*res, name, failures, file, line);
}

} // namespace astrolabe::test

#define ASTROLABE_METRIC(res, name, failures) \
    ::astrolabe::test::require_metric((res), (name), (failures), __FILE__, __LINE__)
