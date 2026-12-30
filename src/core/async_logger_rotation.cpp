#include <astrolabe/core/async_logger.hpp>
#include <astrolabe/core/string_utils.hpp>

#include <algorithm>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <mutex>
#include <string>
#include <string_view>
#include <system_error>
#include <vector>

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

[[nodiscard]] std::string format_date_tag(std::chrono::system_clock::time_point tp) {
    const std::time_t tt = std::chrono::system_clock::to_time_t(tp);
    const std::tm u = to_utc_tm(tt);
    char buf[16];
    std::snprintf(buf, sizeof(buf), "%04d-%02d-%02d",
                  u.tm_year + 1900, u.tm_mon + 1, u.tm_mday);
    return std::string(buf);
}

[[nodiscard]] std::string format_file_suffix(std::chrono::system_clock::time_point tp,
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

struct ExistingDateScan {
    bool has_any{false};
    std::uint64_t max_seq{0};
};

[[nodiscard]] ExistingDateScan scan_existing_date_logs_unlocked(const std::string& log_dir,
                                                                std::string_view date_tag) {
    namespace fs = std::filesystem;
    ExistingDateScan out;
    std::error_code ec;
    if (!fs::exists(log_dir, ec)) return out;
    fs::directory_iterator it(log_dir, ec);
    if (ec) return out;

    const std::string prefix = "astrolabe_" + std::string(date_tag);
    for (const fs::directory_iterator end; it != end; it.increment(ec)) {
        if (ec) break;
        std::error_code ent_ec;
        if (!it->is_regular_file(ent_ec) || ent_ec || it->path().extension() != ".log") continue;
        const std::string stem = it->path().stem().string();
        if (stem == prefix) {
            out.has_any = true;
        } else if (stem.size() > prefix.size() + 1 && stem.rfind(prefix + "_", 0) == 0) {
            out.has_any = true;
            const auto last_sep = stem.rfind('_');
            if (last_sep != std::string::npos && last_sep + 1 < stem.size()) {
                if (auto seq = parse_u64(std::string_view(stem).substr(last_sep + 1))) {
                    out.max_seq = std::max(out.max_seq, *seq);
                }
            }
        }
    }
    return out;
}

[[nodiscard]] bool is_active_log_file(const std::filesystem::path& candidate,
                                      const std::filesystem::path& active_norm,
                                      std::string_view active_filename) noexcept {
    if (active_filename.empty()) return false;
    if (candidate.filename().string() == active_filename ||
        candidate.lexically_normal() == active_norm) {
        return true;
    }
    std::error_code eq_ec;
    return std::filesystem::equivalent(candidate, active_norm, eq_ec) && !eq_ec;
}

} // namespace

void AsyncLogger::prune_retained_files_unlocked(const std::string& log_dir,
                                                const std::string& active_file_path,
                                                std::size_t max_retained_files) {
    namespace fs = std::filesystem;
    std::error_code ec;
    if (max_retained_files == 0 || !fs::exists(log_dir, ec)) return;
    fs::directory_iterator it(log_dir, ec);
    if (ec) return;
    const fs::path active_norm = fs::path(active_file_path).lexically_normal();
    const std::string active_name = active_norm.filename().string();

    std::vector<fs::path> inactive_logs;
    for (const fs::directory_iterator end; it != end; it.increment(ec)) {
        if (ec) break;
        std::error_code entry_ec;
        if (!it->is_regular_file(entry_ec) || entry_ec) continue;
        const auto name = it->path().filename().string();
        if (name.rfind("astrolabe_", 0) == 0 && it->path().extension() == ".log") {
            if (!is_active_log_file(it->path(), active_norm, active_name)) {
                inactive_logs.push_back(it->path());
            }
        }
    }
    const std::size_t max_inactive =
        active_name.empty() ? max_retained_files : (max_retained_files - 1);
    if (inactive_logs.size() <= max_inactive) return;
    std::sort(inactive_logs.begin(), inactive_logs.end());
    const std::size_t to_remove = inactive_logs.size() - max_inactive;
    for (std::size_t i = 0; i < to_remove; ++i) {
        fs::remove(inactive_logs[i], ec);
    }
}

AsyncLogger::RotationPlan AsyncLogger::plan_rotation_locked(
    std::chrono::system_clock::time_point ts,
    bool force,
    bool disk_has_date_files,
    std::uint64_t disk_max_seq) const {
    const std::string date_tag = format_date_tag(ts);
    const bool elapsed_exceeded =
        file_is_open_ && ((ts - active_file_opened_at_) >= rotation_interval_s_);
    const bool day_changed = file_is_open_ && (date_tag != active_date_tag_);
    if (file_is_open_ && !force && !elapsed_exceeded && !day_changed) {
        return RotationPlan{active_file_path_, active_date_tag_, active_file_opened_at_,
                            log_dir_, max_retained_files_, 0, false, false};
    }

    const bool was_open = file_is_open_;
    const bool same_day_reopen = !was_open && ((date_tag == active_date_tag_) || disk_has_date_files);
    const bool need_time_suffix = (was_open && (date_tag == active_date_tag_)) || same_day_reopen;

    std::uint64_t rot_seq = 0;
    const bool update_seq = (was_open || same_day_reopen);
    if (update_seq) {
        const std::uint64_t cur = rotation_count_.load(std::memory_order_relaxed);
        rot_seq = std::max(cur + 1, disk_max_seq + 1);
    }

    const std::string filename =
        "astrolabe_" + format_file_suffix(ts, rot_seq, need_time_suffix) + ".log";
    return RotationPlan{
        (std::filesystem::path(log_dir_) / filename).string(),
        date_tag,
        ts,
        log_dir_,
        max_retained_files_,
        rot_seq,
        update_seq,
        true,
    };
}

AsyncLogger::RotationPlan AsyncLogger::resolve_rotation_plan(
    std::chrono::system_clock::time_point ts,
    bool force) {
    const std::string date_tag = format_date_tag(ts);
    std::string cold_scan_dir;
    {
        std::lock_guard<std::mutex> lock(mu_);
        const bool elapsed_exceeded =
            file_is_open_ && ((ts - active_file_opened_at_) >= rotation_interval_s_);
        const bool day_changed = file_is_open_ && (date_tag != active_date_tag_);
        if (file_is_open_ && !force && !elapsed_exceeded && !day_changed) {
            return RotationPlan{active_file_path_, active_date_tag_, active_file_opened_at_,
                                log_dir_, max_retained_files_, 0, false, false};
        }
        if (!file_is_open_ && active_date_tag_.empty()) {
            cold_scan_dir = log_dir_;
        }
    }

    ExistingDateScan disk_scan;
    if (!cold_scan_dir.empty()) {
        disk_scan = scan_existing_date_logs_unlocked(cold_scan_dir, date_tag);
    }

    std::lock_guard<std::mutex> lock(mu_);
    return plan_rotation_locked(ts, force, disk_scan.has_any, disk_scan.max_seq);
}

void AsyncLogger::open_stream_and_prune(const RotationPlan& plan,
                                        std::ofstream& ofs,
                                        std::string& opened_path,
                                        CachedStreamState& cached) {
    if (!plan.rot_dir.empty()) {
        std::error_code ec;
        std::filesystem::create_directories(plan.rot_dir, ec);
    }
    std::ofstream candidate(plan.target_path, std::ios::out | std::ios::app);
    if (!candidate.is_open()) {
        // Leave any currently open stream and rotation metadata intact on open failure.
        cached.valid = false;
        return;
    }
    if (ofs.is_open()) {
        ofs.flush();
        ofs.close();
    }
    ofs = std::move(candidate);
    opened_path = plan.target_path;
    {
        std::lock_guard<std::mutex> lock(mu_);
        active_file_path_ = plan.target_path;
        active_date_tag_ = plan.date_tag;
        active_file_opened_at_ = plan.opened_at;
        file_is_open_ = true;
        if (plan.update_rot_seq) {
            rotation_count_.store(plan.next_rot_seq, std::memory_order_relaxed);
        }
    }
    cached = {plan.target_path, plan.date_tag, plan.opened_at, true};
    if (plan.rotated) {
        prune_retained_files_unlocked(plan.rot_dir, plan.target_path, plan.max_retained);
    }
}

void AsyncLogger::handle_forced_rotation(std::ofstream& ofs, std::string& opened_path) {
    // Capture timestamp BEFORE locking mu_ so external clock_fn_ is never invoked under lock.
    const auto ts = now();
    const RotationPlan plan = resolve_rotation_plan(ts, true);
    CachedStreamState state;
    open_stream_and_prune(plan, ofs, opened_path, state);
}

void AsyncLogger::ensure_entry_stream(std::chrono::system_clock::time_point ts,
                                      std::string_view entry_date,
                                      bool& force_rot,
                                      CachedStreamState& cached,
                                      std::ofstream& ofs,
                                      std::string& opened_path) {
    const bool need_check =
        !cached.valid || force_rot || (entry_date != cached.date_tag) ||
        ((ts - cached.opened_at) >= rotation_interval_s_);

    RotationPlan plan;
    if (need_check) {
        plan = resolve_rotation_plan(ts, force_rot);
        force_rot = false;
        if (!plan.rotated && plan.target_path == opened_path && ofs.is_open()) {
            cached = {plan.target_path, plan.date_tag, plan.opened_at, true};
            return;
        }
    } else if (cached.target_path == opened_path && ofs.is_open()) {
        return;
    } else {
        plan = resolve_rotation_plan(ts, false);
    }
    open_stream_and_prune(plan, ofs, opened_path, cached);
}

} // namespace astrolabe
