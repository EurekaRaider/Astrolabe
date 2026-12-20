#pragma once

#include <astrolabe/core/aligned_pool.hpp>
#include <astrolabe/core/string_utils.hpp>
#include <astrolabe/core/types.hpp>
#include <astrolabe/engine/host_engine.hpp>
#include <astrolabe/hal/rf_device.hpp>

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <future>
#include <iomanip>
#include <locale>
#include <optional>
#include <span>
#include <sstream>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace astrolabe::engine_detail {

template <typename T>
void drain_futures(std::vector<std::future<T>>& futures) noexcept {
    for (auto& f : futures) {
        if (f.valid()) {
            f.wait();
        }
    }
}

template <typename T>
struct FutureDrainGuard {
    std::vector<std::future<T>>& futures;
    ~FutureDrainGuard() { drain_futures(futures); }
};

[[nodiscard]] inline std::uint64_t utc_now_epoch_ms() noexcept {
    const auto now = std::chrono::system_clock::now();
    return static_cast<std::uint64_t>(
        std::chrono::duration_cast<std::chrono::milliseconds>(now.time_since_epoch()).count());
}

[[nodiscard]] inline std::string fmt_db(double val_db) {
    std::ostringstream oss;
    oss.imbue(std::locale::classic());
    oss << std::fixed << std::setprecision(2) << val_db;
    return oss.str();
}

[[nodiscard]] inline bool is_auto_loss_keyword(std::string_view upper_tok) noexcept {
    return upper_tok == "AUTO" || upper_tok == "TABLE" || upper_tok == "TABL" ||
           upper_tok == "OFF";
}

// Parse a per-test loss override value:
//   - "AUTO" / "TABLE" / "TABL" / "OFF" -> clears override (falls back to active fixture Loss Table)
//   - "<db>"                            -> uniform scalar override for all channels
//   - "<ch0_db_or_AUTO>|<ch1>|..."      -> per-channel overrides (rejects empty tokens / trailing '|')
[[nodiscard]] inline Result<std::vector<std::optional<double>>> parse_pipe_delimited_loss_list(
    std::string_view trimmed) {
    std::vector<std::optional<double>> ch_vals_db;
    std::size_t pos = 0;
    while (true) {
        const std::size_t bar = trimmed.find('|', pos);
        const std::string_view seg = (bar == std::string_view::npos)
                                         ? trimmed.substr(pos)
                                         : trimmed.substr(pos, bar - pos);
        const std::string_view tok = trim_view(seg);
        if (tok.empty()) {
            return make_error(ErrorCode::InvalidArgument,
                              "Empty token in per-channel loss_db list: '" + std::string(trimmed) +
                                  "'");
        }
        if (is_auto_loss_keyword(to_upper(tok))) {
            ch_vals_db.emplace_back(std::nullopt);
        } else {
            auto val_db = parse_double(tok);
            if (!val_db) {
                return make_error(ErrorCode::InvalidArgument,
                                  "Invalid per-channel loss_db value: '" + std::string(tok) + "'");
            }
            ch_vals_db.emplace_back(*val_db);
        }
        if (bar == std::string_view::npos) break;
        pos = bar + 1;
    }
    return ch_vals_db;
}

[[nodiscard]] inline Result<void> parse_loss_override_value(
    std::string_view raw,
    std::optional<double>& scalar_db_out,
    std::vector<std::optional<double>>& per_ch_db_out) {
    const std::string trimmed = trim(raw);
    if (trimmed.empty()) {
        return make_error(ErrorCode::InvalidArgument, "Empty loss_db override value");
    }
    if (is_auto_loss_keyword(to_upper(trimmed))) {
        scalar_db_out.reset();
        per_ch_db_out.clear();
        return {};
    }
    if (trimmed.find('|') != std::string::npos) {
        auto list_res = parse_pipe_delimited_loss_list(trimmed);
        if (!list_res) return std::unexpected(list_res.error());
        scalar_db_out.reset();
        per_ch_db_out = std::move(*list_res);
        return {};
    }
    auto val_db = parse_double(trimmed);
    if (!val_db) {
        return make_error(ErrorCode::InvalidArgument, "Invalid loss_db value: '" + trimmed + "'");
    }
    scalar_db_out = *val_db;
    per_ch_db_out.clear();
    return {};
}

// Extract optional per-test path loss override from a ParameterMap without mutating global config.
// Recognizes "vsa_loss_db" (VSA) / "vsg_loss_db" (VSG), "loss_db", and "loss" (case-insensitive).
[[nodiscard]] inline Result<void> apply_loss_override_from_params(
    const ParameterMap& params,
    RfDirection dir,
    std::optional<double>& scalar_db_out,
    std::vector<std::optional<double>>& per_ch_db_out) {
    const std::string_view dir_key = (dir == RfDirection::Rx) ? "VSA_LOSS_DB" : "VSG_LOSS_DB";
    std::optional<std::string> found_dir;
    std::optional<std::string> found_generic;
    for (const auto& [k, v] : params) {
        const std::string ku = to_upper(trim_view(k));
        if (ku == dir_key) {
            found_dir = v;
        } else if (ku == "LOSS_DB" || ku == "LOSS") {
            found_generic = v;
        }
    }
    if (found_dir) {
        return parse_loss_override_value(*found_dir, scalar_db_out, per_ch_db_out);
    }
    if (found_generic) {
        return parse_loss_override_value(*found_generic, scalar_db_out, per_ch_db_out);
    }
    return {};
}

// Extract optional case-insensitive "fixture" override from a ParameterMap ("AUTO" clears to
// follow the global active fixture).
inline void apply_fixture_override_from_params(const ParameterMap& params,
                                               std::string& fixture_id_out) {
    for (const auto& [k, v] : params) {
        if (to_upper(trim_view(k)) == "FIXTURE") {
            const std::string norm = to_upper(trim(v));
            if (norm == "AUTO") {
                fixture_id_out.clear();
            } else if (!norm.empty()) {
                fixture_id_out = norm;
            }
        }
    }
}

[[nodiscard]] Result<void> check_pre_capture_dynamic_range(const HardwareCapabilities& caps,
                                                           const VsaConfig& cfg,
                                                           const SignalCharacteristics& sig);

[[nodiscard]] Result<void> check_post_capture_dynamic_range(const HardwareCapabilities& caps,
                                                            const VsaConfig& cfg,
                                                            const SignalCharacteristics& sig,
                                                            const CalibratedIqBurst& burst);

void attach_capture_visuals(MeasurementResult& res,
                            const CalibratedIqBurst& burst,
                            const VsaConfig& cfg);

struct StationPlan {
    StationBinding st;
    VsaConfig scfg;
    ParameterMap merged_params;
    double applied_loss_db{0.0};
};

struct ParallelSchedulePlan {
    std::vector<StationPlan> plans;
    std::vector<std::size_t> all_channels;
    double min_freq_hz{0.0};
    double max_freq_hz{0.0};
    double fs_st_hz{1e3};
    double bw_st_hz{1e3};
    double decim_f{1.0};
    double wide_fs_hz{1e3};
    double wide_bw_hz{1e3};
    double wide_cap_time_s{0.0};
    double min_ref_level_dbm{0.0};
    double max_ref_level_dbm{0.0};
    std::optional<double> shared_gain_override_db;
    bool can_parallel{false};
    std::string arbitration_note;
};

struct SharedDdcCtx {
    CalibratedIqBurst wide_burst;
    std::vector<std::size_t> all_channels;
    std::vector<float> ddc_lpf;
};

[[nodiscard]] ParallelSchedulePlan build_multi_dut_schedule_plan(
    const std::vector<StationBinding>& list,
    const VsaConfig& base_cfg,
    const HardwareCapabilities& caps,
    const StandardRegistry& standards);

void decimate_shifted_channel(std::span<const ComplexF> wide_ch,
                              AlignedSlabPool<ComplexF>& slab_pool,
                              double dphi_rad,
                              std::span<const float> ddc_lpf,
                              std::size_t decim,
                              std::span<ComplexF> out_ch);

[[nodiscard]] CalibratedIqBurst extract_station_burst_ddc(const SharedDdcCtx& ctx,
                                                          const IRfDevice& device,
                                                          AlignedSlabPool<ComplexF>& slab_pool,
                                                          const StationPlan& plan,
                                                          double mid_freq_hz,
                                                          double wide_fs_hz,
                                                          double fs_st_hz,
                                                          std::size_t decim);

} // namespace astrolabe::engine_detail
