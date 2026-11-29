#pragma once

#include <astrolabe/core/string_utils.hpp>
#include <astrolabe/core/types.hpp>
#include <astrolabe/dsp/simd_ops.hpp>
#include <astrolabe/hal/rf_device.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <future>
#include <iomanip>
#include <limits>
#include <locale>
#include <optional>
#include <sstream>
#include <string>
#include <string_view>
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

[[nodiscard]] inline std::string fmt_db(double v) {
    std::ostringstream oss;
    oss.imbue(std::locale::classic());
    oss << std::fixed << std::setprecision(2) << v;
    return oss.str();
}

// Parse a per-test loss override value:
//   - "AUTO" / "TABLE" / "OFF" -> clears override (falls back to active fixture Loss Table)
//   - "<db>"                   -> uniform scalar override for all channels
//   - "<ch0_db>|<ch1_db>|..."  -> per-channel overrides (for MIMO)
[[nodiscard]] inline Result<void> parse_loss_override_value(
    std::string_view raw,
    std::optional<double>& scalar_out,
    std::vector<std::optional<double>>& per_ch_out) {
    const std::string trimmed = trim(raw);
    if (trimmed.empty()) {
        return make_error(ErrorCode::InvalidArgument, "Empty loss_db override value");
    }
    const std::string upper = to_upper(trimmed);
    if (upper == "AUTO" || upper == "TABLE" || upper == "TABL" || upper == "OFF") {
        scalar_out.reset();
        per_ch_out.clear();
        return {};
    }
    if (trimmed.find('|') != std::string::npos) {
        std::vector<std::optional<double>> ch_vals;
        std::istringstream iss(trimmed);
        std::string tok;
        while (std::getline(iss, tok, '|')) {
            auto v = parse_double(tok);
            if (!v) {
                return make_error(ErrorCode::InvalidArgument,
                                  "Invalid per-channel loss_db value: '" + tok + "'");
            }
            ch_vals.push_back(*v);
        }
        if (ch_vals.empty()) {
            return make_error(ErrorCode::InvalidArgument, "Empty per-channel loss_db list");
        }
        scalar_out.reset();
        per_ch_out = std::move(ch_vals);
        return {};
    }
    auto v = parse_double(trimmed);
    if (!v) {
        return make_error(ErrorCode::InvalidArgument,
                          "Invalid loss_db value: '" + trimmed + "'");
    }
    scalar_out = *v;
    per_ch_out.clear();
    return {};
}

// Extract optional per-test path loss override from a ParameterMap without mutating global config.
// Recognizes "vsa_loss_db" (VSA) / "vsg_loss_db" (VSG), "loss_db", and "loss" (case-insensitive).
[[nodiscard]] inline Result<void> apply_loss_override_from_params(
    const ParameterMap& params,
    RfDirection dir,
    std::optional<double>& scalar_out,
    std::vector<std::optional<double>>& per_ch_out) {
    const std::string dir_key = (dir == RfDirection::Rx) ? "VSA_LOSS_DB" : "VSG_LOSS_DB";
    std::optional<std::string> found_dir;
    std::optional<std::string> found_generic;
    for (const auto& [k, v] : params) {
        const std::string ku = to_upper(k);
        if (ku == dir_key) {
            found_dir = v;
        } else if (ku == "LOSS_DB" || ku == "LOSS") {
            found_generic = v;
        }
    }
    if (found_dir) {
        return parse_loss_override_value(*found_dir, scalar_out, per_ch_out);
    }
    if (found_generic) {
        return parse_loss_override_value(*found_generic, scalar_out, per_ch_out);
    }
    return {};
}

// Stage A: Pre-capture dynamic range & hardware suitability check combining
// HardwareCapabilities (HAL) and SignalCharacteristics (Standard).
[[nodiscard]] inline Result<void> check_pre_capture_dynamic_range(const HardwareCapabilities& caps,
                                                    const VsaConfig& cfg,
                                                    const SignalCharacteristics& sig) {
    // When hw_gain_override_db is explicitly set, the operator is commanding RF gain directly
    // rather than declaring expected input power via VSA:REFL. Hardware bounds, calibrated linear
    // gain ceilings, and post-capture live ADC clipping / peak power guardrails enforce safety.
    if (!cfg.hw_gain_override_db) {
        if (cfg.ref_level_dbm > caps.rx_max_ref_level_dbm) {
            return make_error(
                ErrorCode::DynamicRangeOverload,
                "Signal overdriven (dynamic range overload): VSA:REFL (" +
                    fmt_db(cfg.ref_level_dbm) + " dBm) exceeds " + caps.model_name +
                    " max reference level (" + fmt_db(caps.rx_max_ref_level_dbm) +
                    " dBm). How to fix: lower VSA:REFL to <= " +
                    fmt_db(caps.rx_max_ref_level_dbm) +
                    " dBm and insert an external RF attenuator (configured in ROUT:VSA:LOSS) if "
                    "DUT power is higher.");
        }
        if (cfg.ref_level_dbm < caps.rx_min_ref_level_dbm) {
            return make_error(
                ErrorCode::DynamicRangeUnderload,
                "Signal underdriven (dynamic range underload): VSA:REFL (" +
                    fmt_db(cfg.ref_level_dbm) + " dBm) is below " + caps.model_name +
                    " min reference level (" + fmt_db(caps.rx_min_ref_level_dbm) +
                    " dBm). How to fix: raise VSA:REFL to >= " +
                    fmt_db(caps.rx_min_ref_level_dbm) +
                    " dBm, reduce external fixture loss, or use an external low-noise amplifier.");
        }
        const double expected_peak_dbm = cfg.ref_level_dbm + sig.papr_db;
        if (expected_peak_dbm > caps.rx_max_peak_input_dbm) {
            return make_error(
                ErrorCode::DynamicRangeOverload,
                "Signal overdriven (dynamic range overload): expected signal peak (REFL " +
                    fmt_db(cfg.ref_level_dbm) + " + PAPR " + fmt_db(sig.papr_db) + " = " +
                    fmt_db(expected_peak_dbm) + " dBm) exceeds " + caps.model_name +
                    " peak ceiling (" + fmt_db(caps.rx_max_peak_input_dbm) +
                    " dBm). How to fix: add external attenuation, lower VSA:REFL to <= " +
                    fmt_db(caps.rx_max_peak_input_dbm - sig.papr_db) +
                    " dBm, or reduce DUT TX power.");
        }
    }
    if (sig.required_evm_floor_db < caps.typical_evm_floor_db) {
        return make_error(
            ErrorCode::DynamicRangeUnderload,
            "Dynamic range insufficient: signal requires residual EVM floor <= " +
                fmt_db(sig.required_evm_floor_db) + " dB, but " + caps.model_name +
                " hardware floor is " + fmt_db(caps.typical_evm_floor_db) +
                " dB. How to fix: switch to a higher-linearity front-end (e.g. X410 ZBX) or test "
                "a lower modulation order.");
    }
    return {};
}

// Stage B: Post-capture live dynamic range check across all captured RX channels.
[[nodiscard]] inline Result<void> check_post_capture_dynamic_range(const HardwareCapabilities& caps,
                                                     const VsaConfig& cfg,
                                                     const SignalCharacteristics& sig,
                                                     const CalibratedIqBurst& burst) {
    const std::size_t n_ch = std::max<std::size_t>(1, burst.meta.num_channels);
    const double bw_hz = std::max(1.0, sig.occupied_bw_hz);

    double worst_conn_peak_dbm = -std::numeric_limits<double>::infinity();
    double worst_meas_peak_dbm = -std::numeric_limits<double>::infinity();
    double best_margin_db = -std::numeric_limits<double>::infinity();
    double best_meas_rms_dbm = -200.0;
    double best_eff_min_dbm = -200.0;
    double best_loss_db = burst.meta.applied_fixture_loss_db;

    for (std::size_t c = 0; c < n_ch; ++c) {
        const auto pstats = dsp::compute_power_stats_mw(burst.channel_view(c));
        const double ch_loss_db = (c < burst.meta.channel_fixture_loss_db.size())
                                      ? burst.meta.channel_fixture_loss_db[c]
                                      : burst.meta.applied_fixture_loss_db;
        const double ch_adc_fs_dbm =
            (c < burst.meta.channel_hw_gains_db.size())
                ? std::min(caps.rx_max_peak_input_dbm,
                           caps.rx_zero_dbfs_gain_db - burst.meta.channel_hw_gains_db[c])
                : burst.meta.adc_full_scale_dbm;
        const double ch_rms_dbm = 10.0 * std::log10(std::max(1e-20, pstats.mean_mw));
        const double ch_peak_dbm = 10.0 * std::log10(std::max(1e-20, pstats.peak_mw));
        const double ch_conn_peak_dbm = ch_peak_dbm - ch_loss_db;
        if (ch_conn_peak_dbm > worst_conn_peak_dbm) {
            worst_conn_peak_dbm = ch_conn_peak_dbm;
            worst_meas_peak_dbm = ch_peak_dbm;
        }
        const double thermal_min_dbm =
            burst.meta.noise_floor_dbm_hz + 10.0 * std::log10(bw_hz) + ch_loss_db +
            sig.min_required_snr_db;
        const double adc_min_dbm =
            ch_adc_fs_dbm + ch_loss_db - caps.rx_instantaneous_dr_db + sig.min_required_snr_db;
        const double ch_eff_min_dbm = std::max(thermal_min_dbm, adc_min_dbm);
        const double margin_db = ch_rms_dbm - ch_eff_min_dbm;
        if (margin_db > best_margin_db) {
            best_margin_db = margin_db;
            best_meas_rms_dbm = ch_rms_dbm;
            best_eff_min_dbm = ch_eff_min_dbm;
            best_loss_db = ch_loss_db;
        }
    }

    if (burst.meta.is_saturated || worst_conn_peak_dbm > caps.rx_max_peak_input_dbm) {
        if (cfg.hw_gain_override_db) {
            const double suggested_gain = std::max(
                caps.rx_min_gain_db,
                std::floor(caps.rx_zero_dbfs_gain_db - worst_conn_peak_dbm - 4.0));
            return make_error(
                ErrorCode::DynamicRangeOverload,
                "Signal overdriven (dynamic range overload / ADC clipping): measured peak " +
                    fmt_db(worst_meas_peak_dbm) + " dBm (connector " + fmt_db(worst_conn_peak_dbm) +
                    " dBm) exceeded ADC/RF ceiling " + fmt_db(burst.meta.adc_full_scale_dbm) +
                    " dBm at manual VSA:GAIN=" + fmt_db(*cfg.hw_gain_override_db) +
                    " dB. How to fix: lower VSA:GAIN (e.g. to <= " + fmt_db(suggested_gain) +
                    " dB, or set VSA:GAIN AUTO), add external RF attenuation, or reduce DUT TX "
                    "power.");
        }
        // 0 dBFS sits at REFL + 6 dB, so REFL = connector_peak - 2 dB restores 4 dB peak headroom.
        const double suggested_refl = std::min(caps.rx_max_ref_level_dbm,
                                               std::ceil(worst_conn_peak_dbm - 2.0));
        return make_error(
            ErrorCode::DynamicRangeOverload,
            "Signal overdriven (dynamic range overload / ADC clipping): measured peak " +
                fmt_db(worst_meas_peak_dbm) + " dBm (connector " + fmt_db(worst_conn_peak_dbm) +
                " dBm) exceeded ADC/RF ceiling " + fmt_db(burst.meta.adc_full_scale_dbm) +
                " dBm. How to fix: raise VSA:REFL (e.g. to >= " + fmt_db(suggested_refl) +
                " dBm), lower VSA:GAIN (or set VSA:GAIN AUTO), add external RF attenuation, or "
                "reduce DUT TX power.");
    }

    if (best_margin_db < 0.0) {
        if (cfg.hw_gain_override_db) {
            const double suggested_gain = std::min(
                caps.rx_max_gain_db,
                std::ceil((caps.rx_zero_dbfs_gain_db - 6.0) - (best_meas_rms_dbm - best_loss_db)));
            return make_error(
                ErrorCode::DynamicRangeUnderload,
                "Signal underdriven (dynamic range underload): measured signal " +
                    fmt_db(best_meas_rms_dbm) + " dBm is below minimum usable floor " +
                    fmt_db(best_eff_min_dbm) + " dBm at manual VSA:GAIN=" +
                    fmt_db(*cfg.hw_gain_override_db) +
                    " dB. How to fix: raise VSA:GAIN (e.g. to ~" + fmt_db(suggested_gain) +
                    " dB, or set VSA:GAIN AUTO), check RF cable connection, or increase DUT TX "
                    "power.");
        }
        const double suggested_refl = std::max(caps.rx_min_ref_level_dbm,
                                               std::floor((best_meas_rms_dbm - best_loss_db) + 6.0));
        return make_error(
            ErrorCode::DynamicRangeUnderload,
            "Signal underdriven (dynamic range underload): measured signal " +
                fmt_db(best_meas_rms_dbm) + " dBm is below minimum usable floor " +
                fmt_db(best_eff_min_dbm) + " dBm (required SNR " +
                fmt_db(sig.min_required_snr_db) + " dB at BW " + fmt_db(bw_hz / 1e6) +
                " MHz, REFL=" + fmt_db(cfg.ref_level_dbm) +
                " dBm). How to fix: lower VSA:REFL (e.g. to ~" + fmt_db(suggested_refl) +
                " dBm), raise VSA:GAIN (or set VSA:GAIN AUTO), check RF cable connection, or "
                "increase DUT TX power.");
    }
    return {};
}

void attach_capture_visuals(MeasurementResult& res,
                            const CalibratedIqBurst& burst,
                            const VsaConfig& cfg);

} // namespace astrolabe::engine_detail
