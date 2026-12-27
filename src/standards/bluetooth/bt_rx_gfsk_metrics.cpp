#include "bt_internal.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string>
#include <vector>

namespace astrolabe::standards::bt_detail {

namespace {

void accumulate_f1_deviations(std::span<const double> sym_freq_hz,
                              std::span<const std::uint8_t> bits,
                              double icft_hz,
                              double& f1_sum_hz,
                              std::size_t& f1_cnt,
                              std::size_t& f1_8sym_cnt,
                              std::size_t& f1_8sym_pass_cnt) noexcept {
    const std::size_t n_syms = sym_freq_hz.size();
    for (std::size_t k = 0; k + 8 <= n_syms; ) {
        const std::uint8_t b0 = bits[k];
        bool first4 = true, next4 = true;
        for (std::size_t j = 0; j < 4; ++j) {
            if (bits[k + j] != b0) first4 = false;
            if (bits[k + 4 + j] == b0) next4 = false;
        }
        if (first4 && next4) {
            double local_mean_hz = 0.0;
            for (std::size_t j = 0; j < 8; ++j) local_mean_hz += sym_freq_hz[k + j];
            local_mean_hz /= 8.0;
            double peak_a_hz = 0.0, peak_b_hz = 0.0;
            for (std::size_t j = 0; j < 4; ++j) {
                peak_a_hz = std::max(peak_a_hz, std::abs(sym_freq_hz[k + j] - local_mean_hz));
                peak_b_hz = std::max(peak_b_hz, std::abs(sym_freq_hz[k + 4 + j] - local_mean_hz));
            }
            f1_sum_hz += 0.5 * (peak_a_hz + peak_b_hz);
            ++f1_cnt;
            ++f1_8sym_cnt;
            if (std::min(peak_a_hz, peak_b_hz) >= 185e3) ++f1_8sym_pass_cnt;
            k += 8;
        } else {
            ++k;
        }
    }
    if (f1_cnt > 0) return;

    for (std::size_t k = 0; k + 4 <= n_syms; ) {
        if (bits[k] == bits[k + 1] && bits[k] == bits[k + 2] && bits[k] == bits[k + 3]) {
            const double pk_hz = std::max(std::abs(sym_freq_hz[k + 1] - icft_hz),
                                          std::abs(sym_freq_hz[k + 2] - icft_hz));
            f1_sum_hz += pk_hz;
            ++f1_cnt;
            k += 4;
        } else {
            ++k;
        }
    }
}

[[nodiscard]] double balanced_f2_local_mean_hz(std::span<const double> sym_freq_hz,
                                               std::size_t k,
                                               bool left4,
                                               bool right4) noexcept {
    const double ml =
        left4 ? 0.25 * (sym_freq_hz[k - 2] + sym_freq_hz[k - 1] + sym_freq_hz[k] + sym_freq_hz[k + 1])
              : 0.0;
    const double mr =
        right4 ? 0.25 * (sym_freq_hz[k - 1] + sym_freq_hz[k] + sym_freq_hz[k + 1] + sym_freq_hz[k + 2])
               : 0.0;
    if (left4 && right4) return 0.5 * (ml + mr);
    return left4 ? ml : mr;
}

void accumulate_f2_deviations(BtMode mode,
                              std::span<const double> sym_freq_hz,
                              std::span<const std::uint8_t> bits,
                              double icft_hz,
                              double& f2_sum_hz,
                              double& f2_max_hz,
                              std::size_t& f2_cnt,
                              std::size_t& f2_pass_cnt) noexcept {
    // BLE Coded S=8 maps every coded bit to 0011/1100 and preamble to 00111100 (zero valid 1010).
    if (mode == BtMode::BleCodedS8) return;

    const std::size_t n_syms = sym_freq_hz.size();
    const double f2_min_limit_hz =
        (mode == BtMode::Br) ? 115e3 : (mode == BtMode::Ble2M ? 370e3 : 185e3);
    const std::size_t k_lo = (n_syms >= 16) ? 2 : 1;
    const std::size_t k_hi = (n_syms >= 16) ? (n_syms - 2) : (n_syms > 0 ? n_syms - 1 : 0);
    auto record_f2 = [&](double dev_hz) noexcept {
        f2_sum_hz += dev_hz;
        f2_max_hz = std::max(f2_max_hz, dev_hz);
        ++f2_cnt;
        if (dev_hz >= f2_min_limit_hz) ++f2_pass_cnt;
    };
    for (std::size_t k = k_lo; k < k_hi; ++k) {
        if (bits[k] == bits[k - 1] || bits[k] == bits[k + 1]) continue;
        const bool left4 = (k >= 2 && bits[k - 2] == bits[k]);
        const bool right4 = (k + 2 < n_syms && bits[k + 2] == bits[k]);
        if (!left4 && !right4) continue;
        record_f2(std::abs(sym_freq_hz[k] - balanced_f2_local_mean_hz(sym_freq_hz, k, left4, right4)));
    }
    if (f2_cnt >= 4) return;

    f2_sum_hz = 0.0;
    f2_max_hz = 0.0;
    f2_cnt = 0;
    f2_pass_cnt = 0;
    for (std::size_t k = k_lo; k < k_hi; ++k) {
        if (bits[k] != bits[k - 1] && bits[k] != bits[k + 1]) {
            record_f2(std::abs(sym_freq_hz[k] - icft_hz));
        }
    }
}

[[nodiscard]] bool evaluate_gfsk_pass_verdict(BtMode mode,
                                              const SpectralMetrics& spec,
                                              double icft_hz,
                                              const GfskDeviationMetrics& dev,
                                              const GfskDriftMetrics& drift,
                                              int decoded_coding_scheme,
                                              std::size_t total_burst_syms) noexcept {
    const double icft_limit_hz = (mode == BtMode::Br) ? 75e3 : 150e3;
    // Bluetooth RF.TS §4.5.6: Classic BR 1-slot DH1 (<= 625 us) drift <= +-25 kHz; DH3/DH5 <= +-40 kHz.
    const double drift_limit_hz =
        (mode == BtMode::Br) ? ((total_burst_syms > 0 && total_burst_syms <= 625) ? 25e3 : 40e3)
                             : 50e3;
    const bool is_coded = (mode == BtMode::BleCodedS2 || mode == BtMode::BleCodedS8);
    const double init_drift_lim_hz = is_coded ? 19.2e3 : 23.0e3;
    const double rate_lim_hz = is_coded ? 19.2e3 : 20.0e3;
    const bool init_drift_ok =
        (mode == BtMode::Br) || (std::abs(drift.initial_drift_hz) <= init_drift_lim_hz);
    const bool abs_freq_ok = (mode == BtMode::Br) || (drift.max_abs_freq_hz <= 150e3);
    bool pass = (dev.f1_cnt > 0 || dev.f2_cnt > 0) &&
                (std::abs(icft_hz) <= icft_limit_hz) &&
                abs_freq_ok &&
                (std::abs(drift.max_drift_hz) <= drift_limit_hz) &&
                (std::abs(drift.max_drift_rate_hz) <= rate_lim_hz) &&
                init_drift_ok &&
                check_bt_acp_pass(mode, spec);
    if (dev.f1_cnt > 0) {
        const double f1_lo_hz = (mode == BtMode::Br) ? 140e3 : (mode == BtMode::Ble2M ? 450e3 : 225e3);
        const double f1_hi_hz = (mode == BtMode::Br) ? 175e3 : (mode == BtMode::Ble2M ? 550e3 : 275e3);
        pass = pass && (dev.delta_f1_avg_hz >= f1_lo_hz && dev.delta_f1_avg_hz <= f1_hi_hz);
    }
    if (dev.f2_cnt > 0 || mode == BtMode::BleCodedS8) {
        pass = pass && (dev.f2_pass_pct >= 99.9);
    }
    if (dev.f2_cnt > 0 && dev.f1_cnt > 0 && !is_coded) {
        pass = pass && (dev.f2_f1_ratio >= 0.80);
    }
    if (is_coded) {
        const int expected_scheme = (mode == BtMode::BleCodedS8) ? 8 : 2;
        pass = pass && (decoded_coding_scheme == expected_scheme);
    }
    return pass;
}

} // namespace

std::vector<double> compute_gfsk_freq_residuals(BtMode mode,
                                                std::span<const double> sym_freq_hz,
                                                std::span<const std::uint8_t> bits,
                                                std::size_t sps,
                                                double sym_rate_hz,
                                                double delta_f1_avg_hz) {
    const std::size_t n_syms = sym_freq_hz.size();
    const double h_est =
        (delta_f1_avg_hz > 1e3) ? (2.0 * delta_f1_avg_hz / sym_rate_hz)
                                : (mode == BtMode::Br ? 0.32 : 0.50);
    const auto pulse = build_gfsk_gaussian_pulse(sps, 0.5);
    const std::size_t p_half = pulse.size() / 2;
    const double peak_dev_est_hz = 0.5 * h_est * sym_rate_hz;

    std::vector<double> residual_hz(n_syms, 0.0);
    for (std::size_t k = 0; k < n_syms; ++k) {
        double mod_est_hz = 0.0;
        for (int d = -1; d <= 1; ++d) {
            const std::int64_t nb = static_cast<std::int64_t>(k) + d;
            if (nb < 0 || static_cast<std::size_t>(nb) >= n_syms) continue;
            const double sym = bits[static_cast<std::size_t>(nb)] ? 1.0 : -1.0;
            const std::int64_t tap_idx =
                static_cast<std::int64_t>(p_half) - d * static_cast<std::int64_t>(sps);
            if (tap_idx >= 0 && static_cast<std::size_t>(tap_idx) < pulse.size()) {
                mod_est_hz += sym * peak_dev_est_hz * pulse[static_cast<std::size_t>(tap_idx)] *
                              static_cast<double>(sps);
            }
        }
        residual_hz[k] = sym_freq_hz[k] - mod_est_hz;
    }
    return residual_hz;
}

GfskDeviationMetrics compute_gfsk_deviation_metrics(BtMode mode,
                                                    std::span<const double> sym_freq_hz,
                                                    std::span<const std::uint8_t> bits,
                                                    double icft_hz) noexcept {
    GfskDeviationMetrics m;
    double f1_sum_hz = 0.0;
    double f2_sum_hz = 0.0;
    std::size_t f1_8sym_cnt = 0;
    std::size_t f1_8sym_pass_cnt = 0;
    std::size_t f2_pass_cnt = 0;

    accumulate_f1_deviations(sym_freq_hz, bits, icft_hz, f1_sum_hz, m.f1_cnt,
                             f1_8sym_cnt, f1_8sym_pass_cnt);
    accumulate_f2_deviations(mode, sym_freq_hz, bits, icft_hz, f2_sum_hz, m.delta_f2_max_hz,
                             m.f2_cnt, f2_pass_cnt);

    m.delta_f1_avg_hz = (m.f1_cnt > 0) ? (f1_sum_hz / static_cast<double>(m.f1_cnt)) : 0.0;
    m.delta_f2_avg_hz = (m.f2_cnt > 0) ? (f2_sum_hz / static_cast<double>(m.f2_cnt)) : 0.0;
    m.f2_f1_ratio = (m.delta_f1_avg_hz > 1.0) ? (m.delta_f2_avg_hz / m.delta_f1_avg_hz) : 0.0;
    if (mode == BtMode::BleCodedS8) {
        m.f2_pass_pct = (f1_8sym_cnt > 0)
                            ? (100.0 * static_cast<double>(f1_8sym_pass_cnt) /
                               static_cast<double>(f1_8sym_cnt))
                            : 0.0;
    } else if (m.f2_cnt > 0) {
        m.f2_pass_pct = 100.0 * static_cast<double>(f2_pass_cnt) / static_cast<double>(m.f2_cnt);
    }
    return m;
}

GfskDriftMetrics compute_gfsk_drift_metrics(BtMode mode,
                                            std::span<const double> sym_freq_hz,
                                            std::span<const std::uint8_t> bits,
                                            std::size_t sps,
                                            double sym_rate_hz,
                                            double delta_f1_avg_hz,
                                            double icft_hz,
                                            bool framed,
                                            std::optional<CodedPreambleFreqs> coded_pre) {
    const auto residual_hz =
        compute_gfsk_freq_residuals(mode, sym_freq_hz, bits, sps, sym_rate_hz, delta_f1_avg_hz);
    const std::size_t n_syms = residual_hz.size();
    const bool is_coded = (mode == BtMode::BleCodedS2 || mode == BtMode::BleCodedS8);
    const std::size_t grp_len = (mode == BtMode::Ble2M) ? 20 : (is_coded ? 16 : 10);
    const std::size_t start_k = (n_syms >= 2 * grp_len + 2) ? 1 : 0;
    const std::size_t end_k = (n_syms >= 2 * grp_len + 2) ? (n_syms - 1) : n_syms;

    std::vector<double> grp_freqs_hz;
    for (std::size_t k = start_k; k + grp_len <= end_k; k += grp_len) {
        double sum_hz = 0.0;
        for (std::size_t j = 0; j < grp_len; ++j) sum_hz += residual_hz[k + j];
        grp_freqs_hz.push_back(sum_hz / static_cast<double>(grp_len));
    }

    GfskDriftMetrics dm;
    if (coded_pre) {
        dm.initial_drift_hz = coded_pre->f3_hz - coded_pre->f0_hz;
        dm.max_abs_freq_hz = std::max(std::abs(coded_pre->f0_hz), std::abs(coded_pre->f3_hz));
    }
    if (grp_freqs_hz.empty()) {
        dm.max_abs_freq_hz = std::max(dm.max_abs_freq_hz, std::abs(icft_hz));
        return dm;
    }
    const bool use_preamble_f0 = framed && (mode != BtMode::Br);
    const double f0_hz =
        coded_pre ? coded_pre->f0_hz : (use_preamble_f0 ? icft_hz : grp_freqs_hz.front());
    dm.max_abs_freq_hz = std::max(dm.max_abs_freq_hz, std::abs(f0_hz));
    for (double fg_hz : grp_freqs_hz) {
        dm.max_abs_freq_hz = std::max(dm.max_abs_freq_hz, std::abs(fg_hz));
        if (std::abs(fg_hz - f0_hz) > std::abs(dm.max_drift_hz)) dm.max_drift_hz = fg_hz - f0_hz;
    }
    if (!coded_pre) {
        dm.initial_drift_hz =
            use_preamble_f0 ? (grp_freqs_hz.front() - f0_hz)
                            : (grp_freqs_hz.size() >= 2 ? (grp_freqs_hz[1] - grp_freqs_hz[0]) : 0.0);
    }
    if (grp_freqs_hz.size() >= 2) {
        const std::size_t target_step = is_coded ? 3u : 5u;
        const std::size_t step_grps = std::min<std::size_t>(target_step, grp_freqs_hz.size() - 1);
        const double scale = static_cast<double>(target_step) / static_cast<double>(step_grps);
        for (std::size_t i = 0; i + step_grps < grp_freqs_hz.size(); ++i) {
            const double dr_hz = (grp_freqs_hz[i + step_grps] - grp_freqs_hz[i]) * scale;
            if (std::abs(dr_hz) > std::abs(dm.max_drift_rate_hz)) dm.max_drift_rate_hz = dr_hz;
        }
    }
    return dm;
}

MeasurementResult build_bt_gfsk_result(BtMode mode,
                                       std::uint64_t cal_ver,
                                       double avg_power_dbm,
                                       double peak_power_dbm,
                                       const SpectralMetrics& spec,
                                       double icft_hz,
                                       const GfskDeviationMetrics& dev,
                                       const GfskDriftMetrics& drift,
                                       int decoded_coding_scheme,
                                       std::size_t total_burst_syms) {
    MeasurementResult res;
    res.standard = "BT_" + bt_mode_to_string(mode);
    res.pass = evaluate_gfsk_pass_verdict(mode, spec, icft_hz, dev, drift, decoded_coding_scheme,
                                          total_burst_syms);
    res.calibration_version = cal_ver;
    res.metrics = {
        MetricEntry{"POWER_AVG", avg_power_dbm, "dBm"},
        MetricEntry{"POWER_PEAK", peak_power_dbm, "dBm"},
        MetricEntry{"POWER_DENSITY", spec.power_density_dbm, "dBm/100kHz"},
        MetricEntry{"BW_20DB", spec.bw_20db_hz, "Hz"},
        MetricEntry{"FREQ_OFFSET", icft_hz, "Hz"},
        MetricEntry{"FREQ_DRIFT", drift.max_drift_hz, "Hz"},
        MetricEntry{"FREQ_DRIFT_RATE", drift.max_drift_rate_hz, "Hz/50us"},
        MetricEntry{"DELTA_F1_AVG", dev.delta_f1_avg_hz, "Hz"},
        MetricEntry{"DELTA_F2_AVG", dev.delta_f2_avg_hz, "Hz"},
        MetricEntry{"DELTA_F2_MAX", dev.delta_f2_max_hz, "Hz"},
        MetricEntry{"DELTA_F2_F1_RATIO", dev.f2_f1_ratio, ""},
        MetricEntry{"DELTA_F2_PASS_PCT", dev.f2_pass_pct, "%"},
    };
    append_bt_acp_metrics(spec, res.metrics);
    if (mode == BtMode::BleCodedS2 || mode == BtMode::BleCodedS8) {
        res.metrics.push_back(
            MetricEntry{"CODING_SCHEME", static_cast<double>(decoded_coding_scheme), ""});
    }
    return res;
}

} // namespace astrolabe::standards::bt_detail
