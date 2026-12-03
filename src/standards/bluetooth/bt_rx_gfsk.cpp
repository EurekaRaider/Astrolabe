#include "bt_internal.hpp"

#include <astrolabe/dsp/fir_filter.hpp>

#include <algorithm>
#include <cmath>
#include <numbers>

namespace astrolabe::standards::bt_detail {

Result<MeasurementResult> analyze_bt_gfsk(BtMode mode,
                                          std::span<const ComplexF> burst_iq,
                                          double fs,
                                          double sym_rate,
                                          std::uint64_t cal_ver,
                                          double avg_power_dbm,
                                          double peak_power_dbm,
                                          const SpectralMetrics& spec) {
    const auto sps = static_cast<std::size_t>(std::round(fs / sym_rate));

    const double lpf_cutoff = std::min(0.45, (1.15 * sym_rate) / fs);
    const auto lpf = dsp::build_lowpass_fir(lpf_cutoff, std::max<std::size_t>(21, sps * 3 + 1));
    const auto filt = dsp::convolve_same_real_fir(burst_iq, lpf);

    const std::size_t trim = std::min<std::size_t>(sps * 2, filt.size() / 10);
    if (filt.size() <= 2 * trim + sps * 8) {
        return make_error(ErrorCode::InvalidArgument, "Bluetooth GFSK burst too short");
    }
    const auto clean = std::span<const ComplexF>(filt.data() + trim, filt.size() - 2 * trim);

    std::vector<double> f_inst(clean.size() - 1);
    const double freq_scale = fs / (2.0 * std::numbers::pi);
    for (std::size_t n = 1; n < clean.size(); ++n) {
        const ComplexF prod = clean[n] * std::conj(clean[n - 1]);
        f_inst[n - 1] = freq_scale * std::atan2(static_cast<double>(prod.imag()),
                                                static_cast<double>(prod.real()));
    }

    std::vector<double> sorted_f = f_inst;
    std::sort(sorted_f.begin(), sorted_f.end());
    const double f_p05 = sorted_f[sorted_f.size() / 20];
    const double f_p95 = sorted_f[(sorted_f.size() * 19) / 20];
    const double coarse_cfo_hz = 0.5 * (f_p05 + f_p95);

    std::size_t best_phase = 0;
    double best_eye = -1.0;
    for (std::size_t ph = 0; ph < sps; ++ph) {
        double eye = 0.0;
        std::size_t cnt = 0;
        for (std::size_t i = ph; i < f_inst.size(); i += sps) {
            eye += std::abs(f_inst[i] - coarse_cfo_hz);
            ++cnt;
        }
        if (cnt > 0 && eye / static_cast<double>(cnt) > best_eye) {
            best_eye = eye / static_cast<double>(cnt);
            best_phase = ph;
        }
    }

    const std::size_t n_syms = (f_inst.size() - best_phase) / sps;
    std::vector<double> sym_freq(n_syms);
    std::vector<std::uint8_t> bits(n_syms);
    for (std::size_t k = 0; k < n_syms; ++k) {
        const double fk = f_inst[best_phase + k * sps];
        sym_freq[k] = fk;
        bits[k] = (fk >= coarse_cfo_hz) ? 1 : 0;
    }

    const std::size_t pre_target =
        (mode == BtMode::Ble2M)
            ? 16
            : ((mode == BtMode::BleCodedS2 || mode == BtMode::BleCodedS8) ? 72 : 8);
    const std::size_t pre_syms = std::min<std::size_t>(n_syms, pre_target);
    double icft_hz = coarse_cfo_hz;
    if (pre_syms >= 4) {
        std::size_t ones = 0;
        double sum_f = 0.0;
        for (std::size_t k = 0; k < pre_syms; ++k) {
            ones += bits[k];
            sum_f += sym_freq[k];
        }
        if (ones * 2 == pre_syms) {
            icft_hz = sum_f / static_cast<double>(pre_syms);
        }
    }

    double f1_sum = 0.0;
    std::size_t f1_cnt = 0;
    double f2_sum = 0.0;
    double f2_max = 0.0;
    std::size_t f2_cnt = 0;
    std::size_t f2_pass_cnt = 0;
    const double f2_min_limit =
        (mode == BtMode::Br) ? 115e3 : (mode == BtMode::Ble2M ? 370e3 : 185e3);

    for (std::size_t k = 0; k + 8 <= n_syms; ) {
        const std::uint8_t b0 = bits[k];
        bool first4 = true;
        bool next4 = true;
        for (std::size_t j = 0; j < 4; ++j) {
            if (bits[k + j] != b0) first4 = false;
            if (bits[k + 4 + j] == b0) next4 = false;
        }
        if (first4 && next4) {
            double local_mean = 0.0;
            for (std::size_t j = 0; j < 8; ++j) local_mean += sym_freq[k + j];
            local_mean /= 8.0;
            double peak_a = 0.0;
            double peak_b = 0.0;
            for (std::size_t j = 0; j < 4; ++j) {
                peak_a = std::max(peak_a, std::abs(sym_freq[k + j] - local_mean));
                peak_b = std::max(peak_b, std::abs(sym_freq[k + 4 + j] - local_mean));
            }
            f1_sum += 0.5 * (peak_a + peak_b);
            ++f1_cnt;
            k += 8;
        } else {
            ++k;
        }
    }

    if (f1_cnt == 0) {
        for (std::size_t k = 0; k + 4 <= n_syms; ) {
            if (bits[k] == bits[k + 1] && bits[k] == bits[k + 2] && bits[k] == bits[k + 3]) {
                double pk = 0.0;
                for (std::size_t j = 1; j <= 2; ++j) {
                    pk = std::max(pk, std::abs(sym_freq[k + j] - icft_hz));
                }
                f1_sum += pk;
                ++f1_cnt;
                k += 4;
            } else {
                ++k;
            }
        }
    }

    for (std::size_t k = 1; k + 1 < n_syms; ++k) {
        if (bits[k] != bits[k - 1] && bits[k] != bits[k + 1]) {
            const double local_c = 0.5 * (sym_freq[k - 1] + sym_freq[k + 1]);
            const double dev = 0.5 * std::abs(sym_freq[k] - local_c);
            f2_sum += dev;
            f2_max = std::max(f2_max, dev);
            ++f2_cnt;
            if (dev >= f2_min_limit) {
                ++f2_pass_cnt;
            }
        }
    }

    const double delta_f1_avg = (f1_cnt > 0) ? (f1_sum / static_cast<double>(f1_cnt)) : 0.0;
    const double delta_f2_avg = (f2_cnt > 0) ? (f2_sum / static_cast<double>(f2_cnt)) : 0.0;
    const double f2_f1_ratio = (delta_f1_avg > 1.0) ? (delta_f2_avg / delta_f1_avg) : 0.0;
    const double f2_pass_pct =
        (f2_cnt > 0) ? (100.0 * static_cast<double>(f2_pass_cnt) / static_cast<double>(f2_cnt))
                     : 0.0;

    const double h_est =
        (delta_f1_avg > 1e3) ? (2.0 * delta_f1_avg / sym_rate)
                             : (mode == BtMode::Br ? 0.32 : 0.50);
    const auto pulse = build_gfsk_gaussian_pulse(sps, 0.5);
    const std::size_t p_half = pulse.size() / 2;
    const double peak_dev_est = 0.5 * h_est * sym_rate;

    std::vector<double> residual_f(n_syms, 0.0);
    for (std::size_t k = 0; k < n_syms; ++k) {
        double mod_est = 0.0;
        for (int d = -1; d <= 1; ++d) {
            const std::int64_t nb = static_cast<std::int64_t>(k) + d;
            if (nb >= 0 && static_cast<std::size_t>(nb) < n_syms) {
                const double s = bits[static_cast<std::size_t>(nb)] ? 1.0 : -1.0;
                const std::int64_t tap_idx =
                    static_cast<std::int64_t>(p_half) - d * static_cast<std::int64_t>(sps);
                if (tap_idx >= 0 && static_cast<std::size_t>(tap_idx) < pulse.size()) {
                    mod_est += s * peak_dev_est * pulse[static_cast<std::size_t>(tap_idx)] *
                               static_cast<double>(sps);
                }
            }
        }
        residual_f[k] = sym_freq[k] - mod_est;
    }

    const std::size_t grp_len = (mode == BtMode::Ble2M) ? 20 : 10;
    std::vector<double> grp_freqs;
    for (std::size_t k = 0; k + grp_len <= n_syms; k += grp_len) {
        double s = 0.0;
        for (std::size_t j = 0; j < grp_len; ++j) s += residual_f[k + j];
        grp_freqs.push_back(s / static_cast<double>(grp_len));
    }
    double max_drift_hz = 0.0;
    double max_drift_rate_hz = 0.0;
    if (!grp_freqs.empty()) {
        const double f0 = grp_freqs.front();
        for (double fg : grp_freqs) {
            if (std::abs(fg - f0) > std::abs(max_drift_hz)) {
                max_drift_hz = fg - f0;
            }
        }
        const std::size_t step_50us = std::min<std::size_t>(5, grp_freqs.size() - 1);
        for (std::size_t i = 0; i + step_50us < grp_freqs.size(); ++i) {
            const double dr = grp_freqs[i + step_50us] - grp_freqs[i];
            if (std::abs(dr) > std::abs(max_drift_rate_hz)) {
                max_drift_rate_hz = dr;
            }
        }
    }

    const double icft_limit = (mode == BtMode::Br) ? 75e3 : 150e3;
    const double drift_limit = (mode == BtMode::Br) ? 40e3 : 50e3;
    bool pass = (f1_cnt > 0 || f2_cnt > 0) &&
                (std::abs(icft_hz) <= icft_limit) &&
                (std::abs(max_drift_hz) <= drift_limit);
    if (f1_cnt > 0) {
        const double f1_lo = (mode == BtMode::Br) ? 140e3 : (mode == BtMode::Ble2M ? 450e3 : 225e3);
        const double f1_hi = (mode == BtMode::Br) ? 175e3 : (mode == BtMode::Ble2M ? 550e3 : 275e3);
        pass = pass && (delta_f1_avg >= f1_lo && delta_f1_avg <= f1_hi);
    }
    if (f2_cnt > 0) {
        pass = pass && (f2_pass_pct >= 99.0);
    }
    if (f2_cnt > 0 && f1_cnt > 0 &&
        mode != BtMode::BleCodedS2 && mode != BtMode::BleCodedS8) {
        pass = pass && (f2_f1_ratio >= 0.80);
    }

    int decoded_coding_scheme = 0;
    if (mode == BtMode::BleCodedS2 || mode == BtMode::BleCodedS8) {
        if (auto ci = decode_ble_coded_ci(sym_freq, icft_hz)) {
            decoded_coding_scheme = *ci;
        }
        const int expected_scheme = (mode == BtMode::BleCodedS8) ? 8 : 2;
        pass = pass && (decoded_coding_scheme == expected_scheme);
    }

    MeasurementResult res;
    res.standard = "BT_" + bt_mode_to_string(mode);
    res.pass = pass;
    res.calibration_version = cal_ver;
    res.metrics = {
        MetricEntry{"POWER_AVG", avg_power_dbm, "dBm"},
        MetricEntry{"POWER_PEAK", peak_power_dbm, "dBm"},
        MetricEntry{"POWER_DENSITY", spec.power_density_dbm, "dBm/100kHz"},
        MetricEntry{"BW_20DB", spec.bw_20db_hz, "Hz"},
        MetricEntry{"ACP_ADJ1", spec.acp_adj1_dbm, "dBm"},
        MetricEntry{"ACP_ADJ2", spec.acp_adj2_dbm, "dBm"},
        MetricEntry{"FREQ_OFFSET", icft_hz, "Hz"},
        MetricEntry{"FREQ_DRIFT", max_drift_hz, "Hz"},
        MetricEntry{"FREQ_DRIFT_RATE", max_drift_rate_hz, "Hz/50us"},
        MetricEntry{"DELTA_F1_AVG", delta_f1_avg, "Hz"},
        MetricEntry{"DELTA_F2_AVG", delta_f2_avg, "Hz"},
        MetricEntry{"DELTA_F2_MAX", f2_max, "Hz"},
        MetricEntry{"DELTA_F2_F1_RATIO", f2_f1_ratio, ""},
        MetricEntry{"DELTA_F2_PASS_PCT", f2_pass_pct, "%"},
    };
    if (mode == BtMode::BleCodedS2 || mode == BtMode::BleCodedS8) {
        res.metrics.push_back(
            MetricEntry{"CODING_SCHEME", static_cast<double>(decoded_coding_scheme), ""});
    }
    return res;
}

} // namespace astrolabe::standards::bt_detail
