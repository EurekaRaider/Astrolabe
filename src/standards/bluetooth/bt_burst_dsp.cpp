#include "bt_internal.hpp"

#include <astrolabe/core/string_utils.hpp>
#include <astrolabe/dsp/fft.hpp>
#include <astrolabe/dsp/spectrum_stitcher.hpp>

#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <numbers>
#include <span>
#include <vector>

namespace astrolabe::standards::bt_detail {

namespace {

// Integrate linear power over [lo_hz, hi_hz] using exact PSD RBW density scaling (df_hz / rbw_hz).
[[nodiscard]] double integrate_psd_window_mw(std::span<const double> lin_bin_mw,
                                             double f_start_hz,
                                             double df_hz,
                                             double f_lo_hz,
                                             double f_hi_hz) noexcept {
    if (lin_bin_mw.empty() || !(df_hz > 0.0) || f_hi_hz <= f_lo_hz) return 0.0;
    const auto n_bins = static_cast<int>(lin_bin_mw.size());
    const double raw_lo = (f_lo_hz - f_start_hz) / df_hz;
    const double raw_hi = (f_hi_hz - f_start_hz) / df_hz;
    const int i0 = std::clamp(static_cast<int>(std::floor(raw_lo + 0.5)), 0, n_bins - 1);
    const int i1 = std::clamp(static_cast<int>(std::ceil(raw_hi - 0.5)), 0, n_bins - 1);

    double sum_mw = 0.0;
    for (int i = i0; i <= i1; ++i) {
        const double cell_lo = static_cast<double>(i) - 0.5;
        const double cell_hi = static_cast<double>(i) + 0.5;
        const double weight = std::min(raw_hi, cell_hi) - std::max(raw_lo, cell_lo);
        if (weight > 0.0) sum_mw += lin_bin_mw[static_cast<std::size_t>(i)] * weight;
    }
    return sum_mw;
}

[[nodiscard]] double compute_peak_100khz_density_dbm(std::span<const double> lin_bin_mw,
                                                     double df_hz,
                                                     double rbw_hz) noexcept {
    if (lin_bin_mw.empty() || !(df_hz > 0.0)) return -120.0;
    constexpr double kWindowHz = 100e3;
    const double win_bins = kWindowHz / df_hz;
    double peak_mw = 0.0;
    if (win_bins <= 1.0) {
        const double scale = kWindowHz / std::max(1.0, rbw_hz);
        for (double p_mw : lin_bin_mw) {
            peak_mw = std::max(peak_mw, p_mw * (rbw_hz / df_hz) * scale);
        }
        return 10.0 * std::log10(std::max(1e-20, peak_mw));
    }

    const auto full_bins = static_cast<std::size_t>(std::floor(win_bins));
    const double frac = win_bins - static_cast<double>(full_bins);
    const std::size_t n = lin_bin_mw.size();
    std::vector<double> ps_mw(n + 1, 0.0);
    for (std::size_t i = 0; i < n; ++i) ps_mw[i + 1] = ps_mw[i] + lin_bin_mw[i];

    const std::size_t span = std::min(n, full_bins);
    for (std::size_t i = 0; i + span <= n; ++i) {
        double w_mw = ps_mw[i + span] - ps_mw[i];
        if (frac > 1e-9 && i + span < n) {
            w_mw += frac * lin_bin_mw[i + span];
        }
        peak_mw = std::max(peak_mw, w_mw);
    }
    return 10.0 * std::log10(std::max(1e-20, peak_mw));
}

void populate_bt_acp_metrics(std::span<const double> lin_bin_mw,
                             double sample_rate_hz,
                             double df_hz,
                             BtMode mode,
                             SpectralMetrics& sm) noexcept {
    const double f_start_hz = -0.5 * sample_rate_hz;
    const double half_fs_hz = 0.5 * sample_rate_hz;
    const auto integ_ch_dbm = [&](double offset_hz) noexcept -> double {
        const double mw = integrate_psd_window_mw(lin_bin_mw, f_start_hz, df_hz,
                                                  offset_hz - 0.5e6, offset_hz + 0.5e6);
        return 10.0 * std::log10(std::max(1e-20, mw));
    };

    // Bluetooth Core v5.4 RF-PHY ACP / In-Band Emissions sweep over all covered 1 MHz channels:
    //   - 1M / BR / EDR: |m| == 2 (<= -20 dBm), |m| >= 3 (<= -40 dBm BR/EDR, <= -30 dBm BLE)
    //   - BLE 2M:        |m| in {4, 5} (<= -20 dBm), |m| >= 6 (<= -30 dBm)
    const bool is_2m = (mode == BtMode::Ble2M);
    const int min_near_m = is_2m ? 4 : 2;
    const int max_near_m = is_2m ? 5 : 2;
    const int max_m = static_cast<int>(std::floor((half_fs_hz - 0.5e6) / 1.0e6));

    for (int m = min_near_m; m <= max_m; ++m) {
        const double off_hz = static_cast<double>(m) * 1.0e6;
        if (off_hz + 0.5e6 > half_fs_hz - 0.25e6) break;
        const double p_dbm = std::max(integ_ch_dbm(-off_hz), integ_ch_dbm(+off_hz));
        if (m <= max_near_m) {
            sm.acp_adj1_dbm = sm.acp_adj1_dbm ? std::max(*sm.acp_adj1_dbm, p_dbm) : p_dbm;
        } else {
            sm.acp_adj2_dbm = sm.acp_adj2_dbm ? std::max(*sm.acp_adj2_dbm, p_dbm) : p_dbm;
        }
        sm.acp_max_dbm = sm.acp_max_dbm ? std::max(*sm.acp_max_dbm, p_dbm) : p_dbm;
    }
    const double enforce_fs_hz = is_2m ? 9.5e6 : 7.0e6;
    sm.acp_enforced = (sample_rate_hz >= enforce_fs_hz) &&
                      (sm.acp_adj1_dbm.has_value() || sm.acp_adj2_dbm.has_value());
}

} // namespace

double map_edr2_dphase_rad(std::uint8_t b0, std::uint8_t b1) noexcept {
    const int idx = ((b0 & 1) << 1) | (b1 & 1);
    switch (idx) {
    case 0: return +0.25 * std::numbers::pi;
    case 1: return +0.75 * std::numbers::pi;
    case 3: return -0.75 * std::numbers::pi;
    case 2: return -0.25 * std::numbers::pi;
    default: return 0.25 * std::numbers::pi;
    }
}

double map_edr3_dphase_rad(std::uint8_t b0, std::uint8_t b1, std::uint8_t b2) noexcept {
    const int idx = ((b0 & 1) << 2) | ((b1 & 1) << 1) | (b2 & 1);
    static constexpr std::array<double, 8> kAngles = {
        0.0,
        +0.25 * std::numbers::pi,
        +0.75 * std::numbers::pi,
        +0.50 * std::numbers::pi,
        -0.25 * std::numbers::pi,
        -0.50 * std::numbers::pi,
        std::numbers::pi,
        -0.75 * std::numbers::pi,
    };
    return kAngles[static_cast<std::size_t>(idx)];
}

double snap_edr2_dphase_rad(double phase_rad) noexcept {
    const double w = wrap_pi(phase_rad);
    static constexpr std::array<double, 4> kValid = {
        -0.75 * std::numbers::pi, -0.25 * std::numbers::pi,
        +0.25 * std::numbers::pi, +0.75 * std::numbers::pi,
    };
    double best = kValid[0];
    double best_err = 1e9;
    for (double v : kValid) {
        const double err = std::abs(wrap_pi(w - v));
        if (err < best_err) {
            best_err = err;
            best = v;
        }
    }
    return best;
}

double snap_edr3_dphase_rad(double phase_rad) noexcept {
    const double step = 0.25 * std::numbers::pi;
    const double k = std::round(wrap_pi(phase_rad) / step);
    return wrap_pi(k * step);
}

BurstBounds detect_active_burst(std::span<const ComplexF> iq, double sample_rate_hz) {
    const std::size_t n = iq.size();
    if (n < 16) return {0, n};

    const std::size_t win = std::min<std::size_t>(16, n / 4);
    std::vector<float> env(n, 0.0f);
    double running = 0.0;
    float max_env = 0.0f;
    for (std::size_t i = 0; i < n; ++i) {
        const float p = iq[i].real() * iq[i].real() + iq[i].imag() * iq[i].imag();
        running += p;
        if (i >= win) {
            const auto& old = iq[i - win];
            running -= (old.real() * old.real() + old.imag() * old.imag());
        }
        const auto avg = static_cast<float>(running / static_cast<double>(std::min(i + 1, win)));
        env[i] = avg;
        if (avg > max_env) max_env = avg;
    }
    if (!std::isfinite(max_env) || max_env <= 1e-20f) return {0, 0};

    const float thresh = max_env * 0.03162f;
    const auto max_internal_gap =
        static_cast<std::size_t>(std::max(16.0, std::round(12e-6 * sample_rate_hz)));
    std::size_t best_s = 0, best_e = 0;
    std::size_t cur_s = n, cur_last = 0, gap_run = 0;
    for (std::size_t i = 0; i < n; ++i) {
        if (env[i] >= thresh) {
            if (cur_s == n) cur_s = (i >= win - 1) ? (i - (win - 1)) : 0;
            cur_last = i + 1;
            gap_run = 0;
            if (cur_last - cur_s > best_e - best_s) {
                best_s = cur_s;
                best_e = cur_last;
            }
        } else if (cur_s < n && ++gap_run > max_internal_gap) {
            cur_s = n;
            gap_run = 0;
        }
    }
    while (best_e > best_s + 1 && std::norm(iq[best_e - 1]) < thresh * 0.05f) --best_e;
    if (best_e <= best_s + 16) return {0, 0};
    return {best_s, best_e};
}

SpectralMetrics compute_bt_spectral_metrics(std::span<const ComplexF> burst_iq,
                                            double sample_rate_hz,
                                            dsp::IFftBackend& fft,
                                            BtMode mode) {
    SpectralMetrics sm;
    if (!std::isfinite(sample_rate_hz) || sample_rate_hz <= 0.0) return sm;

    const auto fft_clamped =
        static_cast<std::size_t>(std::clamp(sample_rate_hz / 66e3, 256.0, 4096.0));
    const std::size_t fft_size = std::bit_ceil(fft_clamped);
    auto psd_res = dsp::SegmentedSpectrumStitcher::compute_segment_psd_dbm(
        burst_iq, 0.0, sample_rate_hz, fft_size, fft);
    if (!psd_res || psd_res->power_dbm.empty()) return sm;

    const auto& p = psd_res->power_dbm;
    const double df_hz = psd_res->bin_spacing_hz;
    const double rbw_hz =
        (psd_res->rbw_hz > 0.0 && std::isfinite(psd_res->rbw_hz)) ? psd_res->rbw_hz : (1.5 * df_hz);
    const double density_scale = df_hz / std::max(1.0, rbw_hz);

    std::vector<double> lin_bin_mw(p.size(), 0.0);
    for (std::size_t i = 0; i < p.size(); ++i) {
        lin_bin_mw[i] = std::pow(10.0, static_cast<double>(p[i]) / 10.0) * density_scale;
    }
    sm.power_density_dbm = compute_peak_100khz_density_dbm(lin_bin_mw, df_hz, rbw_hz);

    const auto peak_it = std::max_element(p.begin(), p.end());
    const float thresh_20db = *peak_it - 20.0f;
    std::size_t left = 0;
    while (left < p.size() && p[left] < thresh_20db) ++left;
    std::size_t right = p.size();
    while (right > left && p[right - 1] < thresh_20db) --right;
    sm.bw_20db_hz = (right > left) ? static_cast<double>(right - left) * df_hz : 0.0;
    populate_bt_acp_metrics(lin_bin_mw, sample_rate_hz, df_hz, mode, sm);
    return sm;
}

bool check_bt_acp_pass(BtMode mode, const SpectralMetrics& spec) noexcept {
    if (!spec.acp_enforced) return true;
    // Bluetooth Core v5.4 RF-PHY: |M-N|=2 <= -20 dBm; |M-N|>=3 <= -40 dBm (BR/EDR) / -30 dBm (BLE).
    const double adj2_lim_dbm =
        (mode == BtMode::Br || mode == BtMode::Edr2 || mode == BtMode::Edr3) ? -40.0 : -30.0;
    const bool ok1 = !spec.acp_adj1_dbm || (*spec.acp_adj1_dbm <= -20.0);
    const bool ok2 = !spec.acp_adj2_dbm || (*spec.acp_adj2_dbm <= adj2_lim_dbm);
    return ok1 && ok2;
}

void append_bt_acp_metrics(const SpectralMetrics& spec, std::vector<MetricEntry>& metrics) {
    if (spec.acp_adj1_dbm) metrics.push_back(MetricEntry{"ACP_ADJ1", *spec.acp_adj1_dbm, "dBm"});
    if (spec.acp_adj2_dbm) metrics.push_back(MetricEntry{"ACP_ADJ2", *spec.acp_adj2_dbm, "dBm"});
    if (spec.acp_max_dbm) metrics.push_back(MetricEntry{"ACP_MAX_DBM", *spec.acp_max_dbm, "dBm"});
}

} // namespace astrolabe::standards::bt_detail
