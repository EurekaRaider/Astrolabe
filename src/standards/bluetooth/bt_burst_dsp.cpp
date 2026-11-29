#include "bt_internal.hpp"

#include <astrolabe/dsp/fft.hpp>
#include <astrolabe/dsp/spectrum_stitcher.hpp>

#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <numbers>
#include <vector>

namespace astrolabe::standards::bt_detail {

double map_edr2_dphase(std::uint8_t b0, std::uint8_t b1) noexcept {
    const int idx = ((b0 & 1) << 1) | (b1 & 1);
    switch (idx) {
    case 0: return +0.25 * std::numbers::pi;
    case 1: return +0.75 * std::numbers::pi;
    case 3: return -0.75 * std::numbers::pi;
    case 2: return -0.25 * std::numbers::pi;
    default: return 0.25 * std::numbers::pi;
    }
}

double map_edr3_dphase(std::uint8_t b0, std::uint8_t b1, std::uint8_t b2) noexcept {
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

double snap_edr2_dphase(double rad) noexcept {
    const double w = wrap_pi(rad);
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

double snap_edr3_dphase(double rad) noexcept {
    const double step = 0.25 * std::numbers::pi;
    const double k = std::round(wrap_pi(rad) / step);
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
    if (!std::isfinite(max_env) || max_env <= 1e-20f) {
        return {0, 0};
    }

    const float thresh = max_env * 0.03162f;
    std::size_t start = 0;
    while (start < n && env[start] < thresh) ++start;
    if (start >= n) return {0, n};

    const auto max_internal_gap =
        static_cast<std::size_t>(std::max(16.0, std::round(12e-6 * sample_rate_hz)));
    std::size_t last_active = start;
    std::size_t gap_run = 0;
    for (std::size_t i = start; i < n; ++i) {
        if (env[i] >= thresh) {
            last_active = i + 1;
            gap_run = 0;
        } else if (++gap_run > max_internal_gap) {
            break;
        }
    }
    if (last_active <= start + 16) return {0, n};
    return {start, last_active};
}

SpectralMetrics compute_bt_spectral_metrics(std::span<const ComplexF> burst_iq,
                                            double sample_rate_hz,
                                            dsp::IFftBackend& fft) {
    SpectralMetrics sm;
    if (!std::isfinite(sample_rate_hz) || sample_rate_hz <= 0.0) {
        return sm;
    }
    const auto fft_clamped =
        static_cast<std::size_t>(std::clamp(sample_rate_hz / 66e3, 256.0, 4096.0));
    const std::size_t fft_size = std::bit_ceil(fft_clamped);
    auto psd_res = dsp::SegmentedSpectrumStitcher::compute_segment_psd_dbm(
        burst_iq, 0.0, sample_rate_hz, fft_size, fft);
    if (!psd_res || psd_res->power_dbm.empty()) {
        return sm;
    }

    const auto& p = psd_res->power_dbm;
    const double df = psd_res->bin_spacing_hz;
    const auto peak_it = std::max_element(p.begin(), p.end());
    sm.power_density_dbm = *peak_it;

    const float thresh_20db = *peak_it - 20.0f;
    std::size_t left = 0;
    while (left < p.size() && p[left] < thresh_20db) ++left;
    std::size_t right = p.size();
    while (right > left && p[right - 1] < thresh_20db) --right;
    sm.bw_20db_hz = (right > left) ? static_cast<double>(right - left) * df : 0.0;

    const auto integrate_channel_dbm = [&](double offset_hz) -> double {
        double sum_mw = 0.0;
        const double f_lo = offset_hz - 0.5e6;
        const double f_hi = offset_hz + 0.5e6;
        const double f_start = -0.5 * sample_rate_hz;
        for (std::size_t i = 0; i < p.size(); ++i) {
            const double f = f_start + static_cast<double>(i) * df;
            if (f >= f_lo && f <= f_hi) {
                sum_mw += std::pow(10.0, static_cast<double>(p[i]) / 10.0) / 1.5;
            }
        }
        return 10.0 * std::log10(std::max(1e-20, sum_mw));
    };

    if (sample_rate_hz >= 5.5e6) {
        sm.acp_adj1_dbm = std::max(integrate_channel_dbm(-2.0e6), integrate_channel_dbm(+2.0e6));
    }
    if (sample_rate_hz >= 7.5e6) {
        sm.acp_adj2_dbm = std::max(integrate_channel_dbm(-3.0e6), integrate_channel_dbm(+3.0e6));
    }
    sm.acp_max_dbm = std::max(sm.acp_adj1_dbm, sm.acp_adj2_dbm);
    return sm;
}

} // namespace astrolabe::standards::bt_detail
