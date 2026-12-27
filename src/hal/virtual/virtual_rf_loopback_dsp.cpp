#include "virtual_rf_internal.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <numbers>
#include <span>

namespace astrolabe::hal::virtual_detail {

namespace {

constexpr int kUpHalf = 16;
constexpr std::size_t kUpTaps = static_cast<std::size_t>(2 * kUpHalf + 1);
constexpr std::size_t kPolyPhases = 256;

constexpr int kDownProtoCrossings = 12;
constexpr int kMaxDownHalfTaps = 96;
constexpr std::size_t kDownProtoSpan =
    static_cast<std::size_t>(2 * kDownProtoCrossings) * kPolyPhases;

const std::array<float, kPolyPhases * kUpTaps>& upsample_polyphase_table() {
    static const auto table = []() {
        std::array<float, kPolyPhases * kUpTaps> poly{};
        constexpr double kCutoffNorm = 0.485;
        for (std::size_t p = 0; p < kPolyPhases; ++p) {
            const double frac = static_cast<double>(p) / static_cast<double>(kPolyPhases);
            double wsum = 0.0;
            for (int m = -kUpHalf; m <= kUpHalf; ++m) {
                const double d = static_cast<double>(m) - frac;
                const double sinc = (std::abs(d) < 1e-12)
                                        ? (2.0 * kCutoffNorm)
                                        : (std::sin(2.0 * std::numbers::pi * kCutoffNorm * d) /
                                           (std::numbers::pi * d));
                const double w = 0.42 + 0.50 * std::cos(std::numbers::pi * d / kUpHalf) +
                                 0.08 * std::cos(2.0 * std::numbers::pi * d / kUpHalf);
                poly[p * kUpTaps + static_cast<std::size_t>(m + kUpHalf)] =
                    static_cast<float>(sinc * w);
                wsum += sinc * w;
            }
            if (std::abs(wsum) > 1e-12) {
                const auto inv = static_cast<float>(1.0 / wsum);
                for (std::size_t k = 0; k < kUpTaps; ++k) {
                    poly[p * kUpTaps + k] *= inv;
                }
            }
        }
        return poly;
    }();
    return table;
}

const std::array<float, kDownProtoSpan + 2>& downsample_polyphase_table() {
    static const auto table = []() {
        std::array<float, kDownProtoSpan + 2> proto{};
        for (std::size_t idx = 0; idx <= kDownProtoSpan; ++idx) {
            const double u =
                (static_cast<double>(idx) / static_cast<double>(kPolyPhases)) -
                static_cast<double>(kDownProtoCrossings);
            const double norm = u / static_cast<double>(kDownProtoCrossings);
            if (std::abs(norm) >= 1.0) {
                proto[idx] = 0.0f;
                continue;
            }
            const double sinc =
                (std::abs(u) < 1e-12) ? 1.0 : (std::sin(std::numbers::pi * u) / (std::numbers::pi * u));
            const double w = 0.42 + 0.50 * std::cos(std::numbers::pi * norm) +
                             0.08 * std::cos(2.0 * std::numbers::pi * norm);
            proto[idx] = static_cast<float>(sinc * w);
        }
        proto[kDownProtoSpan + 1] = 0.0f;
        return proto;
    }();
    return table;
}

[[nodiscard]] ComplexF eval_upsample_window(const ComplexF* src_data,
                                            std::int64_t len_i64,
                                            std::int64_t c_idx,
                                            const float* taps,
                                            const TxModulatorParams& mod) noexcept {
    ComplexF bb{0.0f, 0.0f};
    const std::int64_t base_mod = ((c_idx % len_i64) + len_i64) % len_i64;
    if (base_mod >= kUpHalf && base_mod + kUpHalf < len_i64) {
        const ComplexF* row = src_data + (base_mod - kUpHalf);
        for (std::size_t k = 0; k < kUpTaps; ++k) {
            bb += mod.apply(row[k]) * taps[k];
        }
        return bb;
    }
    for (int m = -kUpHalf; m <= kUpHalf; ++m) {
        const auto wrapped = static_cast<std::size_t>(((base_mod + m) % len_i64 + len_i64) % len_i64);
        bb += mod.apply(src_data[wrapped]) * taps[static_cast<std::size_t>(m + kUpHalf)];
    }
    return bb;
}

void mix_tx_upsampled(std::span<ComplexF> out,
                      const ComplexF* src_data,
                      std::size_t tx_ch_len,
                      std::uint64_t repeat_count,
                      std::uint64_t max_tx_samp,
                      double freq_diff_hz,
                      double tx_fs_hz,
                      double rx_fs_hz,
                      ComplexF h_scaled,
                      const TxModulatorParams& mod) noexcept {
    if (std::abs(freq_diff_hz) > 0.48 * rx_fs_hz + 0.5 * tx_fs_hz) return;
    const auto& poly = upsample_polyphase_table();
    const double rate_ratio = tx_fs_hz / rx_fs_hz;
    const double dphi_rx_rad = 2.0 * std::numbers::pi * freq_diff_hz / rx_fs_hz;
    const double step_re = std::cos(dphi_rx_rad);
    const double step_im = std::sin(dphi_rx_rad);
    const auto len_i64 = static_cast<std::int64_t>(tx_ch_len);
    constexpr std::size_t kAnchor = 256;

    for (std::size_t base = 0; base < out.size(); base += kAnchor) {
        const double aph_rad = dphi_rx_rad * static_cast<double>(base);
        double ore = std::cos(aph_rad);
        double oim = std::sin(aph_rad);
        const std::size_t end = std::min(out.size(), base + kAnchor);
        for (std::size_t n = base; n < end; ++n) {
            const double center_pos = static_cast<double>(n) * rate_ratio;
            if (repeat_count > 0 && center_pos >= static_cast<double>(max_tx_samp)) return;
            const auto c_idx = static_cast<std::int64_t>(std::floor(center_pos));
            const double frac = center_pos - static_cast<double>(c_idx);
            const auto p_idx = std::min<std::size_t>(
                kPolyPhases - 1, static_cast<std::size_t>(frac * static_cast<double>(kPolyPhases)));
            const ComplexF bb =
                eval_upsample_window(src_data, len_i64, c_idx, &poly[p_idx * kUpTaps], mod);
            const ComplexF rot(static_cast<float>(ore), static_cast<float>(oim));
            out[n] += (bb * h_scaled) * rot;
            const double nre = ore * step_re - oim * step_im;
            const double nim = ore * step_im + oim * step_re;
            ore = nre;
            oim = nim;
        }
    }
}

[[nodiscard]] ComplexF eval_downsampled_window(
    const std::array<float, kDownProtoSpan + 2>& proto,
    const ComplexF* src_data,
    std::int64_t len_i64,
    std::int64_t c_idx,
    double frac,
    int aa_half,
    double two_fc,
    double osc_re,
    double osc_im,
    double step_re,
    double step_im,
    ComplexF h_scaled,
    const TxModulatorParams& mod) noexcept {
    ComplexF mixed{0.0f, 0.0f};
    float wsum = 0.0f;
    std::int64_t cur_wrap = (((c_idx - aa_half) % len_i64) + len_i64) % len_i64;
    for (int m = -aa_half; m <= aa_half; ++m) {
        const double u = two_fc * (static_cast<double>(m) - frac);
        if (std::abs(u) < static_cast<double>(kDownProtoCrossings)) {
            const double pos = (u + static_cast<double>(kDownProtoCrossings)) *
                               static_cast<double>(kPolyPhases);
            const auto idx = std::min<std::size_t>(static_cast<std::size_t>(pos), kDownProtoSpan);
            const auto mu = static_cast<float>(pos - static_cast<double>(idx));
            const float tap = proto[idx] + mu * (proto[idx + 1] - proto[idx]);
            const ComplexF rot(static_cast<float>(osc_re), static_cast<float>(osc_im));
            mixed += (mod.apply(src_data[static_cast<std::size_t>(cur_wrap)]) * h_scaled) * rot * tap;
            wsum += tap;
        }
        if (++cur_wrap >= len_i64) cur_wrap = 0;
        const double nre = osc_re * step_re - osc_im * step_im;
        const double nim = osc_re * step_im + osc_im * step_re;
        osc_re = nre;
        osc_im = nim;
    }
    return (wsum > 1e-12f) ? (mixed * (1.0f / wsum)) : ComplexF{0.0f, 0.0f};
}

struct DownsamplePhasorStep {
    std::int64_t floor_r{1};
    int aa_half{14};
    double dphi_tx_rad{0.0};
    double step_re{1.0};
    double step_im{0.0};
    double floor_re{1.0};
    double floor_im{0.0};
    double ceil_re{1.0};
    double ceil_im{0.0};
};

[[nodiscard]] DownsamplePhasorStep init_downsample_phasor_step(double rate_ratio,
                                                               double two_fc,
                                                               double freq_diff_hz,
                                                               double tx_fs_hz) noexcept {
    DownsamplePhasorStep st;
    st.floor_r = static_cast<std::int64_t>(std::floor(rate_ratio));
    st.aa_half = std::clamp(
        static_cast<int>(std::ceil(static_cast<double>(kDownProtoCrossings) / two_fc)),
        14, kMaxDownHalfTaps);
    st.dphi_tx_rad = 2.0 * std::numbers::pi * freq_diff_hz / tx_fs_hz;
    st.step_re = std::cos(st.dphi_tx_rad);
    st.step_im = std::sin(st.dphi_tx_rad);
    st.floor_re = std::cos(st.dphi_tx_rad * static_cast<double>(st.floor_r));
    st.floor_im = std::sin(st.dphi_tx_rad * static_cast<double>(st.floor_r));
    st.ceil_re = st.floor_re * st.step_re - st.floor_im * st.step_im;
    st.ceil_im = st.floor_re * st.step_im + st.floor_im * st.step_re;
    return st;
}

void advance_window_phasor(const DownsamplePhasorStep& st,
                           std::int64_t c_idx,
                           std::int64_t& prev_c_idx,
                           double& win_re,
                           double& win_im) noexcept {
    const std::int64_t delta_c = c_idx - prev_c_idx;
    if (delta_c == st.floor_r) {
        const double nre = win_re * st.floor_re - win_im * st.floor_im;
        const double nim = win_re * st.floor_im + win_im * st.floor_re;
        win_re = nre;
        win_im = nim;
    } else if (delta_c == st.floor_r + 1) {
        const double nre = win_re * st.ceil_re - win_im * st.ceil_im;
        const double nim = win_re * st.ceil_im + win_im * st.ceil_re;
        win_re = nre;
        win_im = nim;
    } else {
        const double ph_rad = st.dphi_tx_rad * static_cast<double>(c_idx - st.aa_half);
        win_re = std::cos(ph_rad);
        win_im = std::sin(ph_rad);
    }
    prev_c_idx = c_idx;
}

void mix_tx_downsampled(std::span<ComplexF> out,
                        const ComplexF* src_data,
                        std::size_t tx_ch_len,
                        std::uint64_t repeat_count,
                        std::uint64_t max_tx_samp,
                        double freq_diff_hz,
                        double tx_fs_hz,
                        double rx_fs_hz,
                        ComplexF h_scaled,
                        const TxModulatorParams& mod) noexcept {
    if (out.empty() || !(tx_fs_hz > 0.0) || !(rx_fs_hz > 0.0) || !std::isfinite(tx_fs_hz) ||
        !std::isfinite(rx_fs_hz)) {
        return;
    }
    const auto& proto = downsample_polyphase_table();
    const double rate_ratio = tx_fs_hz / rx_fs_hz;
    if (!std::isfinite(rate_ratio) || rate_ratio <= 0.0 || rate_ratio >= 1.0e12 ||
        static_cast<double>(out.size()) * rate_ratio >= 1.0e15) {
        return;
    }
    const double min_fc =
        static_cast<double>(kDownProtoCrossings) / (2.0 * static_cast<double>(kMaxDownHalfTaps));
    const double two_fc = 2.0 * std::clamp(0.42 * rx_fs_hz / tx_fs_hz, min_fc, 0.45);
    const DownsamplePhasorStep st =
        init_downsample_phasor_step(rate_ratio, two_fc, freq_diff_hz, tx_fs_hz);
    const auto len_i64 = static_cast<std::int64_t>(tx_ch_len);
    constexpr std::size_t kAnchor = 256;

    for (std::size_t base = 0; base < out.size(); base += kAnchor) {
        auto prev_c_idx =
            static_cast<std::int64_t>(std::floor(static_cast<double>(base) * rate_ratio));
        const double anchor_ph_rad = st.dphi_tx_rad * static_cast<double>(prev_c_idx - st.aa_half);
        double win_re = std::cos(anchor_ph_rad);
        double win_im = std::sin(anchor_ph_rad);
        const std::size_t end = std::min(out.size(), base + kAnchor);

        for (std::size_t n = base; n < end; ++n) {
            const double center_pos = static_cast<double>(n) * rate_ratio;
            if (repeat_count > 0 && center_pos >= static_cast<double>(max_tx_samp)) return;
            const auto c_idx = static_cast<std::int64_t>(std::floor(center_pos));
            const double frac = center_pos - static_cast<double>(c_idx);
            if (n > base) advance_window_phasor(st, c_idx, prev_c_idx, win_re, win_im);
            out[n] += eval_downsampled_window(proto, src_data, len_i64, c_idx, frac, st.aa_half,
                                              two_fc, win_re, win_im, st.step_re, st.step_im,
                                              h_scaled, mod);
        }
    }
}

} // namespace

std::uint64_t compute_required_tx_samples(std::size_t n_samp,
                                          double tx_fs_hz,
                                          double rx_fs_hz) noexcept {
    if (!(tx_fs_hz > 0.0) || !(rx_fs_hz > 0.0) || !std::isfinite(tx_fs_hz) ||
        !std::isfinite(rx_fs_hz)) {
        return static_cast<std::uint64_t>(n_samp);
    }
    const double req = std::ceil(static_cast<double>(n_samp) * (tx_fs_hz / rx_fs_hz));
    if (!std::isfinite(req) || req <= 1.0) return 1;
    // Cap below UINT64_MAX so uint64_t conversion and repeat-rounding additions cannot overflow.
    return static_cast<std::uint64_t>(std::min(req, 1.0e18));
}

std::uint64_t compute_max_tx_samples(const VsgConfig& tx_cfg,
                                     std::uint64_t remaining_repeats,
                                     std::size_t tx_ch_len,
                                     std::uint64_t required_tx_samps) noexcept {
    if (tx_cfg.repeat_count == 0) return required_tx_samps;
    const auto len64 = static_cast<std::uint64_t>(tx_ch_len);
    if (len64 == 0) return 0;
    if (remaining_repeats > required_tx_samps / len64) return required_tx_samps;
    return remaining_repeats * len64;
}

void mix_tx_exact_rate(std::span<ComplexF> out,
                       const ComplexF* src_data,
                       std::size_t tx_ch_len,
                       std::size_t emit_samp,
                       double dphi_rad,
                       ComplexF h_scaled,
                       const TxModulatorParams& mod) noexcept {
    const double step_re = std::cos(dphi_rad);
    const double step_im = std::sin(dphi_rad);
    constexpr std::size_t kAnchor = 256;
    for (std::size_t base = 0; base < emit_samp; base += kAnchor) {
        const double aph_rad = dphi_rad * static_cast<double>(base);
        double ore = std::cos(aph_rad);
        double oim = std::sin(aph_rad);
        const std::size_t end = std::min(emit_samp, base + kAnchor);
        for (std::size_t n = base; n < end; ++n) {
            const ComplexF rot(static_cast<float>(ore), static_cast<float>(oim));
            out[n] += (mod.apply(src_data[n % tx_ch_len]) * h_scaled) * rot;
            const double nre = ore * step_re - oim * step_im;
            const double nim = ore * step_im + oim * step_re;
            ore = nre;
            oim = nim;
        }
    }
}

void mix_tx_resampled(std::span<ComplexF> out,
                      const ComplexF* src_data,
                      std::size_t tx_ch_len,
                      std::uint64_t repeat_count,
                      std::uint64_t max_tx_samp,
                      double freq_diff_hz,
                      double tx_fs_hz,
                      double rx_fs_hz,
                      ComplexF h_scaled,
                      const TxModulatorParams& mod) noexcept {
    if (tx_fs_hz < rx_fs_hz) {
        mix_tx_upsampled(out, src_data, tx_ch_len, repeat_count, max_tx_samp, freq_diff_hz,
                         tx_fs_hz, rx_fs_hz, h_scaled, mod);
        return;
    }
    mix_tx_downsampled(out, src_data, tx_ch_len, repeat_count, max_tx_samp, freq_diff_hz, tx_fs_hz,
                       rx_fs_hz, h_scaled, mod);
}

} // namespace astrolabe::hal::virtual_detail
