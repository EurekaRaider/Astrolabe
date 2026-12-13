#include <astrolabe/core/string_utils.hpp>
#include <astrolabe/dsp/fft.hpp>
#include <astrolabe/dsp/simd_ops.hpp>

#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <cstddef>
#include <numbers>
#include <span>
#include <utility>
#include <vector>

namespace astrolabe::dsp {

namespace {

constexpr std::size_t kMinCwSamples = 64;
constexpr std::size_t kMinCoarseFft = 64;
constexpr std::size_t kMaxCoarseFft = 16384;
constexpr std::size_t kMaxPhaseBlocks = 256;

// Immutable precomputed periodic Hann windows for powers of two in [64, 16384] (log2 = 6..14).
[[nodiscard]] std::span<const float> cached_hann_window_pow2(std::size_t n_fft) {
    static const auto kWindows = [] {
        std::array<std::vector<float>, 9> table;
        for (std::size_t idx = 0; idx < table.size(); ++idx) {
            const std::size_t n = std::size_t{1} << (idx + 6);
            table[idx].resize(n);
            for (std::size_t i = 0; i < n; ++i) {
                table[idx][i] =
                    0.5f * (1.0f - std::cos(2.0f * std::numbers::pi_v<float> *
                                            static_cast<float>(i) / static_cast<float>(n)));
            }
        }
        return table;
    }();
    const std::size_t log2_n = static_cast<std::size_t>(std::countr_zero(n_fft));
    const std::size_t idx = std::clamp<std::size_t>(log2_n - 6, 0, kWindows.size() - 1);
    return kWindows[idx];
}

[[nodiscard]] double interpolate_parabolic_bin_offset(std::span<const ComplexF> fft_out,
                                                      std::size_t peak_bin) noexcept {
    const std::size_t n_fft = fft_out.size();
    const std::size_t prev_bin = (peak_bin + n_fft - 1) % n_fft;
    const std::size_t next_bin = (peak_bin + 1) % n_fft;
    const auto log_mag = [&](std::size_t k) noexcept {
        const double re = fft_out[k].real();
        const double im = fft_out[k].imag();
        return 0.5 * std::log(std::max(1e-30, re * re + im * im));
    };
    const double lm1 = log_mag(prev_bin);
    const double l0 = log_mag(peak_bin);
    const double lp1 = log_mag(next_bin);
    const double denom = lm1 - 2.0 * l0 + lp1;
    if (std::abs(denom) <= 1e-12) {
        return 0.0;
    }
    return std::clamp(0.5 * (lm1 - lp1) / denom, -0.5, 0.5);
}

[[nodiscard]] Result<double> estimate_coarse_fft_freq_hz(std::span<const ComplexF> iq,
                                                         double sample_rate_hz,
                                                         std::size_t n_fft,
                                                         IFftBackend& fft) {
    const auto win = cached_hann_window_pow2(n_fft);
    std::vector<ComplexF> fft_in(n_fft);
    std::vector<ComplexF> fft_out(n_fft);
    apply_real_window(iq.subspan(0, n_fft), win, fft_in);
    if (auto r = fft.forward(fft_in, fft_out); !r) {
        return std::unexpected(r.error());
    }

    std::size_t peak_bin = 0;
    double peak_mag2 = -1.0;
    for (std::size_t k = 0; k < n_fft; ++k) {
        const double re = fft_out[k].real();
        const double im = fft_out[k].imag();
        const double m2 = re * re + im * im;
        if (!std::isfinite(m2)) {
            return make_error(ErrorCode::InvalidArgument,
                              "Non-finite samples in CW frequency input");
        }
        if (m2 > peak_mag2) {
            peak_mag2 = m2;
            peak_bin = k;
        }
    }

    const double delta_bins = interpolate_parabolic_bin_offset(fft_out, peak_bin);
    const double signed_bin =
        (peak_bin < n_fft / 2)
            ? static_cast<double>(peak_bin)
            : (static_cast<double>(peak_bin) - static_cast<double>(n_fft));
    return (signed_bin + delta_bins) * (sample_rate_hz / static_cast<double>(n_fft));
}

[[nodiscard]] Result<double> compute_block_phase_rad(std::span<const ComplexF> block_iq,
                                                     double dphi_rad,
                                                     std::size_t base_sample,
                                                     double step_re,
                                                     double step_im) {
    const double ph0_rad = dphi_rad * static_cast<double>(base_sample);
    double osc_re = std::cos(ph0_rad);
    double osc_im = std::sin(ph0_rad);
    double sum_re = 0.0;
    double sum_im = 0.0;
    for (const ComplexF& sample : block_iq) {
        const double x_re = sample.real();
        const double x_im = sample.imag();
        sum_re += x_re * osc_re - x_im * osc_im;
        sum_im += x_re * osc_im + x_im * osc_re;
        const double next_re = osc_re * step_re - osc_im * step_im;
        const double next_im = osc_re * step_im + osc_im * step_re;
        osc_re = next_re;
        osc_im = next_im;
    }
    if (!std::isfinite(sum_re) || !std::isfinite(sum_im)) {
        return make_error(ErrorCode::InvalidArgument, "Non-finite samples in CW frequency input");
    }
    return std::atan2(sum_im, sum_re);
}

[[nodiscard]] Result<double> estimate_phase_slope_delta_hz(std::span<const ComplexF> iq,
                                                           double sample_rate_hz,
                                                           double ref_freq_hz,
                                                           std::size_t num_blocks,
                                                           std::size_t block_len) {
    if (block_len < 4 || num_blocks < 4) {
        return 0.0;
    }
    const double dphi_rad = -2.0 * std::numbers::pi * ref_freq_hz / sample_rate_hz;
    const double step_re = std::cos(dphi_rad);
    const double step_im = std::sin(dphi_rad);

    std::vector<double> phases_rad;
    phases_rad.reserve(num_blocks);
    for (std::size_t b = 0; b < num_blocks; ++b) {
        const std::size_t base = b * block_len;
        auto angle_res = compute_block_phase_rad(
            iq.subspan(base, block_len), dphi_rad, base, step_re, step_im);
        if (!angle_res) {
            return std::unexpected(angle_res.error());
        }
        double angle_rad = *angle_res;
        if (!phases_rad.empty()) {
            angle_rad = phases_rad.back() + wrap_pi(angle_rad - phases_rad.back());
        }
        phases_rad.push_back(angle_rad);
    }

    const double m_mean = 0.5 * static_cast<double>(num_blocks - 1);
    double num = 0.0;
    double den = 0.0;
    for (std::size_t m = 0; m < num_blocks; ++m) {
        const double dm = static_cast<double>(m) - m_mean;
        num += dm * phases_rad[m];
        den += dm * dm;
    }
    if (den <= 1e-12) {
        return 0.0;
    }
    const double slope_rad_per_block = num / den;
    const double block_duration_s = static_cast<double>(block_len) / sample_rate_hz;
    return slope_rad_per_block / (2.0 * std::numbers::pi * block_duration_s);
}

} // namespace

Result<double> estimate_cw_frequency_hz(std::span<const ComplexF> iq,
                                        double sample_rate_hz,
                                        IFftBackend& fft) {
    if (iq.size() < kMinCwSamples || !std::isfinite(sample_rate_hz) || sample_rate_hz <= 0.0) {
        return make_error(ErrorCode::InvalidArgument,
                          "CW frequency estimator requires >= 64 samples and positive sample rate");
    }

    const std::size_t n_fft =
        std::clamp<std::size_t>(std::bit_floor(iq.size()), kMinCoarseFft, kMaxCoarseFft);
    auto coarse_res = estimate_coarse_fft_freq_hz(iq, sample_rate_hz, n_fft, fft);
    if (!coarse_res) {
        return std::unexpected(coarse_res.error());
    }

    // Stage 1: short blocks (<= n_fft / 4) prevent unwrapping aliasing from <= 0.5-bin coarse error.
    const std::size_t max_block_len = std::max<std::size_t>(4, n_fft / 4);
    const std::size_t min_blocks = (iq.size() + max_block_len - 1) / max_block_len;
    const std::size_t stage1_blocks = std::clamp<std::size_t>(
        std::max<std::size_t>(iq.size() / 32, min_blocks), 8, kMaxPhaseBlocks);
    const std::size_t stage1_block_len = std::min(iq.size() / stage1_blocks, max_block_len);
    const std::size_t stage1_span =
        (stage1_block_len >= 4 && stage1_blocks >= 4) ? (stage1_blocks * stage1_block_len) : 0;

    auto fine1_res = estimate_phase_slope_delta_hz(
        iq, sample_rate_hz, *coarse_res, stage1_blocks, stage1_block_len);
    if (!fine1_res) {
        return std::unexpected(fine1_res.error());
    }
    double est_hz = *coarse_res + *fine1_res;
    std::size_t checked_span = std::max(n_fft, stage1_span);

    // Stage 2: when capture exceeds stage1_span, refine across the full capture using 256 blocks.
    if (iq.size() > stage1_span) {
        const std::size_t stage2_block_len = iq.size() / kMaxPhaseBlocks;
        const std::size_t stage2_span = kMaxPhaseBlocks * stage2_block_len;
        if (stage2_block_len >= 4 && stage2_span > stage1_span) {
            auto fine2_res = estimate_phase_slope_delta_hz(
                iq, sample_rate_hz, est_hz, kMaxPhaseBlocks, stage2_block_len);
            if (!fine2_res) {
                return std::unexpected(fine2_res.error());
            }
            est_hz += *fine2_res;
            checked_span = std::max(checked_span, stage2_span);
        }
    }

    for (std::size_t i = checked_span; i < iq.size(); ++i) {
        if (!std::isfinite(iq[i].real()) || !std::isfinite(iq[i].imag())) {
            return make_error(ErrorCode::InvalidArgument,
                              "Non-finite samples in CW frequency input");
        }
    }
    if (!std::isfinite(est_hz)) {
        return make_error(ErrorCode::InvalidArgument, "Non-finite CW frequency estimate");
    }
    return est_hz;
}

} // namespace astrolabe::dsp
