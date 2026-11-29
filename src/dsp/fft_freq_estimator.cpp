#include <astrolabe/core/string_utils.hpp>
#include <astrolabe/dsp/fft.hpp>
#include <astrolabe/dsp/simd_ops.hpp>

#include <algorithm>
#include <bit>
#include <cmath>
#include <numbers>
#include <vector>

namespace astrolabe::dsp {

Result<double> estimate_cw_frequency_hz(std::span<const ComplexF> iq,
                                        double sample_rate_hz,
                                        IFftBackend& fft) {
    if (iq.size() < 64 || !std::isfinite(sample_rate_hz) || sample_rate_hz <= 0.0) {
        return make_error(ErrorCode::InvalidArgument,
                          "CW frequency estimator requires >= 64 samples and positive sample rate");
    }

    const std::size_t n_fft = std::clamp<std::size_t>(std::bit_floor(iq.size()), 64, 16384);
    std::vector<float> win(n_fft);
    for (std::size_t i = 0; i < n_fft; ++i) {
        win[i] = 0.5f * (1.0f - std::cos(2.0f * std::numbers::pi_v<float> *
                                         static_cast<float>(i) / static_cast<float>(n_fft)));
    }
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
            return make_error(ErrorCode::InvalidArgument, "Non-finite samples in CW frequency input");
        }
        if (m2 > peak_mag2) {
            peak_mag2 = m2;
            peak_bin = k;
        }
    }

    const std::size_t prev_bin = (peak_bin + n_fft - 1) % n_fft;
    const std::size_t next_bin = (peak_bin + 1) % n_fft;
    const auto log_mag = [&](std::size_t k) {
        const double re = fft_out[k].real();
        const double im = fft_out[k].imag();
        return 0.5 * std::log(std::max(1e-30, re * re + im * im));
    };
    const double lm1 = log_mag(prev_bin);
    const double l0 = log_mag(peak_bin);
    const double lp1 = log_mag(next_bin);
    const double denom = (lm1 - 2.0 * l0 + lp1);
    double delta = 0.0;
    if (std::abs(denom) > 1e-12) {
        delta = std::clamp(0.5 * (lm1 - lp1) / denom, -0.5, 0.5);
    }

    const double signed_bin = (peak_bin < n_fft / 2)
                                  ? static_cast<double>(peak_bin)
                                  : static_cast<double>(peak_bin) - static_cast<double>(n_fft);
    const double coarse_freq_hz =
        (signed_bin + delta) * (sample_rate_hz / static_cast<double>(n_fft));

    // Cap block length at n_fft / 4 so worst-case coarse CFO error (<= 0.5 * fs / n_fft)
    // causes <= pi/4 phase advance per block and cannot alias during unwrapping.
    const std::size_t max_block_len = std::max<std::size_t>(4, n_fft / 4);
    const std::size_t min_blocks = (iq.size() + max_block_len - 1) / max_block_len;
    const std::size_t num_blocks =
        std::clamp<std::size_t>(std::max<std::size_t>(iq.size() / 32, min_blocks), 8, 256);
    const std::size_t block_len = std::min(iq.size() / num_blocks, max_block_len);
    double fine_freq_hz = 0.0;
    if (block_len >= 4 && num_blocks >= 4) {
        const double dphi_coarse = -2.0 * std::numbers::pi * coarse_freq_hz / sample_rate_hz;
        const double step_re = std::cos(dphi_coarse);
        const double step_im = std::sin(dphi_coarse);
        std::vector<double> phases;
        phases.reserve(num_blocks);

        for (std::size_t b = 0; b < num_blocks; ++b) {
            const std::size_t base = b * block_len;
            const double ph0 = dphi_coarse * static_cast<double>(base);
            double osc_re = std::cos(ph0);
            double osc_im = std::sin(ph0);
            double sum_re = 0.0;
            double sum_im = 0.0;
            for (std::size_t j = 0; j < block_len; ++j) {
                const double x_re = iq[base + j].real();
                const double x_im = iq[base + j].imag();
                sum_re += x_re * osc_re - x_im * osc_im;
                sum_im += x_re * osc_im + x_im * osc_re;
                const double nre = osc_re * step_re - osc_im * step_im;
                const double nim = osc_re * step_im + osc_im * step_re;
                osc_re = nre;
                osc_im = nim;
            }
            double angle = std::atan2(sum_im, sum_re);
            if (!phases.empty()) {
                angle = phases.back() + wrap_pi(angle - phases.back());
            }
            phases.push_back(angle);
        }

        const double m_mean = 0.5 * static_cast<double>(num_blocks - 1);
        double num = 0.0;
        double den = 0.0;
        for (std::size_t m = 0; m < num_blocks; ++m) {
            const double dm = static_cast<double>(m) - m_mean;
            num += dm * phases[m];
            den += dm * dm;
        }
        if (den > 1e-12) {
            const double slope_rad_per_block = num / den;
            const double block_duration_s = static_cast<double>(block_len) / sample_rate_hz;
            fine_freq_hz = slope_rad_per_block / (2.0 * std::numbers::pi * block_duration_s);
        }
    }
    const double est_hz = coarse_freq_hz + fine_freq_hz;
    if (!std::isfinite(est_hz)) {
        return make_error(ErrorCode::InvalidArgument, "Non-finite CW frequency estimate");
    }
    return est_hz;
}

} // namespace astrolabe::dsp
