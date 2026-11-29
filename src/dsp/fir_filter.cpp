#include <astrolabe/dsp/fir_filter.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <numbers>

#if defined(__aarch64__) || defined(_M_ARM64)
#include <arm_neon.h>
#define ASTROLABE_FIR_NEON 1
#elif defined(__AVX2__)
#include <immintrin.h>
#define ASTROLABE_FIR_AVX2 1
#endif

namespace astrolabe::dsp {

std::vector<float> build_rrc_taps(std::size_t sps, double alpha, int span_syms) {
    sps = std::clamp<std::size_t>(sps, 1, 1024);
    span_syms = std::clamp(span_syms, 1, 256);
    alpha = std::isfinite(alpha) ? std::clamp(alpha, 0.0, 1.0) : 0.35;
    const std::size_t half_len = (static_cast<std::size_t>(span_syms) * sps) / 2;
    const std::size_t len = 2 * half_len + 1;
    std::vector<float> h(len);
    double energy = 0.0;

    for (std::size_t i = 0; i < len; ++i) {
        const double t =
            (static_cast<double>(i) - static_cast<double>(half_len)) / static_cast<double>(sps);
        double val = 0.0;
        if (std::abs(t) < 1e-9) {
            val = 1.0 - alpha + (4.0 * alpha / std::numbers::pi);
        } else if (alpha <= 1e-9) {
            val = std::sin(std::numbers::pi * t) / (std::numbers::pi * t);
        } else if (std::abs(std::abs(4.0 * alpha * t) - 1.0) < 1e-6) {
            const double term1 =
                (1.0 + 2.0 / std::numbers::pi) * std::sin(std::numbers::pi / (4.0 * alpha));
            const double term2 =
                (1.0 - 2.0 / std::numbers::pi) * std::cos(std::numbers::pi / (4.0 * alpha));
            val = (alpha / std::numbers::sqrt2) * (term1 + term2);
        } else {
            const double num =
                std::sin(std::numbers::pi * t * (1.0 - alpha)) +
                4.0 * alpha * t * std::cos(std::numbers::pi * t * (1.0 + alpha));
            const double den =
                std::numbers::pi * t * (1.0 - (4.0 * alpha * t) * (4.0 * alpha * t));
            val = num / den;
        }
        h[i] = static_cast<float>(val);
        energy += val * val;
    }

    const float inv_norm = static_cast<float>(1.0 / std::sqrt(std::max(1e-12, energy)));
    for (float& v : h) v *= inv_norm;
    return h;
}

std::vector<float> build_lowpass_fir(double cutoff_norm, std::size_t num_taps) {
    cutoff_norm = std::isfinite(cutoff_norm) ? std::clamp(cutoff_norm, 1e-4, 0.4999) : 0.25;
    num_taps = std::clamp<std::size_t>(num_taps, 3, 65535);
    if ((num_taps & 1u) == 0) ++num_taps;
    const std::int64_t half = static_cast<std::int64_t>(num_taps / 2);
    std::vector<float> h(num_taps);
    double sum = 0.0;
    for (std::size_t i = 0; i < num_taps; ++i) {
        const std::int64_t m = static_cast<std::int64_t>(i) - half;
        const double md = static_cast<double>(m);
        const double sinc = (m == 0)
                                ? (2.0 * cutoff_norm)
                                : (std::sin(2.0 * std::numbers::pi * cutoff_norm * md) /
                                   (std::numbers::pi * md));
        const double w =
            0.42 -
            0.5 * std::cos(2.0 * std::numbers::pi * static_cast<double>(i) /
                           static_cast<double>(num_taps - 1)) +
            0.08 * std::cos(4.0 * std::numbers::pi * static_cast<double>(i) /
                            static_cast<double>(num_taps - 1));
        h[i] = static_cast<float>(sinc * w);
        sum += h[i];
    }
    if (std::abs(sum) > 1e-12) {
        for (float& v : h) v /= static_cast<float>(sum);
    }
    return h;
}

std::vector<ComplexF> convolve_same_real_fir(std::span<const ComplexF> in,
                                             std::span<const float> taps) {
    const std::size_t n = in.size();
    const std::size_t m = taps.size();
    if (n == 0 || m == 0) {
        return {};
    }
    // Reverse impulse response once so the SIMD inner product computes true linear convolution
    // y[i] = sum_u h[u] * x[i + half - u] for both symmetric and asymmetric FIR kernels.
    std::vector<float> rev_taps(taps.rbegin(), taps.rend());
    const std::size_t half = m / 2;
    std::vector<ComplexF> out(n, ComplexF{0.0f, 0.0f});

    for (std::size_t i = 0; i < n; ++i) {
        // Interior fast path without per-tap boundary branching
        if (i >= half && i + (m - half) <= n) {
            const auto* src = reinterpret_cast<const float*>(in.data() + (i - half));
            float acc_re = 0.0f;
            float acc_im = 0.0f;
            std::size_t k = 0;
#if defined(ASTROLABE_FIR_NEON)
            float32x4_t vre = vdupq_n_f32(0.0f);
            float32x4_t vim = vdupq_n_f32(0.0f);
            for (; k + 4 <= m; k += 4) {
                const float32x4x2_t c = vld2q_f32(src + 2 * k);
                const float32x4_t w = vld1q_f32(rev_taps.data() + k);
                vre = vmlaq_f32(vre, c.val[0], w);
                vim = vmlaq_f32(vim, c.val[1], w);
            }
            acc_re = vaddvq_f32(vre);
            acc_im = vaddvq_f32(vim);
#elif defined(ASTROLABE_FIR_AVX2)
            __m256 vacc = _mm256_setzero_ps();
            for (; k + 4 <= m; k += 4) {
                const __m256 c = _mm256_loadu_ps(src + 2 * k);
                const __m128 w4 = _mm_loadu_ps(rev_taps.data() + k);
                const __m256 w8 = _mm256_permutevar8x32_ps(
                    _mm256_castps128_ps256(w4),
                    _mm256_setr_epi32(0, 0, 1, 1, 2, 2, 3, 3));
                vacc = _mm256_add_ps(vacc, _mm256_mul_ps(c, w8));
            }
            alignas(32) float tmp[8];
            _mm256_store_ps(tmp, vacc);
            acc_re = tmp[0] + tmp[2] + tmp[4] + tmp[6];
            acc_im = tmp[1] + tmp[3] + tmp[5] + tmp[7];
#endif
            for (; k < m; ++k) {
                const float w = rev_taps[k];
                acc_re += src[2 * k] * w;
                acc_im += src[2 * k + 1] * w;
            }
            out[i] = ComplexF(acc_re, acc_im);
        } else {
            float acc_re = 0.0f;
            float acc_im = 0.0f;
            for (std::size_t k = 0; k < m; ++k) {
                const std::int64_t idx =
                    static_cast<std::int64_t>(i + k) - static_cast<std::int64_t>(half);
                if (idx >= 0 && static_cast<std::size_t>(idx) < n) {
                    const auto& s = in[static_cast<std::size_t>(idx)];
                    const float w = rev_taps[k];
                    acc_re += s.real() * w;
                    acc_im += s.imag() * w;
                }
            }
            out[i] = ComplexF(acc_re, acc_im);
        }
    }
    return out;
}

} // namespace astrolabe::dsp
