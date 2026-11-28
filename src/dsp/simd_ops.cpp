#include <astrolabe/dsp/simd_ops.hpp>

#include <algorithm>
#include <cmath>

#if defined(__aarch64__) || defined(_M_ARM64)
#include <arm_neon.h>
#define ASTROLABE_SIMD_NEON 1
#elif defined(__AVX2__)
#include <immintrin.h>
#define ASTROLABE_SIMD_AVX2 1
#endif

namespace astrolabe::dsp {

std::string_view simd_backend_name() noexcept {
#if defined(ASTROLABE_SIMD_NEON)
    return "ARM64-NEON";
#elif defined(ASTROLABE_SIMD_AVX2)
    return "x86-AVX2";
#else
    return "Scalar-C++23";
#endif
}

PowerStats compute_power_stats_mw(std::span<const ComplexF> iq) noexcept {
    const std::size_t n = iq.size();
    if (n == 0) {
        return {};
    }
    const auto* raw = reinterpret_cast<const float*>(iq.data());
    double sum = 0.0;
    float peak = 0.0f;
    std::size_t i = 0;

#if defined(ASTROLABE_SIMD_NEON)
    float32x4_t v_peak = vdupq_n_f32(0.0f);
    // Accumulate in chunks into double to prevent float32 precision loss on large bursts
    constexpr std::size_t kChunk = 1024;
    while (i + 4 <= n) {
        const std::size_t end = std::min(n - (n % 4), i + kChunk);
        float32x4_t v_sum = vdupq_n_f32(0.0f);
        for (; i < end; i += 4) {
            const float32x4x2_t c = vld2q_f32(raw + 2 * i);
            const float32x4_t p = vmlaq_f32(vmulq_f32(c.val[0], c.val[0]), c.val[1], c.val[1]);
            v_sum = vaddq_f32(v_sum, p);
            v_peak = vmaxq_f32(v_peak, p);
        }
        sum += static_cast<double>(vaddvq_f32(v_sum));
    }
    peak = vmaxvq_f32(v_peak);
#elif defined(ASTROLABE_SIMD_AVX2)
    __m256 v_peak = _mm256_setzero_ps();
    constexpr std::size_t kChunk = 1024;
    while (i + 4 <= n) {
        const std::size_t end = std::min(n - (n % 4), i + kChunk);
        __m256 v_sum = _mm256_setzero_ps();
        for (; i < end; i += 4) {
            const __m256 iq4 = _mm256_loadu_ps(raw + 2 * i);
            const __m256 sq = _mm256_mul_ps(iq4, iq4);
            // Horizontal add pairs (I^2 + Q^2)
            const __m256 shuf = _mm256_movehdup_ps(sq);
            const __m256 p = _mm256_add_ps(sq, shuf); // lanes 0,2,4,6 hold powers
            v_sum = _mm256_add_ps(v_sum, p);
            v_peak = _mm256_max_ps(v_peak, p);
        }
        alignas(32) float tmp_sum[8];
        _mm256_store_ps(tmp_sum, v_sum);
        sum += static_cast<double>(tmp_sum[0] + tmp_sum[2] + tmp_sum[4] + tmp_sum[6]);
    }
    alignas(32) float tmp_peak[8];
    _mm256_store_ps(tmp_peak, v_peak);
    peak = std::max({tmp_peak[0], tmp_peak[2], tmp_peak[4], tmp_peak[6]});
#endif

    for (; i < n; ++i) {
        const float re = raw[2 * i];
        const float im = raw[2 * i + 1];
        const float p = re * re + im * im;
        sum += static_cast<double>(p);
        if (p > peak) {
            peak = p;
        }
    }

    return PowerStats{
        .mean_mw = sum / static_cast<double>(n),
        .peak_mw = static_cast<double>(peak),
    };
}

void apply_rx_linear_cal_inplace(std::span<ComplexF> iq,
                                 ComplexF dc_offset,
                                 float m00,
                                 float m01,
                                 float m10,
                                 float m11) noexcept {
    const std::size_t n = iq.size();
    auto* raw = reinterpret_cast<float*>(iq.data());
    const float dc_i = dc_offset.real();
    const float dc_q = dc_offset.imag();
    std::size_t i = 0;

#if defined(ASTROLABE_SIMD_NEON)
    const float32x4_t v_dci = vdupq_n_f32(dc_i);
    const float32x4_t v_dcq = vdupq_n_f32(dc_q);
    const float32x4_t v_m00 = vdupq_n_f32(m00);
    const float32x4_t v_m01 = vdupq_n_f32(m01);
    const float32x4_t v_m10 = vdupq_n_f32(m10);
    const float32x4_t v_m11 = vdupq_n_f32(m11);

    for (; i + 4 <= n; i += 4) {
        float32x4x2_t c = vld2q_f32(raw + 2 * i);
        const float32x4_t ri = vsubq_f32(c.val[0], v_dci);
        const float32x4_t rq = vsubq_f32(c.val[1], v_dcq);
        float32x4x2_t out;
        out.val[0] = vmlaq_f32(vmulq_f32(v_m00, ri), v_m01, rq);
        out.val[1] = vmlaq_f32(vmulq_f32(v_m10, ri), v_m11, rq);
        vst2q_f32(raw + 2 * i, out);
    }
#endif

    for (; i < n; ++i) {
        const float ri = raw[2 * i] - dc_i;
        const float rq = raw[2 * i + 1] - dc_q;
        raw[2 * i] = m00 * ri + m01 * rq;
        raw[2 * i + 1] = m10 * ri + m11 * rq;
    }
}

void apply_real_window(std::span<const ComplexF> in,
                       std::span<const float> win,
                       std::span<ComplexF> out) noexcept {
    const std::size_t n = std::min({in.size(), win.size(), out.size()});
    const auto* src = reinterpret_cast<const float*>(in.data());
    auto* dst = reinterpret_cast<float*>(out.data());
    std::size_t i = 0;

#if defined(ASTROLABE_SIMD_NEON)
    for (; i + 4 <= n; i += 4) {
        const float32x4x2_t c = vld2q_f32(src + 2 * i);
        const float32x4_t w = vld1q_f32(win.data() + i);
        float32x4x2_t r;
        r.val[0] = vmulq_f32(c.val[0], w);
        r.val[1] = vmulq_f32(c.val[1], w);
        vst2q_f32(dst + 2 * i, r);
    }
#endif

    for (; i < n; ++i) {
        const float w = win[i];
        dst[2 * i] = src[2 * i] * w;
        dst[2 * i + 1] = src[2 * i + 1] * w;
    }
}

} // namespace astrolabe::dsp
