#include <astrolabe/dsp/simd_ops.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>

#if defined(__aarch64__) || defined(_M_ARM64)
#include <arm_neon.h>
#define ASTROLABE_SIMD_NEON 1
#elif defined(__AVX2__)
#include <immintrin.h>
#define ASTROLABE_SIMD_AVX2 1
#endif

namespace astrolabe::dsp {

namespace {

#if defined(ASTROLABE_SIMD_NEON)

[[nodiscard]] std::size_t accumulate_power_simd(const float* raw,
                                                std::size_t n,
                                                double& sum_mw,
                                                float& peak_mw) noexcept {
    std::size_t i = 0;
    float32x4_t v_peak = vdupq_n_f32(0.0f);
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
        sum_mw += static_cast<double>(vaddvq_f32(v_sum));
    }
    peak_mw = vmaxvq_f32(v_peak);
    return i;
}

std::size_t apply_rx_linear_cal_simd(float* raw,
                                     std::size_t n,
                                     float dc_i,
                                     float dc_q,
                                     float m00,
                                     float m01,
                                     float m10,
                                     float m11) noexcept {
    const float32x4_t v_dci = vdupq_n_f32(dc_i);
    const float32x4_t v_dcq = vdupq_n_f32(dc_q);
    const float32x4_t v_m00 = vdupq_n_f32(m00);
    const float32x4_t v_m01 = vdupq_n_f32(m01);
    const float32x4_t v_m10 = vdupq_n_f32(m10);
    const float32x4_t v_m11 = vdupq_n_f32(m11);

    std::size_t i = 0;
    for (; i + 4 <= n; i += 4) {
        const float32x4x2_t c = vld2q_f32(raw + 2 * i);
        const float32x4_t ri = vsubq_f32(c.val[0], v_dci);
        const float32x4_t rq = vsubq_f32(c.val[1], v_dcq);
        float32x4x2_t out;
        out.val[0] = vmlaq_f32(vmulq_f32(v_m00, ri), v_m01, rq);
        out.val[1] = vmlaq_f32(vmulq_f32(v_m10, ri), v_m11, rq);
        vst2q_f32(raw + 2 * i, out);
    }
    return i;
}

std::size_t apply_real_window_simd(const float* src,
                                   const float* win,
                                   float* dst,
                                   std::size_t n) noexcept {
    std::size_t i = 0;
    for (; i + 4 <= n; i += 4) {
        const float32x4x2_t c = vld2q_f32(src + 2 * i);
        const float32x4_t w = vld1q_f32(win + i);
        float32x4x2_t r;
        r.val[0] = vmulq_f32(c.val[0], w);
        r.val[1] = vmulq_f32(c.val[1], w);
        vst2q_f32(dst + 2 * i, r);
    }
    return i;
}

std::size_t frequency_shift_block_simd(float* raw,
                                       std::size_t count,
                                       const float init_re[4],
                                       const float init_im[4],
                                       float step4_re,
                                       float step4_im) noexcept {
    float32x4_t osc_re = vld1q_f32(init_re);
    float32x4_t osc_im = vld1q_f32(init_im);
    const float32x4_t s_re = vdupq_n_f32(step4_re);
    const float32x4_t s_im = vdupq_n_f32(step4_im);
    std::size_t i = 0;
    for (; i + 4 <= count; i += 4) {
        const float32x4x2_t x = vld2q_f32(raw + 2 * i);
        float32x4x2_t y;
        y.val[0] = vfmsq_f32(vmulq_f32(x.val[0], osc_re), x.val[1], osc_im);
        y.val[1] = vfmaq_f32(vmulq_f32(x.val[0], osc_im), x.val[1], osc_re);
        vst2q_f32(raw + 2 * i, y);
        const float32x4_t next_re = vfmsq_f32(vmulq_f32(osc_re, s_re), osc_im, s_im);
        const float32x4_t next_im = vfmaq_f32(vmulq_f32(osc_re, s_im), osc_im, s_re);
        osc_re = next_re;
        osc_im = next_im;
    }
    return i;
}

#elif defined(ASTROLABE_SIMD_AVX2)

[[nodiscard]] std::size_t accumulate_power_simd(const float* raw,
                                                std::size_t n,
                                                double& sum_mw,
                                                float& peak_mw) noexcept {
    std::size_t i = 0;
    __m256 v_peak = _mm256_setzero_ps();
    constexpr std::size_t kChunk = 1024;
    while (i + 4 <= n) {
        const std::size_t end = std::min(n - (n % 4), i + kChunk);
        __m256 v_sum = _mm256_setzero_ps();
        for (; i < end; i += 4) {
            const __m256 iq4 = _mm256_loadu_ps(raw + 2 * i);
            const __m256 sq = _mm256_mul_ps(iq4, iq4);
            const __m256 shuf = _mm256_movehdup_ps(sq);
            const __m256 p = _mm256_add_ps(sq, shuf);
            v_sum = _mm256_add_ps(v_sum, p);
            v_peak = _mm256_max_ps(v_peak, p);
        }
        alignas(32) float tmp_sum[8];
        _mm256_store_ps(tmp_sum, v_sum);
        sum_mw += static_cast<double>(tmp_sum[0] + tmp_sum[2] + tmp_sum[4] + tmp_sum[6]);
    }
    alignas(32) float tmp_peak[8];
    _mm256_store_ps(tmp_peak, v_peak);
    peak_mw = std::max({tmp_peak[0], tmp_peak[2], tmp_peak[4], tmp_peak[6]});
    return i;
}

std::size_t apply_rx_linear_cal_simd(float* raw,
                                     std::size_t n,
                                     float dc_i,
                                     float dc_q,
                                     float m00,
                                     float m01,
                                     float m10,
                                     float m11) noexcept {
    const __m256 v_dc = _mm256_setr_ps(dc_i, dc_q, dc_i, dc_q, dc_i, dc_q, dc_i, dc_q);
    const __m256 v_diag = _mm256_setr_ps(m00, m11, m00, m11, m00, m11, m00, m11);
    const __m256 v_cross = _mm256_setr_ps(m01, m10, m01, m10, m01, m10, m01, m10);

    std::size_t i = 0;
    for (; i + 4 <= n; i += 4) {
        const __m256 x = _mm256_sub_ps(_mm256_loadu_ps(raw + 2 * i), v_dc);
        const __m256 x_swap = _mm256_permute_ps(x, 0xB1);
        const __m256 y = _mm256_add_ps(_mm256_mul_ps(v_diag, x), _mm256_mul_ps(v_cross, x_swap));
        _mm256_storeu_ps(raw + 2 * i, y);
    }
    return i;
}

std::size_t apply_real_window_simd(const float* src,
                                   const float* win,
                                   float* dst,
                                   std::size_t n) noexcept {
    const __m256i v_dup_idx = _mm256_setr_epi32(0, 0, 1, 1, 2, 2, 3, 3);
    std::size_t i = 0;
    for (; i + 4 <= n; i += 4) {
        const __m256 c = _mm256_loadu_ps(src + 2 * i);
        const __m128 w4 = _mm_loadu_ps(win + i);
        const __m256 w8 = _mm256_permutevar8x32_ps(_mm256_castps128_ps256(w4), v_dup_idx);
        _mm256_storeu_ps(dst + 2 * i, _mm256_mul_ps(c, w8));
    }
    return i;
}

std::size_t frequency_shift_block_simd(float* raw,
                                       std::size_t count,
                                       const float init_re[4],
                                       const float init_im[4],
                                       float step4_re,
                                       float step4_im) noexcept {
    __m256 osc_re = _mm256_setr_ps(init_re[0], init_re[0], init_re[1], init_re[1],
                                   init_re[2], init_re[2], init_re[3], init_re[3]);
    __m256 osc_im = _mm256_setr_ps(init_im[0], init_im[0], init_im[1], init_im[1],
                                   init_im[2], init_im[2], init_im[3], init_im[3]);
    const __m256 s_re = _mm256_set1_ps(step4_re);
    const __m256 s_im = _mm256_set1_ps(step4_im);
    std::size_t i = 0;
    for (; i + 4 <= count; i += 4) {
        const __m256 x = _mm256_loadu_ps(raw + 2 * i);
        const __m256 x_swap = _mm256_permute_ps(x, 0xB1);
        const __m256 y = _mm256_addsub_ps(_mm256_mul_ps(x, osc_re), _mm256_mul_ps(x_swap, osc_im));
        _mm256_storeu_ps(raw + 2 * i, y);
        const __m256 next_re = _mm256_sub_ps(_mm256_mul_ps(osc_re, s_re), _mm256_mul_ps(osc_im, s_im));
        const __m256 next_im = _mm256_add_ps(_mm256_mul_ps(osc_re, s_im), _mm256_mul_ps(osc_im, s_re));
        osc_re = next_re;
        osc_im = next_im;
    }
    return i;
}

#else

[[nodiscard]] std::size_t accumulate_power_simd(const float* /*raw*/,
                                                std::size_t /*n*/,
                                                double& /*sum_mw*/,
                                                float& /*peak_mw*/) noexcept {
    return 0;
}

std::size_t apply_rx_linear_cal_simd(float* /*raw*/,
                                     std::size_t /*n*/,
                                     float /*dc_i*/,
                                     float /*dc_q*/,
                                     float /*m00*/,
                                     float /*m01*/,
                                     float /*m10*/,
                                     float /*m11*/) noexcept {
    return 0;
}

std::size_t apply_real_window_simd(const float* /*src*/,
                                   const float* /*win*/,
                                   float* /*dst*/,
                                   std::size_t /*n*/) noexcept {
    return 0;
}

std::size_t frequency_shift_block_simd(float* /*raw*/,
                                       std::size_t /*count*/,
                                       const float /*init_re*/[4],
                                       const float /*init_im*/[4],
                                       float /*step4_re*/,
                                       float /*step4_im*/) noexcept {
    return 0;
}

#endif

} // namespace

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

    for (std::size_t i = accumulate_power_simd(raw, n, sum, peak); i < n; ++i) {
        const float re = raw[2 * i];
        const float im = raw[2 * i + 1];
        const float p = re * re + im * im;
        sum += static_cast<double>(p);
        if (p > peak) {
            peak = p;
        }
    }
    // Fall back to scalar double accumulation if float32 SIMD chunk summation overflowed
    // on huge finite samples, preserving exact NaN/Inf/float-square-overflow rejection parity.
    if (!std::isfinite(sum)) {
        return compute_power_stats_mw_scalar(iq);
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

    for (std::size_t i = apply_rx_linear_cal_simd(raw, n, dc_i, dc_q, m00, m01, m10, m11); i < n;
         ++i) {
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

    for (std::size_t i = apply_real_window_simd(src, win.data(), dst, n); i < n; ++i) {
        const float w = win[i];
        dst[2 * i] = src[2 * i] * w;
        dst[2 * i + 1] = src[2 * i + 1] * w;
    }
}

bool all_finite_iq(std::span<const ComplexF> iq) noexcept {
    if (iq.empty()) return true;
    return std::isfinite(compute_power_stats_mw(iq).mean_mw);
}

PowerBurstBounds detect_power_burst(std::span<const ComplexF> iq,
                                    std::size_t smooth_win,
                                    double rel_threshold,
                                    std::size_t pre_margin,
                                    std::size_t post_margin) noexcept {
    const std::size_t n = iq.size();
    if (n == 0) return {};
    const auto stats = compute_power_stats_mw(iq);
    if (!(stats.peak_mw > 0.0) || !std::isfinite(stats.peak_mw)) {
        return PowerBurstBounds{0, n, 0.0};
    }
    const std::size_t win = std::clamp<std::size_t>(smooth_win, 1, n);
    const double clamped_rel =
        std::isfinite(rel_threshold) ? std::clamp(rel_threshold, 1e-6, 0.99) : 0.10;
    const double thresh_sum = stats.peak_mw * clamped_rel * static_cast<double>(win);
    double win_sum = 0.0;
    std::size_t first_on = n;
    std::size_t last_on = 0;
    for (std::size_t i = 0; i < n; ++i) {
        win_sum += static_cast<double>(std::norm(iq[i]));
        if (i >= win) win_sum -= static_cast<double>(std::norm(iq[i - win]));
        if (i + 1 >= win && win_sum >= thresh_sum) {
            const std::size_t w_start = (i + 1) - win;
            if (first_on == n) first_on = w_start;
            last_on = i;
        }
    }
    if (first_on >= n) return PowerBurstBounds{0, n, stats.peak_mw};
    const std::size_t s = (first_on > pre_margin) ? (first_on - pre_margin) : 0;
    const std::size_t e = (post_margin >= (n - 1) - last_on) ? (n - 1) : (last_on + post_margin);
    return PowerBurstBounds{s, e - s + 1, stats.peak_mw};
}

void frequency_shift_inplace(std::span<ComplexF> iq,
                             double dphi_rad,
                             double initial_phase_rad) noexcept {
    if (iq.empty() || (std::abs(dphi_rad) < 1e-18 && std::abs(initial_phase_rad) < 1e-18)) {
        return;
    }
    const double step_re = std::cos(dphi_rad);
    const double step_im = std::sin(dphi_rad);
    const auto step4_re = static_cast<float>(std::cos(4.0 * dphi_rad));
    const auto step4_im = static_cast<float>(std::sin(4.0 * dphi_rad));
    constexpr std::size_t kAnchorBlock = 256;

    const std::size_t n = iq.size();
    auto* raw = reinterpret_cast<float*>(iq.data());
    for (std::size_t base = 0; base < n; base += kAnchorBlock) {
        const double anchor_ph_rad = initial_phase_rad + dphi_rad * static_cast<double>(base);
        double osc_re = std::cos(anchor_ph_rad);
        double osc_im = std::sin(anchor_ph_rad);
        const std::size_t blk_len = std::min(n - base, kAnchorBlock);

        float init_re[4]{};
        float init_im[4]{};
        double t_re = osc_re;
        double t_im = osc_im;
        for (int lane = 0; lane < 4; ++lane) {
            init_re[lane] = static_cast<float>(t_re);
            init_im[lane] = static_cast<float>(t_im);
            const double nr = t_re * step_re - t_im * step_im;
            const double ni = t_re * step_im + t_im * step_re;
            t_re = nr;
            t_im = ni;
        }
        const std::size_t done = frequency_shift_block_simd(
            raw + 2 * base, blk_len, init_re, init_im, step4_re, step4_im);
        if (done > 0) {
            const double tail_ph = anchor_ph_rad + dphi_rad * static_cast<double>(done);
            osc_re = std::cos(tail_ph);
            osc_im = std::sin(tail_ph);
        }
        for (std::size_t i = base + done; i < base + blk_len; ++i) {
            const float xr = iq[i].real();
            const float xi = iq[i].imag();
            const auto cr = static_cast<float>(osc_re);
            const auto ci = static_cast<float>(osc_im);
            iq[i] = ComplexF(xr * cr - xi * ci, xr * ci + xi * cr);
            const double next_re = osc_re * step_re - osc_im * step_im;
            const double next_im = osc_re * step_im + osc_im * step_re;
            osc_re = next_re;
            osc_im = next_im;
        }
    }
}

PowerStats compute_power_stats_mw_scalar(std::span<const ComplexF> iq) noexcept {
    if (iq.empty()) {
        return {};
    }
    double sum = 0.0;
    float peak = 0.0f;
    for (const auto& s : iq) {
        const float re = s.real();
        const float im = s.imag();
        const float p = re * re + im * im;
        sum += static_cast<double>(p);
        if (p > peak) {
            peak = p;
        }
    }
    if (!std::isfinite(sum)) {
        const double qnan = std::numeric_limits<double>::quiet_NaN();
        return PowerStats{qnan, qnan};
    }
    return PowerStats{
        .mean_mw = sum / static_cast<double>(iq.size()),
        .peak_mw = static_cast<double>(peak),
    };
}

void apply_rx_linear_cal_inplace_scalar(std::span<ComplexF> iq,
                                        ComplexF dc_offset,
                                        float m00,
                                        float m01,
                                        float m10,
                                        float m11) noexcept {
    const float dc_i = dc_offset.real();
    const float dc_q = dc_offset.imag();
    for (auto& s : iq) {
        const float ri = s.real() - dc_i;
        const float rq = s.imag() - dc_q;
        s = ComplexF(m00 * ri + m01 * rq, m10 * ri + m11 * rq);
    }
}

void apply_real_window_scalar(std::span<const ComplexF> in,
                              std::span<const float> win,
                              std::span<ComplexF> out) noexcept {
    const std::size_t n = std::min({in.size(), win.size(), out.size()});
    for (std::size_t i = 0; i < n; ++i) {
        out[i] = in[i] * win[i];
    }
}

} // namespace astrolabe::dsp
