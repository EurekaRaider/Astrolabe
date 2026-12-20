#include <astrolabe/dsp/rational_resampler.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <mutex>
#include <numbers>
#include <span>
#include <utility>
#include <vector>

#if defined(__aarch64__) || defined(_M_ARM64)
#include <arm_neon.h>
#define ASTROLABE_RESAMP_NEON 1
#elif defined(__AVX2__)
#include <immintrin.h>
#define ASTROLABE_RESAMP_AVX2 1
#endif

namespace astrolabe::dsp {

namespace {

constexpr std::size_t kPolyPhases = 2048;
constexpr int kHalfTaps = 24;
constexpr double kKaiserBeta = 8.6; // > 85 dB stopband rejection
constexpr double kMaxResampleRatio = 64.0;
constexpr double kRatioQuantScale = 1000000.0;
constexpr std::size_t kMaxCachedPolyBanks = 16;

struct PolyBank {
    int half_taps{kHalfTaps};
    std::vector<float> taps;
};

[[nodiscard]] double bessel_i0(double x) noexcept {
    double sum = 1.0;
    double term = 1.0;
    const double half_x_sq = 0.25 * x * x;
    for (int k = 1; k <= 28; ++k) {
        term *= half_x_sq / static_cast<double>(k * k);
        sum += term;
        if (term < 1e-15 * sum) break;
    }
    return sum;
}

void build_phase_row(double frac,
                     int half_taps,
                     double cutoff_norm,
                     double inv_i0_beta,
                     std::vector<double>& row,
                     float* dst) noexcept {
    const int taps_per_phase = 2 * half_taps;
    double wsum = 0.0;
    for (int k = 0; k < taps_per_phase; ++k) {
        const double u = static_cast<double>(k - half_taps + 1) - frac;
        const double norm = u / static_cast<double>(half_taps);
        if (std::abs(norm) >= 1.0) {
            row[static_cast<std::size_t>(k)] = 0.0;
            continue;
        }
        const double win =
            bessel_i0(kKaiserBeta * std::sqrt(std::max(0.0, 1.0 - norm * norm))) * inv_i0_beta;
        const double x = 2.0 * cutoff_norm * u;
        const double sinc = (std::abs(x) < 1e-12)
                                ? 1.0
                                : (std::sin(std::numbers::pi * x) / (std::numbers::pi * x));
        row[static_cast<std::size_t>(k)] = 2.0 * cutoff_norm * sinc * win;
        wsum += row[static_cast<std::size_t>(k)];
    }
    const double inv_sum = (std::abs(wsum) > 1e-12) ? (1.0 / wsum) : 1.0;
    for (int k = 0; k < taps_per_phase; ++k) {
        dst[k] = static_cast<float>(row[static_cast<std::size_t>(k)] * inv_sum);
    }
}

[[nodiscard]] PolyBank build_polyphase_bank(double scale_ratio) {
    const double clamped_ratio = std::clamp(scale_ratio, 1.0, kMaxResampleRatio);
    // Scale filter support across the full [1.0, 64.0] decimation range (up to 1536 half-taps)
    // so heavy decimation preserves < 0.02 dB passband flatness and > 85 dB alias rejection.
    const int out_half_taps = std::max(
        kHalfTaps,
        static_cast<int>(std::ceil(static_cast<double>(kHalfTaps) * clamped_ratio)));
    const int taps_per_phase = 2 * out_half_taps;
    const double cutoff_norm = 0.455 / clamped_ratio;
    const double inv_i0_beta = 1.0 / bessel_i0(kKaiserBeta);

    PolyBank result;
    result.half_taps = out_half_taps;
    result.taps.assign((kPolyPhases + 1) * static_cast<std::size_t>(taps_per_phase), 0.0f);
    std::vector<double> row(static_cast<std::size_t>(taps_per_phase), 0.0);
    for (std::size_t p = 0; p <= kPolyPhases; ++p) {
        const double frac = static_cast<double>(p) / static_cast<double>(kPolyPhases);
        float* dst = result.taps.data() + p * static_cast<std::size_t>(taps_per_phase);
        build_phase_row(frac, out_half_taps, cutoff_norm, inv_i0_beta, row, dst);
    }
    return result;
}

[[nodiscard]] const PolyBank& unit_prototype_bank() {
    static const PolyBank kBank = build_polyphase_bank(1.0);
    return kBank;
}

class PolyBankCache {
public:
    [[nodiscard]] static PolyBankCache& instance() {
        static PolyBankCache cache;
        return cache;
    }

    [[nodiscard]] std::shared_ptr<const PolyBank> get_or_build(double scale_ratio) {
        const double clamped = std::clamp(scale_ratio, 1.0, kMaxResampleRatio);
        const auto key = static_cast<std::uint64_t>(std::llround(clamped * kRatioQuantScale));
        {
            std::lock_guard<std::mutex> lock(mu_);
            for (auto& entry : entries_) {
                if (entry.key == key) {
                    entry.last_tick = ++tick_;
                    return entry.bank;
                }
            }
        }

        const double quantized_ratio = static_cast<double>(key) / kRatioQuantScale;
        auto built = std::make_shared<const PolyBank>(build_polyphase_bank(quantized_ratio));

        std::lock_guard<std::mutex> lock(mu_);
        for (auto& entry : entries_) {
            if (entry.key == key) {
                entry.last_tick = ++tick_;
                return entry.bank;
            }
        }
        if (entries_.size() < kMaxCachedPolyBanks) {
            entries_.push_back(CacheEntry{key, ++tick_, built});
            return built;
        }
        auto lru_it = std::min_element(
            entries_.begin(), entries_.end(),
            [](const CacheEntry& a, const CacheEntry& b) { return a.last_tick < b.last_tick; });
        *lru_it = CacheEntry{key, ++tick_, built};
        return built;
    }

private:
    struct CacheEntry {
        std::uint64_t key{0};
        std::uint64_t last_tick{0};
        std::shared_ptr<const PolyBank> bank;
    };

    std::mutex mu_; // Guards entries_ and tick_ across concurrent downsampling calls.
    std::uint64_t tick_{0};
    std::vector<CacheEntry> entries_;
};

#if defined(ASTROLABE_RESAMP_NEON)
[[nodiscard]] int eval_interior_simd(const float* src,
                                     const float* row0,
                                     const float* row1,
                                     float mu,
                                     int taps_per_phase,
                                     float& acc_re,
                                     float& acc_im) noexcept {
    float32x4_t vre = vdupq_n_f32(0.0f);
    float32x4_t vim = vdupq_n_f32(0.0f);
    const float32x4_t vmu = vdupq_n_f32(mu);
    int k = 0;
    for (; k + 4 <= taps_per_phase; k += 4) {
        const float32x4_t r0 = vld1q_f32(row0 + k);
        const float32x4_t r1 = vld1q_f32(row1 + k);
        const float32x4_t h = vmlaq_f32(r0, vsubq_f32(r1, r0), vmu);
        const float32x4x2_t c = vld2q_f32(src + 2 * k);
        vre = vmlaq_f32(vre, c.val[0], h);
        vim = vmlaq_f32(vim, c.val[1], h);
    }
    acc_re = vaddvq_f32(vre);
    acc_im = vaddvq_f32(vim);
    return k;
}
#elif defined(ASTROLABE_RESAMP_AVX2)
[[nodiscard]] int eval_interior_simd(const float* src,
                                     const float* row0,
                                     const float* row1,
                                     float mu,
                                     int taps_per_phase,
                                     float& acc_re,
                                     float& acc_im) noexcept {
    __m256 vacc = _mm256_setzero_ps();
    const __m128 vmu = _mm_set1_ps(mu);
    const __m256i vperm = _mm256_setr_epi32(0, 0, 1, 1, 2, 2, 3, 3);
    int k = 0;
    for (; k + 4 <= taps_per_phase; k += 4) {
        const __m128 r0 = _mm_loadu_ps(row0 + k);
        const __m128 r1 = _mm_loadu_ps(row1 + k);
        const __m128 h4 = _mm_add_ps(r0, _mm_mul_ps(vmu, _mm_sub_ps(r1, r0)));
        const __m256 h8 = _mm256_permutevar8x32_ps(_mm256_castps128_ps256(h4), vperm);
        const __m256 c = _mm256_loadu_ps(src + 2 * k);
        vacc = _mm256_add_ps(vacc, _mm256_mul_ps(c, h8));
    }
    alignas(32) float tmp[8];
    _mm256_store_ps(tmp, vacc);
    acc_re = tmp[0] + tmp[2] + tmp[4] + tmp[6];
    acc_im = tmp[1] + tmp[3] + tmp[5] + tmp[7];
    return k;
}
#else
[[nodiscard]] int eval_interior_simd(const float* src,
                                     const float* row0,
                                     const float* row1,
                                     float mu,
                                     int taps_per_phase,
                                     float& acc_re,
                                     float& acc_im) noexcept {
    float re0 = 0.0f, im0 = 0.0f, re1 = 0.0f, im1 = 0.0f;
    int k = 0;
    for (; k + 2 <= taps_per_phase; k += 2) {
        const float h0 = row0[k] + mu * (row1[k] - row0[k]);
        const float h1 = row0[k + 1] + mu * (row1[k + 1] - row0[k + 1]);
        re0 += src[2 * k] * h0;
        im0 += src[2 * k + 1] * h0;
        re1 += src[2 * k + 2] * h1;
        im1 += src[2 * k + 3] * h1;
    }
    acc_re = re0 + re1;
    acc_im = im0 + im1;
    return k;
}
#endif

[[nodiscard]] ComplexF eval_interior_dot(const float* src,
                                         const float* row0,
                                         const float* row1,
                                         float mu,
                                         int taps_per_phase) noexcept {
    float acc_re = 0.0f;
    float acc_im = 0.0f;
    for (int k = eval_interior_simd(src, row0, row1, mu, taps_per_phase, acc_re, acc_im);
         k < taps_per_phase; ++k) {
        const float h = row0[k] + mu * (row1[k] - row0[k]);
        acc_re += src[2 * k] * h;
        acc_im += src[2 * k + 1] * h;
    }
    return ComplexF(acc_re, acc_im);
}

[[nodiscard]] ComplexF eval_polyphase_sample(std::span<const ComplexF> in,
                                             const PolyBank& bank,
                                             double src_pos) noexcept {
    const int half_taps = bank.half_taps;
    const int taps_per_phase = 2 * half_taps;
    const auto base_idx = static_cast<std::int64_t>(std::floor(src_pos));
    const double frac = src_pos - static_cast<double>(base_idx);
    const double phase_f = frac * static_cast<double>(kPolyPhases);
    const auto p0 = std::min<std::size_t>(static_cast<std::size_t>(phase_f), kPolyPhases - 1);
    const float mu = static_cast<float>(phase_f - static_cast<double>(p0));
    const float* row0 = bank.taps.data() + p0 * static_cast<std::size_t>(taps_per_phase);
    const float* row1 = row0 + taps_per_phase;
    const auto n_in = static_cast<std::int64_t>(in.size());

    const std::int64_t first_idx = base_idx - static_cast<std::int64_t>(half_taps) + 1;
    if (first_idx >= 0 && (base_idx + static_cast<std::int64_t>(half_taps)) < n_in) {
        const auto* src =
            reinterpret_cast<const float*>(in.data() + static_cast<std::size_t>(first_idx));
        return eval_interior_dot(src, row0, row1, mu, taps_per_phase);
    }

    // Renormalize by active tap weight sum at burst boundaries so edges suffer zero amplitude droop.
    float acc_re = 0.0f;
    float acc_im = 0.0f;
    float wsum = 0.0f;
    for (int k = 0; k < taps_per_phase; ++k) {
        const std::int64_t idx = first_idx + static_cast<std::int64_t>(k);
        if (idx < 0 || idx >= n_in) continue;
        const float h = row0[k] + mu * (row1[k] - row0[k]);
        acc_re += in[static_cast<std::size_t>(idx)].real() * h;
        acc_im += in[static_cast<std::size_t>(idx)].imag() * h;
        wsum += h;
    }
    const float inv_w = (std::abs(wsum) > 1e-6f) ? (1.0f / wsum) : 1.0f;
    return ComplexF(acc_re * inv_w, acc_im * inv_w);
}

} // namespace

Result<std::vector<ComplexF>> resample_iq(std::span<const ComplexF> in,
                                          double in_rate_hz,
                                          double out_rate_hz) {
    if (!std::isfinite(in_rate_hz) || !std::isfinite(out_rate_hz) || in_rate_hz <= 0.0 ||
        out_rate_hz <= 0.0) {
        return make_error(ErrorCode::InvalidArgument,
                          "Resampler requires finite positive input and output sample rates");
    }
    if (in.empty()) return std::vector<ComplexF>{};
    if (is_exact_sample_rate(in_rate_hz, out_rate_hz, 1e-3)) {
        return std::vector<ComplexF>(in.begin(), in.end());
    }

    const double step = in_rate_hz / out_rate_hz;
    if (step < (1.0 / kMaxResampleRatio) || step > kMaxResampleRatio) {
        return make_error(ErrorCode::InvalidArgument,
                          "Resampler ratio out of supported [1/64, 64] bounds");
    }
    const double out_len_f = std::floor(static_cast<double>(in.size()) / step);
    if (!std::isfinite(out_len_f) || out_len_f < 1.0 || out_len_f > 134217728.0) {
        return make_error(ErrorCode::InvalidArgument,
                          "Resampled output length outside valid bounds");
    }
    const auto n_out = static_cast<std::size_t>(out_len_f);
    std::vector<ComplexF> out(n_out);

    if (step <= 1.000001) {
        const PolyBank& unit_bank = unit_prototype_bank();
        for (std::size_t m = 0; m < n_out; ++m) {
            out[m] = eval_polyphase_sample(in, unit_bank, static_cast<double>(m) * step);
        }
        return out;
    }

    const auto ds_bank = PolyBankCache::instance().get_or_build(step);
    for (std::size_t m = 0; m < n_out; ++m) {
        out[m] = eval_polyphase_sample(in, *ds_bank, static_cast<double>(m) * step);
    }
    return out;
}

} // namespace astrolabe::dsp
