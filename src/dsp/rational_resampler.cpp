#include <astrolabe/dsp/rational_resampler.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <numbers>

namespace astrolabe::dsp {

namespace {

constexpr std::size_t kPolyPhases = 2048;
constexpr int kHalfTaps = 24;
constexpr double kKaiserBeta = 8.6; // > 85 dB stopband rejection

double bessel_i0(double x) noexcept {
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
                     double cutoff,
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
        const double x = 2.0 * cutoff * u;
        const double sinc =
            (std::abs(x) < 1e-12) ? 1.0 : (std::sin(std::numbers::pi * x) / (std::numbers::pi * x));
        row[static_cast<std::size_t>(k)] = 2.0 * cutoff * sinc * win;
        wsum += row[static_cast<std::size_t>(k)];
    }
    const double inv_sum = (std::abs(wsum) > 1e-12) ? (1.0 / wsum) : 1.0;
    for (int k = 0; k < taps_per_phase; ++k) {
        dst[k] = static_cast<float>(row[static_cast<std::size_t>(k)] * inv_sum);
    }
}

std::vector<float> build_polyphase_bank(double scale_ratio, int& out_half_taps) {
    // Stretch filter support by in_rate / out_rate to suppress alias bands before decimation.
    out_half_taps = std::clamp(static_cast<int>(std::ceil(kHalfTaps * scale_ratio)), kHalfTaps, 256);
    const int taps_per_phase = 2 * out_half_taps;
    const double cutoff = 0.455 / std::max(1.0, scale_ratio);
    const double inv_i0_beta = 1.0 / bessel_i0(kKaiserBeta);

    std::vector<float> bank((kPolyPhases + 1) * static_cast<std::size_t>(taps_per_phase), 0.0f);
    std::vector<double> row(static_cast<std::size_t>(taps_per_phase), 0.0);
    for (std::size_t p = 0; p <= kPolyPhases; ++p) {
        const double frac = static_cast<double>(p) / static_cast<double>(kPolyPhases);
        float* dst = bank.data() + p * static_cast<std::size_t>(taps_per_phase);
        build_phase_row(frac, out_half_taps, cutoff, inv_i0_beta, row, dst);
    }
    return bank;
}

const std::vector<float>& unit_prototype_bank() {
    static const std::vector<float> bank = [] {
        int dummy_half = kHalfTaps;
        return build_polyphase_bank(1.0, dummy_half);
    }();
    return bank;
}

ComplexF eval_polyphase_sample(std::span<const ComplexF> in,
                               const float* bank,
                               int half_taps,
                               double src_pos) noexcept {
    const int taps_per_phase = 2 * half_taps;
    const auto base_idx = static_cast<std::int64_t>(std::floor(src_pos));
    const double frac = src_pos - static_cast<double>(base_idx);
    const double phase_f = frac * static_cast<double>(kPolyPhases);
    const auto p0 = std::min<std::size_t>(static_cast<std::size_t>(phase_f), kPolyPhases - 1);
    const float mu = static_cast<float>(phase_f - static_cast<double>(p0));
    const float* row0 = bank + p0 * static_cast<std::size_t>(taps_per_phase);
    const float* row1 = row0 + taps_per_phase;
    const auto n_in = static_cast<std::int64_t>(in.size());

    float acc_re = 0.0f;
    float acc_im = 0.0f;
    for (int k = 0; k < taps_per_phase; ++k) {
        const std::int64_t idx = base_idx + static_cast<std::int64_t>(k - half_taps + 1);
        if (idx < 0 || idx >= n_in) continue;
        const float h = row0[k] + mu * (row1[k] - row0[k]);
        acc_re += in[static_cast<std::size_t>(idx)].real() * h;
        acc_im += in[static_cast<std::size_t>(idx)].imag() * h;
    }
    return ComplexF(acc_re, acc_im);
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
    if (step < (1.0 / 64.0) || step > 64.0) {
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
        const float* bank = unit_prototype_bank().data();
        for (std::size_t m = 0; m < n_out; ++m) {
            out[m] = eval_polyphase_sample(in, bank, kHalfTaps, static_cast<double>(m) * step);
        }
        return out;
    }

    int half_taps = kHalfTaps;
    const auto ds_bank = build_polyphase_bank(step, half_taps);
    for (std::size_t m = 0; m < n_out; ++m) {
        out[m] = eval_polyphase_sample(in, ds_bank.data(), half_taps, static_cast<double>(m) * step);
    }
    return out;
}

} // namespace astrolabe::dsp
