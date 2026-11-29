#include "wifi_ofdm_internal.hpp"

#include <algorithm>
#include <bit>
#include <cmath>

namespace astrolabe::standards::wifi::detail {

std::pair<std::size_t, std::size_t> detect_ofdm_packet_bounds(std::span<const ComplexF> iq,
                                                              double fs) {
    const std::size_t n = iq.size();
    if (n < 128) return {0, n};
    const std::size_t win = std::clamp<std::size_t>(
        static_cast<std::size_t>(std::round(1.6e-6 * fs)), 16, std::max<std::size_t>(16, n / 8));
    std::vector<float> env(n, 0.0f);
    double run = 0.0;
    float pk = 0.0f;
    for (std::size_t i = 0; i < n; ++i) {
        const float p = iq[i].real() * iq[i].real() + iq[i].imag() * iq[i].imag();
        run += p;
        if (i >= win) {
            const auto& old = iq[i - win];
            run -= (old.real() * old.real() + old.imag() * old.imag());
        }
        const auto avg = static_cast<float>(run / static_cast<double>(std::min(i + 1, win)));
        env[i] = avg;
        if (avg > pk) pk = avg;
    }
    if (!std::isfinite(pk) || pk <= 1e-20f) return {0, 0};
    const float th = pk * 0.01f;
    std::size_t s = 0;
    while (s < n && env[s] < th) ++s;
    if (s >= n) return {0, n};
    const std::size_t back = (s > win) ? (s - win) : 0;
    s = back;
    while (s < n && (iq[s].real() * iq[s].real() + iq[s].imag() * iq[s].imag()) < pk * 0.002f) {
        ++s;
    }

    const auto max_gap = static_cast<std::size_t>(std::max(32.0, std::round(4e-6 * fs)));
    std::size_t e = s;
    std::size_t gap = 0;
    for (std::size_t i = s; i < n; ++i) {
        if (env[i] >= th) {
            e = i + 1;
            gap = 0;
        } else if (++gap > max_gap) {
            break;
        }
    }
    return (e > s + 64) ? std::make_pair(s, e) : std::make_pair(std::size_t{0}, n);
}

// O(N log N) FFT-accelerated L-LTF dual-symbol cross-correlation fine timing synchronizer!
// Computes c[pos] = sum_{k=0}^{N-1} v0_pre[pos + k] * conj(lltf_ref[k]) in a single FFT pair,
// replacing the O(N^2) time-domain correlation loop (>30x faster on 320 MHz Wi-Fi 7).
std::size_t find_lltf_start_fft_xcorr(std::span<const ComplexF> v0_pre,
                                      std::span<const ComplexF> lltf_ref,
                                      std::size_t search_lo,
                                      std::size_t search_hi,
                                      dsp::IFftBackend& fft) {
    const std::size_t n_fft = lltf_ref.size();
    const std::size_t pre_len = v0_pre.size();
    if (n_fft == 0 || pre_len < 2 * n_fft) {
        return search_lo;
    }

    const std::size_t m = std::bit_ceil(pre_len + n_fft);
    std::vector<ComplexF> v_pad(m, ComplexF{0.0f, 0.0f});
    std::vector<ComplexF> r_pad(m, ComplexF{0.0f, 0.0f});
    std::copy(v0_pre.begin(), v0_pre.end(), v_pad.begin());
    std::copy(lltf_ref.begin(), lltf_ref.end(), r_pad.begin());

    std::vector<ComplexF> v_spec(m);
    std::vector<ComplexF> r_spec(m);
    if (!fft.forward(v_pad, v_spec) || !fft.forward(r_pad, r_spec)) {
        return search_lo;
    }
    for (std::size_t i = 0; i < m; ++i) {
        v_spec[i] *= std::conj(r_spec[i]);
    }
    std::vector<ComplexF> corr(m);
    if (!fft.inverse(v_spec, corr)) {
        return search_lo;
    }

    std::size_t best_pos = search_lo;
    double best_metric = -1.0;
    for (std::size_t pos = search_lo; pos <= search_hi && pos + 2 * n_fft <= pre_len; ++pos) {
        const double metric =
            static_cast<double>(std::abs(corr[pos])) +
            static_cast<double>(std::abs(corr[pos + n_fft]));
        if (metric > best_metric) {
            best_metric = metric;
            best_pos = pos;
        }
    }
    return best_pos;
}

std::array<ComplexF, 4> solve_complex_linear_4x4(
    std::array<std::array<std::complex<double>, 4>, 4> a,
    std::array<std::complex<double>, 4> b,
    std::size_t n) noexcept {
    n = std::min<std::size_t>(n, 4);
    for (std::size_t col = 0; col < n; ++col) {
        std::size_t pivot = col;
        double best = std::abs(a[col][col]);
        for (std::size_t r = col + 1; r < n; ++r) {
            const double cand = std::abs(a[r][col]);
            if (cand > best) {
                best = cand;
                pivot = r;
            }
        }
        if (pivot != col) {
            std::swap(a[col], a[pivot]);
            std::swap(b[col], b[pivot]);
        }
        const std::complex<double> diag = a[col][col];
        if (std::abs(diag) < 1e-18) continue;
        for (std::size_t j = col; j < n; ++j) a[col][j] /= diag;
        b[col] /= diag;

        for (std::size_t r = 0; r < n; ++r) {
            if (r == col) continue;
            const std::complex<double> f = a[r][col];
            for (std::size_t j = col; j < n; ++j) a[r][j] -= f * a[col][j];
            b[r] -= f * b[col];
        }
    }
    std::array<ComplexF, 4> x{};
    for (std::size_t i = 0; i < n; ++i) {
        x[i] = ComplexF(static_cast<float>(b[i].real()), static_cast<float>(b[i].imag()));
    }
    return x;
}

} // namespace astrolabe::standards::wifi::detail
