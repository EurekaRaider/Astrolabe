#include "wifi_ofdm_rx_internal.hpp"

#include <astrolabe/core/string_utils.hpp>

#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <complex>
#include <numbers>
#include <span>
#include <vector>

namespace astrolabe::standards::wifi::detail {

std::pair<std::size_t, std::size_t> detect_ofdm_packet_bounds(std::span<const ComplexF> iq,
                                                              double fs_hz) {
    const std::size_t n = iq.size();
    if (n < 128) return {0, n};
    const std::size_t win = std::clamp<std::size_t>(
        static_cast<std::size_t>(std::round(1.6e-6 * fs_hz)), 16, std::max<std::size_t>(16, n / 8));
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
    if (!std::isfinite(pk) || pk <= 1.0e-20f) return {0, 0};
    const float th = pk * 0.01f;
    const auto max_gap = static_cast<std::size_t>(std::max(32.0, std::round(4.0e-6 * fs_hz)));
    std::size_t best_s = 0, best_e = 0, cur_s = n, cur_e = 0, gap = 0;
    for (std::size_t i = 0; i < n; ++i) {
        if (env[i] >= th) {
            if (cur_s == n) cur_s = (i > win) ? (i - win) : 0;
            cur_e = i + 1;
            gap = 0;
            if (cur_e - cur_s > best_e - best_s) {
                best_s = cur_s;
                best_e = cur_e;
            }
        } else if (cur_s < n && ++gap > max_gap) {
            cur_s = n;
            gap = 0;
        }
    }
    if (best_e == 0) return {0, n};
    while (best_s < best_e && std::norm(iq[best_s]) < pk * 0.002f) ++best_s;
    while (best_e > best_s + 1 && std::norm(iq[best_e - 1]) < pk * 0.002f) --best_e;
    return (best_e > best_s + 64) ? std::make_pair(best_s, best_e)
                                  : std::make_pair(std::size_t{0}, n);
}

// O(N log N) FFT-accelerated L-LTF dual-symbol cross-correlation fine timing synchronizer!
std::size_t find_lltf_start_fft_xcorr_precomputed(std::span<const ComplexF> v_spec,
                                                  std::size_t pre_len,
                                                  std::span<const ComplexF> lltf_ref,
                                                  std::size_t search_lo,
                                                  std::size_t search_hi,
                                                  dsp::IFftBackend& fft) {
    const std::size_t n_fft = lltf_ref.size();
    const std::size_t m = v_spec.size();
    if (n_fft == 0 || pre_len < 2 * n_fft || m < pre_len + n_fft) return search_lo;

    std::vector<ComplexF> r_pad(m, ComplexF{0.0f, 0.0f});
    std::copy(lltf_ref.begin(), lltf_ref.end(), r_pad.begin());

    std::vector<ComplexF> r_spec(m);
    if (!fft.forward(r_pad, r_spec)) return search_lo;
    for (std::size_t i = 0; i < m; ++i) r_spec[i] = v_spec[i] * std::conj(r_spec[i]);

    std::vector<ComplexF> corr(m);
    if (!fft.inverse(r_spec, corr)) return search_lo;

    std::size_t best_pos = search_lo;
    double best_metric = -1.0;
    for (std::size_t pos = search_lo; pos <= search_hi && pos + 2 * n_fft <= pre_len; ++pos) {
        const double metric = static_cast<double>(std::abs(corr[pos])) +
                              static_cast<double>(std::abs(corr[pos + n_fft]));
        if (metric > best_metric) {
            best_metric = metric;
            best_pos = pos;
        }
    }
    return best_pos;
}

std::size_t find_lltf_start_fft_xcorr(std::span<const ComplexF> v0_pre,
                                      std::span<const ComplexF> lltf_ref,
                                      std::size_t search_lo,
                                      std::size_t search_hi,
                                      dsp::IFftBackend& fft) {
    const std::size_t n_fft = lltf_ref.size();
    const std::size_t pre_len = v0_pre.size();
    if (n_fft == 0 || pre_len < 2 * n_fft) return search_lo;

    const std::size_t m = std::bit_ceil(pre_len + n_fft);
    std::vector<ComplexF> v_pad(m, ComplexF{0.0f, 0.0f});
    std::copy(v0_pre.begin(), v0_pre.end(), v_pad.begin());

    std::vector<ComplexF> v_spec(m);
    if (!fft.forward(v_pad, v_spec)) return search_lo;
    return find_lltf_start_fft_xcorr_precomputed(v_spec, pre_len, lltf_ref, search_lo, search_hi,
                                                 fft);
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
        if (std::abs(diag) < 1.0e-18) continue;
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

namespace astrolabe::standards::wifi::rx_detail {

namespace {

void track_single_stream_pilots(const DetectedPpduFormat& fmt,
                                const OfdmLayout& layout,
                                std::size_t sym_idx,
                                std::size_t pilot_sym_offset,
                                std::size_t stream_idx,
                                double k_bar,
                                std::span<const std::array<ComplexF, 4>> eq_pilots,
                                std::vector<double>& p_ang_scratch,
                                std::vector<double>& res_scratch,
                                double& prev_sco_rad,
                                double& out_cpe_rad,
                                double& out_sco_rad) noexcept {
    const std::size_t n_pilots = layout.pilot_indices.size();
    const std::size_t mid = n_pilots / 2;
    std::complex<double> cpe_acc{0.0, 0.0};
    for (std::size_t p = 0; p < n_pilots; ++p) {
        const double kp = static_cast<double>(layout.pilot_indices[p]);
        const float ref_p = detail::ieee_data_pilot_sign(fmt.std, n_pilots, sym_idx, p,
                                                         pilot_sym_offset, fmt.n_sts, stream_idx);
        const std::complex<double> raw_prod(
            static_cast<double>(eq_pilots[p][stream_idx].real()) * ref_p,
            static_cast<double>(eq_pilots[p][stream_idx].imag()) * ref_p);
        const double pred_rad = -prev_sco_rad * kp;
        const std::complex<double> derot_prod =
            raw_prod * std::complex<double>(std::cos(pred_rad), std::sin(pred_rad));
        cpe_acc += derot_prod;
        p_ang_scratch[p] = std::atan2(derot_prod.imag(), derot_prod.real());
    }

    const double cpe_init_rad = std::atan2(cpe_acc.imag(), cpe_acc.real());
    res_scratch[mid] = wrap_pi(p_ang_scratch[mid] - cpe_init_rad);
    for (std::size_t p = mid + 1; p < n_pilots; ++p) {
        res_scratch[p] =
            res_scratch[p - 1] + wrap_pi((p_ang_scratch[p] - cpe_init_rad) - res_scratch[p - 1]);
    }
    for (std::size_t p = mid; p > 0; --p) {
        res_scratch[p - 1] =
            res_scratch[p] + wrap_pi((p_ang_scratch[p - 1] - cpe_init_rad) - res_scratch[p]);
    }

    double res_sum = 0.0;
    for (std::size_t p = 0; p < n_pilots; ++p) res_sum += res_scratch[p];
    const double res_bar = res_sum / static_cast<double>(n_pilots);

    double num = 0.0;
    double den = 0.0;
    for (std::size_t p = 0; p < n_pilots; ++p) {
        const double dk = static_cast<double>(layout.pilot_indices[p]) - k_bar;
        num += dk * (res_scratch[p] - res_bar);
        den += dk * dk;
    }
    const double delta_sco_rad = (den > 1.0e-12) ? (num / den) : 0.0;
    out_cpe_rad = wrap_pi(cpe_init_rad + res_bar - delta_sco_rad * k_bar);
    out_sco_rad = prev_sco_rad + delta_sco_rad;
    prev_sco_rad = out_sco_rad;
}

} // namespace

void estimate_unwrapped_pilot_cpe_and_sco(
    const DetectedPpduFormat& fmt,
    const OfdmLayout& layout,
    std::size_t sym_idx,
    std::size_t pilot_sym_offset,
    std::span<const std::array<ComplexF, 4>> eq_pilots,
    std::vector<double>& p_ang_scratch,
    std::vector<double>& res_scratch,
    std::array<double, 4>& prev_sco_rad,
    std::array<double, 4>& out_cpe_rad,
    std::array<double, 4>& out_sco_rad) noexcept {
    const std::size_t n_pilots = layout.pilot_indices.size();
    if (n_pilots == 0) return;

    double k_sum = 0.0;
    for (int kp : layout.pilot_indices) k_sum += static_cast<double>(kp);
    const double k_bar = k_sum / static_cast<double>(n_pilots);

    for (std::size_t s = 0; s < fmt.n_sts; ++s) {
        track_single_stream_pilots(fmt, layout, sym_idx, pilot_sym_offset, s, k_bar, eq_pilots,
                                   p_ang_scratch, res_scratch, prev_sco_rad[s], out_cpe_rad[s],
                                   out_sco_rad[s]);
    }
}

Result<RxSymbolGeometry> compute_rx_symbol_geometry(const DetectedPpduFormat& fmt,
                                                    std::size_t n_fft,
                                                    std::size_t pkt_len) {
    RxSymbolGeometry g;
    g.is_he_eht = (fmt.std == WifiStandard::Dot11ax || fmt.std == WifiStandard::Dot11be);
    const std::size_t min_ltf = (fmt.n_sts == 1) ? 1 : (fmt.n_sts == 2 ? 2 : 4);
    g.n_ltf = std::max(fmt.n_ltf, min_ltf);
    const std::size_t n_cp_long = n_fft / 4;
    g.n_fft_data = g.is_he_eht ? (n_fft * 4) : n_fft;
    g.n_cp_data = g.is_he_eht
                      ? (fmt.gi_code == 0 ? (g.n_fft_data / 16)
                                          : (fmt.gi_code == 2 ? (g.n_fft_data / 4)
                                                              : (g.n_fft_data / 8)))
                      : (fmt.short_gi ? (g.n_fft_data / 8) : n_cp_long);
    g.n_cp_ltf = g.is_he_eht ? g.n_cp_data : n_cp_long;
    const std::size_t ltf_step =
        g.is_he_eht ? (fmt.ltf_mult == 1 ? 4 : (fmt.ltf_mult == 2 ? 2 : 1)) : 1;
    const std::size_t sym_len_ltf = (g.n_fft_data / ltf_step) + g.n_cp_ltf;
    g.data_start = g.is_he_eht ? (fmt.xltf_start + g.n_ltf * sym_len_ltf) : fmt.data_start;
    g.sym_len_data = g.n_fft_data + g.n_cp_data;

    if (g.data_start + g.sym_len_data > pkt_len) {
        return make_error(ErrorCode::InvalidArgument, "No complete OFDM data symbols in burst");
    }
    g.num_data_syms = (pkt_len - g.data_start) / g.sym_len_data;
    if (fmt.expected_data_syms > 0 && fmt.expected_data_syms < g.num_data_syms) {
        g.num_data_syms = fmt.expected_data_syms;
    }
    g.num_data_syms = std::min<std::size_t>(g.num_data_syms, 2048);
    return g;
}

double estimate_clock_error_ppm(std::span<const double> sco_slopes_rad,
                                std::size_t sym_len_data,
                                double fs_hz,
                                double scs_hz) noexcept {
    if (sco_slopes_rad.size() < 4) return 0.0;
    const double m_bar = 0.5 * static_cast<double>(sco_slopes_rad.size() - 1);
    double num = 0.0;
    double den = 0.0;
    for (std::size_t l = 0; l < sco_slopes_rad.size(); ++l) {
        const double dl = static_cast<double>(l) - m_bar;
        num += dl * sco_slopes_rad[l];
        den += dl * dl;
    }
    const double dslope_rad_per_sym = (den > 1.0e-12) ? (num / den) : 0.0;
    const double sym_dur_s = static_cast<double>(sym_len_data) / fs_hz;
    return (dslope_rad_per_sym / (2.0 * std::numbers::pi * scs_hz * sym_dur_s)) * 1.0e6;
}

} // namespace astrolabe::standards::wifi::rx_detail
