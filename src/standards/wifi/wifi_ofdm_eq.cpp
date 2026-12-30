#include "wifi_ofdm_internal.hpp"
#include "wifi_phy_tables.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>
#include <vector>

namespace astrolabe::standards::wifi::detail {

namespace {

ComplexF unit_phasor(ComplexF z) noexcept {
    const float mag = std::abs(z);
    return (mag > 1.0e-18f) ? (z / mag) : ComplexF{1.0f, 0.0f};
}

ComplexF polar_midpoint(ComplexF h_lo, ComplexF h_hi) noexcept {
    const float mag = 0.5f * (std::abs(h_lo) + std::abs(h_hi));
    const ComplexF u_sum = unit_phasor(h_lo) + unit_phasor(h_hi);
    return unit_phasor(u_sum) * mag;
}

ComplexF polar_lerp(ComplexF h0, ComplexF h1, double t) noexcept {
    const float mag = static_cast<float>((1.0 - t) * std::abs(h0) + t * std::abs(h1));
    const ComplexF u0 = unit_phasor(h0);
    const ComplexF u1 = unit_phasor(h1);
    const ComplexF delta = u1 * std::conj(u0);
    const double ang_rad =
        std::atan2(static_cast<double>(delta.imag()), static_cast<double>(delta.real())) * t;
    const ComplexF rot(static_cast<float>(std::cos(ang_rad)),
                       static_cast<float>(std::sin(ang_rad)));
    return (u0 * rot) * mag;
}

ComplexF polar_step_extrapolate(ComplexF h_near, ComplexF h_far, double step_ratio) noexcept {
    const float mag = std::abs(h_near);
    const ComplexF u_near = unit_phasor(h_near);
    const ComplexF u_far = unit_phasor(h_far);
    const ComplexF delta = u_near * std::conj(u_far);
    const double ang_rad =
        std::atan2(static_cast<double>(delta.imag()), static_cast<double>(delta.real())) *
        step_ratio;
    const ComplexF rot(static_cast<float>(std::cos(ang_rad)),
                       static_cast<float>(std::sin(ang_rad)));
    return (u_near * rot) * mag;
}

bool same_ltf_segment(int k_a, int k_b) noexcept {
    if ((k_a < 0 && k_b > 0) || (k_a > 0 && k_b < 0)) return false;
    return std::abs(k_b - k_a) <= 8;
}

Result<void> fft_mimo_ltf_symbols(const std::vector<std::vector<ComplexF>>& rx_corr,
                                  std::size_t n_rx,
                                  std::size_t n_ltf,
                                  int tone_step,
                                  std::size_t xltf_start,
                                  std::size_t n_fft_data,
                                  std::size_t n_cp_ltf,
                                  double pop_norm,
                                  dsp::IFftBackend& fft,
                                  std::vector<std::vector<std::vector<ComplexF>>>& y_ltf) {
    const std::size_t body_len = n_fft_data / static_cast<std::size_t>(tone_step);
    const std::size_t sym_len_ltf = body_len + n_cp_ltf;
    std::vector<ComplexF> tiled(n_fft_data);

    for (std::size_t r = 0; r < n_rx; ++r) {
        for (std::size_t m = 0; m < n_ltf; ++m) {
            const std::size_t body_start = xltf_start + m * sym_len_ltf + n_cp_ltf;
            if (body_start + body_len > rx_corr[r].size()) {
                return make_error(ErrorCode::InvalidArgument, "LTF symbol exceeds burst length");
            }
            if (tone_step == 1) {
                auto f = fft_ofdm_symbol(rx_corr[r], body_start, n_fft_data, pop_norm, fft);
                if (!f) return std::unexpected(f.error());
                y_ltf[r][m] = std::move(*f);
                continue;
            }
            for (int rep = 0; rep < tone_step; ++rep) {
                std::copy_n(rx_corr[r].begin() + static_cast<std::ptrdiff_t>(body_start), body_len,
                            tiled.begin() + static_cast<std::ptrdiff_t>(rep * body_len));
            }
            auto f = fft_ofdm_symbol(tiled, 0, n_fft_data, pop_norm, fft);
            if (!f) return std::unexpected(f.error());
            y_ltf[r][m] = std::move(*f);
        }
    }
    return {};
}

void demux_p_matrix_channel(WifiStandard std,
                            WifiBandwidth bw,
                            int ltf_mult,
                            std::span<const int> pop_tones,
                            std::size_t n_rx,
                            std::size_t n_sts,
                            std::size_t n_ltf,
                            std::size_t n_fft_data,
                            const std::vector<std::vector<std::vector<ComplexF>>>& y_ltf,
                            std::vector<std::array<std::array<ComplexF, 4>, 4>>& h_mimo) noexcept {
    // IEEE 802.11 Eq. (21-28) / §27.3.11.10 / §36.3.12.11: 6-LTF uses complex 6x6 DFT P-matrix
    // P_{6x6}[s, m] = exp(-j*2*pi*s*m/6); other LTF counts use real orthogonal +/-1 kP matrix.
    const bool use_p6_dft = (n_ltf == 6);
    const float inv_nltf = 1.0f / static_cast<float>(std::max<std::size_t>(1, n_ltf));
    for (int k : pop_tones) {
        const std::size_t b = sc_to_fft_bin(k, n_fft_data);
        const float ref = ieee_xltf_tone(std, bw, k, ltf_mult);
        const ComplexF inv_ref =
            std::conj(ht_vht_subband_gamma(std, bw, k)) *
            ((std::abs(ref) > 1.0e-6f) ? (inv_nltf / ref) : inv_nltf);
        for (std::size_t r = 0; r < n_rx; ++r) {
            for (std::size_t s = 0; s < n_sts; ++s) {
                ComplexF acc{0.0f, 0.0f};
                for (std::size_t m = 0; m < n_ltf; ++m) {
                    if (use_p6_dft) {
                        const double ang = (2.0 * std::numbers::pi * static_cast<double>(s * m)) / 6.0;
                        acc += y_ltf[r][m][b] * ComplexF(static_cast<float>(std::cos(ang)),
                                                         static_cast<float>(std::sin(ang)));
                    } else {
                        acc += y_ltf[r][m][b] * ieee_p_matrix(s, m);
                    }
                }
                h_mimo[b][r][s] = acc * inv_ref;
            }
        }
    }
}

ComplexF interpolate_single_entry(
    int k,
    std::span<const int>::iterator it,
    std::span<const int> pop_tones,
    bool has_lo,
    bool has_hi,
    std::size_t n_fft_data,
    std::size_t r,
    std::size_t s,
    const std::vector<std::array<std::array<ComplexF, 4>, 4>>& h_mimo) noexcept {
    if (has_lo && has_hi) {
        const int k0 = *(it - 1);
        const int k1 = *it;
        const auto b0 = sc_to_fft_bin(k0, n_fft_data);
        const auto b1 = sc_to_fft_bin(k1, n_fft_data);
        if ((k1 - k0) == 2 && (k - k0) == 1) {
            return polar_midpoint(h_mimo[b0][r][s], h_mimo[b1][r][s]);
        }
        const double t = static_cast<double>(k - k0) / static_cast<double>(k1 - k0);
        return polar_lerp(h_mimo[b0][r][s], h_mimo[b1][r][s], t);
    }
    if (has_hi) {
        const int k_near = *it;
        const auto b_near = sc_to_fft_bin(k_near, n_fft_data);
        if ((it + 1) != pop_tones.end() && same_ltf_segment(k_near, *(it + 1))) {
            const int k_far = *(it + 1);
            const double ratio =
                static_cast<double>(k_near - k) / static_cast<double>(k_far - k_near);
            return polar_step_extrapolate(
                h_mimo[b_near][r][s], h_mimo[sc_to_fft_bin(k_far, n_fft_data)][r][s], ratio);
        }
        return h_mimo[b_near][r][s];
    }
    if (has_lo) {
        const int k_near = *(it - 1);
        const auto b_near = sc_to_fft_bin(k_near, n_fft_data);
        if ((it - 1) != pop_tones.begin() && same_ltf_segment(*(it - 2), k_near)) {
            const int k_far = *(it - 2);
            const double ratio =
                static_cast<double>(k - k_near) / static_cast<double>(k_near - k_far);
            return polar_step_extrapolate(
                h_mimo[b_near][r][s], h_mimo[sc_to_fft_bin(k_far, n_fft_data)][r][s], ratio);
        }
        return h_mimo[b_near][r][s];
    }
    return ComplexF{0.0f, 0.0f};
}

void interpolate_missing_ltf_tones(
    const OfdmLayout& layout,
    std::span<const int> demux_tones,
    std::size_t n_rx,
    std::size_t n_sts,
    std::size_t n_fft_data,
    std::vector<std::array<std::array<ComplexF, 4>, 4>>& h_mimo) noexcept {
    if (demux_tones.empty() || demux_tones.size() == layout.active_indices.size()) return;
    for (int k : layout.active_indices) {
        const auto it = std::lower_bound(demux_tones.begin(), demux_tones.end(), k);
        if (it != demux_tones.end() && *it == k) continue;
        const std::size_t b = sc_to_fft_bin(k, n_fft_data);
        const bool has_hi = (it != demux_tones.end()) && same_ltf_segment(k, *it);
        const bool has_lo = (it != demux_tones.begin()) && same_ltf_segment(*(it - 1), k);
        for (std::size_t r = 0; r < n_rx; ++r) {
            for (std::size_t s = 0; s < n_sts; ++s) {
                h_mimo[b][r][s] = interpolate_single_entry(k, it, demux_tones, has_lo, has_hi,
                                                           n_fft_data, r, s, h_mimo);
            }
        }
    }
}

void compute_mimo_mmse_weights(const OfdmLayout& layout,
                               std::size_t n_rx,
                               std::size_t n_sts,
                               std::size_t n_fft_data,
                               double reg_diag,
                               const std::vector<std::array<std::array<ComplexF, 4>, 4>>& h_mimo,
                               std::vector<std::array<std::array<ComplexF, 4>, 4>>& eq_w) noexcept {
    for (int k : layout.active_indices) {
        const std::size_t b = sc_to_fft_bin(k, n_fft_data);
        if (n_sts == 1) {
            double den = 0.0;
            for (std::size_t r = 0; r < n_rx; ++r) den += std::norm(h_mimo[b][r][0]);
            const float inv_den = (den > 1.0e-18) ? static_cast<float>(1.0 / den) : 0.0f;
            for (std::size_t r = 0; r < n_rx; ++r) {
                eq_w[b][0][r] = std::conj(h_mimo[b][r][0]) * inv_den;
            }
            continue;
        }
        std::array<std::array<std::complex<double>, 4>, 4> g{};
        for (std::size_t i = 0; i < n_sts; ++i) {
            for (std::size_t j = 0; j < n_sts; ++j) {
                std::complex<double> acc{0.0, 0.0};
                for (std::size_t r = 0; r < n_rx; ++r) {
                    const std::complex<double> hi(h_mimo[b][r][i].real(), h_mimo[b][r][i].imag());
                    const std::complex<double> hj(h_mimo[b][r][j].real(), h_mimo[b][r][j].imag());
                    acc += std::conj(hi) * hj;
                }
                g[i][j] = acc;
            }
            g[i][i] += reg_diag;
        }
        for (std::size_t r = 0; r < n_rx; ++r) {
            std::array<std::complex<double>, 4> rhs{};
            for (std::size_t i = 0; i < n_sts; ++i) {
                rhs[i] = std::conj(
                    std::complex<double>(h_mimo[b][r][i].real(), h_mimo[b][r][i].imag()));
            }
            const auto col = solve_complex_linear_4x4(g, rhs, n_sts);
            for (std::size_t s = 0; s < n_sts; ++s) eq_w[b][s][r] = col[s];
        }
    }
}

bool is_inner_flatness_tone(bool is_he_eht, WifiBandwidth bw, int k) noexcept {
    // IEEE Std 802.11-2020 §17.3.9.8.2/19.3.18.2/21.3.18.2, 802.11ax §27.3.18.2, 802.11be §36.3.19.2:
    // 160 MHz & 320 MHz evaluate inner flatness per 80 MHz segment around ±128 (VHT) or ±512/±1536 (HE/EHT).
    const int ak = std::abs(k);
    if (bw == WifiBandwidth::Bw20) return ak <= (is_he_eht ? 84 : 16);
    if (bw == WifiBandwidth::Bw40) return ak <= (is_he_eht ? 168 : 42);
    if (bw == WifiBandwidth::Bw80) return ak <= (is_he_eht ? 336 : 84);
    if (bw == WifiBandwidth::Bw160) {
        return is_he_eht ? (std::abs(ak - 512) <= 336) : (std::abs(ak - 128) <= 84);
    }
    return is_he_eht ? (std::abs(ak - 512) <= 336 || std::abs(ak - 1536) <= 336) : (ak <= 344);
}

void measure_channel_flatness_db(
    WifiStandard std,
    WifiBandwidth bw,
    bool has_partial_ru,
    const OfdmLayout& layout,
    std::size_t n_rx,
    std::size_t n_sts,
    std::size_t n_fft_data,
    const std::vector<std::array<std::array<ComplexF, 4>, 4>>& h_mimo,
    double& out_flatness_db,
    bool& out_flatness_pass,
    double& out_avg_pwr) noexcept {
    const bool is_he_eht = (std == WifiStandard::Dot11ax || std == WifiStandard::Dot11be);

    double h_pow_sum = 0.0;
    double inner_sum = 0.0;
    std::size_t inner_cnt = 0;
    for (int k : layout.active_indices) {
        const std::size_t b = sc_to_fft_bin(k, n_fft_data);
        double p = 0.0;
        for (std::size_t r = 0; r < n_rx; ++r) {
            for (std::size_t s = 0; s < n_sts; ++s) p += std::norm(h_mimo[b][r][s]);
        }
        h_pow_sum += p;
        if (is_inner_flatness_tone(is_he_eht, bw, k)) {
            inner_sum += p;
            ++inner_cnt;
        }
    }
    out_avg_pwr = h_pow_sum / std::max<std::size_t>(1, layout.active_indices.size());
    const double p_ref =
        (!has_partial_ru && inner_cnt > 0) ? (inner_sum / static_cast<double>(inner_cnt))
                                           : out_avg_pwr;

    // IEEE 802.11a/g §17.3.9.8.2 uses ±2 / +2,-4 dB; 11n/ac/ax/be use ±4 / +4,-6 dB.
    const bool tight_2db = (std == WifiStandard::Dot11ag);
    const double in_hi_db = tight_2db ? 2.0 : 4.0;
    const double in_lo_db = tight_2db ? -2.0 : -4.0;
    const double out_hi_db = tight_2db ? 2.0 : 4.0;
    const double out_lo_db = tight_2db ? -4.0 : -6.0;

    double max_abs_dev_db = 0.0;
    bool pass = (p_ref > 1.0e-18);
    for (int k : layout.active_indices) {
        const std::size_t b = sc_to_fft_bin(k, n_fft_data);
        double p = 0.0;
        for (std::size_t r = 0; r < n_rx; ++r) {
            for (std::size_t s = 0; s < n_sts; ++s) p += std::norm(h_mimo[b][r][s]);
        }
        const double dev_db =
            10.0 * std::log10(std::max(1.0e-15, p / std::max(1.0e-18, p_ref)));
        max_abs_dev_db = std::max(max_abs_dev_db, std::abs(dev_db));
        if (has_partial_ru || is_inner_flatness_tone(is_he_eht, bw, k)) {
            if (dev_db < in_lo_db - 1.0e-6 || dev_db > in_hi_db + 1.0e-6) pass = false;
        } else {
            if (dev_db < out_lo_db - 1.0e-6 || dev_db > out_hi_db + 1.0e-6) pass = false;
        }
    }
    out_flatness_db = max_abs_dev_db;
    out_flatness_pass = pass;
}

} // namespace

Result<MimoChannelEstimate> estimate_mimo_channel_and_weights(
    WifiStandard std,
    WifiBandwidth bw,
    const OfdmLayout& layout,
    std::size_t n_rx,
    std::size_t n_sts,
    std::size_t n_ltf,
    int ltf_mult,
    std::size_t xltf_start,
    std::size_t n_fft_data,
    std::size_t n_cp_ltf,
    const std::vector<std::vector<ComplexF>>& rx_corr,
    const std::vector<std::vector<ComplexF>>& h_leg,
    dsp::IFftBackend& fft,
    bool has_partial_ru) {
    if (n_rx == 0 || n_rx > 4 || n_sts == 0 || n_sts > 4 || n_sts > n_rx || n_ltf == 0 ||
        rx_corr.size() < n_rx || h_leg.size() < n_rx) {
        return make_error(ErrorCode::InvalidArgument,
                          "MIMO channel estimator requires 1 <= n_sts <= n_rx <= 4 and n_ltf >= 1");
    }

    MimoChannelEstimate est;
    est.h_mimo.resize(n_fft_data);
    est.eq_w.resize(n_fft_data);

    if (std == WifiStandard::Dot11ag) {
        for (std::size_t r = 0; r < n_rx; ++r) {
            for (int k : layout.active_indices) {
                const std::size_t b = sc_to_fft_bin(k, n_fft_data);
                est.h_mimo[b][r][0] = h_leg[r][b];
            }
        }
    } else {
        const bool is_he_eht = (std == WifiStandard::Dot11ax || std == WifiStandard::Dot11be);
        const int tone_step = is_he_eht ? (ltf_mult == 1 ? 4 : (ltf_mult == 2 ? 2 : 1)) : 1;
        // IEEE 802.11ac/ax/be MIMO LTF pilots use R = P(0,m) across all streams, so demux data
        // tones with P(s,m) and interpolate MIMO pilot channels from neighboring data tones.
        const bool use_r_pilots = (std != WifiStandard::Dot11n && n_sts > 1);
        std::size_t pop_count = 0;
        std::vector<int> demux_tones;
        demux_tones.reserve(layout.active_indices.size());
        for (int k : layout.active_indices) {
            if ((k % tone_step) != 0) continue;
            ++pop_count;
            if (!use_r_pilots || !std::binary_search(layout.pilot_indices.begin(),
                                                     layout.pilot_indices.end(), k)) {
                demux_tones.push_back(k);
            }
        }
        const double pop_norm = static_cast<double>(std::max<std::size_t>(1, pop_count));

        std::vector<std::vector<std::vector<ComplexF>>> y_ltf(
            n_rx, std::vector<std::vector<ComplexF>>(n_ltf));
        if (auto r = fft_mimo_ltf_symbols(rx_corr, n_rx, n_ltf, tone_step, xltf_start, n_fft_data,
                                          n_cp_ltf, pop_norm, fft, y_ltf);
            !r) {
            return std::unexpected(r.error());
        }
        demux_p_matrix_channel(std, bw, ltf_mult, demux_tones, n_rx, n_sts, n_ltf, n_fft_data,
                               y_ltf, est.h_mimo);
        interpolate_missing_ltf_tones(layout, demux_tones, n_rx, n_sts, n_fft_data, est.h_mimo);
    }

    double h_pow_avg = 0.0;
    measure_channel_flatness_db(std, bw, has_partial_ru, layout, n_rx, n_sts, n_fft_data,
                                est.h_mimo, est.flatness_db, est.flatness_pass, h_pow_avg);
    compute_mimo_mmse_weights(layout, n_rx, n_sts, n_fft_data,
                              1.0e-9 * std::max(1.0e-6, h_pow_avg), est.h_mimo, est.eq_w);
    return est;
}

std::array<ComplexF, 4> equalize_subcarrier(
    int k,
    std::size_t n_fft_data,
    std::size_t n_rx,
    std::size_t n_sts,
    const std::vector<std::array<std::array<ComplexF, 4>, 4>>& eq_w,
    const std::vector<std::vector<ComplexF>>& y_sym) noexcept {
    const std::size_t b = sc_to_fft_bin(k, n_fft_data);
    std::array<ComplexF, 4> out{};
    for (std::size_t s = 0; s < n_sts; ++s) {
        ComplexF acc{0.0f, 0.0f};
        for (std::size_t r = 0; r < n_rx; ++r) acc += eq_w[b][s][r] * y_sym[r][b];
        out[s] = acc;
    }
    return out;
}

} // namespace astrolabe::standards::wifi::detail
