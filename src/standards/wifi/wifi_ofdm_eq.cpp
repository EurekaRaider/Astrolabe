#include "wifi_ofdm_internal.hpp"

#include <algorithm>
#include <cmath>

namespace astrolabe::standards::wifi::detail {

namespace {

ComplexF unit_phasor(ComplexF z) noexcept {
    const float mag = std::abs(z);
    return (mag > 1e-18f) ? (z / mag) : ComplexF{1.0f, 0.0f};
}

// Polar midpoint / linear-phase boundary extrapolator for 1x/2x HE/EHT-LTF:
// Exact (zero amplitude droop and zero phase error) for arbitrary linear phase slopes H[k] = A*e^{j(phi0 + alpha*k)}
// produced by timing offsets and 4x4 MIMO cyclic shift diversity (CSD up to -200 ns)!
ComplexF polar_midpoint(ComplexF h_lo, ComplexF h_hi) noexcept {
    const float mag = 0.5f * (std::abs(h_lo) + std::abs(h_hi));
    const ComplexF u_sum = unit_phasor(h_lo) + unit_phasor(h_hi);
    return unit_phasor(u_sum) * mag;
}

ComplexF polar_step_extrapolate(ComplexF h_near, ComplexF h_far, double step_ratio) noexcept {
    const float mag = std::abs(h_near);
    const ComplexF u_near = unit_phasor(h_near);
    const ComplexF u_far = unit_phasor(h_far);
    const ComplexF delta = u_near * std::conj(u_far);
    const double ang = std::atan2(static_cast<double>(delta.imag()),
                                  static_cast<double>(delta.real())) *
                       step_ratio;
    const ComplexF rot(static_cast<float>(std::cos(ang)), static_cast<float>(std::sin(ang)));
    return (u_near * rot) * mag;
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
    dsp::IFftBackend& fft) {
    if (n_rx == 0 || n_rx > 4 || n_sts == 0 || n_sts > 4 || n_sts > n_rx || n_ltf == 0 ||
        rx_corr.size() < n_rx || h_leg.size() < n_rx) {
        return make_error(ErrorCode::InvalidArgument,
                          "MIMO channel estimator requires 1 <= n_sts <= n_rx <= 4 and n_ltf >= 1");
    }
    MimoChannelEstimate est;
    est.h_mimo.resize(n_fft_data);
    est.eq_w.resize(n_fft_data);

    const bool is_he_eht = (std == WifiStandard::Dot11ax || std == WifiStandard::Dot11be);
    const int tone_step = is_he_eht ? (ltf_mult == 1 ? 4 : (ltf_mult == 2 ? 2 : 1)) : 1;
    const std::size_t body_len = n_fft_data / static_cast<std::size_t>(tone_step);
    const std::size_t sym_len_ltf = body_len + n_cp_ltf;

    if (std == WifiStandard::Dot11ag) {
        for (std::size_t r = 0; r < n_rx; ++r) {
            for (int k : layout.active_indices) {
                const std::size_t b = sc_to_fft_bin(k, n_fft_data);
                est.h_mimo[b][r][0] = h_leg[r][b];
            }
        }
    } else {
        std::vector<int> pop_tones;
        pop_tones.reserve(layout.active_indices.size());
        for (int k : layout.active_indices) {
            if ((k % tone_step) == 0) {
                pop_tones.push_back(k);
            }
        }
        const double pop_norm = static_cast<double>(std::max<std::size_t>(1, pop_tones.size()));

        std::vector<std::vector<std::vector<ComplexF>>> y_ltf(
            n_rx, std::vector<std::vector<ComplexF>>(n_ltf));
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
                } else {
                    // Tile periodic 1x/2x LTF useful body (3.2 / 6.4 us) to n_fft_data (12.8 us)
                    for (int rep = 0; rep < tone_step; ++rep) {
                        std::copy_n(rx_corr[r].begin() + static_cast<std::ptrdiff_t>(body_start),
                                    body_len,
                                    tiled.begin() + static_cast<std::ptrdiff_t>(rep * body_len));
                    }
                    auto f = fft_ofdm_symbol(tiled, 0, n_fft_data, pop_norm, fft);
                    if (!f) return std::unexpected(f.error());
                    y_ltf[r][m] = std::move(*f);
                }
            }
        }

        const float inv_nltf = 1.0f / static_cast<float>(n_ltf);
        for (int k : pop_tones) {
            const std::size_t b = sc_to_fft_bin(k, n_fft_data);
            const float ref = ieee_xltf_tone(std, bw, k, ltf_mult);
            const float inv_ref = (std::abs(ref) > 1e-6f) ? (inv_nltf / ref) : inv_nltf;
            for (std::size_t r = 0; r < n_rx; ++r) {
                for (std::size_t s = 0; s < n_sts; ++s) {
                    ComplexF acc{0.0f, 0.0f};
                    for (std::size_t m = 0; m < n_ltf; ++m) {
                        acc += y_ltf[r][m][b] * ieee_p_matrix(s, m);
                    }
                    est.h_mimo[b][r][s] = acc * inv_ref;
                }
            }
        }

        // Interpolate unpopulated subcarriers for 1x / 2x HE/EHT-LTF across continuous subblocks
        if (tone_step > 1 && !pop_tones.empty()) {
            auto same_segment = [](int a, int b_k) noexcept {
                // Prevent interpolating across 20/40/80/160/320 MHz DC or inter-segment guards
                if ((a < 0 && b_k > 0) || (a > 0 && b_k < 0)) return false;
                return std::abs(b_k - a) <= 8;
            };
            for (int k : layout.active_indices) {
                if ((k % tone_step) == 0) continue;
                const std::size_t b = sc_to_fft_bin(k, n_fft_data);
                auto it = std::lower_bound(pop_tones.begin(), pop_tones.end(), k);
                const bool has_hi = (it != pop_tones.end()) && same_segment(k, *it);
                const bool has_lo = (it != pop_tones.begin()) && same_segment(*(it - 1), k);

                for (std::size_t r = 0; r < n_rx; ++r) {
                    for (std::size_t s = 0; s < n_sts; ++s) {
                        if (has_lo && has_hi && (*it - *(it - 1)) == 2 && (k - *(it - 1)) == 1) {
                            const auto b_lo = sc_to_fft_bin(*(it - 1), n_fft_data);
                            const auto b_hi = sc_to_fft_bin(*it, n_fft_data);
                            est.h_mimo[b][r][s] =
                                polar_midpoint(est.h_mimo[b_lo][r][s], est.h_mimo[b_hi][r][s]);
                        } else if (has_lo && has_hi) {
                            const int k0 = *(it - 1);
                            const int k1 = *it;
                            const double t = static_cast<double>(k - k0) / static_cast<double>(k1 - k0);
                            const auto b0 = sc_to_fft_bin(k0, n_fft_data);
                            const auto b1 = sc_to_fft_bin(k1, n_fft_data);
                            est.h_mimo[b][r][s] = polar_step_extrapolate(
                                est.h_mimo[b0][r][s], est.h_mimo[b1][r][s], -t);
                        } else if (has_hi) {
                            const int k_near = *it;
                            const auto b_near = sc_to_fft_bin(k_near, n_fft_data);
                            if ((it + 1) != pop_tones.end() && same_segment(k_near, *(it + 1))) {
                                const int k_far = *(it + 1);
                                const double ratio = static_cast<double>(k_near - k) /
                                                     static_cast<double>(k_far - k_near);
                                est.h_mimo[b][r][s] = polar_step_extrapolate(
                                    est.h_mimo[b_near][r][s],
                                    est.h_mimo[sc_to_fft_bin(k_far, n_fft_data)][r][s], ratio);
                            } else {
                                est.h_mimo[b][r][s] = est.h_mimo[b_near][r][s];
                            }
                        } else if (has_lo) {
                            const int k_near = *(it - 1);
                            const auto b_near = sc_to_fft_bin(k_near, n_fft_data);
                            if ((it - 1) != pop_tones.begin() && same_segment(*(it - 2), k_near)) {
                                const int k_far = *(it - 2);
                                const double ratio = static_cast<double>(k - k_near) /
                                                     static_cast<double>(k_near - k_far);
                                est.h_mimo[b][r][s] = polar_step_extrapolate(
                                    est.h_mimo[b_near][r][s],
                                    est.h_mimo[sc_to_fft_bin(k_far, n_fft_data)][r][s], ratio);
                            } else {
                                est.h_mimo[b][r][s] = est.h_mimo[b_near][r][s];
                            }
                        }
                    }
                }
            }
        }
    }

    double h_pow_min = 1e30, h_pow_max = 0.0, h_pow_sum = 0.0;
    for (int k : layout.active_indices) {
        const std::size_t b = sc_to_fft_bin(k, n_fft_data);
        double p = 0.0;
        for (std::size_t r = 0; r < n_rx; ++r) {
            for (std::size_t s = 0; s < n_sts; ++s) p += std::norm(est.h_mimo[b][r][s]);
        }
        h_pow_min = std::min(h_pow_min, p);
        h_pow_max = std::max(h_pow_max, p);
        h_pow_sum += p;
    }
    const double h_pow_avg = h_pow_sum / std::max<std::size_t>(1, layout.active_indices.size());
    est.flatness_db = 10.0 * std::log10(std::max(1e-12, h_pow_max / std::max(1e-12, h_pow_min)));

    const double reg_diag = 1e-9 * std::max(1e-6, h_pow_avg);
    for (int k : layout.active_indices) {
        const std::size_t b = sc_to_fft_bin(k, n_fft_data);
        if (n_sts == 1) {
            double den = 0.0;
            for (std::size_t r = 0; r < n_rx; ++r) den += std::norm(est.h_mimo[b][r][0]);
            const float inv_den = (den > 1e-18) ? static_cast<float>(1.0 / den) : 0.0f;
            for (std::size_t r = 0; r < n_rx; ++r) {
                est.eq_w[b][0][r] = std::conj(est.h_mimo[b][r][0]) * inv_den;
            }
            continue;
        }
        std::array<std::array<std::complex<double>, 4>, 4> g{};
        for (std::size_t i = 0; i < n_sts; ++i) {
            for (std::size_t j = 0; j < n_sts; ++j) {
                std::complex<double> acc{0.0, 0.0};
                for (std::size_t r = 0; r < n_rx; ++r) {
                    const std::complex<double> hi(est.h_mimo[b][r][i].real(),
                                                  est.h_mimo[b][r][i].imag());
                    const std::complex<double> hj(est.h_mimo[b][r][j].real(),
                                                  est.h_mimo[b][r][j].imag());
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
                    std::complex<double>(est.h_mimo[b][r][i].real(), est.h_mimo[b][r][i].imag()));
            }
            const auto col = solve_complex_linear_4x4(g, rhs, n_sts);
            for (std::size_t s = 0; s < n_sts; ++s) est.eq_w[b][s][r] = col[s];
        }
    }
    return est;
}

} // namespace astrolabe::standards::wifi::detail
