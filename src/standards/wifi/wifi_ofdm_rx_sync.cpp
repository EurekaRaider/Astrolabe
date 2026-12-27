#include "wifi_ofdm_rx_internal.hpp"
#include "wifi_phy_tables.hpp"

#include <astrolabe/core/string_utils.hpp>
#include <astrolabe/dsp/simd_ops.hpp>

#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <numbers>
#include <string>
#include <vector>

namespace astrolabe::standards::wifi::rx_detail {

namespace {

using namespace detail;

struct CandidateBwProbe {
    bool lltf_ok{false};
    bool lsig_ok{false};
    int n_sb{1};
    std::size_t lltf1_start{0};
    std::size_t lsig_start{0};
    double total_cfo_hz{0.0};
    double tone_ratio{0.0};
    std::vector<std::vector<ComplexF>> h_leg;
};

[[nodiscard]] Result<void> validate_burst_and_measure_power(const CalibratedIqBurst& burst,
                                                            std::size_t n_fft,
                                                            SyncAndLsigState& st) {
    const std::size_t n_rx = burst.meta.num_channels;
    const double fs_hz = burst.meta.sample_rate_hz;
    const std::size_t sym_len_long = n_fft + (n_fft / 4);
    if (n_rx == 0) {
        return make_error(ErrorCode::InvalidArgument, "Captured OFDM burst has zero channels");
    }
    for (std::size_t r = 0; r < n_rx; ++r) {
        if (!dsp::all_finite_iq(burst.channel_view(r))) {
            return make_error(ErrorCode::InvalidArgument, "Non-finite samples in OFDM burst");
        }
    }

    const auto [ps, pe] = detect_ofdm_packet_bounds(burst.channel_view(0), fs_hz);
    st.pkt_s = ps;
    st.pkt_len = pe - ps;
    if (st.pkt_len < 6 * sym_len_long) {
        return make_error(ErrorCode::InvalidArgument, "Captured OFDM packet too short");
    }

    double total_rms_mw = 0.0;
    double max_peak_mw = 0.0;
    for (std::size_t r = 0; r < n_rx; ++r) {
        const auto ch = burst.channel_view(r);
        if (ch.size() < st.pkt_s + st.pkt_len) {
            return make_error(ErrorCode::InvalidArgument,
                              "Captured OFDM burst channel shorter than packet bounds");
        }
        const auto pstats = dsp::compute_power_stats_mw(ch.subspan(st.pkt_s, st.pkt_len));
        total_rms_mw += pstats.mean_mw;
        max_peak_mw = std::max(max_peak_mw, pstats.peak_mw);
    }
    st.avg_rx_rms_dbm = 10.0 * std::log10(std::max(1.0e-20, total_rms_mw / n_rx));
    st.peak_rx_dbm = 10.0 * std::log10(std::max(1.0e-20, max_peak_mw));
    return {};
}

[[nodiscard]] double estimate_lstf_coarse_cfo_hz(const CalibratedIqBurst& burst,
                                                 std::size_t pkt_s,
                                                 std::size_t pkt_len,
                                                 std::size_t n_fft) noexcept {
    const std::size_t n_rx = burst.meta.num_channels;
    const double fs_hz = burst.meta.sample_rate_hz;
    const std::size_t d_stf = n_fft / 4;
    const std::size_t stf_corr_len = std::min<std::size_t>((n_fft * 3) / 2, pkt_len - d_stf);
    std::complex<double> stf_corr{0.0, 0.0};
    for (std::size_t r = 0; r < n_rx; ++r) {
        const auto v = burst.channel_view(r).subspan(pkt_s, pkt_len);
        for (std::size_t i = d_stf; i < d_stf + stf_corr_len && i + d_stf < v.size(); ++i) {
            const ComplexF p = v[i + d_stf] * std::conj(v[i]);
            stf_corr += std::complex<double>(p.real(), p.imag());
        }
    }
    return std::atan2(stf_corr.imag(), stf_corr.real()) * fs_hz /
           (2.0 * std::numbers::pi * static_cast<double>(d_stf));
}

[[nodiscard]] bool measure_lltf_coherence_and_cfo(const CalibratedIqBurst& burst,
                                                  const SyncAndLsigState& base_st,
                                                  std::size_t lltf1_start,
                                                  std::size_t n_fft,
                                                  double coarse_cfo_hz,
                                                  double dphi_coarse_rad,
                                                  double& out_total_cfo_hz) noexcept {
    const std::size_t n_rx = burst.meta.num_channels;
    const double fs_hz = burst.meta.sample_rate_hz;
    std::complex<double> raw_lltf_acc{0.0, 0.0};
    double e_lltf1 = 0.0;
    double e_lltf2 = 0.0;
    for (std::size_t r = 0; r < n_rx; ++r) {
        const auto vr = burst.channel_view(r).subspan(base_st.pkt_s, base_st.pkt_len);
        for (std::size_t k = 0; k < n_fft && lltf1_start + n_fft + k < vr.size(); ++k) {
            const ComplexF a = vr[lltf1_start + k];
            const ComplexF b = vr[lltf1_start + n_fft + k];
            const ComplexF p = b * std::conj(a);
            raw_lltf_acc += std::complex<double>(p.real(), p.imag());
            e_lltf1 += static_cast<double>(std::norm(a));
            e_lltf2 += static_cast<double>(std::norm(b));
        }
    }
    const double lltf_coh =
        std::abs(raw_lltf_acc) / std::max(1.0e-20, std::sqrt(e_lltf1 * e_lltf2));
    if (lltf_coh < 0.35) return false;

    const double coarse_delta_rad = dphi_coarse_rad * static_cast<double>(n_fft);
    const std::complex<double> lltf_cfo_acc =
        raw_lltf_acc *
        std::complex<double>(std::cos(coarse_delta_rad), std::sin(coarse_delta_rad));
    const double fine_cfo_hz = std::atan2(lltf_cfo_acc.imag(), lltf_cfo_acc.real()) * fs_hz /
                               (2.0 * std::numbers::pi * static_cast<double>(n_fft));
    out_total_cfo_hz = coarse_cfo_hz + fine_cfo_hz;
    return true;
}

[[nodiscard]] bool check_lsig_parity_and_quality(
    const std::vector<std::vector<ComplexF>>& pre_corr,
    const std::vector<std::vector<ComplexF>>& h_leg,
    std::size_t lsig_start,
    std::size_t n_fft,
    int n_sb,
    dsp::IFftBackend& fft) {
    std::array<int, 48> leg_data48{};
    std::size_t di = 0;
    for (int k = -26; k <= 26; ++k) {
        if (k == 0 || k == -21 || k == -7 || k == 7 || k == 21) continue;
        leg_data48[di++] = k;
    }

    const std::size_t n_cp_long = n_fft / 4;
    const double leg_norm = static_cast<double>(52 * n_sb);
    std::array<ComplexF, 48> eq{};
    std::array<float, 48> den{};

    for (std::size_t r = 0; r < pre_corr.size(); ++r) {
        auto f = fft_ofdm_symbol(pre_corr[r], lsig_start + n_cp_long, n_fft, leg_norm, fft);
        if (!f) return false;
        for (int sb = 0; sb < n_sb; ++sb) {
            const int ck = (2 * sb - (n_sb - 1)) * 32;
            const ComplexF sr_conj = std::conj(subband_rotation(n_sb, sb));
            for (std::size_t i = 0; i < 48; ++i) {
                const std::size_t b = sc_to_fft_bin(ck + leg_data48[i], n_fft);
                const ComplexF h = h_leg[r][b];
                eq[i] += ((*f)[b] * sr_conj) * std::conj(h);
                den[i] += std::norm(h);
            }
        }
    }

    std::vector<std::uint8_t> raw_bits(48);
    double bpsk_mse = 0.0;
    for (std::size_t i = 0; i < 48; ++i) {
        if (den[i] > 1.0e-12f) eq[i] /= den[i];
        raw_bits[i] = (eq[i].real() >= 0.0f) ? 1u : 0u;
        const double dr = std::abs(static_cast<double>(eq[i].real())) - 1.0;
        const double di_im = static_cast<double>(eq[i].imag());
        bpsk_mse += dr * dr + di_im * di_im;
    }
    if ((bpsk_mse / 48.0) > 0.45) return false;
    return decode_lsig_bits(bcc_viterbi_decode_r12(bcc_deinterleave_symbol(raw_bits, 48, 1, 0))).valid;
}

[[nodiscard]] bool estimate_legacy_h_and_subbands(
    const std::vector<std::vector<ComplexF>>& pre_corr,
    std::size_t lltf1_start,
    std::size_t n_fft,
    int n_sb,
    bool lock_bw,
    dsp::IFftBackend& fft,
    std::vector<std::vector<ComplexF>>& out_h_leg,
    double& out_tone_ratio) {
    const std::size_t n_rx = pre_corr.size();
    const double lltf_norm = static_cast<double>(52 * n_sb);
    out_h_leg.assign(n_rx, std::vector<ComplexF>(n_fft, ComplexF{0.0f, 0.0f}));

    double max_tone_pwr = 0.0;
    double sum_tone_pwr = 0.0;
    double total_fft_pwr = 0.0;
    std::vector<double> half_pwr(static_cast<std::size_t>(2 * n_sb), 0.0);

    for (std::size_t r = 0; r < n_rx; ++r) {
        auto f1 = fft_ofdm_symbol(pre_corr[r], lltf1_start, n_fft, lltf_norm, fft);
        auto f2 = fft_ofdm_symbol(pre_corr[r], lltf1_start + n_fft, n_fft, lltf_norm, fft);
        if (!f1 || !f2) return false;
        for (std::size_t b = 0; b < n_fft; ++b) {
            total_fft_pwr += 0.5 * static_cast<double>(std::norm((*f1)[b]) + std::norm((*f2)[b]));
        }
        for (int sb = 0; sb < n_sb; ++sb) {
            const int ck = (2 * sb - (n_sb - 1)) * 32;
            const ComplexF sr_conj = std::conj(subband_rotation(n_sb, sb));
            for (int k20 = -26; k20 <= 26; ++k20) {
                const float ref = ieee_lltf_20m_tone(k20);
                if (ref == 0.0f) continue;
                const std::size_t b = sc_to_fft_bin(ck + k20, n_fft);
                out_h_leg[r][b] = 0.5f * ((*f1)[b] + (*f2)[b]) * (ref * sr_conj);
                const double tp = static_cast<double>(std::norm(out_h_leg[r][b]));
                max_tone_pwr = std::max(max_tone_pwr, tp);
                sum_tone_pwr += tp;
                half_pwr[static_cast<std::size_t>(2 * sb + (k20 > 0 ? 1 : 0))] += tp;
            }
        }
    }

    out_tone_ratio = sum_tone_pwr / std::max(1.0e-20, total_fft_pwr);
    const double min_ratio = lock_bw ? 0.45 : 0.55;
    if (!(sum_tone_pwr > 1.0e-20) || out_tone_ratio < min_ratio ||
        (max_tone_pwr / sum_tone_pwr) > 0.35) {
        return false;
    }
    if (!lock_bw && n_sb > 1) {
        const double avg_half = sum_tone_pwr / static_cast<double>(half_pwr.size());
        for (double hp : half_pwr) {
            if (hp < 0.08 * avg_half) return false;
        }
    }
    return true;
}

[[nodiscard]] Result<std::size_t> find_lltf_start_subband_noncoherent(
    std::span<const ComplexF> v_spec,
    std::size_t pre_len,
    std::size_t n_fft,
    int n_sb,
    std::size_t search_lo,
    std::size_t search_hi,
    dsp::IFftBackend& fft) {
    if (n_sb <= 1) {
        auto lltf_ref = build_lltf_single_symbol(n_fft, 1, 0.0, fft);
        if (!lltf_ref) return std::unexpected(lltf_ref.error());
        return find_lltf_start_fft_xcorr_precomputed(v_spec, pre_len, *lltf_ref,
                                                     search_lo, search_hi, fft);
    }
    const std::size_t m = v_spec.size();
    if (n_fft == 0 || pre_len < 2 * n_fft || m < pre_len + n_fft) return search_lo;
    const std::size_t max_pos = std::min(search_hi, pre_len - 2 * n_fft);
    if (max_pos < search_lo) return search_lo;

    // Accumulate |corr_sb| noncoherently across 20 MHz subbands so narrower PPDUs inside a wider
    // locked BW hint never suffer inter-subband rotation cancellation or late-lag ISI bias.
    std::vector<double> score(max_pos - search_lo + 1, 0.0);
    std::vector<ComplexF> fd(n_fft), td(n_fft), r_pad(m), r_spec(m), corr(m);
    for (int sb = 0; sb < n_sb; ++sb) {
        std::fill(fd.begin(), fd.end(), ComplexF{0.0f, 0.0f});
        const int ck = (2 * sb - (n_sb - 1)) * 32;
        for (int k20 = -26; k20 <= 26; ++k20) {
            const float v = ieee_lltf_20m_tone(k20);
            if (v != 0.0f) fd[sc_to_fft_bin(ck + k20, n_fft)] = ComplexF{v, 0.0f};
        }
        if (auto r = fft.inverse(fd, td); !r) return std::unexpected(r.error());
        std::fill(r_pad.begin(), r_pad.end(), ComplexF{0.0f, 0.0f});
        std::copy(td.begin(), td.end(), r_pad.begin());
        if (auto r = fft.forward(r_pad, r_spec); !r) return std::unexpected(r.error());
        for (std::size_t i = 0; i < m; ++i) r_spec[i] = v_spec[i] * std::conj(r_spec[i]);
        if (auto r = fft.inverse(r_spec, corr); !r) return std::unexpected(r.error());
        for (std::size_t pos = search_lo; pos <= max_pos; ++pos) {
            score[pos - search_lo] += static_cast<double>(std::abs(corr[pos])) +
                                      static_cast<double>(std::abs(corr[pos + n_fft]));
        }
    }
    const auto best_it = std::max_element(score.begin(), score.end());
    return search_lo + static_cast<std::size_t>(best_it - score.begin());
}

[[nodiscard]] Result<CandidateBwProbe> probe_candidate_subbands(const CalibratedIqBurst& burst,
                                                                const SyncAndLsigState& base_st,
                                                                std::span<const ComplexF> v0_spec,
                                                                std::size_t v0_pre_len,
                                                                double coarse_cfo_hz,
                                                                double dphi_coarse_rad,
                                                                std::size_t n_fft,
                                                                int n_sb,
                                                                bool lock_bw,
                                                                dsp::IFftBackend& fft) {
    CandidateBwProbe cand;
    cand.n_sb = n_sb;
    const std::size_t expected_lltf1 = 3 * n_fft;
    const std::size_t search_lo = (expected_lltf1 > n_fft) ? (expected_lltf1 - n_fft) : 0;
    const std::size_t search_hi = std::min(base_st.pkt_len - 2 * n_fft, expected_lltf1 + n_fft);
    auto lltf_start = find_lltf_start_subband_noncoherent(v0_spec, v0_pre_len, n_fft, n_sb,
                                                          search_lo, search_hi, fft);
    if (!lltf_start) return std::unexpected(lltf_start.error());
    cand.lltf1_start = *lltf_start;

    const std::size_t sym_len_long = n_fft + (n_fft / 4);
    const std::size_t candidate_lsig = cand.lltf1_start + 2 * n_fft;
    if (candidate_lsig + sym_len_long > base_st.pkt_len ||
        !measure_lltf_coherence_and_cfo(burst, base_st, cand.lltf1_start, n_fft, coarse_cfo_hz,
                                        dphi_coarse_rad, cand.total_cfo_hz)) {
        return cand;
    }
    cand.lsig_start = candidate_lsig;

    const std::size_t n_rx = burst.meta.num_channels;
    const double fs_hz = burst.meta.sample_rate_hz;
    const std::size_t slice_len = cand.lsig_start + sym_len_long;
    const double dphi_tot_rad = -2.0 * std::numbers::pi * cand.total_cfo_hz / fs_hz;
    std::vector<std::vector<ComplexF>> pre_corr(n_rx);
    for (std::size_t r = 0; r < n_rx; ++r) {
        const auto vr = burst.channel_view(r).subspan(base_st.pkt_s, slice_len);
        pre_corr[r].assign(vr.begin(), vr.end());
        dsp::frequency_shift_inplace(pre_corr[r], dphi_tot_rad);
    }

    if (!estimate_legacy_h_and_subbands(pre_corr, cand.lltf1_start, n_fft, n_sb, lock_bw, fft,
                                        cand.h_leg, cand.tone_ratio)) {
        return cand;
    }
    cand.lltf_ok = true;
    cand.lsig_ok =
        lock_bw || check_lsig_parity_and_quality(pre_corr, cand.h_leg, cand.lsig_start, n_fft,
                                                 n_sb, fft);
    return cand;
}

} // namespace

Result<void> validate_rx_optional_params(const ParameterMap& params) {
    if (auto it = params.find("scrambler"); it != params.end()) {
        auto sc = parse_int(it->second);
        if (!sc || *sc < 1 || *sc > 127) {
            return make_error(ErrorCode::InvalidArgument,
                              "OFDM scrambler seed must be in 1..127");
        }
    }
    const auto fec_it = params.contains("coding") ? params.find("coding") : params.find("fec");
    if (fec_it != params.end()) {
        const std::string fec = to_upper(trim(fec_it->second));
        if (fec != "BCC" && fec != "LDPC") {
            return make_error(ErrorCode::InvalidArgument, "Wi-Fi coding/fec must be BCC or LDPC");
        }
    }
    return {};
}

Result<WifiBandwidth> resolve_rx_bw_hint(const CalibratedIqBurst& burst,
                                         const ParameterMap& params,
                                         double fs_hz,
                                         bool& out_lock_bw) {
    const double max_bw_hz = std::min(320.0e6, fs_hz);
    const auto bw_it = params.contains("bw") ? params.find("bw") : params.find("bandwidth");
    out_lock_bw = (bw_it != params.end());
    if (out_lock_bw) {
        auto b = parse_int(bw_it->second);
        if (!b) return std::unexpected(b.error());
        auto parsed = parse_wifi_bandwidth(*b);
        if (!parsed) return std::unexpected(parsed.error());
        if (static_cast<double>(*b) * 1.0e6 > fs_hz + 1.0) {
            return make_error(ErrorCode::InvalidArgument,
                              "Requested Wi-Fi bandwidth exceeds capture sample rate");
        }
        return *parsed;
    }

    const double meta_bw_hz =
        (std::isfinite(burst.meta.bandwidth_hz) && burst.meta.bandwidth_hz > 0.0)
            ? std::min(max_bw_hz, burst.meta.bandwidth_hz)
            : max_bw_hz;
    const int bw_hint_mhz = static_cast<int>(std::round(meta_bw_hz / 1.0e6));
    if (bw_hint_mhz >= 280 && fs_hz >= 320.0e6 - 1.0) return WifiBandwidth::Bw320;
    if (bw_hint_mhz >= 140 && fs_hz >= 160.0e6 - 1.0) return WifiBandwidth::Bw160;
    if (bw_hint_mhz >= 70 && fs_hz >= 80.0e6 - 1.0) return WifiBandwidth::Bw80;
    if (bw_hint_mhz >= 35 && fs_hz >= 40.0e6 - 1.0) return WifiBandwidth::Bw40;
    return WifiBandwidth::Bw20;
}

Result<SyncAndLsigState> synchronize_and_estimate_legacy_channel(
    const CalibratedIqBurst& burst,
    std::size_t n_fft,
    int n_sb_hint,
    dsp::IFftBackend& fft,
    bool lock_bw) {
    SyncAndLsigState st;
    if (auto v = validate_burst_and_measure_power(burst, n_fft, st); !v) {
        return std::unexpected(v.error());
    }

    const double fs_hz = burst.meta.sample_rate_hz;
    const double coarse_cfo_hz = estimate_lstf_coarse_cfo_hz(burst, st.pkt_s, st.pkt_len, n_fft);
    const double dphi_coarse_rad = -2.0 * std::numbers::pi * coarse_cfo_hz / fs_hz;
    const auto v0 = burst.channel_view(0).subspan(st.pkt_s, std::min(st.pkt_len, 6 * n_fft));
    std::vector<ComplexF> v0_pre(v0.begin(), v0.end());
    dsp::frequency_shift_inplace(v0_pre, dphi_coarse_rad);

    const std::size_t xcorr_m = std::bit_ceil(v0_pre.size() + n_fft);
    std::vector<ComplexF> v0_pad(xcorr_m, ComplexF{0.0f, 0.0f});
    std::copy(v0_pre.begin(), v0_pre.end(), v0_pad.begin());
    std::vector<ComplexF> v0_spec(xcorr_m);
    if (auto fr = fft.forward(v0_pad, v0_spec); !fr) return std::unexpected(fr.error());

    CandidateBwProbe chosen;
    bool saw_coherence = false;
    for (int cand_sb = std::max(1, n_sb_hint); cand_sb >= 1; cand_sb /= 2) {
        auto pr = probe_candidate_subbands(burst, st, v0_spec, v0_pre.size(), coarse_cfo_hz,
                                           dphi_coarse_rad, n_fft, cand_sb, lock_bw, fft);
        if (!pr) return std::unexpected(pr.error());
        if (pr->lsig_start > 0) saw_coherence = true;
        if (pr->lltf_ok && pr->lsig_ok) { chosen = std::move(*pr); break; }
        if (pr->lltf_ok && (!chosen.lltf_ok || pr->tone_ratio > chosen.tone_ratio)) {
            chosen = std::move(*pr);
        }
        if (lock_bw) break;
    }
    if (!chosen.lltf_ok) {
        return make_error(
            ErrorCode::InvalidArgument,
            saw_coherence ? "Rejected narrowband/CW signal without wideband L-LTF subcarriers"
                          : "No valid Wi-Fi OFDM L-LTF preamble detected (low dual-symbol coherence)");
    }

    st.detected_n_sb = chosen.n_sb;
    st.lltf1_start = chosen.lltf1_start;
    st.lsig_start = chosen.lsig_start;
    st.total_cfo_hz = chosen.total_cfo_hz;
    st.h_leg = std::move(chosen.h_leg);
    st.rx_corr.resize(burst.meta.num_channels);
    const double dphi_tot_rad = -2.0 * std::numbers::pi * st.total_cfo_hz / fs_hz;
    for (std::size_t r = 0; r < burst.meta.num_channels; ++r) {
        const auto vr = burst.channel_view(r).subspan(st.pkt_s, st.pkt_len);
        st.rx_corr[r].assign(vr.begin(), vr.end());
        dsp::frequency_shift_inplace(st.rx_corr[r], dphi_tot_rad);
    }
    return st;
}

} // namespace astrolabe::standards::wifi::rx_detail
