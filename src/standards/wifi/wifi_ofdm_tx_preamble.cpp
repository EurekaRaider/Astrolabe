#include "wifi_ofdm_tx_preamble.hpp"
#include "wifi_phy_tables.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <vector>

namespace astrolabe::standards::wifi::detail {

namespace {

Result<void> validate_preamble_input(const OfdmTxPreambleInput& p) {
    if (p.layout == nullptr) {
        return make_error(ErrorCode::InvalidArgument, "Null OfdmLayout in OFDM TX preamble");
    }
    if (p.lsig_coded.size() < 48) {
        return make_error(ErrorCode::InvalidArgument, "L-SIG coded span requires >= 48 bits");
    }
    if (p.std == WifiStandard::Dot11n && p.htsig_coded.size() < 96) {
        return make_error(ErrorCode::InvalidArgument, "HT-SIG coded span requires >= 96 bits");
    }
    if (p.std == WifiStandard::Dot11ac &&
        (p.vhtsiga_coded.size() < 96 || p.vhtsigb_coded.empty())) {
        return make_error(ErrorCode::InvalidArgument,
                          "VHT-SIG-A/B coded spans have insufficient bit length");
    }
    const std::size_t sigb_bits_per_sym = (p.n_subbands >= 2) ? 104u : 52u;
    if (p.std == WifiStandard::Dot11ax &&
        (p.hesiga_coded.size() < 104 ||
         (p.is_he_mu && p.hesigb_coded.size() < p.extra_sig_syms * sigb_bits_per_sym))) {
        return make_error(ErrorCode::InvalidArgument,
                          "HE-SIG-A/B coded spans have insufficient bit length");
    }
    if (p.std == WifiStandard::Dot11be &&
        (p.usig_coded.size() < 104 || p.ehtsig_coded.size() < p.extra_sig_syms * sigb_bits_per_sym)) {
        return make_error(ErrorCode::InvalidArgument,
                          "U-SIG / EHT-SIG coded spans have insufficient bit length");
    }
    return {};
}

Result<std::vector<ComplexF>> build_he_lsig_symbol(
    std::span<const std::uint8_t> coded_48bits,
    std::size_t sym_pilot_idx,
    std::size_t n_fft,
    std::size_t n_cp,
    int n_subbands,
    double csd_ns,
    dsp::IFftBackend& fft) {
    static constexpr std::array<int, 4> kPilots = {-21, -7, 7, 21};
    static constexpr std::array<int, 4> kEdgeK = {-28, -27, 27, 28};
    static constexpr std::array<float, 4> kEdgeVal = {-1.0f, -1.0f, -1.0f, +1.0f};

    std::array<int, 48> data48{};
    std::size_t di = 0;
    for (int k = -26; k <= 26; ++k) {
        if (k == 0 || k == -21 || k == -7 || k == 7 || k == 21) continue;
        data48[di++] = k;
    }

    const auto interleaved = bcc_interleave_symbol(coded_48bits.subspan(0, 48), 48, 1, 0);
    std::vector<ComplexF> bins(n_fft, ComplexF{0.0f, 0.0f});
    for (int sb = 0; sb < n_subbands; ++sb) {
        const int ck = (2 * sb - (n_subbands - 1)) * 32;
        const ComplexF sr = subband_rotation(n_subbands, sb);
        for (std::size_t i = 0; i < 48; ++i) {
            const float bit_val = (interleaved[i] & 1u) ? 1.0f : -1.0f;
            const int k = ck + data48[i];
            bins[sc_to_fft_bin(k, n_fft)] = apply_csd_tone(ComplexF(bit_val, 0.0f) * sr, k, csd_ns);
        }
        for (std::size_t p = 0; p < 4; ++p) {
            const float pval = pilot_base_sign(WifiBandwidth::Bw20, p, sym_pilot_idx);
            const int k = ck + kPilots[p];
            bins[sc_to_fft_bin(k, n_fft)] = apply_csd_tone(ComplexF(pval, 0.0f) * sr, k, csd_ns);
        }
        for (std::size_t e = 0; e < 4; ++e) {
            const int k = ck + kEdgeK[e];
            bins[sc_to_fft_bin(k, n_fft)] =
                apply_csd_tone(ComplexF(kEdgeVal[e], 0.0f) * sr, k, csd_ns);
        }
    }
    return build_ofdm_symbol(bins, n_cp, static_cast<double>(56 * n_subbands), fft);
}

Result<void> append_lstf_and_lltf(std::vector<ComplexF>& out,
                                  std::size_t n_fft,
                                  int n_subbands,
                                  double csd_ns,
                                  dsp::IFftBackend& fft) {
    std::vector<ComplexF> bins(n_fft, ComplexF{0.0f, 0.0f});
    for (int sb = 0; sb < n_subbands; ++sb) {
        const int ck = (2 * sb - (n_subbands - 1)) * 32;
        const ComplexF sr = subband_rotation(n_subbands, sb);
        for (int k20 = -24; k20 <= 24; k20 += 4) {
            const ComplexF t = ieee_lstf_20m_tone(k20);
            if (t == ComplexF{0.0f, 0.0f}) continue;
            const int k = ck + k20;
            bins[sc_to_fft_bin(k, n_fft)] = apply_csd_tone(t * sr, k, csd_ns);
        }
    }
    std::vector<ComplexF> stf_td(n_fft);
    if (auto r = fft.inverse(bins, stf_td); !r) return std::unexpected(r.error());
    const auto sc = static_cast<float>(static_cast<double>(n_fft) / std::sqrt(52.0 * n_subbands));
    for (auto& v : stf_td) v *= sc;
    const std::size_t stf_len = (n_fft * 5) / 2;
    for (std::size_t i = 0; i < stf_len; ++i) out.push_back(stf_td[i % n_fft]);

    auto lltf1 = build_lltf_single_symbol(n_fft, n_subbands, csd_ns, fft);
    if (!lltf1) return std::unexpected(lltf1.error());
    const std::size_t gi2 = n_fft / 2;
    out.insert(out.end(), lltf1->end() - static_cast<std::ptrdiff_t>(gi2), lltf1->end());
    out.insert(out.end(), lltf1->begin(), lltf1->end());
    out.insert(out.end(), lltf1->begin(), lltf1->end());
    return {};
}

Result<void> append_mimo_ltf_symbols(std::vector<ComplexF>& out,
                                     WifiStandard std,
                                     WifiBandwidth bw,
                                     const OfdmLayout& layout,
                                     std::size_t stream_idx,
                                     std::size_t n_ltf,
                                     std::size_t n_fft_ltf,
                                     std::size_t n_cp_ltf,
                                     double csd_ns,
                                     double tone_df_hz,
                                     dsp::IFftBackend& fft,
                                     int ltf_mult = 4) {
    const bool is_he_eht = (std == WifiStandard::Dot11ax || std == WifiStandard::Dot11be);
    const int tone_step = is_he_eht ? (ltf_mult == 1 ? 4 : (ltf_mult == 2 ? 2 : 1)) : 1;
    const std::size_t body_len = n_fft_ltf / static_cast<std::size_t>(tone_step);

    std::size_t pop_count = 0;
    for (int k : layout.active_indices) {
        if ((k % tone_step) == 0) ++pop_count;
    }
    const double pop_norm = static_cast<double>(std::max<std::size_t>(1, pop_count));

    std::vector<ComplexF> bins(n_fft_ltf);
    std::vector<ComplexF> td(n_fft_ltf);
    const bool use_r_pilots = (std != WifiStandard::Dot11n && n_ltf > 1);
    for (std::size_t m = 0; m < n_ltf; ++m) {
        std::fill(bins.begin(), bins.end(), ComplexF{0.0f, 0.0f});
        const float p_val = ieee_p_matrix(stream_idx, m);
        const float r_val = ieee_p_matrix(0, m);
        for (int k : layout.active_indices) {
            if ((k % tone_step) != 0) continue;
            const bool is_pilot =
                use_r_pilots && std::binary_search(layout.pilot_indices.begin(),
                                                   layout.pilot_indices.end(), k);
            const float ref = ieee_xltf_tone(std, bw, k, ltf_mult) * (is_pilot ? r_val : p_val);
            const ComplexF tone = ComplexF(ref, 0.0f) * ht_vht_subband_gamma(std, bw, k);
            bins[sc_to_fft_bin(k, n_fft_ltf)] = apply_csd_tone(tone, k, csd_ns, tone_df_hz);
        }
        if (auto r = fft.inverse(bins, td); !r) return std::unexpected(r.error());
        const auto sc =
            static_cast<float>(static_cast<double>(n_fft_ltf) / std::sqrt(std::max(1.0, pop_norm)));
        for (auto& s : td) s *= sc;
        out.insert(out.end(), td.begin() + static_cast<std::ptrdiff_t>(body_len - n_cp_ltf),
                   td.begin() + static_cast<std::ptrdiff_t>(body_len));
        out.insert(out.end(), td.begin(), td.begin() + static_cast<std::ptrdiff_t>(body_len));
    }
    return {};
}

Result<void> append_vht_sigb_symbol(std::vector<ComplexF>& out,
                                    WifiBandwidth bw,
                                    const OfdmLayout& layout,
                                    std::size_t stream_idx,
                                    std::span<const std::uint8_t> sigb_coded,
                                    std::size_t n_fft,
                                    std::size_t n_cp,
                                    double csd_ns,
                                    dsp::IFftBackend& fft) {
    // IEEE Std 802.11ac-2013 §21.3.8.3.5 Eq. (21-33): apply P_VHTLTF(i_STS, 1) and gamma_k.
    const float p0 = ieee_p_matrix(stream_idx, 0);
    const std::size_t n_sd = layout.data_indices.size();
    std::vector<std::uint8_t> rep_bits(n_sd, 0);
    for (std::size_t i = 0; i < n_sd && !sigb_coded.empty(); ++i) {
        rep_bits[i] = sigb_coded[i % sigb_coded.size()] & 1u;
    }
    const auto intl = bcc_interleave_symbol(rep_bits, n_sd, 1, 0);
    std::vector<ComplexF> sigb_bins(n_fft, ComplexF{0.0f, 0.0f});
    for (std::size_t idx = 0; idx < n_sd; ++idx) {
        const int k = layout.data_indices[idx];
        const float v = ((intl[idx] & 1u) ? 1.0f : -1.0f) * p0;
        const ComplexF gamma = ht_vht_subband_gamma(WifiStandard::Dot11ac, bw, k);
        sigb_bins[sc_to_fft_bin(k, n_fft)] = apply_csd_tone(ComplexF(v, 0.0f) * gamma, k, csd_ns);
    }
    for (std::size_t p = 0; p < layout.pilot_indices.size(); ++p) {
        const int k = layout.pilot_indices[p];
        const float pv = pilot_base_sign(bw, p, 3) * p0;
        const ComplexF gamma = ht_vht_subband_gamma(WifiStandard::Dot11ac, bw, k);
        sigb_bins[sc_to_fft_bin(k, n_fft)] = apply_csd_tone(ComplexF(pv, 0.0f) * gamma, k, csd_ns);
    }
    auto sigb_sym =
        build_ofdm_symbol(sigb_bins, n_cp, static_cast<double>(layout.active_indices.size()), fft);
    if (!sigb_sym) return std::unexpected(sigb_sym.error());
    out.insert(out.end(), sigb_sym->begin(), sigb_sym->end());
    return {};
}

Result<void> append_ht_preamble(std::vector<ComplexF>& out,
                                const OfdmTxPreambleInput& p,
                                std::size_t stream_idx,
                                double legacy_csd_ns,
                                double csd_ns,
                                dsp::IFftBackend& fft) {
    auto s1 = build_legacy_sig_symbol(p.htsig_coded.subspan(0, 48), true, 1, p.n_fft, p.n_cp_long,
                                      p.n_subbands, legacy_csd_ns, fft);
    auto s2 = build_legacy_sig_symbol(p.htsig_coded.subspan(48, 48), true, 2, p.n_fft, p.n_cp_long,
                                      p.n_subbands, legacy_csd_ns, fft);
    auto xstf = build_xstf_symbol(false, p.n_fft, p.n_cp_long, p.n_subbands, csd_ns, fft);
    if (!s1 || !s2 || !xstf) {
        return make_error(ErrorCode::InternalError, "HT-SIG/STF build failed");
    }
    out.insert(out.end(), s1->begin(), s1->end());
    out.insert(out.end(), s2->begin(), s2->end());
    out.insert(out.end(), xstf->begin(), xstf->end());
    return append_mimo_ltf_symbols(out, p.std, p.bw, *p.layout, stream_idx, p.n_ltf, p.n_fft,
                                   p.n_cp_long, csd_ns, kSubcarrierSpacingHz, fft);
}

Result<void> append_vht_preamble(std::vector<ComplexF>& out,
                                 const OfdmTxPreambleInput& p,
                                 std::size_t stream_idx,
                                 double legacy_csd_ns,
                                 double csd_ns,
                                 dsp::IFftBackend& fft) {
    auto s1 = build_legacy_sig_symbol(p.vhtsiga_coded.subspan(0, 48), false, 1, p.n_fft,
                                      p.n_cp_long, p.n_subbands, legacy_csd_ns, fft);
    auto s2 = build_legacy_sig_symbol(p.vhtsiga_coded.subspan(48, 48), true, 2, p.n_fft,
                                      p.n_cp_long, p.n_subbands, legacy_csd_ns, fft);
    auto xstf = build_xstf_symbol(false, p.n_fft, p.n_cp_long, p.n_subbands, csd_ns, fft);
    if (!s1 || !s2 || !xstf) {
        return make_error(ErrorCode::InternalError, "VHT-SIG-A/STF build failed");
    }
    out.insert(out.end(), s1->begin(), s1->end());
    out.insert(out.end(), s2->begin(), s2->end());
    out.insert(out.end(), xstf->begin(), xstf->end());
    if (auto r = append_mimo_ltf_symbols(out, p.std, p.bw, *p.layout, stream_idx, p.n_ltf, p.n_fft,
                                         p.n_cp_long, csd_ns, kSubcarrierSpacingHz, fft);
        !r) {
        return r;
    }
    return append_vht_sigb_symbol(out, p.bw, *p.layout, stream_idx, p.vhtsigb_coded, p.n_fft,
                                  p.n_cp_long, csd_ns, fft);
}

Result<void> append_he_preamble(std::vector<ComplexF>& out,
                                const OfdmTxPreambleInput& p,
                                std::size_t stream_idx,
                                double legacy_csd_ns,
                                double csd_ns,
                                dsp::IFftBackend& fft) {
    auto rlsig = build_he_lsig_symbol(p.lsig_coded, 1, p.n_fft, p.n_cp_long, p.n_subbands,
                                      legacy_csd_ns, fft);
    auto s1 = build_sig52_symbol(p.hesiga_coded.subspan(0, 52), 2, p.n_fft, p.n_cp_long,
                                 p.n_subbands, legacy_csd_ns, fft);
    auto s2 = build_sig52_symbol(p.hesiga_coded.subspan(52, 52), 3, p.n_fft, p.n_cp_long,
                                 p.n_subbands, legacy_csd_ns, fft);
    auto xstf = build_xstf_symbol(true, p.n_fft, p.n_cp_long, p.n_subbands, csd_ns, fft);
    if (!rlsig || !s1 || !s2 || !xstf) {
        return make_error(ErrorCode::InternalError, "HE-SIG-A/STF build failed");
    }
    out.insert(out.end(), rlsig->begin(), rlsig->end());
    out.insert(out.end(), s1->begin(), s1->end());
    out.insert(out.end(), s2->begin(), s2->end());
    if (p.is_he_mu) {
        for (std::size_t m = 0; m < p.extra_sig_syms; ++m) {
            auto sb = (p.n_subbands >= 2)
                          ? build_dual_cc_sig52_symbol(
                                p.hesigb_coded.subspan(m * 104, 52),
                                p.hesigb_coded.subspan(m * 104 + 52, 52), 4 + m, p.n_fft,
                                p.n_cp_long, p.n_subbands, legacy_csd_ns, fft)
                          : build_sig52_symbol(p.hesigb_coded.subspan(m * 52, 52), 4 + m, p.n_fft,
                                               p.n_cp_long, p.n_subbands, legacy_csd_ns, fft);
            if (!sb) return std::unexpected(sb.error());
            out.insert(out.end(), sb->begin(), sb->end());
        }
    }
    out.insert(out.end(), xstf->begin(), xstf->end());
    if (p.is_he_tb) {
        out.insert(out.end(), xstf->begin(), xstf->end());
    }
    return append_mimo_ltf_symbols(out, p.std, p.bw, *p.layout, stream_idx, p.n_ltf, p.n_fft_data,
                                   p.n_cp_he_ltf, csd_ns, p.layout->subcarrier_spacing_hz, fft,
                                   p.ltf_mult);
}

Result<void> append_eht_preamble(std::vector<ComplexF>& out,
                                 const OfdmTxPreambleInput& p,
                                 std::size_t stream_idx,
                                 double legacy_csd_ns,
                                 double csd_ns,
                                 dsp::IFftBackend& fft) {
    auto rlsig = build_he_lsig_symbol(p.lsig_coded, 1, p.n_fft, p.n_cp_long, p.n_subbands,
                                      legacy_csd_ns, fft);
    auto u1 = build_sig52_symbol(p.usig_coded.subspan(0, 52), 2, p.n_fft, p.n_cp_long,
                                 p.n_subbands, legacy_csd_ns, fft);
    auto u2 = build_sig52_symbol(p.usig_coded.subspan(52, 52), 3, p.n_fft, p.n_cp_long,
                                 p.n_subbands, legacy_csd_ns, fft);
    auto xstf = build_xstf_symbol(true, p.n_fft, p.n_cp_long, p.n_subbands, csd_ns, fft);
    if (!rlsig || !u1 || !u2 || !xstf) {
        return make_error(ErrorCode::InternalError, "U-SIG/STF build failed");
    }
    out.insert(out.end(), rlsig->begin(), rlsig->end());
    out.insert(out.end(), u1->begin(), u1->end());
    out.insert(out.end(), u2->begin(), u2->end());
    for (std::size_t m = 0; m < p.extra_sig_syms; ++m) {
        auto es = (p.n_subbands >= 2)
                      ? build_dual_cc_sig52_symbol(p.ehtsig_coded.subspan(m * 104, 52),
                                                   p.ehtsig_coded.subspan(m * 104 + 52, 52), 4 + m,
                                                   p.n_fft, p.n_cp_long, p.n_subbands,
                                                   legacy_csd_ns, fft)
                      : build_sig52_symbol(p.ehtsig_coded.subspan(m * 52, 52), 4 + m, p.n_fft,
                                           p.n_cp_long, p.n_subbands, legacy_csd_ns, fft);
        if (!es) return std::unexpected(es.error());
        out.insert(out.end(), es->begin(), es->end());
    }
    out.insert(out.end(), xstf->begin(), xstf->end());
    return append_mimo_ltf_symbols(out, p.std, p.bw, *p.layout, stream_idx, p.n_ltf, p.n_fft_data,
                                   p.n_cp_he_ltf, csd_ns, p.layout->subcarrier_spacing_hz, fft,
                                   p.ltf_mult);
}

} // namespace

Result<void> append_ofdm_tx_preamble(std::vector<ComplexF>& out,
                                     const OfdmTxPreambleInput& p,
                                     std::size_t stream_idx,
                                     double legacy_csd_ns,
                                     double csd_ns,
                                     dsp::IFftBackend& fft) {
    if (auto v = validate_preamble_input(p); !v) return v;
    if (auto pre = append_lstf_and_lltf(out, p.n_fft, p.n_subbands, legacy_csd_ns, fft); !pre) {
        return pre;
    }

    auto lsig_sym = p.is_he_eht
                        ? build_he_lsig_symbol(p.lsig_coded, 0, p.n_fft, p.n_cp_long, p.n_subbands,
                                               legacy_csd_ns, fft)
                        : build_legacy_sig_symbol(p.lsig_coded.subspan(0, 48), false, 0, p.n_fft,
                                                  p.n_cp_long, p.n_subbands, legacy_csd_ns, fft);
    if (!lsig_sym) return std::unexpected(lsig_sym.error());
    out.insert(out.end(), lsig_sym->begin(), lsig_sym->end());

    if (p.std == WifiStandard::Dot11n) {
        return append_ht_preamble(out, p, stream_idx, legacy_csd_ns, csd_ns, fft);
    }
    if (p.std == WifiStandard::Dot11ac) {
        return append_vht_preamble(out, p, stream_idx, legacy_csd_ns, csd_ns, fft);
    }
    if (p.std == WifiStandard::Dot11ax) {
        return append_he_preamble(out, p, stream_idx, legacy_csd_ns, csd_ns, fft);
    }
    if (p.std == WifiStandard::Dot11be) {
        return append_eht_preamble(out, p, stream_idx, legacy_csd_ns, csd_ns, fft);
    }
    return {};
}

} // namespace astrolabe::standards::wifi::detail
