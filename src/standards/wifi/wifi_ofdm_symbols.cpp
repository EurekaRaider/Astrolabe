#include "wifi_ofdm_internal.hpp"
#include "wifi_phy_tables.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <numbers>

namespace astrolabe::standards::wifi::detail {

namespace {

float ht_mimo_pilot_psi(std::size_t n_pilots,
                        std::size_t n_sts,
                        std::size_t stream_idx,
                        std::size_t cyc_idx) noexcept {
    // IEEE Std 802.11-2020 Table 19-19 (20 MHz, N_SP=4) & Table 19-20 (40 MHz, N_SP=6)
    const std::size_t s = std::min<std::size_t>(stream_idx, 3);
    if (n_pilots == 4) {
        static constexpr float kHt20Nsts2[2][4] = {
            { 1.0f,  1.0f, -1.0f, -1.0f},
            { 1.0f, -1.0f, -1.0f,  1.0f},
        };
        static constexpr float kHt20Nsts3[3][4] = {
            { 1.0f,  1.0f, -1.0f, -1.0f},
            { 1.0f, -1.0f,  1.0f, -1.0f},
            {-1.0f,  1.0f,  1.0f, -1.0f},
        };
        static constexpr float kHt20Nsts4[4][4] = {
            { 1.0f,  1.0f,  1.0f, -1.0f},
            { 1.0f,  1.0f, -1.0f,  1.0f},
            { 1.0f, -1.0f,  1.0f,  1.0f},
            {-1.0f,  1.0f,  1.0f,  1.0f},
        };
        const std::size_t m = cyc_idx % 4;
        if (n_sts == 2) return kHt20Nsts2[s % 2][m];
        if (n_sts == 3) return kHt20Nsts3[s % 3][m];
        return kHt20Nsts4[s][m];
    }
    static constexpr float kHt40Mimo[4][6] = {
        { 1.0f,  1.0f, -1.0f, -1.0f, -1.0f, -1.0f},
        { 1.0f,  1.0f,  1.0f, -1.0f,  1.0f,  1.0f},
        { 1.0f, -1.0f,  1.0f, -1.0f, -1.0f,  1.0f},
        {-1.0f,  1.0f,  1.0f,  1.0f, -1.0f, -1.0f},
    };
    return kHt40Mimo[s][cyc_idx % 6];
}

Result<std::vector<ComplexF>> build_ht_vht_stf_symbol(std::size_t n_fft_sig,
                                                      std::size_t n_cp_sig,
                                                      int n_subbands,
                                                      double csd_ns,
                                                      dsp::IFftBackend& fft) {
    std::vector<ComplexF> bins(n_fft_sig, ComplexF{0.0f, 0.0f});
    for (int sb = 0; sb < n_subbands; ++sb) {
        const int ck = (2 * sb - (n_subbands - 1)) * 32;
        const ComplexF sr = subband_rotation(n_subbands, sb);
        for (int k20 = -24; k20 <= 24; k20 += 4) {
            const ComplexF t = ieee_lstf_20m_tone(k20);
            if (t == ComplexF{0.0f, 0.0f}) continue;
            const int k = ck + k20;
            bins[sc_to_fft_bin(k, n_fft_sig)] = apply_csd_tone(t * sr, k, csd_ns);
        }
    }
    return build_ofdm_symbol(bins, n_cp_sig, static_cast<double>(52 * n_subbands), fft);
}

Result<std::vector<ComplexF>> build_he_eht_stf_symbol(std::size_t n_fft_sig,
                                                      std::size_t n_cp_sig,
                                                      int n_subbands,
                                                      double csd_ns,
                                                      dsp::IFftBackend& fft) {
    // IEEE 802.11ax-2021 §27.3.11.9 Eq. 27-61 / 802.11be §36.3.12.10:
    // 256-pt FFT per 20 MHz HESTF sequence at every 16th tone (±16..±112, 0.8 us periodicity),
    // truncated to 4.0 us (5 * 0.8 us = n_fft_sig + n_cp_sig samples).
    static constexpr std::array<int, 14> kHeStfTones = {
        -112, -96, -80, -64, -48, -32, -16, 16, 32, 48, 64, 80, 96, 112
    };
    static constexpr std::array<float, 14> kHeStfSigns = {
        -1.0f, -1.0f, -1.0f, +1.0f, +1.0f, +1.0f, -1.0f,
        -1.0f, +1.0f, +1.0f, -1.0f, +1.0f, -1.0f, +1.0f
    };
    constexpr float kInvSqrt2 = 0.70710678118f;
    const std::size_t n_fft_he = n_fft_sig * 4;
    std::vector<ComplexF> bins(n_fft_he, ComplexF{0.0f, 0.0f});
    for (int sb = 0; sb < n_subbands; ++sb) {
        const int ck256 = (2 * sb - (n_subbands - 1)) * 128;
        const ComplexF sr = subband_rotation(n_subbands, sb);
        for (std::size_t idx = 0; idx < kHeStfTones.size(); ++idx) {
            const float sgn = kHeStfSigns[idx] * kInvSqrt2;
            const int k = ck256 + kHeStfTones[idx];
            bins[sc_to_fft_bin(k, n_fft_he)] =
                apply_csd_tone(ComplexF(sgn, sgn) * sr, k, csd_ns, 78.125e3);
        }
    }
    std::vector<ComplexF> td(n_fft_he);
    if (auto r = fft.inverse(bins, td); !r) return std::unexpected(r.error());
    const float sc =
        static_cast<float>(static_cast<double>(n_fft_he) / std::sqrt(14.0 * n_subbands));
    const std::size_t out_len = n_fft_sig + n_cp_sig;
    std::vector<ComplexF> out(out_len);
    for (std::size_t i = 0; i < out_len; ++i) {
        out[i] = td[i % n_fft_he] * sc;
    }
    return out;
}

} // namespace

float pilot_base_sign(WifiBandwidth bw, std::size_t pilot_idx, std::size_t sym_idx) noexcept {
    const float p_seq = ieee_pilot_polarity(sym_idx);
    if (bw == WifiBandwidth::Bw20) {
        static constexpr float kBase4[4] = {1.0f, 1.0f, 1.0f, -1.0f};
        return p_seq * kBase4[pilot_idx % 4];
    }
    if (bw == WifiBandwidth::Bw40) {
        static constexpr float kBase6[6] = {1.0f, 1.0f, 1.0f, -1.0f, -1.0f, 1.0f};
        return p_seq * kBase6[pilot_idx % 6];
    }
    static constexpr float kBase8[8] = {1.0f, 1.0f, 1.0f, -1.0f, -1.0f, 1.0f, -1.0f, 1.0f};
    return p_seq * kBase8[pilot_idx % 8];
}

float ieee_data_pilot_sign(WifiStandard std,
                           std::size_t n_pilots,
                           std::size_t data_sym_idx,
                           std::size_t pilot_idx,
                           std::size_t pilot_sym_offset,
                           std::size_t n_sts,
                           std::size_t stream_idx) noexcept {
    const float p_seq = ieee_pilot_polarity(pilot_sym_offset + data_sym_idx);
    static constexpr float kPsi2[2] = {1.0f, -1.0f};
    static constexpr float kPsi4[4] = {1.0f, 1.0f, 1.0f, -1.0f};
    static constexpr float kPsi6[6] = {1.0f, 1.0f, 1.0f, -1.0f, -1.0f, 1.0f};
    static constexpr float kPsi8[8] = {1.0f, 1.0f, 1.0f, -1.0f, -1.0f, 1.0f, -1.0f, 1.0f};

    if (std == WifiStandard::Dot11ag) {
        return p_seq * kPsi4[pilot_idx % 4];
    }
    if (std == WifiStandard::Dot11n && n_sts > 1 && (n_pilots == 4 || n_pilots == 6)) {
        return p_seq * ht_mimo_pilot_psi(n_pilots, n_sts, stream_idx, data_sym_idx + pilot_idx);
    }
    if (n_pilots == 2) return p_seq * kPsi2[(data_sym_idx + pilot_idx) % 2];
    if (n_pilots == 4) return p_seq * kPsi4[(data_sym_idx + pilot_idx) % 4];
    if (n_pilots == 6) return p_seq * kPsi6[(data_sym_idx + pilot_idx) % 6];
    return p_seq * kPsi8[(data_sym_idx + (pilot_idx % 8)) % 8];
}

ComplexF subband_rotation(int n_subbands, int sb_idx) noexcept {
    // IEEE 802.11ac-2013 §21.3.7.2 Eq. (21-10..21-12) & P802.11be §36.3.12.2 Eq. (36-15):
    // 20M: [1]; 40M: [1, +j]; 80M: [1, -1, -1, -1];
    // 160M: [1, -1, -1, -1, 1, -1, -1, -1]; 320M: [gamma_160, -gamma_160].
    if (n_subbands <= 1) return ComplexF{1.0f, 0.0f};
    if (n_subbands == 2) {
        return (sb_idx == 0) ? ComplexF{1.0f, 0.0f} : ComplexF{0.0f, 1.0f};
    }
    if (n_subbands == 4) {
        return (sb_idx == 0) ? ComplexF{1.0f, 0.0f} : ComplexF{-1.0f, 0.0f};
    }
    const int sb8 = ((sb_idx % 8) + 8) % 8;
    const float g160 = (sb8 == 0 || sb8 == 4) ? 1.0f : -1.0f;
    if (n_subbands == 8) {
        return ComplexF{g160, 0.0f};
    }
    return ComplexF{(sb_idx < 8) ? g160 : -g160, 0.0f};
}

ComplexF ht_vht_subband_gamma(WifiStandard std, WifiBandwidth bw, int k) noexcept {
    // IEEE Std 802.11-2020 §19.3.11.8 (HT 40M) & §21.3.7.2/21.3.10.10 (VHT 40/80/160M):
    // HT/VHT-LTF, VHT-SIG-B, and HT/VHT-Data carry per-20 MHz subband phase rotation gamma_k.
    if ((std != WifiStandard::Dot11n && std != WifiStandard::Dot11ac) ||
        bw == WifiBandwidth::Bw20) {
        return ComplexF{1.0f, 0.0f};
    }
    const int n_sb = static_cast<int>(bw) / 20;
    const int shifted = k + 32 * n_sb;
    const int sb = std::clamp((shifted >= 0) ? (shifted / 64) : 0, 0, n_sb - 1);
    return subband_rotation(n_sb, sb);
}

ComplexF apply_csd_tone(ComplexF tone, int k, double csd_ns, double df_hz) noexcept {
    if (std::abs(csd_ns) < 1.0e-9) return tone;
    const double ph_rad =
        -2.0 * std::numbers::pi * static_cast<double>(k) * df_hz * (csd_ns * 1.0e-9);
    return tone * ComplexF(static_cast<float>(std::cos(ph_rad)),
                           static_cast<float>(std::sin(ph_rad)));
}

Result<void> append_ofdm_symbol_from_bins(std::span<const ComplexF> freq_bins,
                                          std::size_t n_cp,
                                          double active_count_norm,
                                          std::vector<ComplexF>& td_scratch,
                                          std::vector<ComplexF>& out,
                                          dsp::IFftBackend& fft) {
    const std::size_t n_fft = freq_bins.size();
    td_scratch.resize(n_fft);
    if (auto r = fft.inverse(freq_bins, td_scratch); !r) {
        return std::unexpected(r.error());
    }
    const float scale =
        static_cast<float>(static_cast<double>(n_fft) / std::sqrt(std::max(1.0, active_count_norm)));
    for (auto& s : td_scratch) s *= scale;

    out.insert(out.end(),
               td_scratch.end() - static_cast<std::ptrdiff_t>(n_cp),
               td_scratch.end());
    out.insert(out.end(), td_scratch.begin(), td_scratch.end());
    return {};
}

Result<std::vector<ComplexF>> build_ofdm_symbol(std::span<const ComplexF> freq_bins,
                                                std::size_t n_cp,
                                                double active_count_norm,
                                                dsp::IFftBackend& fft) {
    std::vector<ComplexF> td_scratch;
    std::vector<ComplexF> sym;
    sym.reserve(n_cp + freq_bins.size());
    if (auto r = append_ofdm_symbol_from_bins(freq_bins, n_cp, active_count_norm, td_scratch, sym,
                                              fft);
        !r) {
        return std::unexpected(r.error());
    }
    return sym;
}

Result<std::vector<ComplexF>> build_lltf_single_symbol(std::size_t n_fft,
                                                       int n_subbands,
                                                       double csd_ns,
                                                       dsp::IFftBackend& fft) {
    std::vector<ComplexF> bins(n_fft, ComplexF{0.0f, 0.0f});
    for (int sb = 0; sb < n_subbands; ++sb) {
        const int center_k = (2 * sb - (n_subbands - 1)) * 32;
        const ComplexF sb_rot = subband_rotation(n_subbands, sb);
        for (int k20 = -26; k20 <= 26; ++k20) {
            const float v = ieee_lltf_20m_tone(k20);
            if (v == 0.0f) continue;
            const int k = center_k + k20;
            bins[sc_to_fft_bin(k, n_fft)] = apply_csd_tone(ComplexF(v, 0.0f) * sb_rot, k, csd_ns);
        }
    }
    std::vector<ComplexF> td(n_fft);
    if (auto r = fft.inverse(bins, td); !r) return std::unexpected(r.error());
    const float sc = static_cast<float>(static_cast<double>(n_fft) / std::sqrt(52.0 * n_subbands));
    for (auto& s : td) s *= sc;
    return td;
}

Result<std::vector<ComplexF>> build_legacy_sig_symbol(
    std::span<const std::uint8_t> coded_48bits,
    bool qbpsk_rotate,
    std::size_t sym_pilot_idx,
    std::size_t n_fft,
    std::size_t n_cp,
    int n_subbands,
    double csd_ns,
    dsp::IFftBackend& fft) {
    static constexpr std::array<int, 4> kPilots = {-21, -7, 7, 21};
    std::array<int, 48> data48{};
    std::size_t di = 0;
    for (int k = -26; k <= 26; ++k) {
        if (k == 0 || k == -21 || k == -7 || k == 7 || k == 21) continue;
        data48[di++] = k;
    }

    const auto interleaved = bcc_interleave_symbol(coded_48bits, 48, 1, 0);
    std::vector<ComplexF> bins(n_fft, ComplexF{0.0f, 0.0f});
    const ComplexF rot_mod = qbpsk_rotate ? ComplexF{0.0f, 1.0f} : ComplexF{1.0f, 0.0f};

    for (int sb = 0; sb < n_subbands; ++sb) {
        const int center_k = (2 * sb - (n_subbands - 1)) * 32;
        const ComplexF sb_rot = subband_rotation(n_subbands, sb);
        for (std::size_t i = 0; i < 48; ++i) {
            const float bit_val = (interleaved[i] & 1u) ? 1.0f : -1.0f;
            const int k = center_k + data48[i];
            bins[sc_to_fft_bin(k, n_fft)] =
                apply_csd_tone(ComplexF(bit_val, 0.0f) * rot_mod * sb_rot, k, csd_ns);
        }
        for (std::size_t p = 0; p < 4; ++p) {
            const float pval = pilot_base_sign(WifiBandwidth::Bw20, p, sym_pilot_idx);
            const int k = center_k + kPilots[p];
            bins[sc_to_fft_bin(k, n_fft)] = apply_csd_tone(ComplexF(pval, 0.0f) * sb_rot, k, csd_ns);
        }
    }
    return build_ofdm_symbol(bins, n_cp, static_cast<double>(52 * n_subbands), fft);
}

Result<std::vector<ComplexF>> build_dual_cc_sig52_symbol(
    std::span<const std::uint8_t> cc1_coded_52bits,
    std::span<const std::uint8_t> cc2_coded_52bits,
    std::size_t sym_pilot_idx,
    std::size_t n_fft,
    std::size_t n_cp,
    int n_subbands,
    double csd_ns,
    dsp::IFftBackend& fft) {
    static constexpr std::array<int, 4> kPilots = {-21, -7, 7, 21};
    std::array<int, 52> data52{};
    std::size_t di = 0;
    for (int k = -28; k <= 28; ++k) {
        if (k == 0 || k == -21 || k == -7 || k == 7 || k == 21) continue;
        data52[di++] = k;
    }

    const auto intl_cc1 = bcc_interleave_symbol(cc1_coded_52bits, 52, 1, 0);
    const auto intl_cc2 = bcc_interleave_symbol(cc2_coded_52bits, 52, 1, 0);
    std::vector<ComplexF> bins(n_fft, ComplexF{0.0f, 0.0f});
    for (int sb = 0; sb < n_subbands; ++sb) {
        const auto& interleaved = ((sb & 1) == 0) ? intl_cc1 : intl_cc2;
        const int center_k = (2 * sb - (n_subbands - 1)) * 32;
        const ComplexF sb_rot = subband_rotation(n_subbands, sb);
        for (std::size_t i = 0; i < 52; ++i) {
            const float bit_val = (interleaved[i] & 1u) ? 1.0f : -1.0f;
            const int k = center_k + data52[i];
            bins[sc_to_fft_bin(k, n_fft)] =
                apply_csd_tone(ComplexF(bit_val, 0.0f) * sb_rot, k, csd_ns);
        }
        for (std::size_t p = 0; p < 4; ++p) {
            const float pval = pilot_base_sign(WifiBandwidth::Bw20, p, sym_pilot_idx);
            const int k = center_k + kPilots[p];
            bins[sc_to_fft_bin(k, n_fft)] =
                apply_csd_tone(ComplexF(pval, 0.0f) * sb_rot, k, csd_ns);
        }
    }
    return build_ofdm_symbol(bins, n_cp, static_cast<double>(56 * n_subbands), fft);
}

Result<std::vector<ComplexF>> build_sig52_symbol(
    std::span<const std::uint8_t> coded_52bits,
    std::size_t sym_pilot_idx,
    std::size_t n_fft,
    std::size_t n_cp,
    int n_subbands,
    double csd_ns,
    dsp::IFftBackend& fft) {
    return build_dual_cc_sig52_symbol(coded_52bits, coded_52bits, sym_pilot_idx, n_fft, n_cp,
                                      n_subbands, csd_ns, fft);
}

Result<std::vector<ComplexF>> build_xstf_symbol(bool is_he_eht,
                                                std::size_t n_fft_sig,
                                                std::size_t n_cp_sig,
                                                int n_subbands,
                                                double csd_ns,
                                                dsp::IFftBackend& fft) {
    if (!is_he_eht) {
        return build_ht_vht_stf_symbol(n_fft_sig, n_cp_sig, n_subbands, csd_ns, fft);
    }
    return build_he_eht_stf_symbol(n_fft_sig, n_cp_sig, n_subbands, csd_ns, fft);
}

Result<std::vector<ComplexF>> fft_ofdm_symbol(std::span<const ComplexF> ch_iq,
                                              std::size_t fft_start,
                                              std::size_t n_fft,
                                              double active_count_norm,
                                              dsp::IFftBackend& fft) {
    if (fft_start + n_fft > ch_iq.size()) {
        return make_error(ErrorCode::InvalidArgument, "OFDM symbol exceeds burst length");
    }
    std::vector<ComplexF> out(n_fft);
    if (auto r = fft.forward(ch_iq.subspan(fft_start, n_fft), out); !r) {
        return std::unexpected(r.error());
    }
    const float inv_scale =
        static_cast<float>(std::sqrt(std::max(1.0, active_count_norm)) / static_cast<double>(n_fft));
    for (auto& v : out) v *= inv_scale;
    return out;
}

} // namespace astrolabe::standards::wifi::detail
