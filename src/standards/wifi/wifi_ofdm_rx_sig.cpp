#include "wifi_ofdm_rx_internal.hpp"

#include <astrolabe/core/string_utils.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <vector>

namespace astrolabe::standards::wifi::rx_detail {

using namespace detail;

Result<DetectedPpduFormat> detect_and_decode_sig_headers(
    SyncAndLsigState& sync,
    const ParameterMap& params,
    WifiBandwidth bw_hint,
    std::size_t n_fft,
    dsp::IFftBackend& fft) {
    const std::size_t n_rx = sync.rx_corr.size();
    const int n_sb_hint = static_cast<int>(bw_hint) / 20;
    const std::size_t n_cp_long = n_fft / 4;
    const std::size_t sym_len_long = n_fft + n_cp_long;
    const double leg_norm = static_cast<double>(52 * n_sb_hint);
    const double sig52_norm = static_cast<double>(56 * n_sb_hint);

    std::array<int, 48> leg_data48{};
    std::array<int, 52> sig_data52{};
    {
        std::size_t d48 = 0, d52 = 0;
        for (int k = -28; k <= 28; ++k) {
            if (k == 0 || k == -21 || k == -7 || k == 7 || k == 21) continue;
            sig_data52[d52++] = k;
            if (k >= -26 && k <= 26) leg_data48[d48++] = k;
        }
    }

    auto equalize_48 = [&](std::size_t sym_start) -> Result<std::vector<ComplexF>> {
        std::vector<ComplexF> eq(48, ComplexF{0.0f, 0.0f});
        std::array<float, 48> den{};
        for (std::size_t r = 0; r < n_rx; ++r) {
            auto f = fft_ofdm_symbol(sync.rx_corr[r], sym_start + n_cp_long, n_fft, leg_norm, fft);
            if (!f) return std::unexpected(f.error());
            for (int sb = 0; sb < n_sb_hint; ++sb) {
                const int ck = (2 * sb - (n_sb_hint - 1)) * 32;
                const ComplexF sr_conj = std::conj(subband_rotation(n_sb_hint, sb));
                for (std::size_t i = 0; i < 48; ++i) {
                    const std::size_t b = sc_to_fft_bin(ck + leg_data48[i], n_fft);
                    const ComplexF h = sync.h_leg[r][b];
                    eq[i] += ((*f)[b] * sr_conj) * std::conj(h);
                    den[i] += std::norm(h);
                }
            }
        }
        for (std::size_t i = 0; i < 48; ++i) {
            if (den[i] > 1e-12f) eq[i] /= den[i];
        }
        return eq;
    };

    auto equalize_52 = [&](std::size_t sym_start) -> Result<std::vector<ComplexF>> {
        std::vector<ComplexF> eq(52, ComplexF{0.0f, 0.0f});
        std::array<float, 52> den{};
        for (std::size_t r = 0; r < n_rx; ++r) {
            auto f = fft_ofdm_symbol(sync.rx_corr[r], sym_start + n_cp_long, n_fft, sig52_norm, fft);
            if (!f) return std::unexpected(f.error());
            for (int sb = 0; sb < n_sb_hint; ++sb) {
                const int ck = (2 * sb - (n_sb_hint - 1)) * 32;
                const ComplexF sr_conj = std::conj(subband_rotation(n_sb_hint, sb));
                for (std::size_t i = 0; i < 52; ++i) {
                    const std::size_t b = sc_to_fft_bin(ck + sig_data52[i], n_fft);
                    const ComplexF h = sync.h_leg[r][b];
                    eq[i] += ((*f)[b] * sr_conj) * std::conj(h);
                    den[i] += std::norm(h);
                }
            }
        }
        for (std::size_t i = 0; i < 52; ++i) {
            if (den[i] > 1e-12f) eq[i] /= den[i];
        }
        return eq;
    };

    auto slice_bits = [](const std::vector<ComplexF>& eq, bool qbpsk) {
        const std::size_t n_sd = eq.size();
        std::vector<std::uint8_t> bits(n_sd);
        for (std::size_t i = 0; i < n_sd; ++i) {
            const float v = qbpsk ? eq[i].imag() : eq[i].real();
            bits[i] = (v >= 0.0f) ? 1u : 0u;
        }
        return bcc_deinterleave_symbol(bits, n_sd, 1, 0);
    };

    auto lsig_eq = equalize_48(sync.lsig_start);
    if (!lsig_eq) return std::unexpected(lsig_eq.error());
    const auto lsig_dec = decode_lsig_bits(bcc_viterbi_decode_r12(slice_bits(*lsig_eq, false)));

    DetectedPpduFormat fmt;
    fmt.bw = bw_hint;
    fmt.mcs = lsig_dec.valid ? lsig_dec.rate_idx : 0;
    fmt.sig_crc_ok = lsig_dec.valid;
    fmt.psdu_bytes = lsig_dec.valid ? lsig_dec.length_bytes : 0;
    fmt.data_start = sync.lsig_start + sym_len_long;

    bool has_explicit_std = false;
    if (auto it = params.find("std"); it != params.end()) {
        if (auto p = parse_wifi_standard(it->second); p && *p != WifiStandard::Auto) {
            fmt.std = *p;
            has_explicit_std = true;
        }
    } else if (auto it2 = params.find("mode"); it2 != params.end()) {
        if (auto p = parse_wifi_standard(it2->second); p && *p != WifiStandard::Auto) {
            fmt.std = *p;
            has_explicit_std = true;
        }
    }

    const std::size_t sym1_pos = sync.lsig_start + sym_len_long;
    const std::size_t sym2_pos = sync.lsig_start + 2 * sym_len_long;
    const std::size_t sym3_pos = sync.lsig_start + 3 * sym_len_long;
    const std::size_t sym4_pos = sync.lsig_start + 4 * sym_len_long;
    if (sym2_pos + sym_len_long <= sync.pkt_len &&
        (!has_explicit_std || fmt.std != WifiStandard::Dot11ag)) {
        auto eq1 = equalize_48(sym1_pos);
        auto eq2 = equalize_48(sym2_pos);
        if (eq1 && eq2) {
            auto axis_ratio = [](const std::vector<ComplexF>& v) {
                double re_p = 0.0, im_p = 0.0;
                for (const auto& z : v) {
                    re_p += z.real() * z.real();
                    im_p += z.imag() * z.imag();
                }
                return im_p / std::max(1e-12, re_p);
            };
            double rlsig_num = 0.0, rlsig_e1 = 0.0, rlsig_e2 = 0.0;
            for (std::size_t i = 0; i < 48; ++i) {
                rlsig_num += static_cast<double>((*lsig_eq)[i].real() * (*eq1)[i].real() +
                                                 (*lsig_eq)[i].imag() * (*eq1)[i].imag());
                rlsig_e1 += static_cast<double>(std::norm((*lsig_eq)[i]));
                rlsig_e2 += static_cast<double>(std::norm((*eq1)[i]));
            }
            const double rlsig_corr = rlsig_num / std::sqrt(std::max(1e-18, rlsig_e1 * rlsig_e2));
            const bool sym1_qbpsk = (axis_ratio(*eq1) > 1.5);
            const bool sym2_qbpsk = (axis_ratio(*eq2) > 1.5);

            if (rlsig_corr > 0.85 && sym3_pos + sym_len_long <= sync.pkt_len) {
                // Estimate edge subcarriers k20 = {-28, -27, +27, +28} from L-SIG + RL-SIG
                static constexpr std::array<int, 4> kEdgeK = {-28, -27, 27, 28};
                static constexpr std::array<float, 4> kEdgeVal = {-1.0f, -1.0f, -1.0f, +1.0f};
                for (std::size_t r = 0; r < n_rx; ++r) {
                    auto fl0 = fft_ofdm_symbol(sync.rx_corr[r], sync.lsig_start + n_cp_long, n_fft,
                                               sig52_norm, fft);
                    auto fl1 = fft_ofdm_symbol(sync.rx_corr[r], sym1_pos + n_cp_long, n_fft,
                                               sig52_norm, fft);
                    if (!fl0 || !fl1) continue;
                    for (int sb = 0; sb < n_sb_hint; ++sb) {
                        const int ck = (2 * sb - (n_sb_hint - 1)) * 32;
                        const ComplexF sr_conj = std::conj(subband_rotation(n_sb_hint, sb));
                        for (std::size_t e = 0; e < 4; ++e) {
                            const std::size_t b = sc_to_fft_bin(ck + kEdgeK[e], n_fft);
                            const ComplexF h_edge =
                                0.5f * ((*fl0)[b] + (*fl1)[b]) * (kEdgeVal[e] * sr_conj);
                            if (std::norm(h_edge) > 1e-12f) {
                                sync.h_leg[r][b] = h_edge;
                            } else {
                                const int nb_k = (kEdgeK[e] < 0) ? -26 : 26;
                                sync.h_leg[r][b] = sync.h_leg[r][sc_to_fft_bin(ck + nb_k, n_fft)];
                            }
                        }
                    }
                }

                auto s52_1 = equalize_52(sym2_pos);
                auto s52_2 = equalize_52(sym3_pos);
                if (s52_1 && s52_2) {
                    std::vector<std::uint8_t> sig104 = slice_bits(*s52_1, false);
                    auto b2 = slice_bits(*s52_2, false);
                    sig104.insert(sig104.end(), b2.begin(), b2.end());
                    const auto dec52 = bcc_viterbi_decode_r12(sig104);

                    // IEEE 802.11be §36.3.12.5: (L_LENGTH % 3) == 0 -> U-SIG + EHT-SIG;
                    // IEEE 802.11ax §27.3.11.5: (L_LENGTH % 3) == 1 (HE SU/TB) or 2 (HE MU).
                    const bool is_eht_lsig = lsig_dec.valid && ((lsig_dec.length_bytes % 3) == 0);
                    const bool is_he_mu_lsig = lsig_dec.valid && ((lsig_dec.length_bytes % 3) == 2);
                    if (is_eht_lsig && sym4_pos + sym_len_long <= sync.pkt_len) {
                        const auto usig = decode_usig_bits(dec52);
                        if (usig.valid &&
                            sym4_pos + (usig.num_eht_sig_syms + 1) * sym_len_long <= sync.pkt_len) {
                            std::vector<std::uint8_t> eht_coded;
                            eht_coded.reserve(usig.num_eht_sig_syms * 52);
                            bool all_eq_ok = true;
                            for (std::size_t m = 0; m < usig.num_eht_sig_syms; ++m) {
                                auto es_eq = equalize_52(sym4_pos + m * sym_len_long);
                                if (!es_eq) {
                                    all_eq_ok = false;
                                    break;
                                }
                                auto sb = slice_bits(*es_eq, false);
                                eht_coded.insert(eht_coded.end(), sb.begin(), sb.end());
                            }
                            if (all_eq_ok) {
                                const auto eht_dec =
                                    decode_ehtsig_coded_bits(usig.bw, eht_coded, usig.ppdu_type);
                                if (eht_dec.valid) {
                                    fmt.std = WifiStandard::Dot11be;
                                    fmt.bw = usig.bw;
                                    fmt.mcs = eht_dec.mcs;
                                    fmt.n_sts = eht_dec.n_sts;
                                    fmt.gi_code = eht_dec.gi_code;
                                    fmt.ltf_mult = eht_dec.ltf_mult;
                                    fmt.ldpc = eht_dec.ldpc;
                                    fmt.ldpc_extra_sym = eht_dec.ldpc_extra_sym;
                                    fmt.pre_fec_factor = eht_dec.pre_fec_factor;
                                    fmt.extra_sig_syms = usig.num_eht_sig_syms;
                                    fmt.ru_tones = eht_dec.ru_tones;
                                    fmt.ru_idx = eht_dec.ru_index;
                                    fmt.psdu_bytes = 0; // A-MPDU subframe delimiter mode
                                    const std::size_t n_ltf =
                                        (fmt.n_sts == 1) ? 1 : (fmt.n_sts == 2 ? 2 : 4);
                                    fmt.expected_data_syms = recover_ppdu_num_data_syms(
                                        WifiStandard::Dot11be, lsig_dec.length_bytes, n_ltf, false,
                                        false, fmt.gi_code, usig.num_eht_sig_syms, false,
                                        fmt.ltf_mult);
                                    fmt.sig_crc_ok = lsig_dec.valid && usig.valid && eht_dec.valid;
                                    fmt.xltf_start = sync.lsig_start +
                                                     (5 + usig.num_eht_sig_syms) * sym_len_long;
                                }
                            }
                        }
                    }
                    if (fmt.xltf_start == 0) {
                        const auto he = decode_hesiga_bits(dec52, is_he_mu_lsig);
                        if (he.valid && he.is_mu &&
                            sym4_pos + (he.num_sigb_syms + 1) * sym_len_long <= sync.pkt_len) {
                            std::vector<std::uint8_t> sigb_coded;
                            sigb_coded.reserve(he.num_sigb_syms * 52);
                            bool all_eq_ok = true;
                            for (std::size_t m = 0; m < he.num_sigb_syms; ++m) {
                                auto sb_eq = equalize_52(sym4_pos + m * sym_len_long);
                                if (!sb_eq) {
                                    all_eq_ok = false;
                                    break;
                                }
                                auto sb = slice_bits(*sb_eq, false);
                                sigb_coded.insert(sigb_coded.end(), sb.begin(), sb.end());
                            }
                            if (all_eq_ok) {
                                const auto sigb = decode_hesigb_coded_bits(he.bw, sigb_coded);
                                if (sigb.valid) {
                                    fmt.std = WifiStandard::Dot11ax;
                                    fmt.bw = he.bw;
                                    fmt.mcs = sigb.mcs;
                                    fmt.n_sts = sigb.n_sts;
                                    fmt.gi_code = he.gi_code;
                                    fmt.ltf_mult = he.ltf_mult;
                                    fmt.ldpc = sigb.ldpc;
                                    fmt.ldpc_extra_sym = he.ldpc_extra_sym;
                                    fmt.pre_fec_factor = he.pre_fec_factor;
                                    fmt.extra_sig_syms = he.num_sigb_syms;
                                    fmt.ru_tones = sigb.ru_tones;
                                    fmt.ru_idx = sigb.ru_index;
                                    fmt.psdu_bytes = 0;
                                    const std::size_t n_ltf =
                                        (fmt.n_sts == 1) ? 1 : (fmt.n_sts == 2 ? 2 : 4);
                                    fmt.expected_data_syms = recover_ppdu_num_data_syms(
                                        WifiStandard::Dot11ax, lsig_dec.length_bytes, n_ltf, false,
                                        false, fmt.gi_code, he.num_sigb_syms, true, fmt.ltf_mult);
                                    fmt.sig_crc_ok = lsig_dec.valid && he.valid && sigb.valid;
                                    fmt.xltf_start =
                                        sync.lsig_start + (5 + he.num_sigb_syms) * sym_len_long;
                                }
                            }
                        } else if (he.valid && !he.is_mu) {
                            fmt.std = WifiStandard::Dot11ax;
                            fmt.bw = he.bw;
                            fmt.psdu_bytes = 0;
                            if (he.is_tb) {
                                // IEEE Table 27-22 HE TB PPDU: read Trigger parameters from WIFI:CONF
                                fmt.is_he_tb = true;
                                fmt.mcs = 0;
                                fmt.n_sts = 1;
                                fmt.gi_code = 1;
                                fmt.ldpc = true;
                                fmt.pre_fec_factor = 4;
                                fmt.ru_tones = 26;
                                fmt.ru_idx = 0;
                                if (auto it = params.find("mcs"); it != params.end()) {
                                    if (auto v = parse_int(it->second)) fmt.mcs = *v;
                                }
                                if (auto it = params.find("nss"); it != params.end()) {
                                    if (auto v = parse_size(it->second)) {
                                        fmt.n_sts = std::clamp<std::size_t>(*v, 1, 4);
                                    }
                                }
                                if (auto it = params.find("gi"); it != params.end()) {
                                    if (it->second == "0.8") fmt.gi_code = 0;
                                    else if (it->second == "3.2") fmt.gi_code = 2;
                                    else fmt.gi_code = 1;
                                }
                                fmt.ltf_mult = (fmt.gi_code == 2) ? 4 : 2;
                                if (auto it = params.find("ltf"); it != params.end()) {
                                    if (it->second == "1" && fmt.gi_code == 0) fmt.ltf_mult = 1;
                                    else if (it->second == "4" && fmt.gi_code != 1) fmt.ltf_mult = 4;
                                }
                                if (auto it = params.find("coding"); it != params.end()) {
                                    fmt.ldpc = (to_upper(it->second) == "LDPC");
                                }
                                if (auto it = params.find("ru"); it != params.end()) {
                                    if (auto v = parse_int(it->second)) fmt.ru_tones = *v;
                                }
                                if (auto it = params.find("ru_idx"); it != params.end()) {
                                    if (auto v = parse_int(it->second)) fmt.ru_idx = *v;
                                }
                                const std::size_t n_ltf =
                                    (fmt.n_sts == 1) ? 1 : (fmt.n_sts == 2 ? 2 : 4);
                                fmt.expected_data_syms = recover_ppdu_num_data_syms(
                                    WifiStandard::Dot11ax, lsig_dec.length_bytes, n_ltf, false,
                                    false, fmt.gi_code, 1, false, fmt.ltf_mult);
                                fmt.sig_crc_ok = lsig_dec.valid && he.valid;
                                fmt.xltf_start = sync.lsig_start + 6 * sym_len_long;
                            } else {
                                fmt.mcs = he.mcs;
                                fmt.n_sts = he.n_sts;
                                fmt.gi_code = he.gi_code;
                                fmt.ltf_mult = he.ltf_mult;
                                fmt.ldpc = he.ldpc;
                                fmt.ldpc_extra_sym = he.ldpc_extra_sym;
                                fmt.pre_fec_factor = he.pre_fec_factor;
                                const std::size_t n_ltf =
                                    (fmt.n_sts == 1) ? 1 : (fmt.n_sts == 2 ? 2 : 4);
                                fmt.expected_data_syms = recover_ppdu_num_data_syms(
                                    WifiStandard::Dot11ax, lsig_dec.length_bytes, n_ltf, false,
                                    false, fmt.gi_code, 0, false, fmt.ltf_mult);
                                fmt.sig_crc_ok = lsig_dec.valid && he.valid;
                                fmt.xltf_start = sync.lsig_start + 5 * sym_len_long;
                            }
                        }
                    }
                }
            } else if (sym1_qbpsk && sym2_qbpsk) {
                std::vector<std::uint8_t> htsig96 = slice_bits(*eq1, true);
                auto b2 = slice_bits(*eq2, true);
                htsig96.insert(htsig96.end(), b2.begin(), b2.end());
                const auto ht = decode_htsig_bits(bcc_viterbi_decode_r12(htsig96));
                if (ht.valid) {
                    fmt.std = WifiStandard::Dot11n;
                    fmt.bw = ht.bw;
                    fmt.mcs = ht.mcs;
                    fmt.n_sts = ht.n_sts;
                    fmt.short_gi = ht.short_gi;
                    fmt.ldpc = ht.ldpc;
                    fmt.psdu_bytes = ht.ht_length;
                    const std::size_t n_ltf = (fmt.n_sts == 1) ? 1 : (fmt.n_sts == 2 ? 2 : 4);
                    if (lsig_dec.valid) {
                        fmt.expected_data_syms = recover_ppdu_num_data_syms(
                            WifiStandard::Dot11n, lsig_dec.length_bytes, n_ltf, fmt.short_gi, false,
                            0);
                    }
                    fmt.sig_crc_ok = lsig_dec.valid && ht.valid;
                    fmt.xltf_start = sync.lsig_start + 4 * sym_len_long;
                    fmt.data_start = fmt.xltf_start + n_ltf * sym_len_long;
                }
            } else if (!sym1_qbpsk && sym2_qbpsk) {
                std::vector<std::uint8_t> vht96 = slice_bits(*eq1, false);
                auto b2 = slice_bits(*eq2, true);
                vht96.insert(vht96.end(), b2.begin(), b2.end());
                const auto vht = decode_vhtsiga_bits(bcc_viterbi_decode_r12(vht96));
                if (vht.valid) {
                    fmt.std = WifiStandard::Dot11ac;
                    fmt.bw = vht.bw;
                    fmt.mcs = vht.mcs;
                    fmt.n_sts = vht.n_sts;
                    fmt.short_gi = vht.short_gi;
                    fmt.ldpc = vht.ldpc;
                    fmt.ldpc_extra_sym = vht.ldpc_extra_sym;
                    fmt.pre_fec_factor = 4;
                    fmt.psdu_bytes = 0; // A-MPDU subframe delimiter mode
                    const std::size_t n_ltf = (fmt.n_sts == 1) ? 1 : (fmt.n_sts == 2 ? 2 : 4);
                    if (lsig_dec.valid) {
                        fmt.expected_data_syms = recover_ppdu_num_data_syms(
                            WifiStandard::Dot11ac, lsig_dec.length_bytes, n_ltf, fmt.short_gi,
                            vht.sgi_disambig, 0);
                    }
                    fmt.sig_crc_ok = lsig_dec.valid && vht.valid;
                    fmt.xltf_start = sync.lsig_start + 4 * sym_len_long;
                    fmt.data_start = fmt.xltf_start + (n_ltf + 1) * sym_len_long;
                }
            }
        }
    }
    if (fmt.std == WifiStandard::Dot11ag && fmt.sig_crc_ok && fmt.psdu_bytes > 0) {
        static constexpr std::array<std::size_t, 8> kLegacyNdbps{{24, 36, 48, 72, 96, 144, 192, 216}};
        const std::size_t n_dbps = kLegacyNdbps[static_cast<std::size_t>(std::clamp(fmt.mcs, 0, 7))];
        fmt.expected_data_syms = std::max<std::size_t>(1, (16 + 8 * fmt.psdu_bytes + 6 + n_dbps - 1) / n_dbps);
    }
    return fmt;
}

} // namespace astrolabe::standards::wifi::rx_detail
