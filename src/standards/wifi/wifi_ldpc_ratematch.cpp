#include "wifi_ldpc_internal.hpp"

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <utility>
#include <vector>

namespace astrolabe::standards::wifi {

namespace {

void rate_fraction(WifiCodeRate rate, std::size_t& r_num, std::size_t& r_den) noexcept {
    switch (rate) {
    case WifiCodeRate::R1_2: r_num = 1; r_den = 2; return;
    case WifiCodeRate::R2_3: r_num = 2; r_den = 3; return;
    case WifiCodeRate::R3_4: r_num = 3; r_den = 4; return;
    case WifiCodeRate::R5_6: r_num = 5; r_den = 6; return;
    }
    r_num = 1;
    r_den = 2;
}

std::size_t lookup_nsd_short(std::size_t n_sd, bool is_he_eht) noexcept {
    if (!is_he_eht) {
        return std::max<std::size_t>(1, n_sd / 4);
    }
    // IEEE Std 802.11ax-2021 Table 27-33 / 802.11be Table 36-41: N_SD,short
    static constexpr std::array<std::pair<std::size_t, std::size_t>, 8> kShortTable{{
        {24, 6}, {48, 12}, {102, 24}, {234, 60}, {468, 120}, {980, 240}, {1960, 480}, {3920, 960},
    }};
    for (const auto& [sd, sh] : kShortTable) {
        if (n_sd == sd) return sh;
    }
    return std::max<std::size_t>(1, n_sd / 4);
}

void select_ldpc_cw_and_len(LdpcRateMatchParams& p,
                            std::size_t r_num,
                            std::size_t r_den) noexcept {
    const std::size_t m_num = r_den - r_num;
    if (p.n_avbits <= 648) {
        p.n_cw = 1;
        p.l_ldpc = (p.n_avbits * r_den >= p.n_pld * r_den + 912 * m_num) ? 1296 : 648;
    } else if (p.n_avbits <= 1296) {
        p.n_cw = 1;
        p.l_ldpc = (p.n_avbits * r_den >= p.n_pld * r_den + 1464 * m_num) ? 1944 : 1296;
    } else if (p.n_avbits <= 1944) {
        p.n_cw = 1;
        p.l_ldpc = 1944;
    } else if (p.n_avbits <= 2592) {
        p.n_cw = 2;
        p.l_ldpc = (p.n_avbits * r_den >= p.n_pld * r_den + 2916 * m_num) ? 1944 : 1296;
    } else {
        p.l_ldpc = 1944;
        const std::size_t k_1944 = (1944 * r_num) / r_den;
        p.n_cw = (p.n_pld + k_1944 - 1) / k_1944;
    }
}

void apply_ldpc_extra_segment(LdpcRateMatchParams& p,
                              int a0,
                              bool has_short_seg,
                              std::size_t n_cbps_short) noexcept {
    p.ldpc_extra_sym = true;
    if (!has_short_seg) {
        p.n_avbits += p.n_cbps;
        p.num_data_syms = p.n_sym_init + 1;
        p.pre_fec_factor_final = 4;
        return;
    }
    // IEEE Std 802.11ax-2021 §27.3.12.5.2 Eq. (27-80) & (27-81): increment pre-FEC factor
    // a: 1 -> 2 -> 3 -> 4 before allocating an additional OFDM symbol (4 -> 1).
    if (a0 < 3) {
        p.pre_fec_factor_final = a0 + 1;
        p.num_data_syms = p.n_sym_init;
        p.n_avbits = (p.n_sym_init - 1) * p.n_cbps +
                     static_cast<std::size_t>(p.pre_fec_factor_final) * n_cbps_short;
    } else if (a0 == 3) {
        p.pre_fec_factor_final = 4;
        p.num_data_syms = p.n_sym_init;
        p.n_avbits = p.n_sym_init * p.n_cbps;
    } else {
        p.pre_fec_factor_final = 1;
        p.num_data_syms = p.n_sym_init + 1;
        p.n_avbits = p.n_sym_init * p.n_cbps + n_cbps_short;
    }
}

} // namespace

std::size_t lookup_he_eht_ncbps_short(std::size_t n_sd,
                                      std::size_t n_bpsc,
                                      std::size_t n_sts) noexcept {
    const std::size_t n_sd_sh = lookup_nsd_short(n_sd, true);
    return std::max<std::size_t>(1, n_sd_sh * std::max<std::size_t>(1, n_bpsc) *
                                        std::max<std::size_t>(1, n_sts));
}

std::size_t compute_pre_fec_padded_bits(std::size_t raw_pld_bits,
                                        std::size_t n_sd,
                                        std::size_t n_bpsc,
                                        std::size_t n_sts,
                                        WifiCodeRate rate,
                                        bool is_he_eht,
                                        int& out_pre_fec_factor,
                                        std::size_t& out_n_sym_init) noexcept {
    std::size_t r_num = 1, r_den = 2;
    rate_fraction(rate, r_num, r_den);
    const std::size_t n_cbps = std::max<std::size_t>(1, n_sd * n_bpsc * n_sts);
    const std::size_t rate_num = std::max<std::size_t>(1, n_cbps * r_num);
    const std::size_t n_sym_init =
        std::max<std::size_t>(1, (raw_pld_bits * r_den + rate_num - 1) / rate_num);
    if (!is_he_eht) {
        out_pre_fec_factor = 4;
        out_n_sym_init = n_sym_init;
        return std::max<std::size_t>(1, (n_sym_init * rate_num) / r_den);
    }
    const std::size_t n_sd_sh = lookup_nsd_short(n_sd, true);
    const std::size_t n_dbps_sh =
        std::max<std::size_t>(1, (n_sd_sh * n_bpsc * n_sts * r_num) / r_den);
    const std::size_t base_bits = ((n_sym_init - 1) * rate_num) / r_den;
    const std::size_t rem_bits = (raw_pld_bits > base_bits) ? (raw_pld_bits - base_bits) : 1;
    const int a = std::clamp(static_cast<int>((rem_bits + n_dbps_sh - 1) / n_dbps_sh), 1, 4);
    out_pre_fec_factor = a;
    out_n_sym_init = n_sym_init;
    return (a == 4) ? std::max<std::size_t>(1, (n_sym_init * rate_num) / r_den)
                    : (base_bits + static_cast<std::size_t>(a) * n_dbps_sh);
}

std::size_t recover_pre_fec_n_pld(std::size_t n_sym_init,
                                  int pre_fec_factor,
                                  std::size_t n_sd,
                                  std::size_t n_bpsc,
                                  std::size_t n_sts,
                                  WifiCodeRate rate,
                                  bool is_he_eht) noexcept {
    std::size_t r_num = 1, r_den = 2;
    rate_fraction(rate, r_num, r_den);
    const std::size_t sym = std::max<std::size_t>(1, n_sym_init);
    const std::size_t n_cbps = std::max<std::size_t>(1, n_sd * n_bpsc * n_sts);
    const std::size_t rate_num = std::max<std::size_t>(1, n_cbps * r_num);
    const int a = std::clamp(pre_fec_factor, 1, 4);
    if (!is_he_eht || a == 4) {
        return std::max<std::size_t>(1, (sym * rate_num) / r_den);
    }
    const std::size_t n_sd_sh = lookup_nsd_short(n_sd, true);
    const std::size_t n_dbps_sh =
        std::max<std::size_t>(1, (n_sd_sh * n_bpsc * n_sts * r_num) / r_den);
    return ((sym - 1) * rate_num) / r_den + static_cast<std::size_t>(a) * n_dbps_sh;
}

LdpcRateMatchParams compute_ieee_ldpc_params(std::size_t n_pld,
                                             std::size_t n_cbps,
                                             WifiCodeRate rate,
                                             std::size_t force_n_sym_init,
                                             int a_init,
                                             std::size_t n_cbps_short) noexcept {
    // IEEE Std 802.11-2020 §19.3.11.7.5 Table 19-15 & 802.11ax-2021 §27.3.12.5.2 Table 27-35
    LdpcRateMatchParams p;
    p.n_pld = std::max<std::size_t>(1, n_pld);
    p.n_cbps = std::max<std::size_t>(1, n_cbps);

    std::size_t r_num = 1, r_den = 2;
    rate_fraction(rate, r_num, r_den);
    const std::size_t m_num = r_den - r_num;
    const int a0 = std::clamp(a_init, 1, 4);
    const bool has_short_seg = (n_cbps_short > 0 && n_cbps_short <= p.n_cbps);

    p.n_sym_init = (force_n_sym_init > 0)
                       ? force_n_sym_init
                       : std::max<std::size_t>(
                             1, (p.n_pld * r_den + p.n_cbps * r_num - 1) / (p.n_cbps * r_num));
    p.num_data_syms = p.n_sym_init;
    p.pre_fec_factor_final = a0;
    p.n_avbits = (has_short_seg && a0 < 4)
                     ? ((p.n_sym_init - 1) * p.n_cbps + static_cast<std::size_t>(a0) * n_cbps_short)
                     : (p.n_sym_init * p.n_cbps);

    select_ldpc_cw_and_len(p, r_num, r_den);

    const std::size_t k_0 = (p.l_ldpc * r_num) / r_den;
    const std::size_t m_0 = p.l_ldpc - k_0;
    p.n_shrt = (p.n_cw * k_0 > p.n_pld) ? (p.n_cw * k_0 - p.n_pld) : 0;
    p.n_punc = (p.n_cw * p.l_ldpc > p.n_avbits + p.n_shrt)
                   ? (p.n_cw * p.l_ldpc - p.n_avbits - p.n_shrt)
                   : 0;

    const std::size_t m_tot = p.n_cw * m_0;
    const bool c1 = (10 * p.n_punc > m_tot) && (5 * p.n_shrt * m_num < 6 * p.n_punc * r_num);
    const bool c2 = (10 * p.n_punc > 3 * m_tot);
    if (c1 || c2) {
        apply_ldpc_extra_segment(p, a0, has_short_seg, n_cbps_short);
        p.n_punc = (p.n_cw * p.l_ldpc > p.n_avbits + p.n_shrt)
                       ? (p.n_cw * p.l_ldpc - p.n_avbits - p.n_shrt)
                       : 0;
    }

    const std::size_t coded_after = p.n_cw * p.l_ldpc - p.n_shrt - p.n_punc;
    p.n_rep = (p.n_avbits > coded_after) ? (p.n_avbits - coded_after) : 0;
    return p;
}

std::vector<std::uint8_t> ldpc_encode_rate_matched(std::span<const std::uint8_t> pld_bits,
                                                   const LdpcRateMatchParams& rm,
                                                   WifiCodeRate rate) {
    if ((rm.l_ldpc != 648 && rm.l_ldpc != 1296 && rm.l_ldpc != 1944) || rm.n_cw == 0) {
        return {};
    }
    const std::size_t k_0 = ldpc_info_bits_per_block(rate, rm.l_ldpc);
    if (k_0 == 0 || k_0 > rm.l_ldpc) return {};
    const std::size_t m_0 = rm.l_ldpc - k_0;
    std::vector<std::uint8_t> out;
    out.reserve(rm.n_avbits);

    std::size_t in_off = 0;
    std::vector<std::uint8_t> cw_info(k_0, 0);
    std::vector<std::uint8_t> tx_cw;
    for (std::size_t cw = 0; cw < rm.n_cw; ++cw) {
        const std::size_t n_sp = (rm.n_shrt / rm.n_cw) + ((cw < (rm.n_shrt % rm.n_cw)) ? 1 : 0);
        const std::size_t n_pp = (rm.n_punc / rm.n_cw) + ((cw < (rm.n_punc % rm.n_cw)) ? 1 : 0);
        const std::size_t n_rp = (rm.n_rep / rm.n_cw) + ((cw < (rm.n_rep % rm.n_cw)) ? 1 : 0);
        const std::size_t k_cw = (k_0 > n_sp) ? (k_0 - n_sp) : 0;
        const std::size_t m_cw = (m_0 > n_pp) ? (m_0 - n_pp) : 0;

        std::fill(cw_info.begin(), cw_info.end(), 0u);
        for (std::size_t i = 0; i < k_cw && in_off < pld_bits.size(); ++i, ++in_off) {
            cw_info[i] = pld_bits[in_off] & 1u;
        }
        const auto full_cw = ldpc_encode_block(cw_info, rate, rm.l_ldpc);

        tx_cw.clear();
        tx_cw.insert(tx_cw.end(), full_cw.begin(),
                     full_cw.begin() + static_cast<std::ptrdiff_t>(k_cw));
        tx_cw.insert(tx_cw.end(), full_cw.begin() + static_cast<std::ptrdiff_t>(k_0),
                     full_cw.begin() + static_cast<std::ptrdiff_t>(k_0 + m_cw));

        out.insert(out.end(), tx_cw.begin(), tx_cw.end());
        if (!tx_cw.empty()) {
            for (std::size_t r = 0; r < n_rp; ++r) {
                out.push_back(tx_cw[r % tx_cw.size()]);
            }
        }
    }
    if (out.size() < rm.n_avbits) {
        out.resize(rm.n_avbits, 0u);
    }
    return out;
}

std::vector<std::uint8_t> ldpc_decode_rate_matched(std::span<const std::uint8_t> rx_coded_bits,
                                                   const LdpcRateMatchParams& rm,
                                                   WifiCodeRate rate) {
    if ((rm.l_ldpc != 648 && rm.l_ldpc != 1296 && rm.l_ldpc != 1944) || rm.n_cw == 0) {
        return {};
    }
    const std::size_t k_0 = ldpc_info_bits_per_block(rate, rm.l_ldpc);
    if (k_0 == 0 || k_0 > rm.l_ldpc) return {};
    const std::size_t m_0 = rm.l_ldpc - k_0;
    std::vector<std::uint8_t> out;
    out.reserve(rm.n_pld);

    std::size_t rx_off = 0;
    std::vector<float> cw_llr(rm.l_ldpc, 0.0f);
    std::vector<std::uint8_t> dec_info(k_0, 0);
    detail::LdpcDecoderWorkspace ws;

    for (std::size_t cw = 0; cw < rm.n_cw; ++cw) {
        const std::size_t n_sp = (rm.n_shrt / rm.n_cw) + ((cw < (rm.n_shrt % rm.n_cw)) ? 1 : 0);
        const std::size_t n_pp = (rm.n_punc / rm.n_cw) + ((cw < (rm.n_punc % rm.n_cw)) ? 1 : 0);
        const std::size_t n_rp = (rm.n_rep / rm.n_cw) + ((cw < (rm.n_rep % rm.n_cw)) ? 1 : 0);
        const std::size_t k_cw = (k_0 > n_sp) ? (k_0 - n_sp) : 0;
        const std::size_t m_cw = (m_0 > n_pp) ? (m_0 - n_pp) : 0;
        const std::size_t base_tx_len = k_cw + m_cw;
        const std::size_t total_cw_rx = base_tx_len + n_rp;

        std::fill(cw_llr.begin(), cw_llr.end(), 0.0f);
        for (std::size_t i = k_cw; i < k_0; ++i) {
            cw_llr[i] = 50.0f;
        }
        for (std::size_t t = 0; t < total_cw_rx && rx_off < rx_coded_bits.size(); ++t, ++rx_off) {
            if (base_tx_len == 0) continue;
            const std::size_t idx = t % base_tx_len;
            const std::size_t cw_pos = (idx < k_cw) ? idx : (k_0 + (idx - k_cw));
            cw_llr[cw_pos] += (rx_coded_bits[rx_off] & 1u) ? -4.0f : 4.0f;
        }

        if (!detail::ldpc_decode_llr_with_workspace(cw_llr, rate, rm.l_ldpc, 15, ws, dec_info)) {
            return out;
        }
        out.insert(out.end(), dec_info.begin(), dec_info.begin() + static_cast<std::ptrdiff_t>(k_cw));
    }
    return out;
}

std::size_t ldpc_tone_mapping_distance(std::size_t n_sd, bool is_vht) noexcept {
    if (is_vht) {
        // IEEE Std 802.11ac-2013 §21.3.10.9.2 Table 21-22 (VHT 20/40/80/160 MHz)
        static constexpr std::array<std::pair<std::size_t, std::size_t>, 4> kVhtDtm{{
            {52, 4}, {108, 6}, {234, 9}, {468, 9},
        }};
        for (const auto& [sd, dtm] : kVhtDtm) {
            if (n_sd == sd) return dtm;
        }
        return 1;
    }
    // IEEE Std 802.11ax-2021 Table 27-39 / 802.11be §36.3.12.12
    static constexpr std::array<std::pair<std::size_t, std::size_t>, 7> kHeEhtDtm{{
        {48, 3}, {102, 6}, {234, 9}, {468, 12}, {980, 20}, {1960, 20}, {3920, 20},
    }};
    for (const auto& [sd, dtm] : kHeEhtDtm) {
        if (n_sd == sd) return dtm;
    }
    return 1;
}

void ldpc_tone_map_symbol_into(std::span<const std::uint8_t> sym_bits,
                               std::size_t n_sd,
                               std::size_t n_bpsc,
                               bool inverse,
                               std::vector<std::uint8_t>& out,
                               bool is_vht) {
    if (n_sd == 0 || n_bpsc == 0 || sym_bits.size() != n_sd * n_bpsc) {
        out.assign(sym_bits.begin(), sym_bits.end());
        return;
    }
    const std::size_t d_tm = ldpc_tone_mapping_distance(n_sd, is_vht);
    if (d_tm <= 1) {
        out.assign(sym_bits.begin(), sym_bits.end());
        return;
    }

    // VHT 160 MHz maps two 234-tone 80 MHz segments; HE/EHT 160/320 MHz maps 980-tone 80 MHz segments.
    const std::size_t seg_tones =
        (is_vht && n_sd == 468) ? 234 : ((n_sd >= 980 && (n_sd % 980 == 0)) ? 980 : n_sd);
    const std::size_t n_segs = n_sd / seg_tones;
    const std::size_t cols = seg_tones / d_tm;
    out.resize(sym_bits.size());

    for (std::size_t seg = 0; seg < n_segs; ++seg) {
        const std::size_t base_tone = seg * seg_tones;
        for (std::size_t k = 0; k < seg_tones; ++k) {
            const std::size_t t = d_tm * (k % cols) + (k / cols);
            const std::size_t src = (base_tone + (inverse ? t : k)) * n_bpsc;
            const std::size_t dst = (base_tone + (inverse ? k : t)) * n_bpsc;
            for (std::size_t b = 0; b < n_bpsc; ++b) {
                out[dst + b] = sym_bits[src + b] & 1u;
            }
        }
    }
}

std::vector<std::uint8_t> ldpc_tone_map_symbol(std::span<const std::uint8_t> sym_bits,
                                               std::size_t n_sd,
                                               std::size_t n_bpsc,
                                               bool inverse,
                                               bool is_vht) {
    std::vector<std::uint8_t> out;
    ldpc_tone_map_symbol_into(sym_bits, n_sd, n_bpsc, inverse, out, is_vht);
    return out;
}

} // namespace astrolabe::standards::wifi
