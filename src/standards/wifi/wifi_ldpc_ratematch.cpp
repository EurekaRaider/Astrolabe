#include "wifi_coding.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <span>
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
    // IEEE Std 802.11ax-2021 Table 27-33: N_SD,short
    if (n_sd == 24) return 6;
    if (n_sd == 48) return 12;
    if (n_sd == 102) return 24;
    if (n_sd == 234) return 60;
    if (n_sd == 468) return 120;
    if (n_sd == 980) return 240;
    if (n_sd == 1960) return 480;
    if (n_sd == 3920) return 960;
    return std::max<std::size_t>(1, n_sd / 4);
}

const std::array<std::uint8_t, 128>& scrambler_prefix_to_seed() {
    static const std::array<std::uint8_t, 128> kMap = []() {
        std::array<std::uint8_t, 128> m{};
        for (std::uint8_t seed = 1; seed < 128; ++seed) {
            std::vector<std::uint8_t> zeros(7, 0);
            scramble_ofdm_bits(zeros, seed);
            std::uint8_t prefix = 0;
            for (std::size_t i = 0; i < 7; ++i) {
                prefix = static_cast<std::uint8_t>(prefix | ((zeros[i] & 1u) << i));
            }
            m[prefix] = seed;
        }
        return m;
    }();
    return kMap;
}

void push_ampdu_delimiter(std::vector<std::uint8_t>& apep, bool eof_bit, std::uint16_t mpdu_len) {
    const auto hdr16 = static_cast<std::uint16_t>(
        (eof_bit ? 1u : 0u) |
        (((mpdu_len >> 12) & 0x3u) << 2) |
        ((mpdu_len & 0xFFFu) << 4));
    std::array<std::uint8_t, 16> hdr_bits{};
    for (std::size_t i = 0; i < 16; ++i) {
        hdr_bits[i] = static_cast<std::uint8_t>((hdr16 >> i) & 1u);
    }
    const std::uint8_t crc = compute_sig_crc8(hdr_bits);
    std::uint8_t crc_byte = 0;
    for (int i = 0; i < 8; ++i) {
        crc_byte = static_cast<std::uint8_t>(crc_byte | (((crc >> (7 - i)) & 1u) << i));
    }
    apep.push_back(static_cast<std::uint8_t>(hdr16 & 0xFFu));
    apep.push_back(static_cast<std::uint8_t>((hdr16 >> 8) & 0xFFu));
    apep.push_back(crc_byte);
    apep.push_back(0x4Eu); // IEEE Delimiter Signature 'N'
}

} // namespace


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
    const std::size_t n_dbps = std::max<std::size_t>(1, (n_cbps * r_num) / r_den);
    if (!is_he_eht) {
        out_pre_fec_factor = 4;
        out_n_sym_init = std::max<std::size_t>(1, (raw_pld_bits + n_dbps - 1) / n_dbps);
        return out_n_sym_init * n_dbps;
    }
    const std::size_t n_sd_sh = lookup_nsd_short(n_sd, true);
    const std::size_t n_dbps_sh =
        std::max<std::size_t>(1, (n_sd_sh * n_bpsc * n_sts * r_num) / r_den);
    const std::size_t n_sym_init = std::max<std::size_t>(1, (raw_pld_bits + n_dbps - 1) / n_dbps);
    const std::size_t base_bits = (n_sym_init - 1) * n_dbps;
    const std::size_t rem_bits = (raw_pld_bits > base_bits) ? (raw_pld_bits - base_bits) : 1;
    int a = static_cast<int>((rem_bits + n_dbps_sh - 1) / n_dbps_sh);
    a = std::clamp(a, 1, 4);
    out_pre_fec_factor = a;
    out_n_sym_init = n_sym_init;
    return (a == 4) ? (n_sym_init * n_dbps)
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
    const std::size_t n_dbps = std::max<std::size_t>(1, (n_cbps * r_num) / r_den);
    const int a = std::clamp(pre_fec_factor, 1, 4);
    if (!is_he_eht || a == 4) {
        return sym * n_dbps;
    }
    const std::size_t n_sd_sh = lookup_nsd_short(n_sd, true);
    const std::size_t n_dbps_sh =
        std::max<std::size_t>(1, (n_sd_sh * n_bpsc * n_sts * r_num) / r_den);
    return (sym - 1) * n_dbps + static_cast<std::size_t>(a) * n_dbps_sh;
}

LdpcRateMatchParams compute_ieee_ldpc_params(std::size_t n_pld,
                                             std::size_t n_cbps,
                                             WifiCodeRate rate,
                                             std::size_t force_n_sym_init) noexcept {
    // IEEE Std 802.11-2020 §19.3.11.7.5 Table 19-15 & 802.11ax-2021 §27.3.12.5 Table 27-35
    LdpcRateMatchParams p;
    p.n_pld = std::max<std::size_t>(1, n_pld);
    p.n_cbps = std::max<std::size_t>(1, n_cbps);

    std::size_t r_num = 1, r_den = 2;
    rate_fraction(rate, r_num, r_den);
    const std::size_t m_num = r_den - r_num;

    p.n_sym_init = (force_n_sym_init > 0)
                       ? force_n_sym_init
                       : std::max<std::size_t>(
                             1, (p.n_pld * r_den + p.n_cbps * r_num - 1) / (p.n_cbps * r_num));
    p.n_avbits = p.n_sym_init * p.n_cbps;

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

    const std::size_t k_0 = (p.l_ldpc * r_num) / r_den;
    const std::size_t m_0 = p.l_ldpc - k_0;
    p.n_shrt = (p.n_cw * k_0 > p.n_pld) ? (p.n_cw * k_0 - p.n_pld) : 0;
    p.n_punc = (p.n_cw * p.l_ldpc > p.n_avbits + p.n_shrt)
                   ? (p.n_cw * p.l_ldpc - p.n_avbits - p.n_shrt)
                   : 0;

    {
        const std::size_t m_tot = p.n_cw * m_0;
        const bool c1 = (10 * p.n_punc > m_tot) && (5 * p.n_shrt * m_num < 6 * p.n_punc * r_num);
        const bool c2 = (10 * p.n_punc > 3 * m_tot);
        if (c1 || c2) {
            p.ldpc_extra_sym = true;
            p.n_avbits += p.n_cbps;
            p.n_punc = (p.n_cw * p.l_ldpc > p.n_avbits + p.n_shrt)
                           ? (p.n_cw * p.l_ldpc - p.n_avbits - p.n_shrt)
                           : 0;
        }
    }
    p.num_data_syms = p.n_avbits / p.n_cbps;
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
    for (std::size_t cw = 0; cw < rm.n_cw; ++cw) {
        const std::size_t n_sp = (rm.n_shrt / rm.n_cw) + ((cw < (rm.n_shrt % rm.n_cw)) ? 1 : 0);
        const std::size_t n_pp = (rm.n_punc / rm.n_cw) + ((cw < (rm.n_punc % rm.n_cw)) ? 1 : 0);
        const std::size_t n_rp = (rm.n_rep / rm.n_cw) + ((cw < (rm.n_rep % rm.n_cw)) ? 1 : 0);
        const std::size_t k_cw = (k_0 > n_sp) ? (k_0 - n_sp) : 0;
        const std::size_t m_cw = (m_0 > n_pp) ? (m_0 - n_pp) : 0;
        const std::size_t base_tx_len = k_cw + m_cw;
        const std::size_t total_cw_rx = base_tx_len + n_rp;

        std::fill(cw_llr.begin(), cw_llr.end(), 0.0f);
        // Pin shortened systematic positions [k_cw .. k_0 - 1] to known '0' (+50.0f)
        for (std::size_t i = k_cw; i < k_0; ++i) {
            cw_llr[i] = 50.0f;
        }
        // Accumulate channel LLRs (including repeated copies) into systematic + unpunctured parity
        for (std::size_t t = 0; t < total_cw_rx && rx_off < rx_coded_bits.size(); ++t, ++rx_off) {
            if (base_tx_len == 0) continue;
            const std::size_t idx = t % base_tx_len;
            const std::size_t cw_pos = (idx < k_cw) ? idx : (k_0 + (idx - k_cw));
            cw_llr[cw_pos] += (rx_coded_bits[rx_off] & 1u) ? -4.0f : 4.0f;
        }

        const auto dec = ldpc_decode_llr_block(cw_llr, rate, rm.l_ldpc, 15);
        if (dec.size() < k_cw) return out;
        out.insert(out.end(), dec.begin(), dec.begin() + static_cast<std::ptrdiff_t>(k_cw));
    }
    return out;
}

std::size_t ldpc_tone_mapping_distance(std::size_t n_sd) noexcept {
    // IEEE Std 802.11ax-2021 Table 27-39 / 802.11be §36.3.12.12
    if (n_sd == 48) return 3;
    if (n_sd == 102) return 6;
    if (n_sd == 234) return 9;
    if (n_sd == 468) return 12;
    if (n_sd == 980 || n_sd == 1960 || n_sd == 3920) return 20;
    return 1;
}

std::vector<std::uint8_t> ldpc_tone_map_symbol(std::span<const std::uint8_t> sym_bits,
                                               std::size_t n_sd,
                                               std::size_t n_bpsc,
                                               bool inverse) {
    if (n_sd == 0 || n_bpsc == 0 || sym_bits.size() != n_sd * n_bpsc) {
        return std::vector<std::uint8_t>(sym_bits.begin(), sym_bits.end());
    }
    const std::size_t d_tm = ldpc_tone_mapping_distance(n_sd);
    if (d_tm <= 1) {
        return std::vector<std::uint8_t>(sym_bits.begin(), sym_bits.end());
    }

    const std::size_t seg_tones = (n_sd >= 980 && (n_sd % 980 == 0)) ? 980 : n_sd;
    const std::size_t n_segs = n_sd / seg_tones;
    const std::size_t cols = seg_tones / d_tm;
    std::vector<std::uint8_t> out(sym_bits.size(), 0);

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
    return out;
}

std::vector<std::uint8_t> build_ampdu_psdu(std::span<const std::uint8_t> payload_bytes,
                                           std::size_t min_ampdu_bytes) {
    constexpr std::size_t kMaxSubframeBody = 11450;
    const bool single_mpdu = (payload_bytes.size() <= kMaxSubframeBody);
    std::vector<std::uint8_t> apep;
    apep.reserve(std::max(min_ampdu_bytes, payload_bytes.size() + 16));

    std::size_t offset = 0;
    while (offset < payload_bytes.size()) {
        const std::size_t chunk_len = std::min(kMaxSubframeBody, payload_bytes.size() - offset);
        const bool is_last = (offset + chunk_len >= payload_bytes.size());
        const auto mpdu_len = static_cast<std::uint16_t>(chunk_len + 4);
        push_ampdu_delimiter(apep, single_mpdu, mpdu_len);

        const auto sub_span = payload_bytes.subspan(offset, chunk_len);
        apep.insert(apep.end(), sub_span.begin(), sub_span.end());
        const std::uint32_t fcs = compute_fcs32(sub_span);
        for (int b = 0; b < 4; ++b) {
            apep.push_back(static_cast<std::uint8_t>((fcs >> (8 * b)) & 0xFFu));
        }
        if (!is_last || apep.size() < min_ampdu_bytes) {
            const std::size_t pad = (4 - (mpdu_len % 4)) % 4;
            apep.insert(apep.end(), pad, 0u);
        }
        offset += chunk_len;
    }
    // Append IEEE §9.7.3 null EOF padding delimiters (mpdu_len=0, EOF=1) if requested
    while (apep.size() < min_ampdu_bytes) {
        push_ampdu_delimiter(apep, true, 0);
    }
    return apep;
}

bool verify_ofdm_payload_fcs(std::span<const std::uint8_t> rx_coded_bits,
                             WifiCodeRate rate,
                             bool use_ldpc,
                             std::size_t psdu_total_bytes,
                             std::size_t n_sd,
                             std::size_t n_bpsc,
                             std::size_t n_sts,
                             std::size_t num_data_syms,
                             bool ldpc_extra_sym,
                             int pre_fec_factor,
                             bool is_he_eht) {
    if (rx_coded_bits.empty()) return false;
    const bool ampdu_mode = (psdu_total_bytes == 0);
    if (!ampdu_mode && psdu_total_bytes < 5) return false;

    std::vector<std::uint8_t> info_bits;
    if (use_ldpc) {
        if (n_sd > 0 && n_bpsc > 0 && num_data_syms > 0) {
            const std::size_t n_cbps = n_sd * n_bpsc * std::max<std::size_t>(1, n_sts);
            const std::size_t n_sym_init =
                (ldpc_extra_sym && num_data_syms > 1) ? (num_data_syms - 1) : num_data_syms;
            const std::size_t n_pld =
                ampdu_mode ? recover_pre_fec_n_pld(n_sym_init, pre_fec_factor, n_sd, n_bpsc, n_sts,
                                                   rate, is_he_eht)
                           : (16 + psdu_total_bytes * 8);
            auto rm = compute_ieee_ldpc_params(n_pld, n_cbps, rate, ampdu_mode ? n_sym_init : 0);
            if (ldpc_extra_sym && !rm.ldpc_extra_sym) {
                rm.ldpc_extra_sym = true;
                rm.n_avbits = num_data_syms * n_cbps;
                rm.num_data_syms = num_data_syms;
                rm.n_punc = (rm.n_cw * rm.l_ldpc > rm.n_avbits + rm.n_shrt)
                                ? (rm.n_cw * rm.l_ldpc - rm.n_avbits - rm.n_shrt)
                                : 0;
                const std::size_t coded_after = rm.n_cw * rm.l_ldpc - rm.n_shrt - rm.n_punc;
                rm.n_rep = (rm.n_avbits > coded_after) ? (rm.n_avbits - coded_after) : 0;
            }
            info_bits = ldpc_decode_rate_matched(rx_coded_bits, rm, rate);
        } else {
            // Legacy block-stream fallback when OFDM geometry is omitted
            constexpr std::size_t kBlkLen = 648;
            for (std::size_t off = 0; off + kBlkLen <= rx_coded_bits.size(); off += kBlkLen) {
                auto blk = ldpc_decode_block(rx_coded_bits.subspan(off, kBlkLen), rate, kBlkLen);
                info_bits.insert(info_bits.end(), blk.begin(), blk.end());
            }
        }
    } else {
        std::size_t take = rx_coded_bits.size();
        if (!ampdu_mode) {
            const std::size_t raw_info = 16 + psdu_total_bytes * 8 + 6;
            std::size_t needed_coded = raw_info * 2;
            if (rate == WifiCodeRate::R2_3) needed_coded = ((raw_info + 1) / 2) * 3;
            else if (rate == WifiCodeRate::R3_4) needed_coded = ((raw_info + 2) / 3) * 4;
            else if (rate == WifiCodeRate::R5_6) needed_coded = ((raw_info + 4) / 5) * 6;
            take = std::min(rx_coded_bits.size(), needed_coded);
        }
        info_bits = bcc_viterbi_decode(rx_coded_bits.subspan(0, take), rate);
    }

    if (info_bits.size() < 16 + 40) return false;
    std::uint8_t prefix = 0;
    for (std::size_t i = 0; i < 7; ++i) {
        prefix = static_cast<std::uint8_t>(prefix | ((info_bits[i] & 1u) << i));
    }
    const std::uint8_t seed = scrambler_prefix_to_seed()[prefix];
    if (seed == 0) return false;
    scramble_ofdm_bits(info_bits, seed);

    const std::size_t avail_bytes = (info_bits.size() - 16) / 8;
    if (!ampdu_mode && avail_bytes < psdu_total_bytes) return false;
    const std::size_t unpack_bytes = ampdu_mode ? avail_bytes : psdu_total_bytes;
    std::vector<std::uint8_t> psdu(unpack_bytes, 0);
    for (std::size_t i = 0; i < unpack_bytes; ++i) {
        std::uint8_t byte = 0;
        for (int b = 0; b < 8; ++b) {
            byte = static_cast<std::uint8_t>(
                byte | ((info_bits[16 + i * 8 + static_cast<std::size_t>(b)] & 1u) << b));
        }
        psdu[i] = byte;
    }

    auto check_mpdu_fcs = [](std::span<const std::uint8_t> mpdu) noexcept -> bool {
        if (mpdu.size() < 5) return false;
        const std::size_t body_len = mpdu.size() - 4;
        const std::uint32_t calc_fcs = compute_fcs32(mpdu.subspan(0, body_len));
        const std::uint32_t rx_fcs =
            static_cast<std::uint32_t>(mpdu[body_len]) |
            (static_cast<std::uint32_t>(mpdu[body_len + 1]) << 8) |
            (static_cast<std::uint32_t>(mpdu[body_len + 2]) << 16) |
            (static_cast<std::uint32_t>(mpdu[body_len + 3]) << 24);
        return calc_fcs == rx_fcs;
    };

    if (!ampdu_mode) return check_mpdu_fcs(psdu);

    std::size_t pos = 0;
    std::size_t verified_mpdus = 0;
    while (pos + 4 <= psdu.size()) {
        if (psdu[pos + 3] != 0x4Eu) break;
        const auto hdr16 = static_cast<std::uint16_t>(
            psdu[pos] | (static_cast<std::uint16_t>(psdu[pos + 1]) << 8));
        std::array<std::uint8_t, 16> hdr_bits{};
        for (std::size_t i = 0; i < 16; ++i) {
            hdr_bits[i] = static_cast<std::uint8_t>((hdr16 >> i) & 1u);
        }
        const std::uint8_t crc = compute_sig_crc8(hdr_bits);
        std::uint8_t exp_crc_byte = 0;
        for (int i = 0; i < 8; ++i) {
            exp_crc_byte =
                static_cast<std::uint8_t>(exp_crc_byte | (((crc >> (7 - i)) & 1u) << i));
        }
        if (psdu[pos + 2] != exp_crc_byte) break;
        const bool eof_flag = ((hdr16 & 1u) != 0);
        const std::size_t mpdu_len =
            static_cast<std::size_t>(((hdr16 >> 4) & 0xFFFu) | (((hdr16 >> 2) & 0x3u) << 12));
        if (mpdu_len == 0) {
            pos += 4;
            continue;
        }
        if (mpdu_len < 5 || pos + 4 + mpdu_len > psdu.size()) return false;
        if (!check_mpdu_fcs(std::span<const std::uint8_t>(psdu.data() + pos + 4, mpdu_len))) {
            return false;
        }
        ++verified_mpdus;
        if (eof_flag) break;
        pos += 4 + ((mpdu_len + 3u) & ~std::size_t(3u));
    }
    return verified_mpdus > 0;
}

} // namespace astrolabe::standards::wifi
