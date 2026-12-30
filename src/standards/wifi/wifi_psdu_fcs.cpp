#include "wifi_coding.hpp"
#include "wifi_ldpc_internal.hpp"

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <span>
#include <vector>

namespace astrolabe::standards::wifi {

namespace {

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

std::uint8_t reverse_crc8_bits(std::uint8_t crc) noexcept {
    std::uint8_t crc_byte = 0;
    for (int i = 0; i < 8; ++i) {
        crc_byte = static_cast<std::uint8_t>(crc_byte | (((crc >> (7 - i)) & 1u) << i));
    }
    return crc_byte;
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
    apep.push_back(static_cast<std::uint8_t>(hdr16 & 0xFFu));
    apep.push_back(static_cast<std::uint8_t>((hdr16 >> 8) & 0xFFu));
    apep.push_back(reverse_crc8_bits(compute_sig_crc8(hdr_bits)));
    apep.push_back(0x4Eu); // IEEE Delimiter Signature 'N'
}

bool check_mpdu_fcs(std::span<const std::uint8_t> mpdu) noexcept {
    if (mpdu.size() < 5) return false;
    const std::size_t body_len = mpdu.size() - 4;
    const std::uint32_t calc_fcs = compute_fcs32(mpdu.subspan(0, body_len));
    const std::uint32_t rx_fcs =
        static_cast<std::uint32_t>(mpdu[body_len]) |
        (static_cast<std::uint32_t>(mpdu[body_len + 1]) << 8) |
        (static_cast<std::uint32_t>(mpdu[body_len + 2]) << 16) |
        (static_cast<std::uint32_t>(mpdu[body_len + 3]) << 24);
    return calc_fcs == rx_fcs;
}

bool verify_ampdu_subframes(std::span<const std::uint8_t> psdu) noexcept {
    std::size_t pos = 0;
    std::size_t verified_mpdus = 0;
    bool saw_eof = false;
    while (pos + 4 <= psdu.size()) {
        if (psdu[pos + 3] != 0x4Eu) break;
        const auto hdr16 = static_cast<std::uint16_t>(
            psdu[pos] | (static_cast<std::uint16_t>(psdu[pos + 1]) << 8));
        std::array<std::uint8_t, 16> hdr_bits{};
        for (std::size_t i = 0; i < 16; ++i) {
            hdr_bits[i] = static_cast<std::uint8_t>((hdr16 >> i) & 1u);
        }
        if (psdu[pos + 2] != reverse_crc8_bits(compute_sig_crc8(hdr_bits))) return false;
        const bool eof_flag = ((hdr16 & 1u) != 0);
        const std::size_t mpdu_len =
            static_cast<std::size_t>(((hdr16 >> 4) & 0xFFFu) | (((hdr16 >> 2) & 0x3u) << 12));
        if (mpdu_len == 0) {
            if (eof_flag) saw_eof = true;
            pos += 4;
            continue;
        }
        if (mpdu_len < 5 || pos + 4 + mpdu_len > psdu.size()) return false;
        if (!check_mpdu_fcs(psdu.subspan(pos + 4, mpdu_len))) return false;
        ++verified_mpdus;
        pos += 4 + ((mpdu_len + 3u) & ~std::size_t(3u));
        if (eof_flag) {
            saw_eof = true;
            break;
        }
    }
    if (verified_mpdus == 0) return false;
    if (!saw_eof) {
        for (std::size_t i = pos; i < psdu.size(); ++i) {
            if (psdu[i] != 0u) return false;
        }
    }
    return true;
}

std::vector<std::uint8_t> decode_ofdm_ldpc_payload(std::span<const std::uint8_t> rx_coded_bits,
                                                   WifiCodeRate rate,
                                                   bool ampdu_mode,
                                                   std::size_t psdu_total_bytes,
                                                   std::size_t n_sd,
                                                   std::size_t n_bpsc,
                                                   std::size_t n_sts,
                                                   std::size_t num_data_syms,
                                                   bool ldpc_extra_sym,
                                                   int pre_fec_factor,
                                                   bool is_he_eht) {
    if (n_sd == 0 || n_bpsc == 0 || num_data_syms == 0) {
        constexpr std::size_t kBlkLen = 648;
        std::vector<std::uint8_t> info_bits;
        for (std::size_t off = 0; off + kBlkLen <= rx_coded_bits.size(); off += kBlkLen) {
            auto blk = ldpc_decode_block(rx_coded_bits.subspan(off, kBlkLen), rate, kBlkLen);
            info_bits.insert(info_bits.end(), blk.begin(), blk.end());
        }
        return info_bits;
    }

    const std::size_t eff_sts = std::max<std::size_t>(1, n_sts);
    const std::size_t n_cbps = n_sd * n_bpsc * eff_sts;
    const bool he_short_mode = ampdu_mode && is_he_eht;
    const int a_final = std::clamp(pre_fec_factor, 1, 4);

    // IEEE Std 802.11ax-2021 §27.3.12.5.2 Eq. (27-84) & (27-85): invert (N_SYM, a) -> (N_SYM,init, a_init)
    std::size_t n_sym_init = num_data_syms;
    int a_init = he_short_mode ? a_final : 4;
    if (ldpc_extra_sym) {
        if (!he_short_mode) {
            n_sym_init = (num_data_syms > 1) ? (num_data_syms - 1) : 1;
        } else if (a_final == 1) {
            n_sym_init = (num_data_syms > 1) ? (num_data_syms - 1) : 1;
            a_init = 4;
        } else {
            n_sym_init = num_data_syms;
            a_init = a_final - 1;
        }
    }

    const std::size_t n_pld =
        ampdu_mode ? recover_pre_fec_n_pld(n_sym_init, a_init, n_sd, n_bpsc, eff_sts, rate,
                                           he_short_mode)
                   : (16 + psdu_total_bytes * 8);
    const std::size_t n_cbps_sh =
        he_short_mode ? lookup_he_eht_ncbps_short(n_sd, n_bpsc, eff_sts) : 0;
    auto rm = compute_ieee_ldpc_params(n_pld, n_cbps, rate, ampdu_mode ? n_sym_init : 0, a_init,
                                       n_cbps_sh);
    if (ldpc_extra_sym && !rm.ldpc_extra_sym) {
        rm.ldpc_extra_sym = true;
        rm.num_data_syms = num_data_syms;
        rm.pre_fec_factor_final = a_final;
        rm.n_avbits = (he_short_mode && a_final < 4)
                          ? ((num_data_syms - 1) * n_cbps +
                             static_cast<std::size_t>(a_final) * n_cbps_sh)
                          : (num_data_syms * n_cbps);
        rm.n_punc = (rm.n_cw * rm.l_ldpc > rm.n_avbits + rm.n_shrt)
                        ? (rm.n_cw * rm.l_ldpc - rm.n_avbits - rm.n_shrt)
                        : 0;
        const std::size_t coded_after = rm.n_cw * rm.l_ldpc - rm.n_shrt - rm.n_punc;
        rm.n_rep = (rm.n_avbits > coded_after) ? (rm.n_avbits - coded_after) : 0;
    }
    return ldpc_decode_rate_matched(rx_coded_bits, rm, rate);
}

std::vector<std::uint8_t> decode_ofdm_bcc_payload(std::span<const std::uint8_t> rx_coded_bits,
                                                  WifiCodeRate rate,
                                                  bool ampdu_mode,
                                                  std::size_t psdu_total_bytes,
                                                  std::size_t n_es,
                                                  std::size_t n_bpsc) {
    const std::size_t eff_es = std::max<std::size_t>(1, n_es);
    const std::size_t s_blk = std::max<std::size_t>(1, n_bpsc / 2);
    std::size_t take = rx_coded_bits.size();
    if (!ampdu_mode) {
        const std::size_t raw_info = 16 + psdu_total_bytes * 8 + 6 * eff_es;
        std::size_t needed_coded = raw_info * 2;
        if (rate == WifiCodeRate::R2_3) needed_coded = ((raw_info + 1) / 2) * 3;
        else if (rate == WifiCodeRate::R3_4) needed_coded = ((raw_info + 2) / 3) * 4;
        else if (rate == WifiCodeRate::R5_6) needed_coded = ((raw_info + 4) / 5) * 6;
        const std::size_t unit = eff_es * s_blk;
        needed_coded = ((needed_coded + unit - 1) / unit) * unit;
        take = std::min(rx_coded_bits.size(), needed_coded);
    }
    return bcc_viterbi_decode_multi_es(rx_coded_bits.subspan(0, take), rate, eff_es, s_blk);
}

} // namespace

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
        if (!is_last || !single_mpdu || apep.size() < min_ampdu_bytes) {
            const std::size_t pad = (4 - (mpdu_len % 4)) % 4;
            apep.insert(apep.end(), pad, 0u);
        }
        offset += chunk_len;
    }
    if (!single_mpdu && apep.size() >= min_ampdu_bytes) {
        push_ampdu_delimiter(apep, true, 0);
    }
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
                             bool is_he_eht,
                             std::size_t n_es) {
    if (rx_coded_bits.empty()) return false;
    const bool ampdu_mode = (psdu_total_bytes == 0);
    if (!ampdu_mode && psdu_total_bytes < 5) return false;

    std::vector<std::uint8_t> info_bits =
        use_ldpc ? decode_ofdm_ldpc_payload(rx_coded_bits, rate, ampdu_mode, psdu_total_bytes,
                                            n_sd, n_bpsc, n_sts, num_data_syms, ldpc_extra_sym,
                                            pre_fec_factor, is_he_eht)
                 : decode_ofdm_bcc_payload(rx_coded_bits, rate, ampdu_mode, psdu_total_bytes,
                                           n_es, n_bpsc);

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

    return ampdu_mode ? verify_ampdu_subframes(psdu) : check_mpdu_fcs(psdu);
}

std::size_t compute_ieee_bcc_nes(WifiStandard std,
                                 std::size_t n_sd,
                                 std::size_t n_bpsc,
                                 std::size_t n_sts,
                                 WifiCodeRate rate) noexcept {
    const std::size_t r_num = (rate == WifiCodeRate::R1_2) ? 1u
                                  : (rate == WifiCodeRate::R2_3 ? 2u : (rate == WifiCodeRate::R3_4 ? 3u : 5u));
    const std::size_t r_den = (rate == WifiCodeRate::R1_2) ? 2u
                                  : (rate == WifiCodeRate::R2_3 ? 3u : (rate == WifiCodeRate::R3_4 ? 4u : 6u));
    const std::size_t n_cbps = n_sd * n_bpsc * n_sts;
    const std::size_t n_dbps = (n_cbps * r_num) / r_den;
    if (std == WifiStandard::Dot11n) return (n_dbps > 1200u) ? 2u : 1u;
    if (std != WifiStandard::Dot11ac || n_dbps <= 2160u) return 1u;
    const std::size_t punc_blocks = n_cbps / r_den;
    const std::size_t min_es = (n_dbps + 2159u) / 2160u;
    for (std::size_t e = min_es; e <= 12u; ++e) {
        if ((punc_blocks % e) == 0) return e;
    }
    return min_es;
}

std::vector<std::uint8_t> bcc_encode_multi_es(std::span<const std::uint8_t> bits,
                                              WifiCodeRate rate,
                                              std::size_t n_es,
                                              std::size_t s_blk) {
    if (n_es <= 1) return bcc_encode(bits, rate);
    const std::size_t s = std::max<std::size_t>(1, s_blk);
    std::vector<std::vector<std::uint8_t>> enc_in(n_es);
    for (std::size_t e = 0; e < n_es; ++e) enc_in[e].reserve((bits.size() + n_es - 1) / n_es);
    for (std::size_t k = 0; k < bits.size(); ++k) enc_in[k % n_es].push_back(bits[k] & 1u);

    std::vector<std::vector<std::uint8_t>> enc_out(n_es);
    std::size_t min_len = std::numeric_limits<std::size_t>::max();
    for (std::size_t e = 0; e < n_es; ++e) {
        enc_out[e] = bcc_encode(enc_in[e], rate);
        min_len = std::min(min_len, enc_out[e].size());
    }
    const std::size_t n_blks = min_len / s;
    std::vector<std::uint8_t> out;
    out.reserve(n_blks * n_es * s);
    for (std::size_t blk = 0; blk < n_blks; ++blk) {
        for (std::size_t e = 0; e < n_es; ++e) {
            const std::size_t off = blk * s;
            out.insert(out.end(), enc_out[e].begin() + static_cast<std::ptrdiff_t>(off),
                       enc_out[e].begin() + static_cast<std::ptrdiff_t>(off + s));
        }
    }
    return out;
}

std::vector<std::uint8_t> bcc_viterbi_decode_multi_es(std::span<const std::uint8_t> coded_bits,
                                                      WifiCodeRate rate,
                                                      std::size_t n_es,
                                                      std::size_t s_blk) {
    if (n_es <= 1) return bcc_viterbi_decode(coded_bits, rate);
    const std::size_t s = std::max<std::size_t>(1, s_blk);
    const std::size_t n_blks = coded_bits.size() / (n_es * s);
    std::vector<std::vector<std::uint8_t>> enc_coded(n_es);
    for (std::size_t e = 0; e < n_es; ++e) enc_coded[e].reserve(n_blks * s);
    for (std::size_t blk = 0; blk < n_blks; ++blk) {
        for (std::size_t e = 0; e < n_es; ++e) {
            const std::size_t off = (blk * n_es + e) * s;
            enc_coded[e].insert(enc_coded[e].end(), coded_bits.begin() + static_cast<std::ptrdiff_t>(off),
                                coded_bits.begin() + static_cast<std::ptrdiff_t>(off + s));
        }
    }
    std::vector<std::vector<std::uint8_t>> dec(n_es);
    std::size_t min_dec = std::numeric_limits<std::size_t>::max();
    for (std::size_t e = 0; e < n_es; ++e) {
        dec[e] = bcc_viterbi_decode(enc_coded[e], rate);
        min_dec = std::min(min_dec, dec[e].size());
    }
    std::vector<std::uint8_t> out(min_dec * n_es);
    for (std::size_t i = 0; i < min_dec; ++i) {
        for (std::size_t e = 0; e < n_es; ++e) out[i * n_es + e] = dec[e][i];
    }
    return out;
}

} // namespace astrolabe::standards::wifi
