#include "wifi_ofdm_internal.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <span>
#include <vector>

namespace astrolabe::standards::wifi::detail {

std::vector<std::uint8_t> encode_lsig_bits(int legacy_rate_idx, std::uint16_t length_bytes) {
    static constexpr std::array<std::uint8_t, 8> kRateCode = {
        0xDu, 0xFu, 0x5u, 0x7u, 0x9u, 0xBu, 0x1u, 0x3u
    };
    const std::uint8_t rcode =
        kRateCode[static_cast<std::size_t>(std::clamp(legacy_rate_idx, 0, 7))];

    std::vector<std::uint8_t> bits(24, 0);
    for (int i = 0; i < 4; ++i) bits[static_cast<std::size_t>(i)] = (rcode >> (3 - i)) & 1u;
    bits[4] = 0;
    const auto len12 = static_cast<std::uint16_t>(std::min<std::uint16_t>(length_bytes, 4095));
    for (int i = 0; i < 12; ++i) bits[static_cast<std::size_t>(5 + i)] = (len12 >> i) & 1u;
    std::uint8_t parity = 0;
    for (int i = 0; i < 17; ++i) parity ^= bits[static_cast<std::size_t>(i)];
    bits[17] = parity;
    return bits;
}

DecodedLsig decode_lsig_bits(std::span<const std::uint8_t> bits) {
    DecodedLsig out;
    if (bits.size() < 24) return out;
    std::uint8_t parity = 0;
    for (int i = 0; i < 18; ++i) parity ^= (bits[static_cast<std::size_t>(i)] & 1u);
    if (parity != 0 || bits[4] != 0) return out;

    const auto rcode = static_cast<std::uint8_t>(
        ((bits[0] & 1u) << 3) | ((bits[1] & 1u) << 2) | ((bits[2] & 1u) << 1) | (bits[3] & 1u));
    static constexpr std::array<std::uint8_t, 8> kRateCode = {
        0xDu, 0xFu, 0x5u, 0x7u, 0x9u, 0xBu, 0x1u, 0x3u
    };
    int ridx = -1;
    for (int i = 0; i < 8; ++i) {
        if (kRateCode[static_cast<std::size_t>(i)] == rcode) ridx = i;
    }
    if (ridx < 0) return out;

    std::uint16_t len = 0;
    for (int i = 0; i < 12; ++i) {
        len |= static_cast<std::uint16_t>((bits[static_cast<std::size_t>(5 + i)] & 1u) << i);
    }
    out.valid = true;
    out.rate_idx = ridx;
    out.length_bytes = len;
    return out;
}

std::uint16_t compute_ppdu_lsig_length(WifiStandard std,
                                       std::size_t psdu_bytes,
                                       std::size_t n_ltf,
                                       std::size_t num_data_syms,
                                       bool short_gi,
                                       int gi_code,
                                       std::size_t extra_sig_syms,
                                       bool is_he_mu,
                                       int ltf_mult) noexcept {
    if (std == WifiStandard::Dot11ag) {
        return static_cast<std::uint16_t>(std::min<std::size_t>(4095, psdu_bytes));
    }
    if (std == WifiStandard::Dot11n || std == WifiStandard::Dot11ac) {
        const double pre_us =
            ((std == WifiStandard::Dot11ac) ? 16.0 : 12.0) + 4.0 * static_cast<double>(n_ltf);
        const double t_sym_us = short_gi ? 3.6 : 4.0;
        const double total_us = pre_us + static_cast<double>(num_data_syms) * t_sym_us;
        const auto n_4us = static_cast<int>(std::ceil((total_us - 1.0e-9) / 4.0));
        return static_cast<std::uint16_t>(std::clamp(3 * n_4us - 3, 3, 4095));
    }
    const double t_cp_us = (gi_code == 0) ? 0.8 : (gi_code == 2 ? 3.2 : 1.6);
    const double t_ltf_body_us = (ltf_mult == 1) ? 3.2 : (ltf_mult == 2 ? 6.4 : 12.8);
    const double t_ltf_us = t_ltf_body_us + t_cp_us;
    const double t_sym_us = 12.8 + t_cp_us;
    const double pre_us = 16.0 + 4.0 * static_cast<double>(extra_sig_syms) +
                          t_ltf_us * static_cast<double>(n_ltf);
    const double total_us = pre_us + static_cast<double>(num_data_syms) * t_sym_us;
    const auto n_4us = static_cast<int>(std::ceil((total_us - 1.0e-9) / 4.0));
    if (std == WifiStandard::Dot11ax) {
        // IEEE 802.11ax §27.3.11.5:
        // - HE SU / HE TB: m = 2 so (L_LENGTH % 3) == 1
        // - HE MU:         m = 1 so (L_LENGTH % 3) == 2
        if (is_he_mu) {
            return static_cast<std::uint16_t>(std::clamp(3 * n_4us - 4, 2, 4094));
        }
        return static_cast<std::uint16_t>(std::clamp(3 * n_4us - 5, 1, 4093));
    }
    // IEEE 802.11be §36.3.12.5: m = 0 so (L_LENGTH % 3) == 0 identifies EHT!
    return static_cast<std::uint16_t>(std::clamp(3 * n_4us - 3, 3, 4095));
}

std::size_t recover_ppdu_num_data_syms(WifiStandard std,
                                       std::uint16_t lsig_len,
                                       std::size_t n_ltf,
                                       bool short_gi,
                                       bool sgi_disambig,
                                       int gi_code,
                                       std::size_t extra_sig_syms,
                                       bool is_he_mu,
                                       int ltf_mult) noexcept {
    if (std == WifiStandard::Dot11ac || std == WifiStandard::Dot11n) {
        const double pre_us =
            ((std == WifiStandard::Dot11ac) ? 16.0 : 12.0) + 4.0 * static_cast<double>(n_ltf);
        const double total_us = ((static_cast<int>(lsig_len) + 3) / 3) * 4.0;
        const double data_us = std::max(0.0, total_us - pre_us);
        if (short_gi) {
            const int n =
                static_cast<int>(std::floor((data_us + 1e-6) / 3.6)) - (sgi_disambig ? 1 : 0);
            return static_cast<std::size_t>(std::max(0, n));
        }
        return static_cast<std::size_t>(
            std::max(0, static_cast<int>(std::floor((data_us + 1e-6) / 4.0))));
    }
    const int pad_m = (std == WifiStandard::Dot11ax) ? (is_he_mu ? 4 : 5) : 3;
    const double t_cp_us = (gi_code == 0) ? 0.8 : (gi_code == 2 ? 3.2 : 1.6);
    const double t_ltf_body_us = (ltf_mult == 1) ? 3.2 : (ltf_mult == 2 ? 6.4 : 12.8);
    const double t_ltf_us = t_ltf_body_us + t_cp_us;
    const double t_sym_us = 12.8 + t_cp_us;
    const double pre_us = 16.0 + 4.0 * static_cast<double>(extra_sig_syms) +
                          t_ltf_us * static_cast<double>(n_ltf);
    const double total_us = ((static_cast<int>(lsig_len) + pad_m) / 3) * 4.0;
    const double data_us = std::max(0.0, total_us - pre_us);
    const int n_syms =
        static_cast<int>(std::floor((data_us + 1.0e-6) / t_sym_us)) - (sgi_disambig ? 1 : 0);
    return static_cast<std::size_t>(std::max(0, n_syms));
}

std::vector<std::uint8_t> encode_htsig_bits(int mcs,
                                            WifiBandwidth bw,
                                            std::uint16_t ht_length,
                                            bool ldpc,
                                            bool short_gi) {
    std::vector<std::uint8_t> bits(48, 0);
    for (int i = 0; i < 7; ++i) bits[static_cast<std::size_t>(i)] = (mcs >> i) & 1u;
    bits[7] = (bw == WifiBandwidth::Bw40) ? 1u : 0u;
    for (int i = 0; i < 16; ++i) bits[static_cast<std::size_t>(8 + i)] = (ht_length >> i) & 1u;
    bits[24] = 1;
    bits[25] = 1;
    bits[26] = 1;
    bits[30] = ldpc ? 1u : 0u;
    bits[31] = short_gi ? 1u : 0u;
    const std::uint8_t crc = compute_sig_crc8(std::span<const std::uint8_t>(bits.data(), 34));
    for (int i = 0; i < 8; ++i) bits[static_cast<std::size_t>(34 + i)] = (crc >> (7 - i)) & 1u;
    return bits;
}

DecodedHtSig decode_htsig_bits(std::span<const std::uint8_t> bits) {
    DecodedHtSig out;
    if (bits.size() < 48) return out;
    const std::uint8_t expected = compute_sig_crc8(bits.subspan(0, 34));
    std::uint8_t rx_crc = 0;
    for (int i = 0; i < 8; ++i) {
        rx_crc = static_cast<std::uint8_t>(
            (rx_crc << 1) | (bits[static_cast<std::size_t>(34 + i)] & 1u));
    }
    if (rx_crc != expected) return out;

    int mcs = 0;
    for (int i = 0; i < 7; ++i) mcs |= ((bits[static_cast<std::size_t>(i)] & 1u) << i);
    // Reject unsupported HT-SIG modes: MCS > 31, STBC (B28..B29 != 0), or Ness ELTFs (B32..B33 != 0).
    if (mcs > 31 || ((bits[28] | bits[29] | bits[32] | bits[33]) & 1u) != 0u) return out;
    std::uint16_t len = 0;
    for (int i = 0; i < 16; ++i) {
        len |= static_cast<std::uint16_t>((bits[static_cast<std::size_t>(8 + i)] & 1u) << i);
    }
    out.valid = true;
    out.mcs = mcs;
    out.bw = bits[7] ? WifiBandwidth::Bw40 : WifiBandwidth::Bw20;
    out.ht_length = len;
    out.ldpc = (bits[30] != 0);
    out.short_gi = (bits[31] != 0);
    out.n_sts = static_cast<std::size_t>(std::clamp(mcs / 8 + 1, 1, 4));
    return out;
}

std::vector<std::uint8_t> encode_vhtsiga_bits(WifiBandwidth bw,
                                              std::size_t n_sts,
                                              int mcs,
                                              bool ldpc,
                                              bool short_gi,
                                              bool sgi_disambig,
                                              std::uint16_t partial_aid,
                                              bool ldpc_extra_sym) {
    // IEEE 802.11ac-2013 Table 21-12 (VHT-SIG-A1 & VHT-SIG-A2):
    // B13..B21 carries genuine 9-bit Partial AID; B27 carries LDPC Extra OFDM Symbol.
    std::vector<std::uint8_t> bits(48, 0);
    int bw_code = 0;
    if (bw == WifiBandwidth::Bw40) bw_code = 1;
    else if (bw == WifiBandwidth::Bw80) bw_code = 2;
    else if (bw == WifiBandwidth::Bw160) bw_code = 3;

    bits[0] = bw_code & 1u;
    bits[1] = (bw_code >> 1) & 1u;
    bits[2] = 1u; // Reserved = 1
    const std::size_t nsts_field = std::clamp<std::size_t>(n_sts, 1, 4) - 1;
    for (int i = 0; i < 3; ++i) bits[static_cast<std::size_t>(10 + i)] = (nsts_field >> i) & 1u;
    for (int i = 0; i < 9; ++i) bits[static_cast<std::size_t>(13 + i)] = (partial_aid >> i) & 1u;
    bits[22] = 1u; // TXOP_PS_NOT_ALLOWED = 1
    bits[23] = 1u; // Reserved = 1

    bits[24] = short_gi ? 1u : 0u;
    bits[25] = (short_gi && sgi_disambig) ? 1u : 0u;
    bits[26] = ldpc ? 1u : 0u;
    bits[27] = (ldpc && ldpc_extra_sym) ? 1u : 0u;
    for (int i = 0; i < 4; ++i) bits[static_cast<std::size_t>(28 + i)] = (mcs >> i) & 1u;
    bits[33] = 1u; // Reserved = 1

    const std::uint8_t crc = compute_sig_crc8(std::span<const std::uint8_t>(bits.data(), 34));
    for (int i = 0; i < 8; ++i) bits[static_cast<std::size_t>(34 + i)] = (crc >> (7 - i)) & 1u;
    return bits;
}

DecodedVhtSigA decode_vhtsiga_bits(std::span<const std::uint8_t> bits) {
    DecodedVhtSigA out;
    if (bits.size() < 48) return out;
    const std::uint8_t expected = compute_sig_crc8(bits.subspan(0, 34));
    std::uint8_t rx_crc = 0;
    for (int i = 0; i < 8; ++i) {
        rx_crc = static_cast<std::uint8_t>(
            (rx_crc << 1) | (bits[static_cast<std::size_t>(34 + i)] & 1u));
    }
    if (rx_crc != expected) return out;

    // Reject unsupported VHT-SIG-A modes: STBC (B3 != 0) or MU-MIMO (Group ID 1..62).
    if ((bits[3] & 1u) != 0u) return out;
    int gid = 0;
    for (int i = 0; i < 6; ++i) gid |= ((bits[static_cast<std::size_t>(4 + i)] & 1u) << i);
    if (gid != 0 && gid != 63) return out;

    const int bw_code = (bits[0] & 1u) | ((bits[1] & 1u) << 1);
    static constexpr WifiBandwidth kBws[4] = {
        WifiBandwidth::Bw20, WifiBandwidth::Bw40, WifiBandwidth::Bw80, WifiBandwidth::Bw160
    };
    out.bw = kBws[bw_code];
    out.n_sts = static_cast<std::size_t>(
        ((bits[10] & 1u) | ((bits[11] & 1u) << 1) | ((bits[12] & 1u) << 2)) + 1);
    std::uint16_t paid = 0;
    for (int i = 0; i < 9; ++i) {
        paid |= static_cast<std::uint16_t>((bits[static_cast<std::size_t>(13 + i)] & 1u) << i);
    }
    out.partial_aid = paid;
    out.short_gi = (bits[24] != 0);
    out.sgi_disambig = (bits[25] != 0);
    out.ldpc = (bits[26] != 0);
    out.ldpc_extra_sym = (bits[27] != 0);
    out.mcs = (bits[28] & 1u) | ((bits[29] & 1u) << 1) |
              ((bits[30] & 1u) << 2) | ((bits[31] & 1u) << 3);
    const bool invalid_vht_combo =
        (out.bw == WifiBandwidth::Bw20 && out.mcs == 9 && out.n_sts != 3) ||
        (out.bw == WifiBandwidth::Bw80 && out.mcs == 6 && out.n_sts == 3) ||
        (out.bw == WifiBandwidth::Bw160 && out.mcs == 9 && out.n_sts == 3);
    out.valid = (!invalid_vht_combo && out.mcs <= 9 && out.n_sts >= 1 && out.n_sts <= 4);
    return out;
}

std::vector<std::uint8_t> encode_vhtsigb_bits(WifiBandwidth bw, std::size_t apep_bytes) {
    // IEEE 802.11ac-2013 §21.3.8.3.4 SU VHT-SIG-B (Length in 4-octet units + reserved 1s + 6 tail 0s)
    const auto len_4b = static_cast<std::uint32_t>((apep_bytes + 3) / 4);
    if (bw == WifiBandwidth::Bw20) {
        std::vector<std::uint8_t> b(26, 0);
        for (int i = 0; i < 17; ++i) b[static_cast<std::size_t>(i)] = (len_4b >> i) & 1u;
        b[17] = 1u;
        b[18] = 1u;
        b[19] = 1u;
        return b; // 26 info -> 52 coded bits
    }
    if (bw == WifiBandwidth::Bw40) {
        std::vector<std::uint8_t> b(27, 0);
        for (int i = 0; i < 19; ++i) b[static_cast<std::size_t>(i)] = (len_4b >> i) & 1u;
        b[19] = 1u;
        b[20] = 1u;
        return b; // 27 info -> 54 coded bits (repeated x2 = 108)
    }
    // 80/160 MHz: repeat 29-bit field 4x + 1 zero pad bit = 117 info bits -> 234 coded bits per 80M seg.
    std::vector<std::uint8_t> b29(29, 0);
    for (int i = 0; i < 21; ++i) b29[static_cast<std::size_t>(i)] = (len_4b >> i) & 1u;
    b29[21] = 1u;
    b29[22] = 1u;
    std::vector<std::uint8_t> b117;
    b117.reserve(117);
    for (int rep = 0; rep < 4; ++rep) b117.insert(b117.end(), b29.begin(), b29.end());
    b117.push_back(0u);
    return b117;
}

} // namespace astrolabe::standards::wifi::detail
