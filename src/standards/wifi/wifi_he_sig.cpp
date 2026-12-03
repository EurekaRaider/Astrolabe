#include "wifi_ofdma_ru_plan.hpp"

#include <algorithm>
#include <cmath>

namespace astrolabe::standards::wifi::detail {

using namespace sig_util;

std::vector<std::uint8_t> encode_hesiga_su_bits(WifiBandwidth bw,
                                                int mcs,
                                                std::size_t n_sts,
                                                int gi_code,
                                                bool ldpc,
                                                bool ldpc_extra_sym,
                                                int pre_fec_factor,
                                                int ltf_mult) {
    // IEEE Std 802.11ax-2021 Table 27-20: HE SU PPDU HE-SIG-A1 (B0..B25) & HE-SIG-A2 (B26..B51)
    // GI+LTF Size (B21..B22):
    //   0 = 1x LTF + 0.8us, 1 = 2x LTF + 0.8us, 2 = 2x LTF + 1.6us,
    //   3 = 4x LTF + 3.2us (or 4x LTF + 0.8us when DCM=1 & STBC=1!)
    std::vector<std::uint8_t> bits(42, 0);
    const int bw_code = encode_he_bw(bw);
    const std::size_t nsts_f = std::clamp<std::size_t>(n_sts, 1, 4) - 1;
    const bool is_4x_08 = (ltf_mult == 4 && gi_code == 0);
    int gi_ltf = 2;
    if (gi_code == 0) {
        gi_ltf = (ltf_mult == 1) ? 0 : (is_4x_08 ? 3 : 1);
    } else if (gi_code == 1) {
        gi_ltf = 2; // 2x HE-LTF + 1.6 us GI
    } else {
        gi_ltf = 3; // 4x HE-LTF + 3.2 us GI
    }

    bits[0] = 1u;  // Format = 1 (HE SU)
    bits[1] = 1u;  // Beam Change
    bits[2] = 0u;  // UL/DL
    for (int i = 0; i < 4; ++i) bits[static_cast<std::size_t>(3 + i)] = (mcs >> i) & 1u;
    bits[7] = is_4x_08 ? 1u : 0u; // DCM (1 with STBC=1 signals 4x LTF + 0.8us GI)
    bits[8] = 1u;                 // BSS Color = 1
    bits[14] = 1u;                // Reserved = 1
    for (int i = 0; i < 4; ++i) bits[static_cast<std::size_t>(15 + i)] = 1u;
    bits[19] = bw_code & 1u;
    bits[20] = (bw_code >> 1) & 1u;
    bits[21] = gi_ltf & 1u;
    bits[22] = (gi_ltf >> 1) & 1u;
    for (int i = 0; i < 3; ++i) bits[static_cast<std::size_t>(23 + i)] = (nsts_f >> i) & 1u;

    for (int i = 0; i < 7; ++i) bits[static_cast<std::size_t>(26 + i)] = 1u; // TXOP = 127
    bits[33] = ldpc ? 1u : 0u;
    bits[34] = (ldpc && ldpc_extra_sym) ? 1u : 0u;
    bits[35] = is_4x_08 ? 1u : 0u; // STBC (1 with DCM=1 signals 4x LTF + 0.8us GI)
    bits[36] = 0u;
    const int pf_code = encode_pre_fec_code(pre_fec_factor);
    bits[37] = pf_code & 1u;
    bits[38] = (pf_code >> 1) & 1u;
    bits[39] = 0u;
    bits[40] = 1u; // Reserved = 1
    bits[41] = 0u;
    append_crc4_and_tail(bits, 42);
    return bits;
}

std::vector<std::uint8_t> encode_hesiga_mu_bits(WifiBandwidth bw,
                                                std::size_t n_ltf,
                                                int gi_code,
                                                std::size_t num_sigb_syms,
                                                bool ldpc_extra_sym,
                                                int pre_fec_factor,
                                                int ltf_mult) {
    // IEEE Std 802.11ax-2021 Table 27-21: HE MU PPDU HE-SIG-A1 & HE-SIG-A2
    // GI+LTF Size (B23..B24):
    //   0 = 4x LTF + 0.8us, 1 = 2x LTF + 0.8us, 2 = 2x LTF + 1.6us, 3 = 4x LTF + 3.2us!
    std::vector<std::uint8_t> bits(42, 0);
    bits[0] = 0u;
    bits[5] = 1u;
    for (int i = 0; i < 4; ++i) bits[static_cast<std::size_t>(11 + i)] = 1u;
    const int bw_code = encode_he_bw(bw);
    for (int i = 0; i < 3; ++i) bits[static_cast<std::size_t>(15 + i)] = (bw_code >> i) & 1u;
    const std::size_t n_sigb = std::clamp<std::size_t>(num_sigb_syms, 1, 16) - 1;
    for (int i = 0; i < 4; ++i) bits[static_cast<std::size_t>(18 + i)] = (n_sigb >> i) & 1u;
    bits[22] = 0u; // SIGB Compression = 0
    int gi_ltf = 2;
    if (gi_code == 0) {
        gi_ltf = (ltf_mult == 4) ? 0 : 1;
    } else if (gi_code == 1) {
        gi_ltf = 2;
    } else {
        gi_ltf = 3;
    }
    bits[23] = gi_ltf & 1u;
    bits[24] = (gi_ltf >> 1) & 1u;
    bits[25] = 0u;

    for (int i = 0; i < 7; ++i) bits[static_cast<std::size_t>(26 + i)] = 1u;
    bits[33] = 1u; // Reserved = 1
    const int ltf_code = (n_ltf <= 1) ? 0 : (n_ltf == 2 ? 1 : 2);
    for (int i = 0; i < 3; ++i) bits[static_cast<std::size_t>(34 + i)] = (ltf_code >> i) & 1u;
    bits[37] = ldpc_extra_sym ? 1u : 0u;
    bits[38] = 0u;
    const int pf_code = encode_pre_fec_code(pre_fec_factor);
    bits[39] = pf_code & 1u;
    bits[40] = (pf_code >> 1) & 1u;
    bits[41] = 0u;
    append_crc4_and_tail(bits, 42);
    return bits;
}

std::vector<std::uint8_t> encode_hesiga_tb_bits(WifiBandwidth bw) {
    // IEEE Std 802.11ax-2021 Table 27-22: HE TB PPDU HE-SIG-A1 & HE-SIG-A2 (B33..B41 = all 1s)
    std::vector<std::uint8_t> bits(42, 0);
    bits[0] = 0u;
    bits[1] = 1u;
    for (int i = 0; i < 16; ++i) bits[static_cast<std::size_t>(7 + i)] = 1u;
    bits[23] = 1u;
    const int bw_code = encode_he_bw(bw);
    bits[24] = bw_code & 1u;
    bits[25] = (bw_code >> 1) & 1u;
    for (int i = 0; i < 7; ++i) bits[static_cast<std::size_t>(26 + i)] = 1u;
    for (int i = 0; i < 9; ++i) bits[static_cast<std::size_t>(33 + i)] = 1u;
    append_crc4_and_tail(bits, 42);
    return bits;
}

DecodedHeSigA decode_hesiga_bits(std::span<const std::uint8_t> bits52, bool is_he_mu_lsig) {
    DecodedHeSigA out;
    if (bits52.size() < 52 || !check_crc4(bits52, 42)) return out;

    static constexpr WifiBandwidth kBws[4] = {
        WifiBandwidth::Bw20, WifiBandwidth::Bw40, WifiBandwidth::Bw80, WifiBandwidth::Bw160
    };
    if (is_he_mu_lsig) {
        out.is_mu = true;
        const int bw_code =
            (bits52[15] & 1u) | ((bits52[16] & 1u) << 1) | ((bits52[17] & 1u) << 2);
        if (bw_code > 3) return out;
        out.bw = kBws[bw_code];
        std::size_t n_sigb = 0;
        for (int i = 0; i < 4; ++i) {
            n_sigb |= (static_cast<std::size_t>(bits52[static_cast<std::size_t>(18 + i)] & 1u) << i);
        }
        out.num_sigb_syms = n_sigb + 1;
        const int gi_ltf = (bits52[23] & 1u) | ((bits52[24] & 1u) << 1);
        if (gi_ltf == 0) { out.gi_code = 0; out.ltf_mult = 4; }
        else if (gi_ltf == 1) { out.gi_code = 0; out.ltf_mult = 2; }
        else if (gi_ltf == 2) { out.gi_code = 1; out.ltf_mult = 2; }
        else { out.gi_code = 2; out.ltf_mult = 4; }
        out.ldpc_extra_sym = (bits52[37] != 0);
        out.pre_fec_factor = decode_pre_fec_code((bits52[39] & 1u) | ((bits52[40] & 1u) << 1));
        out.valid = true;
        return out;
    }

    if (bits52[0] != 0) {
        out.mcs = (bits52[3] & 1u) | ((bits52[4] & 1u) << 1) |
                  ((bits52[5] & 1u) << 2) | ((bits52[6] & 1u) << 3);
        const int bw_code = (bits52[19] & 1u) | ((bits52[20] & 1u) << 1);
        out.bw = kBws[bw_code];
        const int gi_ltf = (bits52[21] & 1u) | ((bits52[22] & 1u) << 1);
        const bool is_4x_08 = (gi_ltf == 3 && bits52[7] != 0 && bits52[35] != 0);
        if (gi_ltf == 0) { out.gi_code = 0; out.ltf_mult = 1; }
        else if (gi_ltf == 1) { out.gi_code = 0; out.ltf_mult = 2; }
        else if (gi_ltf == 2) { out.gi_code = 1; out.ltf_mult = 2; }
        else if (is_4x_08) { out.gi_code = 0; out.ltf_mult = 4; }
        else { out.gi_code = 2; out.ltf_mult = 4; }
        out.n_sts = static_cast<std::size_t>(
            ((bits52[23] & 1u) | ((bits52[24] & 1u) << 1) | ((bits52[25] & 1u) << 2)) + 1);
        out.ldpc = (bits52[33] != 0);
        out.ldpc_extra_sym = (bits52[34] != 0);
        out.pre_fec_factor = decode_pre_fec_code((bits52[37] & 1u) | ((bits52[38] & 1u) << 1));
        out.valid = (out.mcs <= 11 && out.n_sts >= 1 && out.n_sts <= 4);
        return out;
    }

    out.is_tb = true;
    const int bw_code = (bits52[24] & 1u) | ((bits52[25] & 1u) << 1);
    out.bw = kBws[bw_code];
    out.valid = true;
    return out;
}

std::vector<std::uint8_t> encode_hesigb_coded_bits(WifiBandwidth bw,
                                                   int mcs,
                                                   std::size_t n_sts,
                                                   bool ldpc,
                                                   int ru_tones,
                                                   int ru_index,
                                                   std::size_t& out_num_syms) {
    // IEEE Std 802.11ax-2021 §27.3.11.8 Table 27-24 / Table 27-26 / Table 27-27:
    // Common block(s): 8-bit RU Allocation per 20 MHz subblock (up to 4 per block) + Center 26-tone
    // bit (when >= 80 MHz) + CRC-4 + 6 Tail; User block(s): 21-bit User fields paired 2-per-BCC-block!
    const auto plan = build_ieee_ofdma_ru_plan(bw, ru_tones, ru_index, false);
    const std::size_t n_sub20 = plan.subblock_codes.size();
    std::vector<std::uint8_t> coded;

    for (std::size_t g = 0; g < n_sub20; g += 4) {
        const std::size_t take_sb = std::min<std::size_t>(4, n_sub20 - g);
        const bool has_c26 = (bw >= WifiBandwidth::Bw80);
        const std::size_t info_len = take_sb * 8 + (has_c26 ? 1 : 0);
        std::vector<std::uint8_t> common(info_len, 0);
        for (std::size_t s = 0; s < take_sb; ++s) {
            const std::uint16_t code = plan.subblock_codes[g + s];
            for (int b = 0; b < 8; ++b) {
                common[s * 8 + static_cast<std::size_t>(b)] = (code >> b) & 1u;
            }
        }
        if (has_c26) {
            common[take_sb * 8] = plan.center26[g / 4] & 1u;
        }
        append_crc4_and_tail(common, info_len);
        const auto c = bcc_encode(common, WifiCodeRate::R1_2);
        coded.insert(coded.end(), c.begin(), c.end());
    }

    std::vector<std::vector<std::uint8_t>> users(plan.total_users, std::vector<std::uint8_t>(21, 0));
    const std::size_t nsts_f = std::clamp<std::size_t>(n_sts, 1, 4) - 1;
    for (std::size_t u = 0; u < plan.total_users; ++u) {
        const std::uint16_t sta_id = (u == plan.active_user_pos) ? kActiveStaId : kUnoccupiedStaId;
        for (int b = 0; b < 11; ++b) users[u][static_cast<std::size_t>(b)] = (sta_id >> b) & 1u;
        if (u == plan.active_user_pos) {
            for (int b = 0; b < 3; ++b) users[u][static_cast<std::size_t>(11 + b)] = (nsts_f >> b) & 1u;
            for (int b = 0; b < 4; ++b) users[u][static_cast<std::size_t>(15 + b)] = (mcs >> b) & 1u;
            users[u][20] = ldpc ? 1u : 0u;
        }
    }
    encode_user_blocks_bcc(users, 21, coded);

    out_num_syms = (coded.size() + 51) / 52;
    coded.resize(out_num_syms * 52, 0u);
    return coded;
}

DecodedHeSigB decode_hesigb_coded_bits(WifiBandwidth bw, std::span<const std::uint8_t> coded_bits) {
    DecodedHeSigB out;
    const std::size_t n_sub20 = static_cast<std::size_t>(std::max(1, static_cast<int>(bw) / 20));
    std::vector<std::uint16_t> sb_codes(n_sub20, 113u);
    std::array<std::uint8_t, 4> c26{};
    std::size_t off = 0;

    for (std::size_t g = 0; g < n_sub20; g += 4) {
        const std::size_t take_sb = std::min<std::size_t>(4, n_sub20 - g);
        const bool has_c26 = (bw >= WifiBandwidth::Bw80);
        const std::size_t info_len = take_sb * 8 + (has_c26 ? 1 : 0);
        const std::size_t clen = (info_len + 10) * 2;
        if (off + clen > coded_bits.size()) return out;
        const auto common = bcc_viterbi_decode_r12(coded_bits.subspan(off, clen));
        if (!check_crc4(common, info_len)) return out;
        for (std::size_t s = 0; s < take_sb; ++s) {
            std::uint16_t code = 0;
            for (int b = 0; b < 8; ++b) {
                code |= static_cast<std::uint16_t>(
                    (common[s * 8 + static_cast<std::size_t>(b)] & 1u) << b);
            }
            sb_codes[g + s] = code;
        }
        if (has_c26) c26[g / 4] = common[take_sb * 8] & 1u;
        off += clen;
    }

    struct UserSlotRef {
        int sb{-1};
        int center_seg{-1};
        int sub_ru_tones{0};
        std::size_t slot{0};
    };
    std::vector<UserSlotRef> user_slots;
    for (std::size_t s = 0; s < n_sub20; ++s) {
        const auto d = describe_subblock_code(sb_codes[s], false);
        for (std::size_t slot = 0; slot < d.n_users; ++slot) {
            user_slots.push_back(UserSlotRef{static_cast<int>(s), -1, d.ru_tones, slot});
        }
    }
    for (std::size_t seg = 0; seg < n_sub20 / 4; ++seg) {
        if (c26[seg] != 0) {
            user_slots.push_back(UserSlotRef{-1, static_cast<int>(seg), 26, 0});
        }
    }
    const std::size_t total_users = user_slots.size();
    if (total_users == 0) return out;

    std::vector<std::vector<std::uint8_t>> users;
    if (!decode_user_blocks_bcc(coded_bits.subspan(off), total_users, 21, users)) return out;

    for (std::size_t u = 0; u < users.size(); ++u) {
        std::uint16_t sta_id = 0;
        for (int b = 0; b < 11; ++b) {
            sta_id |= static_cast<std::uint16_t>((users[u][static_cast<std::size_t>(b)] & 1u) << b);
        }
        if (sta_id == kUnoccupiedStaId) continue;

        const auto& uref = user_slots[u];
        if (uref.center_seg >= 0) {
            out.ru_tones = 26;
            out.ru_index = uref.center_seg * 37 + 18;
        } else {
            if (!map_subblock_slot_to_ru(bw, uref.sb, uref.sub_ru_tones, uref.slot, out.ru_tones,
                                         out.ru_index)) {
                return out;
            }
        }
        // Map full-BW single RU back to ru_tones=0 if it spans the entire PPDU BW
        if ((bw == WifiBandwidth::Bw20 && out.ru_tones == 242) ||
            (bw == WifiBandwidth::Bw40 && out.ru_tones == 484) ||
            (bw == WifiBandwidth::Bw80 && out.ru_tones == 996)) {
            out.ru_tones = 0;
            out.ru_index = 0;
        }
        out.n_sts = static_cast<std::size_t>(
            ((users[u][11] & 1u) | ((users[u][12] & 1u) << 1) | ((users[u][13] & 1u) << 2)) + 1);
        out.mcs = (users[u][15] & 1u) | ((users[u][16] & 1u) << 1) |
                  ((users[u][17] & 1u) << 2) | ((users[u][18] & 1u) << 3);
        out.ldpc = (users[u][20] != 0);
        out.valid = (out.mcs <= 11 && out.n_sts >= 1 && out.n_sts <= 4);
        return out;
    }
    return out;
}


} // namespace astrolabe::standards::wifi::detail
