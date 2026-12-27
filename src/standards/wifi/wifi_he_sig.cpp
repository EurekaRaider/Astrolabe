#include "wifi_ofdma_ru_plan.hpp"

#include <algorithm>
#include <array>

namespace astrolabe::standards::wifi::detail {

using namespace sig_util;

namespace {

constexpr std::array<WifiBandwidth, 4> kHeBws = {
    WifiBandwidth::Bw20, WifiBandwidth::Bw40, WifiBandwidth::Bw80, WifiBandwidth::Bw160
};

struct HeUserSlotRef {
    int sb{-1};
    int center_seg{-1};
    int sub_ru_tones{0};
    std::size_t slot{0};
};

DecodedHeSigA decode_hesiga_mu(std::span<const std::uint8_t> bits52) noexcept {
    DecodedHeSigA out;
    out.is_mu = true;
    // Reject unsupported HE-MU modes: SIG-B MCS != 0 (B1..B3), SIG-B DCM (B4),
    // SIG-B Compression (B22), Doppler (B25), or STBC (B38).
    if (((bits52[1] | bits52[2] | bits52[3] | bits52[4] |
          bits52[22] | bits52[25] | bits52[38]) & 1u) != 0u) {
        return out;
    }
    const int bw_code = (bits52[15] & 1u) | ((bits52[16] & 1u) << 1) | ((bits52[17] & 1u) << 2);
    if (bw_code > 3) return out;
    out.bw = kHeBws[static_cast<std::size_t>(bw_code)];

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

    const int ltf_code = (bits52[34] & 1u) | ((bits52[35] & 1u) << 1) | ((bits52[36] & 1u) << 2);
    out.n_ltf = decode_he_eht_n_ltf_code(ltf_code);
    if (out.n_ltf == 0) return out;

    out.ldpc_extra_sym = (bits52[37] != 0);
    out.pre_fec_factor = decode_pre_fec_code((bits52[39] & 1u) | ((bits52[40] & 1u) << 1));
    out.pe_disambig = (bits52[41] != 0);
    out.valid = true;
    return out;
}

DecodedHeSigA decode_hesiga_su(std::span<const std::uint8_t> bits52) noexcept {
    DecodedHeSigA out;
    out.mcs = (bits52[3] & 1u) | ((bits52[4] & 1u) << 1) |
              ((bits52[5] & 1u) << 2) | ((bits52[6] & 1u) << 3);
    const int bw_code = (bits52[19] & 1u) | ((bits52[20] & 1u) << 1);
    out.bw = kHeBws[static_cast<std::size_t>(bw_code)];

    const int gi_ltf = (bits52[21] & 1u) | ((bits52[22] & 1u) << 1);
    const bool is_4x_08 = (gi_ltf == 3 && bits52[7] != 0 && bits52[35] != 0);
    // Reject reserved DCM=1&&STBC=1 (gi_ltf != 3), unsupported standalone DCM/STBC, and Doppler (B41).
    if (((bits52[7] != 0 || bits52[35] != 0) && !is_4x_08) || bits52[41] != 0) return out;
    if (gi_ltf == 0) { out.gi_code = 0; out.ltf_mult = 1; }
    else if (gi_ltf == 1) { out.gi_code = 0; out.ltf_mult = 2; }
    else if (gi_ltf == 2) { out.gi_code = 1; out.ltf_mult = 2; }
    else if (is_4x_08) { out.gi_code = 0; out.ltf_mult = 4; }
    else { out.gi_code = 2; out.ltf_mult = 4; }

    out.n_sts = static_cast<std::size_t>(
        ((bits52[23] & 1u) | ((bits52[24] & 1u) << 1) | ((bits52[25] & 1u) << 2)) + 1);
    out.n_ltf = (out.n_sts == 1) ? 1 : (out.n_sts == 2 ? 2 : 4);
    out.ldpc = (bits52[33] != 0);
    out.ldpc_extra_sym = (bits52[34] != 0);
    out.pre_fec_factor = decode_pre_fec_code((bits52[37] & 1u) | ((bits52[38] & 1u) << 1));
    out.pe_disambig = (bits52[39] != 0);
    out.valid = (out.mcs <= 11 && out.n_sts >= 1 && out.n_sts <= 4);
    return out;
}

bool decode_hesigb_cc_common(WifiBandwidth bw,
                             std::size_t cc_idx,
                             std::size_t n_ccs,
                             std::span<const std::uint8_t> cc_coded,
                             std::vector<HeUserSlotRef>& out_slots,
                             std::size_t& out_coded_off) {
    const auto n_sub20 = static_cast<std::size_t>(std::max(1, static_cast<int>(bw) / 20));
    std::vector<std::size_t> cc_sbs;
    for (std::size_t sb = cc_idx; sb < n_sub20; sb += n_ccs) cc_sbs.push_back(sb);
    std::vector<std::uint16_t> sb_codes(cc_sbs.size(), 113u);
    std::array<std::uint8_t, 4> c26{};
    std::size_t off = 0;

    for (std::size_t g = 0; g < cc_sbs.size(); g += 4) {
        const std::size_t take_sb = std::min<std::size_t>(4, cc_sbs.size() - g);
        const bool has_c26 = (bw >= WifiBandwidth::Bw80);
        const std::size_t info_len = take_sb * 8 + (has_c26 ? 1 : 0);
        const std::size_t clen = (info_len + 10) * 2;
        if (off + clen > cc_coded.size()) return false;
        const auto common = bcc_viterbi_decode_r12(cc_coded.subspan(off, clen));
        if (!check_crc4(common, info_len)) return false;
        for (std::size_t s = 0; s < take_sb; ++s) {
            std::uint16_t code = 0;
            for (int b = 0; b < 8; ++b) {
                code |= static_cast<std::uint16_t>(
                    (common[s * 8 + static_cast<std::size_t>(b)] & 1u) << b);
            }
            sb_codes[g + s] = code;
        }
        if (has_c26) {
            const std::size_t seg = (bw == WifiBandwidth::Bw80) ? 0u : (2 * (g / 4) + cc_idx);
            if (seg < c26.size()) c26[seg] = common[take_sb * 8] & 1u;
        }
        off += clen;
    }

    out_slots.clear();
    for (std::size_t i = 0; i < cc_sbs.size(); ++i) {
        const auto d = describe_subblock_code(sb_codes[i], false);
        for (std::size_t slot = 0; slot < d.n_users; ++slot) {
            out_slots.push_back(HeUserSlotRef{static_cast<int>(cc_sbs[i]), -1, d.ru_tones, slot});
        }
    }
    for (std::size_t seg = cc_idx; seg < n_sub20 / 4; seg += n_ccs) {
        if (c26[seg] != 0) out_slots.push_back(HeUserSlotRef{-1, static_cast<int>(seg), 26, 0});
    }
    out_coded_off = off;
    return true;
}

std::vector<std::uint8_t> encode_hesigb_single_cc(WifiBandwidth bw,
                                                  const OfdmaRuPlan& plan,
                                                  const std::vector<std::vector<std::uint8_t>>& all_users,
                                                  const std::vector<std::size_t>& user_cc_owner,
                                                  std::size_t cc_idx,
                                                  std::size_t n_ccs) {
    const std::size_t n_sub20 = plan.subblock_codes.size();
    std::vector<std::size_t> cc_sbs;
    for (std::size_t sb = cc_idx; sb < n_sub20; sb += n_ccs) cc_sbs.push_back(sb);
    std::vector<std::uint8_t> coded;
    for (std::size_t g = 0; g < cc_sbs.size(); g += 4) {
        const std::size_t take_sb = std::min<std::size_t>(4, cc_sbs.size() - g);
        const bool has_c26 = (bw >= WifiBandwidth::Bw80);
        const std::size_t info_len = take_sb * 8 + (has_c26 ? 1 : 0);
        std::vector<std::uint8_t> common(info_len, 0);
        for (std::size_t s = 0; s < take_sb; ++s) {
            const std::uint16_t code = plan.subblock_codes[cc_sbs[g + s]];
            for (int b = 0; b < 8; ++b) {
                common[s * 8 + static_cast<std::size_t>(b)] = (code >> b) & 1u;
            }
        }
        if (has_c26) {
            const std::size_t seg = (bw == WifiBandwidth::Bw80) ? 0u : (2 * (g / 4) + cc_idx);
            common[take_sb * 8] = (seg < plan.center26.size()) ? (plan.center26[seg] & 1u) : 0u;
        }
        append_crc4_and_tail(common, info_len);
        const auto c = bcc_encode(common, WifiCodeRate::R1_2);
        coded.insert(coded.end(), c.begin(), c.end());
    }
    std::vector<std::vector<std::uint8_t>> cc_users;
    for (std::size_t u = 0; u < all_users.size(); ++u) {
        if (user_cc_owner[u] == cc_idx) cc_users.push_back(all_users[u]);
    }
    encode_user_blocks_bcc(cc_users, 21, coded);
    return coded;
}

bool try_extract_active_he_user(WifiBandwidth bw,
                                const std::vector<HeUserSlotRef>& user_slots,
                                const std::vector<std::vector<std::uint8_t>>& users,
                                DecodedHeSigB& found) noexcept {
    for (std::size_t u = 0; !found.valid && u < users.size(); ++u) {
        std::uint16_t sta_id = 0;
        for (int b = 0; b < 11; ++b) {
            sta_id |= static_cast<std::uint16_t>((users[u][static_cast<std::size_t>(b)] & 1u) << b);
        }
        if (sta_id == kUnoccupiedStaId) continue;
        const auto& uref = user_slots[u];
        if (uref.center_seg >= 0) {
            found.ru_tones = 26;
            found.ru_index = uref.center_seg * 37 + 18;
        } else if (!map_subblock_slot_to_ru(bw, uref.sb, uref.sub_ru_tones, uref.slot,
                                            found.ru_tones, found.ru_index)) {
            return false;
        }
        if ((bw == WifiBandwidth::Bw20 && found.ru_tones == 242) ||
            (bw == WifiBandwidth::Bw40 && found.ru_tones == 484) ||
            (bw == WifiBandwidth::Bw80 && found.ru_tones == 996)) {
            found.ru_tones = 0;
            found.ru_index = 0;
        }
        found.n_sts = static_cast<std::size_t>(
            ((users[u][11] & 1u) | ((users[u][12] & 1u) << 1) | ((users[u][13] & 1u) << 2)) + 1);
        found.mcs = (users[u][15] & 1u) | ((users[u][16] & 1u) << 1) |
                    ((users[u][17] & 1u) << 2) | ((users[u][18] & 1u) << 3);
        if ((users[u][19] & 1u) != 0u) return false; // Unsupported HE-MU User DCM.
        found.ldpc = (users[u][20] != 0);
        found.valid = (found.mcs <= 11 && found.n_sts >= 1 && found.n_sts <= 4);
    }
    return true;
}

} // namespace

std::vector<std::uint8_t> encode_hesiga_su_bits(WifiBandwidth bw,
                                                int mcs,
                                                std::size_t n_sts,
                                                int gi_code,
                                                bool ldpc,
                                                bool ldpc_extra_sym,
                                                int pre_fec_factor,
                                                int ltf_mult,
                                                bool pe_disambig) {
    // IEEE Std 802.11ax-2021 Table 27-18 (HE SU PPDU HE-SIG-A; DCM=0, STBC=0):
    // gi_ltf = 0 (1x+0.8), 1 (2x+0.8), 2 (2x+1.6), 3 (4x+3.2).
    std::vector<std::uint8_t> bits(42, 0);
    const int bw_code = encode_he_bw(bw);
    const std::size_t nsts_f = std::clamp<std::size_t>(n_sts, 1, 4) - 1;
    int gi_ltf = 2;
    if (gi_code == 0) {
        gi_ltf = (ltf_mult == 1) ? 0 : 1;
    } else if (gi_code == 1) {
        gi_ltf = 2;
    } else {
        gi_ltf = 3;
    }

    bits[0] = 1u;
    bits[1] = 1u;
    bits[2] = 0u;
    for (int i = 0; i < 4; ++i) bits[static_cast<std::size_t>(3 + i)] = (mcs >> i) & 1u;
    bits[7] = 0u;
    bits[8] = 1u;
    bits[14] = 1u;
    for (int i = 0; i < 4; ++i) bits[static_cast<std::size_t>(15 + i)] = 1u;
    bits[19] = bw_code & 1u;
    bits[20] = (bw_code >> 1) & 1u;
    bits[21] = gi_ltf & 1u;
    bits[22] = (gi_ltf >> 1) & 1u;
    for (int i = 0; i < 3; ++i) bits[static_cast<std::size_t>(23 + i)] = (nsts_f >> i) & 1u;

    for (int i = 0; i < 7; ++i) bits[static_cast<std::size_t>(26 + i)] = 1u;
    bits[33] = ldpc ? 1u : 0u;
    bits[34] = (ldpc && ldpc_extra_sym) ? 1u : 0u;
    bits[35] = 0u;
    const int pf_code = encode_pre_fec_code(pre_fec_factor);
    bits[37] = pf_code & 1u;
    bits[38] = (pf_code >> 1) & 1u;
    bits[39] = pe_disambig ? 1u : 0u;
    bits[40] = 1u;
    append_crc4_and_tail(bits, 42);
    return bits;
}

std::vector<std::uint8_t> encode_hesiga_mu_bits(WifiBandwidth bw,
                                                std::size_t n_ltf,
                                                int gi_code,
                                                std::size_t num_sigb_syms,
                                                bool ldpc_extra_sym,
                                                int pre_fec_factor,
                                                int ltf_mult,
                                                bool pe_disambig) {
    std::vector<std::uint8_t> bits(42, 0);
    bits[5] = 1u;
    for (int i = 0; i < 4; ++i) bits[static_cast<std::size_t>(11 + i)] = 1u;
    const int bw_code = encode_he_bw(bw);
    for (int i = 0; i < 3; ++i) bits[static_cast<std::size_t>(15 + i)] = (bw_code >> i) & 1u;
    const std::size_t n_sigb = std::clamp<std::size_t>(num_sigb_syms, 1, 16) - 1;
    for (int i = 0; i < 4; ++i) bits[static_cast<std::size_t>(18 + i)] = (n_sigb >> i) & 1u;

    int gi_ltf = 2;
    if (gi_code == 0) gi_ltf = (ltf_mult == 4) ? 0 : 1;
    else if (gi_code == 1) gi_ltf = 2;
    else gi_ltf = 3;
    bits[23] = gi_ltf & 1u;
    bits[24] = (gi_ltf >> 1) & 1u;

    for (int i = 0; i < 7; ++i) bits[static_cast<std::size_t>(26 + i)] = 1u;
    bits[33] = 1u;
    const int ltf_code = encode_he_eht_n_ltf_code(n_ltf);
    for (int i = 0; i < 3; ++i) bits[static_cast<std::size_t>(34 + i)] = (ltf_code >> i) & 1u;
    bits[37] = ldpc_extra_sym ? 1u : 0u;
    const int pf_code = encode_pre_fec_code(pre_fec_factor);
    bits[39] = pf_code & 1u;
    bits[40] = (pf_code >> 1) & 1u;
    bits[41] = pe_disambig ? 1u : 0u;
    append_crc4_and_tail(bits, 42);
    return bits;
}

std::vector<std::uint8_t> encode_hesiga_tb_bits(WifiBandwidth bw) {
    std::vector<std::uint8_t> bits(42, 0);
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
    if (is_he_mu_lsig) return decode_hesiga_mu(bits52);
    if (bits52[0] != 0) return decode_hesiga_su(bits52);

    out.is_tb = true;
    const int bw_code = (bits52[24] & 1u) | ((bits52[25] & 1u) << 1);
    out.bw = kHeBws[static_cast<std::size_t>(bw_code)];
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
    if (bw >= WifiBandwidth::Bw160 && (ru_tones <= 0 || ru_tones == 1992)) {
        out_num_syms = 0;
        return {};
    }
    const int eff_ru_tones =
        (ru_tones > 0) ? ru_tones
                       : (bw == WifiBandwidth::Bw20 ? 242 : (bw == WifiBandwidth::Bw40 ? 484 : 996));
    const auto plan = build_ieee_ofdma_ru_plan(bw, eff_ru_tones, ru_index, false);
    const std::size_t n_sub20 = plan.subblock_codes.size();
    const std::size_t n_ccs = (bw >= WifiBandwidth::Bw40) ? 2u : 1u;

    std::vector<std::size_t> user_cc_owner;
    user_cc_owner.reserve(plan.total_users);
    for (std::size_t s = 0; s < n_sub20; ++s) {
        const auto d = describe_subblock_code(plan.subblock_codes[s], false);
        for (std::size_t slot = 0; slot < d.n_users; ++slot) user_cc_owner.push_back(s % n_ccs);
    }
    for (std::size_t seg = 0; seg < n_sub20 / 4; ++seg) {
        if (plan.center26[seg] != 0) user_cc_owner.push_back(seg % n_ccs);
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
    if (n_ccs == 1) {
        auto cc1 = encode_hesigb_single_cc(bw, plan, users, user_cc_owner, 0, 1);
        out_num_syms = std::max<std::size_t>(1, (cc1.size() + 51) / 52);
        cc1.resize(out_num_syms * 52, 0u);
        return cc1;
    }
    const auto cc1 = encode_hesigb_single_cc(bw, plan, users, user_cc_owner, 0, 2);
    const auto cc2 = encode_hesigb_single_cc(bw, plan, users, user_cc_owner, 1, 2);
    return pack_dual_cc_sig52_symbols(cc1, cc2, out_num_syms);
}

DecodedHeSigB decode_hesigb_coded_bits(WifiBandwidth bw, std::span<const std::uint8_t> coded_bits) {
    const std::size_t n_ccs = (bw >= WifiBandwidth::Bw40) ? 2u : 1u;
    std::array<std::vector<std::uint8_t>, 2> cc_bufs;
    if (n_ccs == 1) {
        cc_bufs[0].assign(coded_bits.begin(), coded_bits.end());
    } else {
        unpack_dual_cc_sig52_symbols(coded_bits, cc_bufs[0], cc_bufs[1]);
    }

    DecodedHeSigB found;
    for (std::size_t cc = 0; cc < n_ccs; ++cc) {
        std::vector<HeUserSlotRef> user_slots;
        std::size_t off = 0;
        if (!decode_hesigb_cc_common(bw, cc, n_ccs, cc_bufs[cc], user_slots, off)) {
            return DecodedHeSigB{};
        }
        std::vector<std::vector<std::uint8_t>> users;
        if (!decode_user_blocks_bcc(std::span<const std::uint8_t>(cc_bufs[cc]).subspan(off),
                                    user_slots.size(), 21, users)) {
            return DecodedHeSigB{};
        }
        if (!try_extract_active_he_user(bw, user_slots, users, found)) {
            return DecodedHeSigB{};
        }
    }
    return found;
}

} // namespace astrolabe::standards::wifi::detail
