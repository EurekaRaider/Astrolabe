#include "wifi_ofdma_ru_plan.hpp"

#include <algorithm>
#include <array>

namespace astrolabe::standards::wifi::detail {

using namespace sig_util;

namespace {

struct EhtUserSlotRef {
    int sb{-1};
    int center_seg{-1};
    int sub_ru_tones{0};
    std::size_t slot{0};
};

int encode_eht_gi_ltf(int gi_code, int ltf_mult) noexcept {
    if (gi_code == 0) return (ltf_mult == 2) ? 0 : 2;
    if (gi_code == 1) return 1;
    return 3;
}

void apply_eht_common_hdr_fields(std::span<const std::uint8_t> common,
                                 DecodedEhtSig& out,
                                 bool& out_ltf_ok) noexcept {
    const int gi_ltf = (common[4] & 1u) | ((common[5] & 1u) << 1);
    if (gi_ltf == 0) { out.gi_code = 0; out.ltf_mult = 2; }
    else if (gi_ltf == 1) { out.gi_code = 1; out.ltf_mult = 2; }
    else if (gi_ltf == 2) { out.gi_code = 0; out.ltf_mult = 4; }
    else { out.gi_code = 2; out.ltf_mult = 4; }

    const int ltf_code = (common[6] & 1u) | ((common[7] & 1u) << 1) | ((common[8] & 1u) << 2);
    out.n_ltf = decode_he_eht_n_ltf_code(ltf_code);
    out_ltf_ok = (out.n_ltf > 0);
    out.ldpc_extra_sym = (common[9] != 0);
    out.pre_fec_factor = decode_pre_fec_code((common[10] & 1u) | ((common[11] & 1u) << 1));
}

void write_eht_common_hdr_bits(std::vector<std::uint8_t>& common,
                               int gi_ltf,
                               int ltf_code,
                               bool ldpc_extra,
                               int pf_code) noexcept {
    for (int i = 0; i < 4; ++i) common[static_cast<std::size_t>(i)] = 1u;
    common[4] = gi_ltf & 1u;
    common[5] = (gi_ltf >> 1) & 1u;
    for (int i = 0; i < 3; ++i) common[static_cast<std::size_t>(6 + i)] = (ltf_code >> i) & 1u;
    common[9] = ldpc_extra ? 1u : 0u;
    common[10] = pf_code & 1u;
    common[11] = (pf_code >> 1) & 1u;
}

std::vector<std::uint8_t> encode_ehtsig_ofdma_single_cc(
    WifiBandwidth bw,
    const OfdmaRuPlan& plan,
    const std::vector<std::vector<std::uint8_t>>& all_users,
    const std::vector<std::size_t>& user_cc_owner,
    std::size_t cc_idx,
    std::size_t n_ccs,
    int gi_ltf,
    int ltf_code,
    bool ldpc_extra,
    int pf_code) {
    const std::size_t n_sub20 = plan.subblock_codes.size();
    std::vector<std::size_t> cc_sbs;
    for (std::size_t sb = cc_idx; sb < n_sub20; sb += n_ccs) cc_sbs.push_back(sb);
    std::vector<std::uint8_t> coded;
    for (std::size_t g = 0; g < cc_sbs.size(); g += 4) {
        const std::size_t take_sb = std::min<std::size_t>(4, cc_sbs.size() - g);
        const bool has_hdr = (g == 0);
        const bool has_c26 = (bw >= WifiBandwidth::Bw80);
        const std::size_t hdr_len = has_hdr ? 14 : 0;
        const std::size_t info_len = hdr_len + take_sb * 9 + (has_c26 ? 1 : 0);
        std::vector<std::uint8_t> common(info_len, 0);
        if (has_hdr) {
            write_eht_common_hdr_bits(common, gi_ltf, ltf_code, ldpc_extra, pf_code);
            common[13] = 1u;
        }
        for (std::size_t s = 0; s < take_sb; ++s) {
            const std::uint16_t code = plan.subblock_codes[cc_sbs[g + s]];
            for (int b = 0; b < 9; ++b) {
                common[hdr_len + s * 9 + static_cast<std::size_t>(b)] = (code >> b) & 1u;
            }
        }
        if (has_c26) {
            const std::size_t seg = (bw == WifiBandwidth::Bw80) ? 0u : (2 * (g / 4) + cc_idx);
            common[hdr_len + take_sb * 9] =
                (seg < plan.center26.size()) ? (plan.center26[seg] & 1u) : 0u;
        }
        append_crc4_and_tail(common, info_len);
        const auto c = bcc_encode(common, WifiCodeRate::R1_2);
        coded.insert(coded.end(), c.begin(), c.end());
    }
    std::vector<std::vector<std::uint8_t>> cc_users;
    for (std::size_t u = 0; u < all_users.size(); ++u) {
        if (user_cc_owner[u] == cc_idx) cc_users.push_back(all_users[u]);
    }
    encode_user_blocks_bcc(cc_users, 22, coded);
    return coded;
}

std::vector<std::uint8_t> encode_ehtsig_ofdma_blocks(WifiBandwidth bw,
                                                     int mcs,
                                                     std::size_t n_sts,
                                                     bool ldpc,
                                                     int ru_tones,
                                                     int ru_index,
                                                     int gi_ltf,
                                                     int ltf_code,
                                                     bool ldpc_extra,
                                                     int pf_code,
                                                     std::size_t& out_num_syms) {
    const auto plan = build_ieee_ofdma_ru_plan(bw, ru_tones, ru_index, true);
    const std::size_t n_sub20 = plan.subblock_codes.size();
    const std::size_t n_ccs = (bw >= WifiBandwidth::Bw40) ? 2u : 1u;

    std::vector<std::size_t> user_cc_owner;
    user_cc_owner.reserve(plan.total_users);
    for (std::size_t s = 0; s < n_sub20; ++s) {
        const auto d = describe_subblock_code(plan.subblock_codes[s], true);
        for (std::size_t slot = 0; slot < d.n_users; ++slot) user_cc_owner.push_back(s % n_ccs);
    }
    for (std::size_t seg = 0; seg < n_sub20 / 4; ++seg) {
        if (plan.center26[seg] != 0) user_cc_owner.push_back(seg % n_ccs);
    }

    std::vector<std::vector<std::uint8_t>> users(plan.total_users, std::vector<std::uint8_t>(22, 0));
    const std::size_t nsts_f = std::clamp<std::size_t>(n_sts, 1, 4) - 1;
    for (std::size_t u = 0; u < plan.total_users; ++u) {
        const std::uint16_t sta_id = (u == plan.active_user_pos) ? kActiveStaId : kUnoccupiedStaId;
        for (int b = 0; b < 11; ++b) users[u][static_cast<std::size_t>(b)] = (sta_id >> b) & 1u;
        if (u == plan.active_user_pos) {
            for (int b = 0; b < 4; ++b) users[u][static_cast<std::size_t>(11 + b)] = (mcs >> b) & 1u;
            for (int b = 0; b < 4; ++b) users[u][static_cast<std::size_t>(16 + b)] = (nsts_f >> b) & 1u;
            users[u][21] = ldpc ? 1u : 0u;
        }
    }

    auto cc1 = encode_ehtsig_ofdma_single_cc(bw, plan, users, user_cc_owner, 0, n_ccs, gi_ltf,
                                             ltf_code, ldpc_extra, pf_code);
    if (n_ccs == 1) {
        out_num_syms = std::max<std::size_t>(1, (cc1.size() + 51) / 52);
        cc1.resize(out_num_syms * 52, 0u);
        return cc1;
    }
    const auto cc2 = encode_ehtsig_ofdma_single_cc(bw, plan, users, user_cc_owner, 1, n_ccs, gi_ltf,
                                                   ltf_code, ldpc_extra, pf_code);
    return pack_dual_cc_sig52_symbols(cc1, cc2, out_num_syms);
}

bool decode_ehtsig_ofdma_cc_common(WifiBandwidth bw,
                                   std::size_t cc_idx,
                                   std::size_t n_ccs,
                                   std::span<const std::uint8_t> cc_coded,
                                   DecodedEhtSig& out,
                                   std::vector<EhtUserSlotRef>& out_slots,
                                   std::size_t& out_coded_off) {
    const auto n_sub20 = static_cast<std::size_t>(std::max(1, static_cast<int>(bw) / 20));
    std::vector<std::size_t> cc_sbs;
    for (std::size_t sb = cc_idx; sb < n_sub20; sb += n_ccs) cc_sbs.push_back(sb);
    std::vector<std::uint16_t> sb_codes(cc_sbs.size(), 28u);
    std::array<std::uint8_t, 4> c26{};
    std::size_t off = 0;

    for (std::size_t g = 0; g < cc_sbs.size(); g += 4) {
        const std::size_t take_sb = std::min<std::size_t>(4, cc_sbs.size() - g);
        const bool has_hdr = (g == 0);
        const bool has_c26 = (bw >= WifiBandwidth::Bw80);
        const std::size_t hdr_len = has_hdr ? 14 : 0;
        const std::size_t info_len = hdr_len + take_sb * 9 + (has_c26 ? 1 : 0);
        const std::size_t clen = (info_len + 10) * 2;
        if (off + clen > cc_coded.size()) return false;
        const auto common = bcc_viterbi_decode_r12(cc_coded.subspan(off, clen));
        if (!check_crc4(common, info_len)) return false;
        if (has_hdr) {
            bool ltf_ok = false;
            apply_eht_common_hdr_fields(common, out, ltf_ok);
            if (!ltf_ok) return false;
        }
        for (std::size_t s = 0; s < take_sb; ++s) {
            std::uint16_t code = 0;
            for (int b = 0; b < 9; ++b) {
                code |= static_cast<std::uint16_t>(
                    (common[hdr_len + s * 9 + static_cast<std::size_t>(b)] & 1u) << b);
            }
            sb_codes[g + s] = code;
        }
        if (has_c26) {
            const std::size_t seg = (bw == WifiBandwidth::Bw80) ? 0u : (2 * (g / 4) + cc_idx);
            if (seg < c26.size()) c26[seg] = common[hdr_len + take_sb * 9] & 1u;
        }
        off += clen;
    }

    out_slots.clear();
    for (std::size_t i = 0; i < cc_sbs.size(); ++i) {
        const auto d = describe_subblock_code(sb_codes[i], true);
        for (std::size_t slot = 0; slot < d.n_users; ++slot) {
            out_slots.push_back(EhtUserSlotRef{static_cast<int>(cc_sbs[i]), -1, d.ru_tones, slot});
        }
    }
    for (std::size_t seg = cc_idx; seg < n_sub20 / 4; seg += n_ccs) {
        if (c26[seg] != 0) out_slots.push_back(EhtUserSlotRef{-1, static_cast<int>(seg), 26, 0});
    }
    out_coded_off = off;
    return true;
}

bool try_extract_active_eht_user(WifiBandwidth bw,
                                 const std::vector<EhtUserSlotRef>& user_slots,
                                 const std::vector<std::vector<std::uint8_t>>& users,
                                 DecodedEhtSig& out) noexcept {
    for (std::size_t u = 0; !out.valid && u < users.size(); ++u) {
        std::uint16_t sta_id = 0;
        for (int b = 0; b < 11; ++b) {
            sta_id |= static_cast<std::uint16_t>((users[u][static_cast<std::size_t>(b)] & 1u) << b);
        }
        if (sta_id == kUnoccupiedStaId) continue;

        const auto& uref = user_slots[u];
        if (uref.center_seg >= 0) {
            out.ru_tones = 26;
            out.ru_index = uref.center_seg * 37 + 18;
        } else if (!map_subblock_slot_to_ru(bw, uref.sb, uref.sub_ru_tones, uref.slot,
                                            out.ru_tones, out.ru_index)) {
            return false;
        }
        out.mcs = (users[u][11] & 1u) | ((users[u][12] & 1u) << 1) |
                  ((users[u][13] & 1u) << 2) | ((users[u][14] & 1u) << 3);
        out.n_sts = static_cast<std::size_t>(
            ((users[u][16] & 1u) | ((users[u][17] & 1u) << 1) |
             ((users[u][18] & 1u) << 2) | ((users[u][19] & 1u) << 3)) + 1);
        out.ldpc = (users[u][21] != 0);
        out.valid = (out.mcs <= 13 && out.n_sts >= 1 && out.n_sts <= 4);
    }
    return true;
}

DecodedEhtSig decode_ehtsig_non_ofdma_cc(std::span<const std::uint8_t> cc_bits) {
    DecodedEhtSig out;
    constexpr std::size_t kCommonCoded = (17 + 10) * 2;
    if (cc_bits.size() < kCommonCoded + 64) return out;
    const auto common = bcc_viterbi_decode_r12(cc_bits.subspan(0, kCommonCoded));
    if (!check_crc4(common, 17)) return out;

    bool ltf_ok = false;
    apply_eht_common_hdr_fields(common, out, ltf_ok);
    if (!ltf_ok) return out;

    std::vector<std::vector<std::uint8_t>> users;
    if (!decode_user_blocks_bcc(cc_bits.subspan(kCommonCoded), 1, 22, users)) return out;
    out.mcs = (users[0][11] & 1u) | ((users[0][12] & 1u) << 1) |
              ((users[0][13] & 1u) << 2) | ((users[0][14] & 1u) << 3);
    out.n_sts = static_cast<std::size_t>(
        ((users[0][16] & 1u) | ((users[0][17] & 1u) << 1) |
         ((users[0][18] & 1u) << 2) | ((users[0][19] & 1u) << 3)) + 1);
    out.ldpc = (users[0][21] != 0);
    out.valid = (out.mcs <= 13 && out.n_sts >= 1 && out.n_sts <= 4);
    return out;
}

} // namespace

std::vector<std::uint8_t> encode_usig_bits(WifiBandwidth bw,
                                           bool has_partial_ru,
                                           std::size_t num_eht_sig_syms) {
    std::vector<std::uint8_t> bits(42, 0);
    int bw_code = 0;
    if (bw == WifiBandwidth::Bw40) bw_code = 1;
    else if (bw == WifiBandwidth::Bw80) bw_code = 2;
    else if (bw == WifiBandwidth::Bw160) bw_code = 3;
    else if (bw == WifiBandwidth::Bw320) bw_code = 4;
    for (int i = 0; i < 3; ++i) bits[static_cast<std::size_t>(3 + i)] = (bw_code >> i) & 1u;
    bits[7] = 1u;
    for (int i = 0; i < 7; ++i) bits[static_cast<std::size_t>(13 + i)] = 1u;
    for (int i = 0; i < 5; ++i) bits[static_cast<std::size_t>(20 + i)] = 1u;
    bits[25] = 1u;

    const std::uint8_t ppdu_type = has_partial_ru ? 0u : 1u;
    bits[26] = ppdu_type & 1u;
    bits[27] = (ppdu_type >> 1) & 1u;
    bits[28] = 1u;
    bits[34] = 1u;
    const std::size_t n_eht = std::clamp<std::size_t>(num_eht_sig_syms, 1, 32) - 1;
    for (int i = 0; i < 5; ++i) bits[static_cast<std::size_t>(37 + i)] = (n_eht >> i) & 1u;
    append_crc4_and_tail(bits, 42);
    return bits;
}

DecodedUSig decode_usig_bits(std::span<const std::uint8_t> bits52) {
    DecodedUSig out;
    if (bits52.size() < 52 || !check_crc4(bits52, 42)) return out;
    out.phy_version = static_cast<std::uint8_t>(
        (bits52[0] & 1u) | ((bits52[1] & 1u) << 1) | ((bits52[2] & 1u) << 2));
    if (out.phy_version != 0 || bits52[25] != 1u || bits52[28] != 1u || bits52[34] != 1u) {
        return out;
    }
    const int bw_code = (bits52[3] & 1u) | ((bits52[4] & 1u) << 1) | ((bits52[5] & 1u) << 2);
    if (bw_code > 5) return out;
    static constexpr WifiBandwidth kBws[6] = {
        WifiBandwidth::Bw20, WifiBandwidth::Bw40, WifiBandwidth::Bw80,
        WifiBandwidth::Bw160, WifiBandwidth::Bw320, WifiBandwidth::Bw320
    };
    out.bw = kBws[bw_code];
    out.ppdu_type = static_cast<std::uint8_t>((bits52[26] & 1u) | ((bits52[27] & 1u) << 1));
    out.eht_sig_mcs = static_cast<std::uint8_t>((bits52[35] & 1u) | ((bits52[36] & 1u) << 1));
    std::size_t n_eht = 0;
    for (int i = 0; i < 5; ++i) {
        n_eht |= (static_cast<std::size_t>(bits52[static_cast<std::size_t>(37 + i)] & 1u) << i);
    }
    out.num_eht_sig_syms = n_eht + 1;
    out.valid = true;
    return out;
}

std::vector<std::uint8_t> encode_ehtsig_coded_bits(WifiBandwidth bw,
                                                   int mcs,
                                                   std::size_t n_sts,
                                                   std::size_t n_ltf,
                                                   int gi_code,
                                                   bool ldpc,
                                                   int ru_tones,
                                                   int ru_index,
                                                   std::size_t& out_num_syms,
                                                   bool ldpc_extra_sym,
                                                   int pre_fec_factor,
                                                   int ltf_mult) {
    const int gi_ltf = encode_eht_gi_ltf(gi_code, ltf_mult);
    const int ltf_code = encode_he_eht_n_ltf_code(n_ltf);
    const int pf_code = encode_pre_fec_code(pre_fec_factor);
    const bool ldpc_extra = (ldpc && ldpc_extra_sym);

    if (ru_tones <= 0) {
        std::vector<std::uint8_t> common(17, 0);
        write_eht_common_hdr_bits(common, gi_ltf, ltf_code, ldpc_extra, pf_code);
        for (int i = 13; i < 17; ++i) common[static_cast<std::size_t>(i)] = 1u;
        append_crc4_and_tail(common, 17);
        auto cc1 = bcc_encode(common, WifiCodeRate::R1_2);

        std::vector<std::uint8_t> user(22, 0);
        user[0] = 1u;
        for (int i = 0; i < 4; ++i) user[static_cast<std::size_t>(11 + i)] = (mcs >> i) & 1u;
        const std::size_t nsts_f = std::clamp<std::size_t>(n_sts, 1, 4) - 1;
        for (int i = 0; i < 4; ++i) user[static_cast<std::size_t>(16 + i)] = (nsts_f >> i) & 1u;
        user[21] = ldpc ? 1u : 0u;
        encode_user_blocks_bcc({user}, 22, cc1);
        if (bw >= WifiBandwidth::Bw40) {
            // IEEE P802.11be §36.3.12.8.2: Non-OFDMA >= 40 MHz duplicates CC1 onto CC2.
            return pack_dual_cc_sig52_symbols(cc1, cc1, out_num_syms);
        }
        out_num_syms = std::max<std::size_t>(1, (cc1.size() + 51) / 52);
        cc1.resize(out_num_syms * 52, 0u);
        return cc1;
    }
    return encode_ehtsig_ofdma_blocks(bw, mcs, n_sts, ldpc, ru_tones, ru_index, gi_ltf, ltf_code,
                                      ldpc_extra, pf_code, out_num_syms);
}

DecodedEhtSig decode_ehtsig_coded_bits(WifiBandwidth bw,
                                       std::span<const std::uint8_t> coded_bits,
                                       std::uint8_t ppdu_type) {
    const std::size_t n_ccs = (bw >= WifiBandwidth::Bw40) ? 2u : 1u;
    std::array<std::vector<std::uint8_t>, 2> cc_bufs;
    if (n_ccs == 1) {
        cc_bufs[0].assign(coded_bits.begin(), coded_bits.end());
    } else {
        unpack_dual_cc_sig52_symbols(coded_bits, cc_bufs[0], cc_bufs[1]);
    }

    if (ppdu_type != 0) {
        auto out = decode_ehtsig_non_ofdma_cc(cc_bufs[0]);
        if (!out.valid && n_ccs == 2) out = decode_ehtsig_non_ofdma_cc(cc_bufs[1]);
        return out;
    }

    DecodedEhtSig found;
    for (std::size_t cc = 0; cc < n_ccs; ++cc) {
        std::vector<EhtUserSlotRef> user_slots;
        std::size_t off = 0;
        if (!decode_ehtsig_ofdma_cc_common(bw, cc, n_ccs, cc_bufs[cc], found, user_slots, off)) {
            return DecodedEhtSig{};
        }
        std::vector<std::vector<std::uint8_t>> users;
        if (!decode_user_blocks_bcc(std::span<const std::uint8_t>(cc_bufs[cc]).subspan(off),
                                    user_slots.size(), 22, users)) {
            return DecodedEhtSig{};
        }
        if (!try_extract_active_eht_user(bw, user_slots, users, found)) {
            return DecodedEhtSig{};
        }
    }
    return found;
}

} // namespace astrolabe::standards::wifi::detail
