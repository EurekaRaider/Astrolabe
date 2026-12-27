#include "wifi_ofdma_ru_plan.hpp"

#include <algorithm>

namespace astrolabe::standards::wifi::detail::sig_util {

namespace {

OfdmaRuPlan build_wide_ofdma_ru_plan(int n_sub20,
                                     int ru_tones,
                                     int ru_index,
                                     bool is_eht) {
    // IEEE Std 802.11ax-2021 Table 27-26 & IEEE P802.11be Table 36-34 RU Allocation subfields.
    const std::uint16_t c_empty242 = is_eht ? 27u : 113u;
    const std::uint16_t c_empty484 = is_eht ? 29u : 114u;
    const std::uint16_t c_empty996 = is_eht ? 30u : 115u;
    const std::uint16_t c_242 = is_eht ? 64u : 192u;
    const std::uint16_t c_484 = is_eht ? 72u : 200u;
    const std::uint16_t c_996 = is_eht ? 80u : 208u;

    OfdmaRuPlan plan;
    plan.subblock_codes.assign(static_cast<std::size_t>(n_sub20), c_empty242);
    plan.total_users = 1;
    plan.active_user_pos = 0;

    if (ru_tones == 1992 && is_eht) {
        const int seg160 = std::clamp(ru_index, 0, std::max(0, n_sub20 / 8 - 1));
        const int sb0 = seg160 * 8;
        plan.subblock_codes[static_cast<std::size_t>(sb0)] = 88u;
        for (int k = 1; k < 8 && sb0 + k < n_sub20; ++k) {
            plan.subblock_codes[static_cast<std::size_t>(sb0 + k)] = c_empty996;
        }
        return plan;
    }
    if (ru_tones == 996) {
        const int seg80 = std::clamp(ru_index, 0, std::max(0, n_sub20 / 4 - 1));
        const int sb0 = seg80 * 4;
        plan.subblock_codes[static_cast<std::size_t>(sb0)] = c_996;
        for (int k = 1; k < 4 && sb0 + k < n_sub20; ++k) {
            plan.subblock_codes[static_cast<std::size_t>(sb0 + k)] = c_empty996;
        }
        return plan;
    }
    if (ru_tones == 484) {
        const int h40 = std::clamp(ru_index, 0, std::max(0, n_sub20 / 2 - 1));
        const int sb0 = h40 * 2;
        plan.subblock_codes[static_cast<std::size_t>(sb0)] = c_484;
        if (sb0 + 1 < n_sub20) {
            plan.subblock_codes[static_cast<std::size_t>(sb0 + 1)] = c_empty484;
        }
        return plan;
    }
    const int sb = std::clamp(ru_index, 0, n_sub20 - 1);
    plan.subblock_codes[static_cast<std::size_t>(sb)] = c_242;
    return plan;
}

OfdmaRuPlan build_narrow_ofdma_ru_plan(WifiBandwidth bw,
                                       int n_sub20,
                                       int ru_tones,
                                       int ru_index,
                                       bool is_eht) {
    const std::uint16_t c_empty242 = is_eht ? 27u : 113u;
    const std::uint16_t c_26 = 0u;
    const std::uint16_t c_52 = 15u;                 // 52|52|26|52|52 (5 users)
    const std::uint16_t c_106 = is_eht ? 25u : 128u; // 106|26|106 (3 users)

    OfdmaRuPlan plan;
    plan.subblock_codes.assign(static_cast<std::size_t>(n_sub20), c_empty242);
    if (ru_tones == 106) {
        const int clamped = std::clamp(ru_index, 0, 2 * n_sub20 - 1);
        plan.subblock_codes[static_cast<std::size_t>(clamped / 2)] = c_106;
        plan.total_users = 3;
        plan.active_user_pos = ((clamped % 2) == 0) ? 0 : 2;
        return plan;
    }
    if (ru_tones == 52) {
        const int clamped = std::clamp(ru_index, 0, 4 * n_sub20 - 1);
        const int local = clamped % 4;
        plan.subblock_codes[static_cast<std::size_t>(clamped / 4)] = c_52;
        plan.total_users = 5;
        plan.active_user_pos = static_cast<std::size_t>((local < 2) ? local : (local + 1));
        return plan;
    }
    int sb = 0;
    int local = 0;
    if (bw < WifiBandwidth::Bw80) {
        const int clamped = std::clamp(ru_index, 0, 9 * n_sub20 - 1);
        sb = clamped / 9;
        local = clamped % 9;
    } else {
        const int clamped = std::clamp(ru_index, 0, 37 * (n_sub20 / 4) - 1);
        const int seg_local = clamped % 37;
        const int adj = (seg_local < 18) ? seg_local : (seg_local - 1);
        sb = (clamped / 37) * 4 + (adj / 9);
        local = adj % 9;
    }
    plan.subblock_codes[static_cast<std::size_t>(sb)] = c_26;
    plan.total_users = 9;
    plan.active_user_pos = static_cast<std::size_t>(local);
    return plan;
}

} // namespace

void append_crc4_and_tail(std::vector<std::uint8_t>& block, std::size_t info_len) {
    block.resize(info_len + 10, 0);
    const std::uint8_t crc4 = compute_sig_crc4(std::span<const std::uint8_t>(block.data(), info_len));
    for (int i = 0; i < 4; ++i) {
        block[info_len + static_cast<std::size_t>(i)] = (crc4 >> (3 - i)) & 1u;
    }
    for (std::size_t i = 0; i < 6; ++i) {
        block[info_len + 4 + i] = 0u;
    }
}

bool check_crc4(std::span<const std::uint8_t> block, std::size_t info_len) noexcept {
    if (block.size() < info_len + 4) return false;
    const std::uint8_t expected = compute_sig_crc4(block.subspan(0, info_len));
    std::uint8_t rx = 0;
    for (int i = 0; i < 4; ++i) {
        rx = static_cast<std::uint8_t>((rx << 1) | (block[info_len + static_cast<std::size_t>(i)] & 1u));
    }
    return rx == expected;
}

int encode_pre_fec_code(int pre_fec_factor) noexcept {
    if (pre_fec_factor == 1) return 1;
    if (pre_fec_factor == 2) return 2;
    if (pre_fec_factor == 3) return 3;
    return 0;
}

int decode_pre_fec_code(int code) noexcept {
    if (code == 1) return 1;
    if (code == 2) return 2;
    if (code == 3) return 3;
    return 4;
}

int encode_he_bw(WifiBandwidth bw) noexcept {
    if (bw == WifiBandwidth::Bw40) return 1;
    if (bw == WifiBandwidth::Bw80) return 2;
    if (bw == WifiBandwidth::Bw160) return 3;
    return 0;
}

int encode_he_eht_n_ltf_code(std::size_t n_ltf) noexcept {
    if (n_ltf <= 1) return 0;
    if (n_ltf <= 2) return 1;
    if (n_ltf <= 4) return 2;
    if (n_ltf <= 6) return 3;
    return 4;
}

std::size_t decode_he_eht_n_ltf_code(int ltf_code) noexcept {
    // IEEE Std 802.11ax-2021 Table 27-21 & IEEE P802.11be Table 36-33:
    // 0 -> 1 LTF, 1 -> 2 LTF, 2 -> 4 LTF, 3 -> 6 LTF, 4 -> 8 LTF.
    static constexpr std::array<std::size_t, 5> kNltf = {1, 2, 4, 6, 8};
    if (ltf_code < 0 || ltf_code >= static_cast<int>(kNltf.size())) return 0;
    return kNltf[static_cast<std::size_t>(ltf_code)];
}

OfdmaRuPlan build_ieee_ofdma_ru_plan(WifiBandwidth bw,
                                     int ru_tones,
                                     int ru_index,
                                     bool is_eht) {
    const int n_sub20 = std::max(1, static_cast<int>(bw) / 20);
    if (!is_eht && bw >= WifiBandwidth::Bw80 && ru_tones == 26 && (ru_index % 37) == 18) {
        OfdmaRuPlan plan;
        plan.subblock_codes.assign(static_cast<std::size_t>(n_sub20), 113u);
        const int seg80 = std::clamp(ru_index / 37, 0, n_sub20 / 4 - 1);
        plan.center26[static_cast<std::size_t>(seg80)] = 1u;
        plan.total_users = 1;
        plan.active_user_pos = 0;
        return plan;
    }
    if (ru_tones >= 242) {
        return build_wide_ofdma_ru_plan(n_sub20, ru_tones, ru_index, is_eht);
    }
    return build_narrow_ofdma_ru_plan(bw, n_sub20, ru_tones, ru_index, is_eht);
}

SubblockUsersDesc describe_subblock_code(std::uint16_t code, bool is_eht) noexcept {
    struct SubblockEntry {
        std::uint16_t code;
        SubblockUsersDesc desc;
    };
    static constexpr std::array<SubblockEntry, 7> kEhtMap{{
        {0u, {26, 9}}, {15u, {52, 5}}, {25u, {106, 3}},
        {64u, {242, 1}}, {72u, {484, 1}}, {80u, {996, 1}}, {88u, {1992, 1}},
    }};
    static constexpr std::array<SubblockEntry, 6> kHeMap{{
        {0u, {26, 9}}, {15u, {52, 5}}, {128u, {106, 3}},
        {192u, {242, 1}}, {200u, {484, 1}}, {208u, {996, 1}},
    }};
    if (is_eht) {
        for (const auto& e : kEhtMap) {
            if (e.code == code) return e.desc;
        }
        return {0, 0};
    }
    for (const auto& e : kHeMap) {
        if (e.code == code) return e.desc;
    }
    return {0, 0};
}

bool map_subblock_slot_to_ru(WifiBandwidth bw,
                             int sb,
                             int sub_ru_tones,
                             std::size_t slot,
                             int& out_ru_tones,
                             int& out_ru_index) noexcept {
    out_ru_tones = sub_ru_tones;
    switch (sub_ru_tones) {
    case 1992:
        out_ru_index = sb / 8;
        return true;
    case 996:
        out_ru_index = sb / 4;
        return true;
    case 484:
        out_ru_index = sb / 2;
        return true;
    case 242:
        out_ru_index = sb;
        return true;
    case 106:
        if (slot == 1) return false;
        out_ru_index = sb * 2 + ((slot == 0) ? 0 : 1);
        return true;
    case 52:
        if (slot == 2) return false;
        out_ru_index = sb * 4 + ((slot < 2) ? static_cast<int>(slot) : static_cast<int>(slot - 1));
        return true;
    case 26:
        if (bw < WifiBandwidth::Bw80) {
            out_ru_index = sb * 9 + static_cast<int>(slot);
        } else {
            const int seg80 = sb / 4;
            const int adj = (sb % 4) * 9 + static_cast<int>(slot);
            out_ru_index = seg80 * 37 + ((adj < 18) ? adj : (adj + 1));
        }
        return true;
    default:
        return false;
    }
}

void encode_user_blocks_bcc(const std::vector<std::vector<std::uint8_t>>& users,
                            std::size_t user_bits_len,
                            std::vector<std::uint8_t>& out_coded) {
    std::size_t u = 0;
    while (u + 2 <= users.size()) {
        std::vector<std::uint8_t> blk;
        blk.reserve(2 * user_bits_len + 10);
        blk.insert(blk.end(), users[u].begin(), users[u].end());
        blk.insert(blk.end(), users[u + 1].begin(), users[u + 1].end());
        append_crc4_and_tail(blk, 2 * user_bits_len);
        const auto c = bcc_encode(blk, WifiCodeRate::R1_2);
        out_coded.insert(out_coded.end(), c.begin(), c.end());
        u += 2;
    }
    if (u < users.size()) {
        std::vector<std::uint8_t> blk = users[u];
        append_crc4_and_tail(blk, user_bits_len);
        const auto c = bcc_encode(blk, WifiCodeRate::R1_2);
        out_coded.insert(out_coded.end(), c.begin(), c.end());
    }
}

bool decode_user_blocks_bcc(std::span<const std::uint8_t> coded,
                            std::size_t total_users,
                            std::size_t user_bits_len,
                            std::vector<std::vector<std::uint8_t>>& out_users) {
    out_users.clear();
    out_users.reserve(total_users);
    std::size_t off = 0;
    std::size_t rem = total_users;
    while (rem >= 2) {
        const std::size_t clen = (2 * user_bits_len + 10) * 2;
        if (off + clen > coded.size()) return false;
        const auto dec = bcc_viterbi_decode_r12(coded.subspan(off, clen));
        if (!check_crc4(dec, 2 * user_bits_len)) return false;
        out_users.emplace_back(dec.begin(), dec.begin() + static_cast<std::ptrdiff_t>(user_bits_len));
        out_users.emplace_back(dec.begin() + static_cast<std::ptrdiff_t>(user_bits_len),
                               dec.begin() + static_cast<std::ptrdiff_t>(2 * user_bits_len));
        off += clen;
        rem -= 2;
    }
    if (rem == 1) {
        const std::size_t clen = (user_bits_len + 10) * 2;
        if (off + clen > coded.size()) return false;
        const auto dec = bcc_viterbi_decode_r12(coded.subspan(off, clen));
        if (!check_crc4(dec, user_bits_len)) return false;
        out_users.emplace_back(dec.begin(), dec.begin() + static_cast<std::ptrdiff_t>(user_bits_len));
    }
    return true;
}

std::vector<std::uint8_t> pack_dual_cc_sig52_symbols(std::span<const std::uint8_t> cc1_coded,
                                                     std::span<const std::uint8_t> cc2_coded,
                                                     std::size_t& out_num_syms) {
    const std::size_t s1 = std::max<std::size_t>(1, (cc1_coded.size() + 51) / 52);
    const std::size_t s2 = std::max<std::size_t>(1, (cc2_coded.size() + 51) / 52);
    out_num_syms = std::max(s1, s2);
    std::vector<std::uint8_t> out(out_num_syms * 104, 0u);
    for (std::size_t m = 0; m < out_num_syms; ++m) {
        for (std::size_t b = 0; b < 52; ++b) {
            const std::size_t idx = m * 52 + b;
            if (idx < cc1_coded.size()) out[m * 104 + b] = cc1_coded[idx] & 1u;
            if (idx < cc2_coded.size()) out[m * 104 + 52 + b] = cc2_coded[idx] & 1u;
        }
    }
    return out;
}

void unpack_dual_cc_sig52_symbols(std::span<const std::uint8_t> interleaved,
                                  std::vector<std::uint8_t>& out_cc1,
                                  std::vector<std::uint8_t>& out_cc2) {
    const std::size_t n_syms = interleaved.size() / 104;
    out_cc1.assign(n_syms * 52, 0u);
    out_cc2.assign(n_syms * 52, 0u);
    for (std::size_t m = 0; m < n_syms; ++m) {
        for (std::size_t b = 0; b < 52; ++b) {
            out_cc1[m * 52 + b] = interleaved[m * 104 + b] & 1u;
            out_cc2[m * 52 + b] = interleaved[m * 104 + 52 + b] & 1u;
        }
    }
}

} // namespace astrolabe::standards::wifi::detail::sig_util
