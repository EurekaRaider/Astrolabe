#include "wifi_ofdma_ru_plan.hpp"

#include <algorithm>

namespace astrolabe::standards::wifi::detail::sig_util {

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

// Map IEEE Table 27-26 (HE 8-bit) / Table 36-34 (EHT 9-bit) RU Allocation subfields <-> (ru_tones, ru_index)
OfdmaRuPlan build_ieee_ofdma_ru_plan(WifiBandwidth bw,
                                     int ru_tones,
                                     int ru_index,
                                     bool is_eht) {
    // IEEE Table 27-26 (HE 8-bit): Empty242=113, EmptyWide=114, 9x26=0, 4x52+26=16, 2x106+26=96,
    //                              RU242=192, RU484=200, RU996=208
    // IEEE Table 36-34 (EHT 9-bit): Empty242=28, EmptyWide=29, 9x26=0, 4x52+26=16, 2x106+26=24,
    //                               RU242=36, RU484=44, RU996=52
    const std::uint16_t c_empty242 = is_eht ? 28u : 113u;
    const std::uint16_t c_empty_wide = is_eht ? 29u : 114u;
    const std::uint16_t c_26 = 0u;
    const std::uint16_t c_52 = 16u;
    const std::uint16_t c_106 = is_eht ? 24u : 96u;
    const std::uint16_t c_242 = is_eht ? 36u : 192u;
    const std::uint16_t c_484 = is_eht ? 44u : 200u;
    const std::uint16_t c_996 = is_eht ? 52u : 208u;

    const int n_sub20 = std::max(1, static_cast<int>(bw) / 20);
    OfdmaRuPlan plan;
    plan.subblock_codes.assign(static_cast<std::size_t>(n_sub20), c_empty242);

    if (bw >= WifiBandwidth::Bw80 && ru_tones == 26 && (ru_index % 37) == 18) {
        const int seg80 = std::clamp(ru_index / 37, 0, n_sub20 / 4 - 1);
        plan.center26[static_cast<std::size_t>(seg80)] = 1u;
        plan.total_users = 1;
        plan.active_user_pos = 0;
        return plan;
    }

    if (ru_tones == 996) {
        const int seg80 = std::clamp(ru_index, 0, std::max(0, n_sub20 / 4 - 1));
        const int sb0 = seg80 * 4;
        plan.subblock_codes[static_cast<std::size_t>(sb0)] = c_996;
        for (int k = 1; k < 4 && sb0 + k < n_sub20; ++k) {
            plan.subblock_codes[static_cast<std::size_t>(sb0 + k)] = c_empty_wide;
        }
        plan.total_users = 1;
        plan.active_user_pos = 0;
        return plan;
    }
    if (ru_tones == 484) {
        const int h40 = std::clamp(ru_index, 0, std::max(0, n_sub20 / 2 - 1));
        const int sb0 = h40 * 2;
        plan.subblock_codes[static_cast<std::size_t>(sb0)] = c_484;
        if (sb0 + 1 < n_sub20) {
            plan.subblock_codes[static_cast<std::size_t>(sb0 + 1)] = c_empty_wide;
        }
        plan.total_users = 1;
        plan.active_user_pos = 0;
        return plan;
    }
    if (ru_tones == 242) {
        const int sb = std::clamp(ru_index, 0, n_sub20 - 1);
        plan.subblock_codes[static_cast<std::size_t>(sb)] = c_242;
        plan.total_users = 1;
        plan.active_user_pos = 0;
        return plan;
    }
    if (ru_tones == 106) {
        const int clamped = std::clamp(ru_index, 0, 2 * n_sub20 - 1);
        const int sb = clamped / 2;
        const int local = clamped % 2;
        plan.subblock_codes[static_cast<std::size_t>(sb)] = c_106;
        plan.total_users = 3;
        plan.active_user_pos = (local == 0) ? 0 : 2;
        return plan;
    }
    if (ru_tones == 52) {
        const int clamped = std::clamp(ru_index, 0, 4 * n_sub20 - 1);
        const int sb = clamped / 4;
        const int local = clamped % 4;
        plan.subblock_codes[static_cast<std::size_t>(sb)] = c_52;
        plan.total_users = 5;
        plan.active_user_pos = static_cast<std::size_t>((local < 2) ? local : (local + 1));
        return plan;
    }
    // ru_tones == 26 (non-center)
    int sb = 0;
    int local = 0;
    if (bw < WifiBandwidth::Bw80) {
        const int clamped = std::clamp(ru_index, 0, 9 * n_sub20 - 1);
        sb = clamped / 9;
        local = clamped % 9;
    } else {
        const int n_seg80 = n_sub20 / 4;
        const int clamped = std::clamp(ru_index, 0, 37 * n_seg80 - 1);
        const int seg80 = clamped / 37;
        const int seg_local = clamped % 37;
        const int adj = (seg_local < 18) ? seg_local : (seg_local - 1);
        sb = seg80 * 4 + (adj / 9);
        local = adj % 9;
    }
    plan.subblock_codes[static_cast<std::size_t>(sb)] = c_26;
    plan.total_users = 9;
    plan.active_user_pos = static_cast<std::size_t>(local);
    return plan;
}

SubblockUsersDesc describe_subblock_code(std::uint16_t code, bool is_eht) noexcept {
    if (is_eht) {
        if (code == 28u || code == 29u) return {0, 0};
        if (code == 0u) return {26, 9};
        if (code == 16u) return {52, 5};
        if (code == 24u) return {106, 3};
        if (code == 36u) return {242, 1};
        if (code == 44u) return {484, 1};
        if (code == 52u) return {996, 1};
        return {0, 0};
    }
    if (code == 113u || code == 114u) return {0, 0};
    if (code == 0u) return {26, 9};
    if (code == 16u) return {52, 5};
    if (code == 96u) return {106, 3};
    if (code == 192u) return {242, 1};
    if (code == 200u) return {484, 1};
    if (code == 208u) return {996, 1};
    return {0, 0};
}

bool map_subblock_slot_to_ru(WifiBandwidth bw,
                             int sb,
                             int sub_ru_tones,
                             std::size_t slot,
                             int& out_ru_tones,
                             int& out_ru_index) noexcept {
    out_ru_tones = sub_ru_tones;
    if (sub_ru_tones == 996) {
        out_ru_index = sb / 4;
        return true;
    }
    if (sub_ru_tones == 484) {
        out_ru_index = sb / 2;
        return true;
    }
    if (sub_ru_tones == 242) {
        out_ru_index = sb;
        return true;
    }
    if (sub_ru_tones == 106) {
        if (slot == 1) return false;
        out_ru_index = sb * 2 + ((slot == 0) ? 0 : 1);
        return true;
    }
    if (sub_ru_tones == 52) {
        if (slot == 2) return false;
        const int local = (slot < 2) ? static_cast<int>(slot) : static_cast<int>(slot - 1);
        out_ru_index = sb * 4 + local;
        return true;
    }
    if (sub_ru_tones == 26) {
        if (bw < WifiBandwidth::Bw80) {
            out_ru_index = sb * 9 + static_cast<int>(slot);
        } else {
            const int seg80 = sb / 4;
            const int adj = (sb % 4) * 9 + static_cast<int>(slot);
            const int seg_local = (adj < 18) ? adj : (adj + 1);
            out_ru_index = seg80 * 37 + seg_local;
        }
        return true;
    }
    return false;
}

void encode_user_blocks_bcc(const std::vector<std::vector<std::uint8_t>>& users,
                            std::size_t user_bits_len,
                            std::vector<std::uint8_t>& out_coded) {
    // IEEE 802.11ax §27.3.11.8.4 / 802.11be §36.3.12.8.3: pair 2 User fields per BCC block!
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

} // namespace astrolabe::standards::wifi::detail::sig_util
