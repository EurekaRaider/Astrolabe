#pragma once

#include "wifi_ofdm_internal.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

namespace astrolabe::standards::wifi::detail::sig_util {

inline constexpr std::uint16_t kActiveStaId = 1u;
inline constexpr std::uint16_t kUnoccupiedStaId = 2046u;

void append_crc4_and_tail(std::vector<std::uint8_t>& block, std::size_t info_len);
[[nodiscard]] bool check_crc4(std::span<const std::uint8_t> block, std::size_t info_len) noexcept;
[[nodiscard]] int encode_pre_fec_code(int pre_fec_factor) noexcept;
[[nodiscard]] int decode_pre_fec_code(int code) noexcept;
[[nodiscard]] int encode_he_bw(WifiBandwidth bw) noexcept;
[[nodiscard]] int encode_he_eht_n_ltf_code(std::size_t n_ltf) noexcept;
[[nodiscard]] std::size_t decode_he_eht_n_ltf_code(int ltf_code) noexcept;

struct OfdmaRuPlan {
    std::vector<std::uint16_t> subblock_codes; // length = n_sub20
    std::array<std::uint8_t, 4> center26{};    // 1 per 80 MHz segment when bw >= 80 MHz
    std::size_t total_users{1};
    std::size_t active_user_pos{0};
};

[[nodiscard]] OfdmaRuPlan build_ieee_ofdma_ru_plan(WifiBandwidth bw,
                                                   int ru_tones,
                                                   int ru_index,
                                                   bool is_eht);

struct SubblockUsersDesc {
    int ru_tones{0};
    std::size_t n_users{0};
};

[[nodiscard]] SubblockUsersDesc describe_subblock_code(std::uint16_t code, bool is_eht) noexcept;

[[nodiscard]] bool map_subblock_slot_to_ru(WifiBandwidth bw,
                                           int sb,
                                           int sub_ru_tones,
                                           std::size_t slot,
                                           int& out_ru_tones,
                                           int& out_ru_index) noexcept;

void encode_user_blocks_bcc(const std::vector<std::vector<std::uint8_t>>& users,
                            std::size_t user_bits_len,
                            std::vector<std::uint8_t>& out_coded);
[[nodiscard]] bool decode_user_blocks_bcc(std::span<const std::uint8_t> coded,
                                          std::size_t total_users,
                                          std::size_t user_bits_len,
                                          std::vector<std::vector<std::uint8_t>>& out_users);

[[nodiscard]] std::vector<std::uint8_t> pack_dual_cc_sig52_symbols(
    std::span<const std::uint8_t> cc1_coded,
    std::span<const std::uint8_t> cc2_coded,
    std::size_t& out_num_syms);
void unpack_dual_cc_sig52_symbols(std::span<const std::uint8_t> interleaved,
                                  std::vector<std::uint8_t>& out_cc1,
                                  std::vector<std::uint8_t>& out_cc2);

} // namespace astrolabe::standards::wifi::detail::sig_util
