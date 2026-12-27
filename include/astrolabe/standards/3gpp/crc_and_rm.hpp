#pragma once

#include <astrolabe/core/types.hpp>

#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

namespace astrolabe::standards::threegpp {

enum class CrcType : std::uint8_t {
    Crc6,
    Crc8,
    Crc11,
    Crc16,
    Crc24A,
    Crc24B,
    Crc24C,
};

[[nodiscard]] std::size_t crc_bit_width(CrcType type) noexcept;

// Compute 3GPP CRC parity bits (MSB-first bit vector {0, 1}) per TS 36.212 §5.1.1 / TS 38.212 §5.1.
[[nodiscard]] std::vector<std::uint8_t> compute_crc_bits(std::span<const std::uint8_t> data_bits,
                                                         CrcType type,
                                                         std::uint32_t rnti_mask = 0);

// Return `data_bits` followed by `crc_bit_width(type)` parity bits (optionally XOR-masked by RNTI).
[[nodiscard]] std::vector<std::uint8_t> append_crc_bits(std::span<const std::uint8_t> data_bits,
                                                        CrcType type,
                                                        std::uint32_t rnti_mask = 0);

// Verify trailing 3GPP CRC parity bits (with optional RNTI mask).
[[nodiscard]] bool verify_crc_bits(std::span<const std::uint8_t> bits_with_crc,
                                   CrcType type,
                                   std::uint32_t rnti_mask = 0) noexcept;

// 3GPP Small-Block / Reed-Muller UCI encoder for 1 <= O <= 11 information bits, rate-matched
// via circular repetition to `out_coded_bits` (TS 36.212 §5.2.2.6 / TS 38.212 §5.3.3).
[[nodiscard]] Result<std::vector<std::uint8_t>> encode_small_uci_bits(
    std::span<const std::uint8_t> info_bits,
    std::size_t out_coded_bits);

// Optimal Maximum-Likelihood soft-LLR correlation decoder for 3GPP Small-Block / Reed-Muller UCI
// (1 <= num_info_bits <= 11; LLR > 0 => bit 0, LLR < 0 => bit 1).
[[nodiscard]] Result<std::vector<std::uint8_t>> decode_small_uci_llrs(
    std::span<const float> coded_llrs,
    std::size_t num_info_bits);

// 3GPP TS 36.212 §5.2.3.1 (32, O) Reed-Muller encoder/decoder for ALL 1 <= O <= 11 (used by LTE
// PUCCH Format 3 single/dual RM without substituting the (3, 2) simplex code for O = 2).
[[nodiscard]] Result<std::vector<std::uint8_t>> encode_rm32_uci_bits(
    std::span<const std::uint8_t> info_bits,
    std::size_t out_coded_bits);
[[nodiscard]] Result<std::vector<std::uint8_t>> decode_rm32_uci_llrs(
    std::span<const float> coded_llrs,
    std::size_t num_info_bits);

// 3GPP TS 36.212 §5.2.3.3 Table 5.2.3.3-1 (20, A) Reed-Muller encoder/decoder for LTE PUCCH Format 2
// (1 <= A <= 13 information bits -> 20 coded bits).
[[nodiscard]] Result<std::vector<std::uint8_t>> encode_pucch_f2_rm20(
    std::span<const std::uint8_t> info_bits);
[[nodiscard]] Result<std::vector<std::uint8_t>> decode_pucch_f2_rm20(
    std::span<const float> coded_llrs_20,
    std::size_t num_info_bits);

// Shared 3GPP UCI bit generator and re-encoded soft-LLR confidence gate.
[[nodiscard]] std::vector<std::uint8_t> build_3gpp_uci_info_bits(std::size_t num_bits,
                                                                 std::uint32_t payload);
[[nodiscard]] bool verify_reencoded_uci_llrs(std::span<const float> coded_llrs,
                                             std::span<const std::uint8_t> decoded_info_bits,
                                             bool use_pucch_f2_rm20 = false,
                                             double min_mean_abs_llr = 0.0,
                                             double min_corr_ratio = 0.55);

} // namespace astrolabe::standards::threegpp
