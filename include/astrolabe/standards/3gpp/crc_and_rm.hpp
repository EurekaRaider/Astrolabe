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

} // namespace astrolabe::standards::threegpp
