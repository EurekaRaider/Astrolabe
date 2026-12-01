#pragma once

#include <astrolabe/core/types.hpp>

#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

namespace astrolabe::standards::threegpp {

// 3GPP TS 36.211 §7.2 / TS 38.211 §5.2.1 length-31 Gold pseudo-random sequence generator.
[[nodiscard]] std::vector<std::uint8_t> generate_gold_bits(std::uint32_t c_init,
                                                           std::size_t num_bits);

// Scramble binary bits {0, 1} with 3GPP Gold sequence initialized by `c_init`.
[[nodiscard]] std::vector<std::uint8_t> scramble_bits_gold(std::span<const std::uint8_t> bits,
                                                           std::uint32_t c_init);

// Descramble soft LLRs (convention: LLR > 0 => bit 0, LLR < 0 => bit 1) using `c_init`.
[[nodiscard]] std::vector<float> descramble_llrs_gold(std::span<const float> llrs,
                                                      std::uint32_t c_init);

// Generate unit-power QPSK reference symbols r(m) = (1 - 2*c(2m) + j*(1 - 2*c(2m+1))) / sqrt(2).
[[nodiscard]] std::vector<ComplexF> generate_gold_qpsk(std::uint32_t c_init,
                                                       std::size_t num_symbols);

// Generate Zadoff-Chu sequence x_u(n) = exp(-j * pi * u * n * (n + (L mod 2)) / L),
// cyclically shifted right by `cyclic_shift_samples` (modulo `length_zc`).
[[nodiscard]] Result<std::vector<ComplexF>> generate_zadoff_chu(std::size_t length_zc,
                                                                std::size_t root_u,
                                                                int cyclic_shift_samples = 0);

// Generate 3GPP low-PAPR reference sequence r_{u,v}^{(alpha)}(n) = exp(j * alpha * n) * r_bar(n)
// per TS 36.211 §5.5.1 / TS 38.211 §5.2.2 (uses QPSK phi(n) tables for M_sc in {6, 12, 18, 24}
// and cyclically extended largest-prime Zadoff-Chu for M_sc >= 30).
[[nodiscard]] Result<std::vector<ComplexF>> generate_low_papr_sequence(std::size_t seq_len,
                                                                       std::size_t group_u,
                                                                       std::size_t base_v,
                                                                       double alpha_rad = 0.0);

} // namespace astrolabe::standards::threegpp
