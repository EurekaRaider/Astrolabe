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

// Generate `num_bits` Gold bits starting at `bit_offset` without allocating skipped prefix bits.
[[nodiscard]] std::vector<std::uint8_t> generate_gold_slice(std::uint32_t c_init,
                                                            std::size_t bit_offset,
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

// Generate `num_symbols` Gold QPSK symbols starting at `sym_offset` (e.g. CRB0 DMRS offset).
[[nodiscard]] std::vector<ComplexF> generate_gold_qpsk_slice(std::uint32_t c_init,
                                                             std::size_t sym_offset,
                                                             std::size_t num_symbols);

// Generate Zadoff-Chu sequence x_u(n) = exp(-j * pi * u * n * (n + (L mod 2)) / L),
// cyclically shifted left by `cyclic_shift_samples` (modulo `length_zc`): x_u((n + C_v) mod L).
[[nodiscard]] Result<std::vector<ComplexF>> generate_zadoff_chu(std::size_t length_zc,
                                                                std::size_t root_u,
                                                                int cyclic_shift_samples = 0);

// Generate 3GPP low-PAPR reference sequence r_{u,v}^{(alpha)}(n) = exp(j * alpha * n) * r_bar(n)
// per TS 36.211 §5.5.1 (is_lte=true) / TS 38.211 §5.2.2 (is_lte=false).
[[nodiscard]] Result<std::vector<ComplexF>> generate_low_papr_sequence(std::size_t seq_len,
                                                                       std::size_t group_u,
                                                                       std::size_t base_v,
                                                                       double alpha_rad = 0.0,
                                                                       bool is_lte = false);

// Map 3GPP PRACH logical root sequence index to physical Zadoff-Chu root u per
// TS 36.211 Tables 5.7.2-4/5 & TS 38.211 Tables 6.3.3.1-3/4 (L_RA in {139, 839}).
[[nodiscard]] std::size_t lookup_3gpp_prach_physical_root(std::size_t logical_idx,
                                                          std::size_t l_ra) noexcept;

} // namespace astrolabe::standards::threegpp
