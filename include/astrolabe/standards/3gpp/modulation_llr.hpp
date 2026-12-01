#pragma once

#include <astrolabe/core/types.hpp>

#include <cstddef>
#include <cstdint>
#include <span>
#include <string_view>
#include <vector>

namespace astrolabe::standards::threegpp {

enum class ModScheme : std::uint8_t {
    Pi2Bpsk = 0,
    Bpsk,
    Qpsk,
    Qam16,
    Qam64,
    Qam256,
};

[[nodiscard]] std::size_t bits_per_symbol(ModScheme scheme) noexcept;
[[nodiscard]] std::string_view mod_scheme_name(ModScheme scheme) noexcept;
[[nodiscard]] Result<ModScheme> parse_mod_scheme(std::string_view token);

// 3GPP TS 36.211 §7.1 / TS 38.211 §5.1 unit-average-power constellation mapper.
[[nodiscard]] Result<std::vector<ComplexF>> modulate_3gpp_bits(std::span<const std::uint8_t> bits,
                                                               ModScheme scheme);

struct SlicedSymbol {
    ComplexF ideal{0.0f, 0.0f};
    std::uint8_t hard_bits[8]{};
    std::size_t num_bits{0};
};

// Nearest-neighbor constellation decision for `sym` at symbol index `sym_idx` (needed for pi/2-BPSK).
[[nodiscard]] SlicedSymbol slice_3gpp_symbol(ComplexF sym,
                                             ModScheme scheme,
                                             std::size_t sym_idx = 0) noexcept;

// Max-Log LLR soft demapper: emits `syms.size() * bits_per_symbol(scheme)` LLRs
// (positive LLR => bit 0, negative LLR => bit 1), scaled by `noise_var` (sigma^2).
[[nodiscard]] std::vector<float> demodulate_3gpp_llrs(std::span<const ComplexF> syms,
                                                      ModScheme scheme,
                                                      float noise_var = 0.01f);

} // namespace astrolabe::standards::threegpp
