#pragma once

#include <astrolabe/standards/wifi/wifi_types.hpp>

#include <cstdint>

namespace astrolabe::standards::wifi {

// Exact IEEE 802.11 MSB-first Gray-coded QAM mapper, hard slicer, & hard bit demapper
// normalized to unit average constellation energy (P_0 = 1.0).
[[nodiscard]] ComplexF map_qam_symbol(WifiModulation mod, std::uint32_t bit_group) noexcept;
[[nodiscard]] ComplexF slice_qam_symbol(WifiModulation mod, ComplexF rx_sym) noexcept;
[[nodiscard]] std::uint32_t demap_qam_bits(WifiModulation mod, ComplexF rx_sym) noexcept;

} // namespace astrolabe::standards::wifi
