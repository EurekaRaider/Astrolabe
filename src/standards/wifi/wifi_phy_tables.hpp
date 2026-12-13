#pragma once

#include <astrolabe/standards/wifi/wifi_types.hpp>

#include <cstddef>

namespace astrolabe::standards::wifi {

// Exact IEEE 802.11 127-length pilot polarity sequence p[sym_idx % 127] in {-1.0f, +1.0f}
[[nodiscard]] float ieee_pilot_polarity(std::size_t sym_idx) noexcept;

// Standard IEEE 802.11 20 MHz L-LTF frequency-domain sequence for k in [-26..+26]
[[nodiscard]] float ieee_lltf_20m_tone(int k) noexcept;

// Standard IEEE 802.11 20 MHz L-STF frequency-domain tone for k in [-24..+24]
[[nodiscard]] ComplexF ieee_lstf_20m_tone(int k) noexcept;

// HT-LTF / VHT-LTF / 1x,2x,4x HE-LTF / 2x,4x EHT-LTF reference polarity across 20..320 MHz
[[nodiscard]] float ieee_xltf_tone(WifiStandard std,
                                   WifiBandwidth bw,
                                   int k,
                                   int ltf_mult = 4) noexcept;
[[nodiscard]] float ieee_xltf_tone(WifiBandwidth bw, int k) noexcept;

// IEEE Std 802.11ax-2021 Tables 27-7 / 27-8 / 27-9 partial-RU subcarrier & pilot population
[[nodiscard]] bool populate_ieee_partial_ru_layout(OfdmLayout& layout,
                                                   WifiBandwidth bw,
                                                   int ru_tones,
                                                   int ru_index);

} // namespace astrolabe::standards::wifi
