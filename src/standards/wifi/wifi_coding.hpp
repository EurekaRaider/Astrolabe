#pragma once

#include <astrolabe/standards/wifi/wifi_types.hpp>

#include <cstdint>
#include <span>
#include <vector>

namespace astrolabe::standards::wifi {

// IEEE 802.11 / 802.3 CRC-32 (FCS-32)
[[nodiscard]] std::uint32_t compute_fcs32(std::span<const std::uint8_t> bytes) noexcept;

// IEEE 802.11 8-bit SIG CRC (polynomial x^8 + x^2 + x + 1, init 0xFF, used in HT-SIG & VHT-SIG-A)
[[nodiscard]] std::uint8_t compute_sig_crc8(std::span<const std::uint8_t> bits) noexcept;

// IEEE 802.11 16-bit CCITT CRC (used in 802.11b PLCP Header)
[[nodiscard]] std::uint16_t compute_11b_crc16(std::span<const std::uint8_t> bits) noexcept;

// IEEE 802.11 OFDM 7-bit Scrambler: S(x) = x^7 + x^4 + 1 (in-place XOR)
void scramble_ofdm_bits(std::vector<std::uint8_t>& bits, std::uint8_t seed = 0x5Du) noexcept;

// IEEE 802.11 BCC Convolutional Encoder (K=7, g0=133o, g1=171o) + puncturing (1/2, 2/3, 3/4, 5/6)
[[nodiscard]] std::vector<std::uint8_t> bcc_encode(std::span<const std::uint8_t> bits,
                                                   WifiCodeRate rate);

// Hard-decision Viterbi decoder for Rate-1/2 BCC (used to decode L-SIG, HT-SIG, VHT-SIG-A)
[[nodiscard]] std::vector<std::uint8_t> bcc_viterbi_decode_r12(
    std::span<const std::uint8_t> coded_bits);

// IEEE 802.11n/ac LDPC Quasi-Cyclic Encoder (N=648 / 1296 / 1944, Z=27/54/81, R=1/2..5/6)
[[nodiscard]] std::vector<std::uint8_t> ldpc_encode_block(std::span<const std::uint8_t> info_bits,
                                                          WifiCodeRate rate,
                                                          std::size_t block_len = 648);

// Exact Gray-coded QAM mapper & hard slicer (unit average constellation power = 1.0)
[[nodiscard]] ComplexF map_qam_symbol(WifiModulation mod, std::uint32_t bit_group) noexcept;
[[nodiscard]] ComplexF slice_qam_symbol(WifiModulation mod, ComplexF rx_sym) noexcept;

// Exact IEEE 802.11 127-length pilot polarity sequence p[sym_idx % 127] in {-1.0f, +1.0f}
[[nodiscard]] float ieee_pilot_polarity(std::size_t sym_idx) noexcept;

// Standard IEEE 802.11 20 MHz L-LTF frequency-domain sequence for k in [-26..+26]
[[nodiscard]] float ieee_lltf_20m_tone(int k) noexcept;

// Standard IEEE 802.11 20 MHz L-STF frequency-domain tone for k in [-24..+24]
[[nodiscard]] ComplexF ieee_lstf_20m_tone(int k) noexcept;

// HT-LTF / VHT-LTF known reference sign (+1/-1) across 20/40/80/160 MHz active subcarriers
[[nodiscard]] float ieee_xltf_tone(WifiBandwidth bw, int k) noexcept;

} // namespace astrolabe::standards::wifi
