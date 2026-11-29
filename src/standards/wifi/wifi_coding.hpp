#pragma once

#include <astrolabe/standards/wifi/wifi_ldpc.hpp>
#include <astrolabe/standards/wifi/wifi_types.hpp>

#include <array>
#include <cstdint>
#include <span>
#include <vector>

namespace astrolabe::standards::wifi {

// IEEE 802.11 / 802.3 CRC-32 (FCS-32)
[[nodiscard]] std::uint32_t compute_fcs32(std::span<const std::uint8_t> bytes) noexcept;

// IEEE 802.11 8-bit SIG CRC (polynomial x^8 + x^2 + x + 1, init 0xFF, used in HT-SIG & VHT-SIG-A)
[[nodiscard]] std::uint8_t compute_sig_crc8(std::span<const std::uint8_t> bits) noexcept;

// IEEE 802.11ax/be 4-bit SIG CRC (4 MSBs ~c7..~c4 of the 8-bit SIG CRC shift register)
[[nodiscard]] std::uint8_t compute_sig_crc4(std::span<const std::uint8_t> bits) noexcept;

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

// Puncturing-aware Viterbi decoder supporting R=1/2, 2/3, 3/4, and 5/6
[[nodiscard]] std::vector<std::uint8_t> bcc_viterbi_decode(
    std::span<const std::uint8_t> coded_bits,
    WifiCodeRate rate);

// IEEE 802.11 two-stage BCC frequency/bit interleaver + MIMO stream rotation & exact inverse
[[nodiscard]] std::vector<std::uint8_t> bcc_interleave_symbol(
    std::span<const std::uint8_t> in_bits,
    std::size_t n_sd,
    std::size_t n_bpsc,
    std::size_t stream_idx = 0);
[[nodiscard]] std::vector<std::uint8_t> bcc_deinterleave_symbol(
    std::span<const std::uint8_t> in_bits,
    std::size_t n_sd,
    std::size_t n_bpsc,
    std::size_t stream_idx = 0);

// IEEE 802.11 §19.3.11.7.2 round-robin MIMO Stream Parser & Deparser (s = max(1, N_BPSC / 2))
[[nodiscard]] std::array<std::vector<std::uint8_t>, 4> stream_parse_symbol(
    std::span<const std::uint8_t> sym_coded_bits,
    std::size_t n_sts,
    std::size_t n_sd,
    std::size_t n_bpsc);
void stream_deparse_symbol(
    const std::array<std::vector<std::uint8_t>, 4>& stream_bits,
    std::size_t n_sts,
    std::size_t n_sd,
    std::size_t n_bpsc,
    std::span<std::uint8_t> out_sym_coded_bits);

// IEEE 802.11-2020 §9.7.3 A-MPDU subframe wrapper (4B delimiter with EOF/14b-len/CRC8/'N' + MPDU+FCS32)
[[nodiscard]] std::vector<std::uint8_t> build_ampdu_psdu(
    std::span<const std::uint8_t> payload_bytes,
    std::size_t min_ampdu_bytes = 0);

// End-to-end RX PSDU FEC decode + scrambler seed recovery + IEEE 802.11 FCS-32 check
[[nodiscard]] bool verify_ofdm_payload_fcs(std::span<const std::uint8_t> rx_coded_bits,
                                           WifiCodeRate rate,
                                           bool use_ldpc,
                                           std::size_t psdu_total_bytes,
                                           std::size_t n_sd = 0,
                                           std::size_t n_bpsc = 0,
                                           std::size_t n_sts = 1,
                                           std::size_t num_data_syms = 0,
                                           bool ldpc_extra_sym = false,
                                           int pre_fec_factor = 4,
                                           bool is_he_eht = false);

// Exact Gray-coded QAM mapper, hard slicer, & hard bit demapper (unit average power = 1.0)
[[nodiscard]] ComplexF map_qam_symbol(WifiModulation mod, std::uint32_t bit_group) noexcept;
[[nodiscard]] ComplexF slice_qam_symbol(WifiModulation mod, ComplexF rx_sym) noexcept;
[[nodiscard]] std::uint32_t demap_qam_bits(WifiModulation mod, ComplexF rx_sym) noexcept;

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
[[nodiscard]] bool populate_ieee_partial_ru_layout(OfdmLayout& l,
                                                   WifiBandwidth bw,
                                                   int ru_tones,
                                                   int ru_index);

} // namespace astrolabe::standards::wifi
