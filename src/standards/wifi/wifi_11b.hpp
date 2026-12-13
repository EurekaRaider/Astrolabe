#pragma once

#include <astrolabe/core/types.hpp>
#include <astrolabe/dsp/fft.hpp>
#include <astrolabe/standards/wifi/wifi_types.hpp>

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <numbers>
#include <span>

namespace astrolabe::standards::wifi {

namespace b11_detail {

inline constexpr double kChipRateHz = 11.0e6;
inline constexpr std::uint16_t kLongSfd = 0xF3A0u;
inline constexpr std::uint16_t kShortSfd = 0x05CFu;

inline constexpr std::array<float, 11> kBarker11 = {
    1.0f, -1.0f, 1.0f, 1.0f, -1.0f, 1.0f, 1.0f, 1.0f, -1.0f, -1.0f, -1.0f
};

// IEEE Std 802.11-2020 Table 15-3 (2 Mbps DQPSK) & Table 16-3 (CCK dphi1): Gray dibit -> phase.
[[nodiscard]] inline double map_dqpsk_gray_phase_rad(std::uint8_t b0, std::uint8_t b1) noexcept {
    const int idx = ((b0 & 1) << 1) | (b1 & 1);
    switch (idx) {
    case 0: return 0.0;
    case 1: return 0.5 * std::numbers::pi;
    case 3: return std::numbers::pi;
    case 2: return -0.5 * std::numbers::pi;
    default: return 0.0;
    }
}

// IEEE Std 802.11-2020 Table 16-5 (11 Mbps CCK phi2, phi3, phi4): natural-binary QPSK phase.
[[nodiscard]] inline double map_cck_qpsk_phase_rad(std::uint8_t b0, std::uint8_t b1) noexcept {
    const int idx = ((b0 & 1) << 1) | (b1 & 1);
    switch (idx) {
    case 0: return 0.0;
    case 1: return 0.5 * std::numbers::pi;
    case 2: return std::numbers::pi;
    case 3: return -0.5 * std::numbers::pi;
    default: return 0.0;
    }
}

// IEEE Std 802.11-2020 Eq. (16-1) 8-chip CCK codeword from (phi1..phi4).
[[nodiscard]] inline std::array<ComplexF, 8> build_cck_chips(double p1_rad,
                                                             double p2_rad,
                                                             double p3_rad,
                                                             double p4_rad) noexcept {
    const std::array<double, 8> ang = {
        p1_rad + p2_rad + p3_rad + p4_rad,
        p1_rad + p3_rad + p4_rad,
        p1_rad + p2_rad + p4_rad,
        p1_rad + p4_rad + std::numbers::pi,
        p1_rad + p2_rad + p3_rad,
        p1_rad + p3_rad,
        p1_rad + p2_rad + std::numbers::pi,
        p1_rad,
    };
    std::array<ComplexF, 8> out{};
    for (std::size_t i = 0; i < 8; ++i) {
        out[i] = ComplexF(static_cast<float>(std::cos(ang[i])),
                          static_cast<float>(std::sin(ang[i])));
    }
    return out;
}

struct Decoded11bPacket {
    bool sfd_found{false};
    bool short_preamble{false};
    bool hdr_crc_ok{false};
    bool payload_crc_ok{false};
    double rate_mbps{0.0};
    std::size_t bpsk_end_chip{0};
    std::size_t data_start_chip{0};
    std::size_t data_end_chip{0};
};

[[nodiscard]] Decoded11bPacket sync_sfd_and_decode_packet(std::span<const ComplexF> all_chips,
                                                          std::size_t barker_off);

} // namespace b11_detail

// Generate IEEE 802.11b compliant waveform (1 / 2 Mbps Barker-11 DSSS, 5.5 / 11 Mbps CCK)
// with Long/Short PLCP preamble, RRC (alpha=0.35) pulse shaping, and unit-RMS normalization.
[[nodiscard]] Result<IdealBasebandWaveform> generate_11b_waveform(const ParameterMap& params);

// Demodulate IEEE 802.11b burst from calibrated baseband IQ (sqrt(mW)):
// Barker-11 + Long/Short SFD sync, PLCP Header CRC-16, DBPSK/DQPSK/CCK PSDU FCS-32,
// Power, EVM, Frequency Error, Phase Error, Spectral Mask, and Chip Constellation.
[[nodiscard]] Result<MeasurementResult> demodulate_11b_burst(const CalibratedIqBurst& burst,
                                                             const ParameterMap& params,
                                                             dsp::IFftBackend& fft);

} // namespace astrolabe::standards::wifi
