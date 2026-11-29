#pragma once

#include <astrolabe/core/types.hpp>
#include <astrolabe/dsp/fft.hpp>
#include <astrolabe/standards/bluetooth/bt_module.hpp>

#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <string_view>
#include <vector>

namespace astrolabe::standards::bt_detail {

struct BurstBounds {
    std::size_t start{0};
    std::size_t end{0};
};

struct SpectralMetrics {
    double power_density_dbm{0.0};
    double bw_20db_hz{0.0};
    double acp_adj1_dbm{-100.0};
    double acp_adj2_dbm{-100.0};
    double acp_max_dbm{-100.0};
};

[[nodiscard]] BtPayloadPattern parse_payload_pattern(std::string_view s);
[[nodiscard]] std::vector<std::uint8_t> generate_payload_bits(BtPayloadPattern pat,
                                                              std::size_t num_bytes);
void append_bits_lsb(std::vector<std::uint8_t>& dst, std::uint64_t val, std::size_t nbits);
[[nodiscard]] std::uint32_t compute_ble_crc24(const std::vector<std::uint8_t>& pdu_bits,
                                              std::uint32_t init = 0x555555u);
[[nodiscard]] std::uint16_t compute_bt_crc16(const std::vector<std::uint8_t>& bits,
                                             std::uint16_t init = 0x00FFu);
void apply_bt_whitening(std::vector<std::uint8_t>& bits, std::uint8_t channel_idx);

[[nodiscard]] std::vector<double> build_gfsk_gaussian_pulse(std::size_t sps, double bt = 0.5);
[[nodiscard]] std::vector<ComplexF> modulate_gfsk(const std::vector<std::uint8_t>& bits,
                                                  double sym_rate_hz,
                                                  double sample_rate_hz,
                                                  double mod_index_h,
                                                  double bt = 0.5);
[[nodiscard]] std::vector<ComplexF> resample_iq_cubic(std::span<const ComplexF> in,
                                                      double fs_in_hz,
                                                      double fs_out_hz);
[[nodiscard]] std::vector<std::uint8_t> encode_ble_coded_symbols(
    const std::vector<std::uint8_t>& pdu_and_crc_bits,
    bool is_s8);
[[nodiscard]] std::optional<int> decode_ble_coded_ci(std::span<const double> sym_freq,
                                                     double cfo_hz);

[[nodiscard]] double map_edr2_dphase(std::uint8_t b0, std::uint8_t b1) noexcept;
[[nodiscard]] double map_edr3_dphase(std::uint8_t b0, std::uint8_t b1, std::uint8_t b2) noexcept;
[[nodiscard]] double snap_edr2_dphase(double rad) noexcept;
[[nodiscard]] double snap_edr3_dphase(double rad) noexcept;

[[nodiscard]] BurstBounds detect_active_burst(std::span<const ComplexF> iq, double sample_rate_hz);
[[nodiscard]] SpectralMetrics compute_bt_spectral_metrics(std::span<const ComplexF> burst_iq,
                                                          double sample_rate_hz,
                                                          dsp::IFftBackend& fft);

[[nodiscard]] Result<IdealBasebandWaveform> generate_bt_waveform(const ParameterMap& params);

[[nodiscard]] Result<MeasurementResult> analyze_bt_gfsk(BtMode mode,
                                                        std::span<const ComplexF> burst_iq,
                                                        double fs,
                                                        double sym_rate,
                                                        std::uint64_t cal_ver,
                                                        double avg_power_dbm,
                                                        double peak_power_dbm,
                                                        const SpectralMetrics& spec);

[[nodiscard]] Result<MeasurementResult> analyze_bt_edr(BtMode mode,
                                                       std::span<const ComplexF> burst_iq,
                                                       double fs,
                                                       std::uint64_t cal_ver,
                                                       double avg_power_dbm,
                                                       double peak_power_dbm,
                                                       const SpectralMetrics& spec);

} // namespace astrolabe::standards::bt_detail
