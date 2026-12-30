#pragma once

#include <astrolabe/core/types.hpp>
#include <astrolabe/dsp/fft.hpp>
#include <astrolabe/standards/bluetooth/bt_module.hpp>

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <string_view>
#include <vector>

namespace astrolabe::standards::bt_detail {

// Bluetooth Core v5.4 Vol 2 Part B §6.6.1: 11-symbol EDR DPSK sync sequence differential phase
// steps (in units of pi/4 rad): [+3, -3, +3, -3, +3, -3, -3, +3, +3, +3] * pi/4.
inline constexpr std::array<int, 10> kEdrSyncSteps = {3, -3, 3, -3, 3, -3, -3, 3, 3, 3};

// Official Bluetooth GIAC (LAP = 0x9E8B33) 64-bit Barker-extended sync word:
// bit 0 = s_0 (transmitted first via append_bits_lsb), bits [57:34] = 0x9E8B33, bits [63:58] = 0x13
// (matches Vol 2 Part G §1 left-to-right on-air hex 0x475C58CC73345E72 when bit-reversed).
inline constexpr std::uint64_t kGiacSyncWord = 0x4E7A2CCE331A3AE2ULL;

struct BurstBounds {
    std::size_t start{0};
    std::size_t end{0};
};

struct SpectralMetrics {
    double power_density_dbm{0.0};
    double bw_20db_hz{0.0};
    std::optional<double> inband_100khz_peak_dbm;
    std::optional<double> acp_adj0_dbm;
    std::optional<double> acp_adj1_dbm;
    std::optional<double> acp_adj2_dbm;
    std::optional<double> acp_max_dbm;
    bool acp_enforced{false};
};

struct GfskDeviationMetrics {
    double delta_f1_avg_hz{0.0};
    double delta_f2_avg_hz{0.0};
    double delta_f2_max_hz{0.0};
    double f2_f1_ratio{0.0};
    double f2_pass_pct{0.0};
    std::size_t f1_cnt{0};
    std::size_t f2_cnt{0};
};

struct GfskDriftMetrics {
    double max_drift_hz{0.0};
    double max_drift_rate_hz{0.0};
    double initial_drift_hz{0.0};
    double max_abs_freq_hz{0.0};
};

struct CodedPreambleFreqs {
    double f0_hz{0.0};
    double f3_hz{0.0};
};

[[nodiscard]] Result<BtPayloadPattern> parse_payload_pattern(std::string_view s);
[[nodiscard]] std::vector<std::uint8_t> generate_payload_bits(BtPayloadPattern pat,
                                                              std::size_t num_bytes);
void append_bits_lsb(std::vector<std::uint8_t>& dst, std::uint64_t val, std::size_t nbits);
void append_bits_msb(std::vector<std::uint8_t>& dst, std::uint64_t val, std::size_t nbits);
[[nodiscard]] std::uint32_t compute_ble_crc24(const std::vector<std::uint8_t>& pdu_bits,
                                              std::uint32_t init = 0x555555u);
[[nodiscard]] std::uint16_t compute_bt_crc16(const std::vector<std::uint8_t>& bits,
                                             std::uint16_t init = 0x0047u);
[[nodiscard]] std::uint8_t compute_bt_hec8(std::span<const std::uint8_t> hdr10_bits,
                                           std::uint8_t uap = 0x47u) noexcept;
[[nodiscard]] std::uint8_t init_bt_whitening_lfsr(std::uint8_t channel_idx) noexcept;
void step_bt_whitening(std::span<std::uint8_t> bits, std::uint8_t& lfsr) noexcept;
void apply_bt_whitening(std::vector<std::uint8_t>& bits, std::uint8_t channel_idx);

[[nodiscard]] std::vector<double> build_gfsk_gaussian_pulse(std::size_t sps, double bt = 0.5);
[[nodiscard]] std::vector<ComplexF> modulate_gfsk(const std::vector<std::uint8_t>& bits,
                                                  double sym_rate_hz,
                                                  double sample_rate_hz,
                                                  double mod_index_h,
                                                  double bt = 0.5);
[[nodiscard]] std::vector<double> compute_gfsk_freq_residuals(BtMode mode,
                                                              std::span<const double> sym_freq_hz,
                                                              std::span<const std::uint8_t> bits,
                                                              std::size_t sps,
                                                              double sym_rate_hz,
                                                              double delta_f1_avg_hz);
[[nodiscard]] std::vector<ComplexF> resample_iq_cubic(std::span<const ComplexF> in,
                                                      double fs_in_hz,
                                                      double fs_out_hz);
[[nodiscard]] std::vector<std::uint8_t> encode_ble_coded_symbols(
    const std::vector<std::uint8_t>& pdu_and_crc_bits,
    bool is_s8);
[[nodiscard]] std::optional<int> decode_ble_coded_ci(std::span<const double> sym_freq_hz,
                                                     double cfo_hz);

[[nodiscard]] double map_edr2_dphase_rad(std::uint8_t b0, std::uint8_t b1) noexcept;
[[nodiscard]] double map_edr3_dphase_rad(std::uint8_t b0, std::uint8_t b1, std::uint8_t b2) noexcept;
[[nodiscard]] double snap_edr2_dphase_rad(double phase_rad) noexcept;
[[nodiscard]] double snap_edr3_dphase_rad(double phase_rad) noexcept;

[[nodiscard]] BurstBounds detect_active_burst(std::span<const ComplexF> iq, double sample_rate_hz);
[[nodiscard]] SpectralMetrics compute_bt_spectral_metrics(std::span<const ComplexF> burst_iq,
                                                          double sample_rate_hz,
                                                          dsp::IFftBackend& fft,
                                                          BtMode mode = BtMode::Ble1M);
[[nodiscard]] bool check_bt_acp_pass(BtMode mode,
                                     const SpectralMetrics& spec,
                                     double carrier_power_dbm = 0.0) noexcept;
void append_bt_acp_metrics(const SpectralMetrics& spec, std::vector<MetricEntry>& metrics);

[[nodiscard]] GfskDeviationMetrics compute_gfsk_deviation_metrics(
    BtMode mode,
    std::span<const double> sym_freq_hz,
    std::span<const std::uint8_t> bits,
    double icft_hz) noexcept;
[[nodiscard]] GfskDriftMetrics compute_gfsk_drift_metrics(
    BtMode mode,
    std::span<const double> sym_freq_hz,
    std::span<const std::uint8_t> bits,
    std::size_t sps,
    double sym_rate_hz,
    double delta_f1_avg_hz,
    double icft_hz = 0.0,
    bool framed = false,
    std::optional<CodedPreambleFreqs> coded_pre = std::nullopt);
[[nodiscard]] MeasurementResult build_bt_gfsk_result(BtMode mode,
                                                     std::uint64_t cal_ver,
                                                     double avg_power_dbm,
                                                     double peak_power_dbm,
                                                     const SpectralMetrics& spec,
                                                     double icft_hz,
                                                     const GfskDeviationMetrics& dev,
                                                     const GfskDriftMetrics& drift,
                                                     int decoded_coding_scheme,
                                                     std::size_t total_burst_syms = 0);

[[nodiscard]] Result<IdealBasebandWaveform> generate_bt_waveform(const ParameterMap& params);

[[nodiscard]] Result<MeasurementResult> analyze_bt_gfsk(BtMode mode,
                                                        std::span<const ComplexF> burst_iq,
                                                        double fs_hz,
                                                        double sym_rate_hz,
                                                        std::uint64_t cal_ver,
                                                        double avg_power_dbm,
                                                        double peak_power_dbm,
                                                        const SpectralMetrics& spec);

[[nodiscard]] Result<MeasurementResult> analyze_bt_edr(BtMode mode,
                                                       std::span<const ComplexF> burst_iq,
                                                       double fs_hz,
                                                       std::uint64_t cal_ver,
                                                       double avg_power_dbm,
                                                       double peak_power_dbm,
                                                       const SpectralMetrics& spec);

} // namespace astrolabe::standards::bt_detail
