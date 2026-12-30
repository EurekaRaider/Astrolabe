#pragma once

#include <astrolabe/core/types.hpp>
#include <astrolabe/dsp/fft.hpp>
#include <astrolabe/standards/3gpp/modulation_llr.hpp>
#include <astrolabe/standards/3gpp/ofdm_grid.hpp>

#include <cstddef>
#include <span>
#include <vector>

namespace astrolabe::standards::threegpp {

// Build a single-capture calibrated SpectrumTrace around `center_freq_hz` using Welch Hann PSD.
[[nodiscard]] Result<SpectrumTrace> build_burst_spectrum_trace(std::span<const ComplexF> iq,
                                                               double center_freq_hz,
                                                               double sample_rate_hz,
                                                               dsp::IFftBackend& fft,
                                                               std::size_t fft_size = 4096);

// Integrate absolute channel power (dBm) over [f_low_hz, f_high_hz] from a SpectrumTrace.
[[nodiscard]] double integrate_band_power_dbm(const SpectrumTrace& trace,
                                              double f_low_hz,
                                              double f_high_hz) noexcept;

// Compute 99% Occupied Bandwidth (Hz) within [-max_half_span_hz, +max_half_span_hz] of `center_hz`.
[[nodiscard]] double compute_obw_99_hz(const SpectrumTrace& trace,
                                       double center_hz,
                                       double max_half_span_hz) noexcept;

struct AclrSpec {
    double carrier_bw_hz{20.0e6};
    double main_integ_bw_hz{18.0e6};      // Occupied 12*N_RB*SCS integration BW
    double adj_offset_hz{20.0e6};         // E-UTRA / NR adjacent carrier center offset
    double adj_integ_bw_hz{18.0e6};       // E-UTRA / NR adjacent integration BW
    double utra1_offset_hz{12.5e6};       // carrier_bw_hz/2 + 2.5 MHz
    double utra2_offset_hz{17.5e6};       // carrier_bw_hz/2 + 7.5 MHz
    double utra_integ_bw_hz{3.84e6};      // WCDMA 3.84 MHz RRC bandwidth
};

struct AclrResult {
    bool available{false};
    bool utra1_available{false};
    bool utra2_available{false};
    double carrier_power_dbm{-120.0};
    double adj_lower_dbc{-80.0};
    double adj_upper_dbc{-80.0};
    double utra1_lower_dbc{-80.0};
    double utra1_upper_dbc{-80.0};
    double utra2_lower_dbc{-80.0};
    double utra2_upper_dbc{-80.0};
    double worst_adj_dbc{-80.0};
    double worst_utra_dbc{-80.0};
};

// Evaluate 3GPP Adjacent Channel Leakage Ratio (E-UTRA/NR adjacent + UTRA1/UTRA2) when the
// SpectrumTrace span covers the adjacent channel offsets.
[[nodiscard]] AclrResult evaluate_3gpp_aclr(const SpectrumTrace& trace,
                                            double center_freq_hz,
                                            const AclrSpec& spec) noexcept;

struct SemLimitSegment {
    double start_offset_hz{0.0};  // Distance from channel edge (>= 0)
    double stop_offset_hz{0.0};   // Distance from channel edge (> start_offset_hz)
    double start_limit_dbm{0.0};  // Absolute dBm limit at start_offset_hz
    double stop_limit_dbm{0.0};   // Linearly interpolated dBm limit at stop_offset_hz
    double meas_bw_hz{100e3};     // 3GPP measurement filter bandwidth (e.g. 30 kHz, 100 kHz, 1 MHz)
};

struct SemEvalResult {
    bool pass{true};
    double worst_margin_db{60.0}; // Positive = dB below limit (PASS); negative = violation (FAIL)
    double worst_offset_hz{0.0};
    double reference_power_dbm{-120.0};
    std::size_t evaluated_points{0};
};

// Evaluate 3GPP TS 36.521-1 / TS 38.521-1 Spectrum Emission Mask over both lower and upper
// out-of-band shoulders relative to `center_freq_hz +/- channel_bw_hz / 2`.
[[nodiscard]] SemEvalResult evaluate_3gpp_sem(const SpectrumTrace& trace,
                                              double center_freq_hz,
                                              double channel_bw_hz,
                                              std::span<const SemLimitSegment> segments) noexcept;

// Build display-ready out-of-band SEM limit segments normalized to `trace.rbw_hz` across lower
// and upper shoulders for direct PSD overlay in UI/reports (in-band span left open per 3GPP).
[[nodiscard]] std::vector<SpectrumMaskSegment> build_3gpp_sem_mask_overlay(
    const SpectrumTrace& trace,
    double center_freq_hz,
    double channel_bw_hz,
    std::span<const SemLimitSegment> segments);

// Compute per-RB relative power (dBc relative to mean allocated RB power) and allocation flags.
// If `active_symbols` is non-empty, integrates power only across those OFDM symbol indices.
[[nodiscard]] ResourceBlockProfile build_rb_power_profile(
    const ResourceGrid& grid,
    std::size_t alloc_rb_start,
    std::size_t alloc_rb_count,
    double scs_khz,
    std::span<const std::size_t> active_symbols = {});

struct InBandEmissionResult {
    bool pass{true};
    double worst_margin_db{40.0};
    double max_unalloc_rb_dbc{-80.0};
};

// Evaluate 3GPP TS 36.101 §6.5.2.3 / TS 38.101-1 Table 6.4.2.3-1 In-Band Emissions for partial-RB
// allocations across unallocated RBs (general EVM/RB curve + IQ image -25/-28 dBc + DC leakage).
[[nodiscard]] InBandEmissionResult evaluate_inband_emissions(
    const ResourceGrid& grid,
    std::size_t alloc_rb_start,
    std::size_t alloc_rb_count,
    ModScheme mod = ModScheme::Qam64,
    double evm_limit_pct = 8.0,
    bool null_dc_subcarrier = false,
    std::span<const std::size_t> active_symbols = {},
    double carrier_power_dbm = 0.0,
    double scs_khz = 15.0) noexcept;

struct TddOnOffMaskResult {
    bool is_bursty{false};
    bool pass{true};
    double on_power_dbm{-120.0};
    double off_power_dbm{-120.0};
    double off_limit_dbm{-50.0};
};

// Evaluate 3GPP TDD Transmit ON/OFF Time Mask (active ON power vs OFF period power <= -50 dBm,
// excluding `ramp_exclusion_us` transient guard around ON burst edges).
[[nodiscard]] TddOnOffMaskResult evaluate_tdd_on_off_mask(std::span<const ComplexF> iq,
                                                          double sample_rate_hz,
                                                          double off_limit_dbm = -50.0,
                                                          double ramp_exclusion_us = 20.0) noexcept;

} // namespace astrolabe::standards::threegpp
