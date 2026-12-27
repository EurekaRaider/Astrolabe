#pragma once

#include <astrolabe/core/types.hpp>
#include <astrolabe/dsp/fft.hpp>
#include <astrolabe/standards/3gpp/rf_spectrum_time.hpp>

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <string>
#include <string_view>

namespace astrolabe::standards::threegpp {

// Shared strict 3GPP parameter parsing helpers.
[[nodiscard]] Result<bool> parse_3gpp_bool(std::string_view val, std::string_view key);
[[nodiscard]] Result<int> parse_3gpp_int_range(std::string_view val,
                                               std::string_view key,
                                               int lo,
                                               int hi);
[[nodiscard]] Result<std::size_t> parse_3gpp_size_range(std::string_view val,
                                                        std::string_view key,
                                                        std::size_t lo,
                                                        std::size_t hi);
[[nodiscard]] Result<std::uint32_t> parse_3gpp_u32(std::string_view val, std::string_view key);
[[nodiscard]] Result<double> parse_3gpp_double_range(std::string_view val,
                                                     std::string_view key,
                                                     double lo,
                                                     double hi);

// Normalize a raw ParameterMap key (lowercased + trimmed) and split optional "cc0."/"cc1." prefix.
// Returns false when the trimmed key is empty; fails on unsupported CC indices (e.g. "cc2.").
[[nodiscard]] Result<bool> split_3gpp_cc_param_key(std::string_view raw_key,
                                                   std::size_t& cc_idx_out,
                                                   std::string& sub_key_out,
                                                   bool& has_cc_prefix_out);

// Validate single-channel calibrated IQ burst invariants and finiteness.
[[nodiscard]] Result<std::span<const ComplexF>> validate_3gpp_burst_iq(
    const CalibratedIqBurst& burst,
    std::string_view standard_name);

// Normalize active [active_offset_samples, samples.size()) to unit RMS and append trailing idle.
void finalize_3gpp_unit_rms_waveform(IdealBasebandWaveform& wf,
                                     std::size_t active_offset_samples,
                                     double idle_us);

// Resample a unit-RMS IdealBasebandWaveform to `target_fs_hz` (checking `min_nyquist_hz` bound)
// while preserving exact active-burst unit RMS and `idle_samples` ratio.
[[nodiscard]] Result<void> resample_3gpp_waveform_if_needed(
    IdealBasebandWaveform& wf,
    std::optional<double> target_fs_hz,
    double min_nyquist_hz,
    std::string_view standard_name);

// Evaluate 3GPP UE carrier frequency error compliance (TS 36.521-1 / TS 38.521-1: +15 Hz tol).
[[nodiscard]] bool check_3gpp_freq_error_pass(std::optional<double> explicit_ppm_limit,
                                              double center_freq_hz,
                                              double freq_error_hz,
                                              double tolerance_hz = 15.0) noexcept;

// Evaluate 3GPP ACLR pass/fail across E-UTRA/NR adjacent channel and UTRA1 (-33 dBc) / UTRA2 (-36 dBc).
[[nodiscard]] bool check_3gpp_aclr_pass(const AclrResult& aclr,
                                        double adj_limit_dbc,
                                        double utra1_limit_dbc = -33.0,
                                        double utra2_limit_dbc = -36.0) noexcept;

struct PrachPdpResult {
    bool detected{false};
    std::size_t detected_idx{0};
    double ta_us{0.0};
    double evm_pct{100.0};
    double evm_peak_db{0.0};
    double peak_to_mean{0.0};
};

// Shared 3GPP LTE / 5G NR PRACH frequency-subband Zadoff-Chu PDP correlation, causal cyclic-shift
// preamble classification, sub-chip timing advance estimation, and delay-compensated EVM.
[[nodiscard]] Result<PrachPdpResult> correlate_3gpp_prach_pdp(std::span<const ComplexF> rx_sub,
                                                              std::size_t logical_root_idx,
                                                              std::size_t raw_ncs,
                                                              double scs_ra_hz,
                                                              dsp::IFftBackend& fft);

struct NrFr1CanonicalRbRow {
    int bw_mhz;
    int scs_khz;
    std::size_t mu;
    std::size_t max_rb;
    std::size_t default_n_fft;
};

[[nodiscard]] constexpr bool is_235_smooth(std::size_t n) noexcept {
    if (n == 0) return false;
    while (n % 2 == 0) n /= 2;
    while (n % 3 == 0) n /= 3;
    while (n % 5 == 0) n /= 5;
    return n == 1;
}

// Complete 39-entry 3GPP TS 38.101-1 Table 5.3.2-1 FR1 Maximum Transmission Bandwidth N_RB table.
// default_n_fft keeps occupied edges <= 0.40 * fs (well inside resampler passband).
inline constexpr std::array<NrFr1CanonicalRbRow, 39> kNrFr1CanonicalRbTable{{
    // SCS = 15 kHz (mu = 0): 5..50 MHz (10 entries)
    {5, 15, 0, 25, 512},     {10, 15, 0, 52, 1024},   {15, 15, 0, 79, 1536},
    {20, 15, 0, 106, 2048},  {25, 15, 0, 133, 2048},  {30, 15, 0, 160, 4096},
    {35, 15, 0, 188, 4096},  {40, 15, 0, 216, 4096},  {45, 15, 0, 242, 4096},
    {50, 15, 0, 270, 4096},
    // SCS = 30 kHz (mu = 1): 5..100 MHz (15 entries)
    {5, 30, 1, 11, 256},     {10, 30, 1, 24, 512},    {15, 30, 1, 38, 1024},
    {20, 30, 1, 51, 1024},   {25, 30, 1, 65, 1024},   {30, 30, 1, 78, 2048},
    {35, 30, 1, 92, 2048},   {40, 30, 1, 106, 2048},  {45, 30, 1, 119, 2048},
    {50, 30, 1, 133, 2048},  {60, 30, 1, 162, 4096},  {70, 30, 1, 189, 4096},
    {80, 30, 1, 217, 4096},  {90, 30, 1, 245, 4096},  {100, 30, 1, 273, 4096},
    // SCS = 60 kHz (mu = 2): 10..100 MHz (14 entries)
    {10, 60, 2, 11, 256},    {15, 60, 2, 18, 512},    {20, 60, 2, 24, 512},
    {25, 60, 2, 31, 512},    {30, 60, 2, 38, 1024},   {35, 60, 2, 44, 1024},
    {40, 60, 2, 51, 1024},   {45, 60, 2, 58, 1024},   {50, 60, 2, 65, 1024},
    {60, 60, 2, 79, 2048},   {70, 60, 2, 93, 2048},   {80, 60, 2, 107, 2048},
    {90, 60, 2, 121, 2048},  {100, 60, 2, 135, 2048},
}};

} // namespace astrolabe::standards::threegpp
