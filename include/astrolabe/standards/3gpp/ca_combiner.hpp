#pragma once

#include <astrolabe/core/types.hpp>
#include <astrolabe/dsp/fft.hpp>

#include <utility>

namespace astrolabe::standards::threegpp {

// 3GPP TS 36.101 §5.7.1A nominal intra-band contiguous 2CC spacing (300 kHz raster multiple).
[[nodiscard]] double compute_lte_2cc_spacing_hz(double bw0_mhz, double bw1_mhz) noexcept;

// 3GPP TS 38.101-1 §5.4.1.2 nominal intra-band contiguous FR1 2CC spacing.
[[nodiscard]] double compute_nr_fr1_2cc_spacing_hz(double bw0_mhz,
                                                   double bw1_mhz,
                                                   double max_scs_khz) noexcept;

// Returns {cc0_offset_hz, cc1_offset_hz} relative to the aggregated channel center so the
// combined occupied span [cc0_low, cc1_high] is symmetrically centered around 0 Hz.
[[nodiscard]] std::pair<double, double> compute_2cc_center_offsets_hz(double bw0_hz,
                                                                      double bw1_hz,
                                                                      double spacing_hz) noexcept;

// Combine two unit-RMS single-CC IdealBasebandWaveforms into one wideband unit-RMS 2CC waveform
// sampled at `wide_sample_rate_hz` with carrier offsets `cc0_offset_hz` and `cc1_offset_hz`.
[[nodiscard]] Result<IdealBasebandWaveform> combine_2cc_waveforms(
    const IdealBasebandWaveform& cc0,
    const IdealBasebandWaveform& cc1,
    double cc0_offset_hz,
    double cc1_offset_hz,
    double wide_sample_rate_hz,
    double aggregated_bw_hz);

// Frequency-shift a wideband CalibratedIqBurst by `-cc_offset_hz` and decimate/resample to
// `target_cc_sample_rate_hz` while preserving exact sqrt(mW) in-band power calibration.
[[nodiscard]] Result<CalibratedIqBurst> extract_cc_subburst(const CalibratedIqBurst& wide_burst,
                                                            double cc_offset_hz,
                                                            double target_cc_sample_rate_hz,
                                                            double cc_bw_hz);

// Merge single-CC measurement results (`cc0`, `cc1`) with wideband aggregated RF metrics into
// a unified 2CC MeasurementResult (prefixing per-CC metrics as CC0_* and CC1_*).
[[nodiscard]] Result<MeasurementResult> merge_2cc_results(const std::string& standard_label,
                                                          const CalibratedIqBurst& wide_burst,
                                                          const MeasurementResult& cc0,
                                                          const MeasurementResult& cc1,
                                                          double aggregated_bw_hz,
                                                          dsp::IFftBackend& fft);

} // namespace astrolabe::standards::threegpp
