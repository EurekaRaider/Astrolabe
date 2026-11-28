#pragma once

#include <astrolabe/core/types.hpp>
#include <astrolabe/dsp/fft.hpp>
#include <astrolabe/standards/wifi/wifi_types.hpp>

namespace astrolabe::standards::wifi {

// Generate IEEE 802.11b compliant waveform (1 / 2 Mbps Barker-11 DSSS, 5.5 / 11 Mbps CCK)
// with RRC (alpha=0.35) pulse shaping and unit-RMS active burst normalization.
[[nodiscard]] Result<IdealBasebandWaveform> generate_11b_waveform(const ParameterMap& params);

// Demodulate IEEE 802.11b burst from calibrated baseband IQ (sqrt(mW)):
// Power (RMS/Peak), EVM (RMS dB/%, Peak dB/%), Frequency Error (Hz),
// Phase Error (RMS/Peak deg), 11b Spectral Mask, and Chip Constellation.
[[nodiscard]] Result<MeasurementResult> demodulate_11b_burst(const CalibratedIqBurst& burst,
                                                             const ParameterMap& params,
                                                             dsp::IFftBackend& fft);

} // namespace astrolabe::standards::wifi
