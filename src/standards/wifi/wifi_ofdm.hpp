#pragma once

#include <astrolabe/core/types.hpp>
#include <astrolabe/dsp/fft.hpp>
#include <astrolabe/standards/wifi/wifi_types.hpp>

namespace astrolabe::standards::wifi {

// Generate IEEE 802.11 a/g/n/ac compliant OFDM waveform (20/40/80/160 MHz, 1..4 MIMO streams,
// BCC or LDPC coding, BPSK..256-QAM, exact L-STF/L-LTF/SIG/x-LTF preambles & CSD).
[[nodiscard]] Result<IdealBasebandWaveform> generate_ofdm_waveform(const ParameterMap& params,
                                                                   dsp::IFftBackend& fft);

// Demodulate IEEE 802.11 a/g/n/ac SISO or coherent MIMO (up to 4x4) burst:
// Auto-detects 11a/g vs 11n HT vs 11ac VHT via L-SIG/HT-SIG/VHT-SIG-A Viterbi decoding,
// estimates full MIMO channel matrix via orthogonal P-matrix x-LTFs, tracks per-symbol
// CPE + SCO via pilots, performs ZF/MMSE MIMO spatial equalization, and evaluates
// Power, EVM (overall & per-stream), Frequency Error, Clock Error, Phase Error,
// Spectral Flatness, LO Leakage, and IEEE Spectral Emission Mask.
[[nodiscard]] Result<MeasurementResult> demodulate_ofdm_burst(const CalibratedIqBurst& burst,
                                                              const ParameterMap& params,
                                                              dsp::IFftBackend& fft);

} // namespace astrolabe::standards::wifi
