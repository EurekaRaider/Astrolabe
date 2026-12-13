#pragma once

#include <astrolabe/core/fixture_loss.hpp>
#include <astrolabe/core/rf_config.hpp>

#include <cmath>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <expected>
#include <map>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace astrolabe {

using ComplexF = std::complex<float>;

enum class ErrorCode : std::uint32_t {
    Ok = 0,
    InvalidArgument,
    HardwareCapabilityExceeded,
    DynamicRangeOverload,
    DynamicRangeUnderload,
    HardwareIoError,
    CalibrationError,
    StorageError,
    ScpiSyntaxError,
    ScpiExecutionError,
    StandardNotFound,
    PluginLoadError,
    OutOfMemory,
    NotSupported,
    TriggerTimeout,
    InternalError,
};

struct Error {
    ErrorCode code{ErrorCode::InternalError};
    std::string message;
};

template <typename T>
using Result = std::expected<T, Error>;

[[nodiscard]] inline std::unexpected<Error> make_error(ErrorCode code, std::string msg) {
    return std::unexpected<Error>(Error{code, std::move(msg)});
}

// ---------------------------------------------------------------------------
// Sacred Decoupling Contract: RX Calibrated Baseband IQ
//
// Every sample in CalibratedIqBurst is guaranteed by the RF Hardware +
// Hardware Calibrator boundary to be:
//   - Expressed in root-milliwatts (sqrt(mW)) at the DUT reference plane,
//     so mean(|x[n]|^2) directly equals absolute power in mW, and
//     10 * log10(mean(|x[n]|^2)) directly equals absolute power in dBm.
//   - Already compensated for DC offset, IQ imbalance, wideband flatness,
//     hardware gain calibration, external fixture path loss, and frequency PPM.
//
// Pure demodulation standards NEVER know which SDR hardware produced this
// burst or which calibration physics model compensated it.
// ---------------------------------------------------------------------------
struct CalibratedBurstMeta {
    double center_freq_hz{0.0};
    double sample_rate_hz{0.0};
    double bandwidth_hz{0.0};
    std::uint64_t timestamp_ns{0};
    std::size_t num_channels{1};
    std::size_t samples_per_channel{0};
    std::uint64_t calibration_version{0};
    bool is_saturated{false};
    double adc_full_scale_dbm{0.0};
    double noise_floor_dbm_hz{-174.0};
    double applied_fixture_loss_db{0.0};
    double hw_gain_db{0.0};
    std::vector<double> channel_hw_gains_db;
    std::vector<double> channel_fixture_loss_db;
};

// Pure signal-side characteristics declared by each Standard module (zero hardware coupling).
// HostEngine combines this with HardwareCapabilities to enforce dynamic range guardrails.
struct SignalCharacteristics {
    double papr_db{0.0};                 // Expected Peak-to-Average Power Ratio (CW=0, OFDM~12 dB)
    double occupied_bw_hz{1e6};          // Effective signal bandwidth for thermal noise integration
    double min_required_snr_db{10.0};    // Minimum SNR required for trustworthy measurement
    double required_evm_floor_db{-20.0}; // Required instrument residual EVM floor (e.g. -44 dB for 4096-QAM)
};

struct CalibratedIqBurst {
    CalibratedBurstMeta meta;
    // Channel-major contiguous layout: channel c occupies
    // [c * samples_per_channel, (c + 1) * samples_per_channel).
    std::vector<ComplexF> samples;

    [[nodiscard]] std::span<const ComplexF> channel_view(std::size_t ch = 0) const noexcept {
        if (ch >= meta.num_channels || meta.samples_per_channel == 0) {
            return {};
        }
        if (samples.size() / meta.samples_per_channel <= ch) {
            return {};
        }
        const std::size_t offset = ch * meta.samples_per_channel;
        return std::span<const ComplexF>(samples.data() + offset, meta.samples_per_channel);
    }

    [[nodiscard]] std::span<ComplexF> channel_mutable_view(std::size_t ch = 0) noexcept {
        if (ch >= meta.num_channels || meta.samples_per_channel == 0) {
            return {};
        }
        if (samples.size() / meta.samples_per_channel <= ch) {
            return {};
        }
        const std::size_t offset = ch * meta.samples_per_channel;
        return std::span<ComplexF>(samples.data() + offset, meta.samples_per_channel);
    }
};

// ---------------------------------------------------------------------------
// Sacred Decoupling Contract: TX Ideal Normalized Baseband Waveform
//
// Waveform generators emit unit-RMS (mean(|x[n]|^2) == 1.0) baseband samples.
// The RF Hardware + Calibrator boundary handles DAC scaling, analog gain,
// TX IQ/DC pre-distortion, and external fixture loss compensation.
// ---------------------------------------------------------------------------
struct IdealBasebandWaveform {
    std::string standard_name;
    std::string description;
    double sample_rate_hz{0.0};
    double occupied_bw_hz{0.0};
    double papr_db{0.0};
    std::size_t num_channels{1};
    std::size_t packet_samples{0};
    std::size_t idle_samples{0};
    std::vector<ComplexF> samples;
};

struct MetricEntry {
    std::string name;
    double value{0.0};
    std::string unit;
};

struct SpectrumMaskSegment {
    double start_freq_hz{0.0};
    double stop_freq_hz{0.0};
    // Limit normalized to SpectrumTrace::rbw_hz for direct 1:1 PSD trace overlay.
    double start_limit_dbm{0.0};
    double stop_limit_dbm{0.0};
};

struct SpectrumTrace {
    double start_freq_hz{0.0};
    double bin_spacing_hz{0.0};
    double rbw_hz{100e3};
    std::vector<float> power_dbm;
    std::size_t stitched_segments{1};
    std::vector<SpectrumMaskSegment> mask_segments;
};

// Per-Resource-Block relative power & allocation profile (dBc relative to mean allocated RB).
// Populated by cellular OFDM/SC-FDMA standards; empty (total_rb == 0) for non-RB standards.
struct ResourceBlockProfile {
    std::size_t total_rb{0};
    std::size_t cc_split_rb{0}; // 0 for single-carrier; CC0 RB count for 2CC CA
    double scs_khz{0.0};
    std::vector<float> rb_power_dbc;
    std::vector<std::uint8_t> rb_allocated;
};

// Lightweight peak-preserving Min/Avg/Max time-domain IQ envelope summary (in dBm at DUT plane).
// Computed in a single O(N) pass during capture so even multi-million-sample bursts occupy only ~12 KB.
struct TimeDomainEnvelope {
    double sample_rate_hz{0.0};
    double duration_s{0.0};
    std::size_t total_samples{0};
    double trigger_level_dbm{-30.0};
    double adc_full_scale_dbm{0.0};
    bool is_saturated{false};
    std::vector<float> min_dbm;
    std::vector<float> avg_dbm;
    std::vector<float> max_dbm;
};

struct MeasurementResult {
    std::string standard;
    bool pass{true};
    std::uint64_t calibration_version{0};
    double center_freq_hz{0.0};
    double applied_fixture_loss_db{0.0};
    double hw_gain_db{0.0};
    std::uint64_t timestamp_ms{0};
    std::vector<MetricEntry> metrics;
    SpectrumTrace spectrum;
    TimeDomainEnvelope time_domain;
    std::vector<ComplexF> constellation;
    ResourceBlockProfile rb_profile;

    [[nodiscard]] const MetricEntry* find_metric(std::string_view key) const noexcept {
        for (const auto& m : metrics) {
            if (m.name == key) {
                return &m;
            }
        }
        return nullptr;
    }
};

using ParameterMap = std::map<std::string, std::string>;

} // namespace astrolabe
