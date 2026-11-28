#pragma once

#include <complex>
#include <cstddef>
#include <cstdint>
#include <expected>
#include <map>
#include <span>
#include <string>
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
    InternalError,
};

struct Error {
    ErrorCode code{ErrorCode::InternalError};
    std::string message;
};

template <typename T>
using Result = std::expected<T, Error>;

inline std::unexpected<Error> make_error(ErrorCode code, std::string msg) {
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
        const std::size_t offset = ch * meta.samples_per_channel;
        if (offset + meta.samples_per_channel > samples.size()) {
            return {};
        }
        return std::span<const ComplexF>(samples.data() + offset, meta.samples_per_channel);
    }

    [[nodiscard]] std::span<ComplexF> channel_mutable_view(std::size_t ch = 0) noexcept {
        if (ch >= meta.num_channels || meta.samples_per_channel == 0) {
            return {};
        }
        const std::size_t offset = ch * meta.samples_per_channel;
        if (offset + meta.samples_per_channel > samples.size()) {
            return {};
        }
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

struct SpectrumTrace {
    double start_freq_hz{0.0};
    double bin_spacing_hz{0.0};
    double rbw_hz{100e3};
    std::vector<float> power_dbm;
    std::size_t stitched_segments{1};
};

struct MeasurementResult {
    std::string standard;
    bool pass{true};
    std::uint64_t calibration_version{0};
    std::vector<MetricEntry> metrics;
    SpectrumTrace spectrum;
    std::vector<ComplexF> constellation;

    [[nodiscard]] const MetricEntry* find_metric(const std::string& key) const noexcept {
        for (const auto& m : metrics) {
            if (m.name == key) {
                return &m;
            }
        }
        return nullptr;
    }
};

enum class TriggerSource {
    Immediate,
    RfBurst,
    External,
};

enum class StitchMode {
    Auto,
    Off,
};

struct VsaConfig {
    double center_freq_hz{2.412e9};
    double sample_rate_hz{10e6};
    double bandwidth_hz{10e6};
    double ref_level_dbm{0.0};
    double capture_time_s{0.001};
    std::size_t capture_count{1};
    TriggerSource trigger_source{TriggerSource::Immediate};
    double trigger_level_dbm{-30.0};
    StitchMode stitch_mode{StitchMode::Auto};
    bool mask_auto_gain{true};
    std::vector<std::size_t> channels{0};
};

struct VsgConfig {
    double center_freq_hz{2.412e9};
    double power_dbm{-20.0};
    std::uint64_t repeat_count{0}; // 0 = continuous loop
    bool playing{false};
    std::vector<std::size_t> channels{0};
};

enum class CalEntryType {
    RxPower,
    TxPower,
    FreqPpm,
    RxIqDc,
    TxIqDc,
};

struct CalibrationPoint {
    CalEntryType type{CalEntryType::RxPower};
    std::size_t channel{0};
    double freq_hz{0.0};
    double gain_db{0.0};
    double bw_hz{0.0};
    double temp_c{25.0};
    double reference_value{0.0}; // Golden power (dBm) or golden freq offset (Hz/ppm)
    double measured_value{0.0};  // Uncalibrated reading or secondary parameter
    double extra_a{0.0};         // e.g. dc_q or phase_imbal_rad
    double extra_b{0.0};         // e.g. gain_imbal
};

struct FixturePathLossPoint {
    std::string port_id{"PORT1"};
    std::string fixture_id{"DEFAULT"};
    double freq_hz{0.0};
    double loss_db{0.0};
};

using ParameterMap = std::map<std::string, std::string>;

} // namespace astrolabe
