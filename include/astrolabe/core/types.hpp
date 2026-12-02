#pragma once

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

enum class TriggerSource {
    Immediate,
    RfBurst,
    External,
};

enum class StitchMode {
    Auto,
    Off,
};

enum class RfDirection {
    Rx,
    Tx,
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
    // Optional fixture ID override (empty = use global active fixture).
    std::string fixture_id;
    // Optional per-test RX external path loss override (dB).
    // When unset (std::nullopt), the active fixture's Loss Table is interpolated automatically.
    std::optional<double> path_loss_override_db;
    // Optional per-channel RX loss overrides aligned with `channels` (takes precedence over scalar).
    std::vector<std::optional<double>> channel_loss_override_db;
    // Optional explicit hardware RX gain lock (dB); std::nullopt = AUTO from ref_level_dbm.
    std::optional<double> hw_gain_override_db;
};

struct VsgConfig {
    double center_freq_hz{2.412e9};
    double power_dbm{-20.0};
    std::uint64_t repeat_count{0}; // 0 = continuous loop
    bool playing{false};
    // Calibration-only raw transmit mode: bypasses active VSG calibration & fixture loss.
    bool raw_uncalibrated{false};
    std::vector<std::size_t> channels{0};
    // Optional fixture ID override (empty = use global active fixture).
    std::string fixture_id;
    // Optional per-test VSG external path loss override (dB).
    // When unset (std::nullopt), the active fixture's Loss Table is interpolated automatically.
    std::optional<double> path_loss_override_db;
    // Optional per-channel VSG loss overrides aligned with `channels` (takes precedence over scalar).
    std::vector<std::optional<double>> channel_loss_override_db;
    // Optional explicit hardware TX gain lock (dB); std::nullopt = AUTO from power_dbm.
    std::optional<double> hw_gain_override_db;
};

// Pure value-type partial updates for atomic config patching without invoking external
// callbacks under internal state mutexes.
struct VsaConfigPatch {
    std::optional<double> center_freq_hz;
    std::optional<double> sample_rate_hz;
    std::optional<double> bandwidth_hz;
    std::optional<double> ref_level_dbm;
    std::optional<double> capture_time_s;
    std::optional<std::size_t> capture_count;
    std::optional<TriggerSource> trigger_source;
    std::optional<double> trigger_level_dbm;
    std::optional<StitchMode> stitch_mode;
    std::optional<bool> mask_auto_gain;
    std::optional<std::vector<std::size_t>> channels;
    std::optional<std::string> fixture_id;
    std::optional<double> path_loss_override_db;
    std::optional<std::vector<std::optional<double>>> channel_loss_override_db;
    bool clear_path_loss_override{false};
    std::optional<double> hw_gain_override_db;
    bool clear_hw_gain_override{false};
};

struct VsgConfigPatch {
    std::optional<double> center_freq_hz;
    std::optional<double> power_dbm;
    std::optional<std::uint64_t> repeat_count;
    std::optional<bool> playing;
    std::optional<bool> raw_uncalibrated;
    std::optional<std::vector<std::size_t>> channels;
    std::optional<std::string> fixture_id;
    std::optional<double> path_loss_override_db;
    std::optional<std::vector<std::optional<double>>> channel_loss_override_db;
    bool clear_path_loss_override{false};
    std::optional<double> hw_gain_override_db;
    bool clear_hw_gain_override{false};
};

inline void apply_vsa_config_patch(VsaConfig& cfg, const VsaConfigPatch& p) {
    if (p.center_freq_hz) cfg.center_freq_hz = *p.center_freq_hz;
    if (p.sample_rate_hz) cfg.sample_rate_hz = *p.sample_rate_hz;
    if (p.bandwidth_hz) cfg.bandwidth_hz = *p.bandwidth_hz;
    if (p.ref_level_dbm) cfg.ref_level_dbm = *p.ref_level_dbm;
    if (p.capture_time_s) cfg.capture_time_s = *p.capture_time_s;
    if (p.capture_count) cfg.capture_count = *p.capture_count;
    if (p.trigger_source) cfg.trigger_source = *p.trigger_source;
    if (p.trigger_level_dbm) cfg.trigger_level_dbm = *p.trigger_level_dbm;
    if (p.stitch_mode) cfg.stitch_mode = *p.stitch_mode;
    if (p.mask_auto_gain) cfg.mask_auto_gain = *p.mask_auto_gain;
    if (p.channels) cfg.channels = *p.channels;
    if (p.fixture_id) cfg.fixture_id = *p.fixture_id;
    if (p.clear_path_loss_override) {
        cfg.path_loss_override_db.reset();
        cfg.channel_loss_override_db.clear();
    } else if (p.channel_loss_override_db) {
        cfg.path_loss_override_db.reset();
        cfg.channel_loss_override_db = *p.channel_loss_override_db;
    } else if (p.path_loss_override_db) {
        cfg.path_loss_override_db = *p.path_loss_override_db;
        cfg.channel_loss_override_db.clear();
    }
    if (p.clear_hw_gain_override) {
        cfg.hw_gain_override_db.reset();
    } else if (p.hw_gain_override_db) {
        cfg.hw_gain_override_db = *p.hw_gain_override_db;
    }
}

inline void apply_vsg_config_patch(VsgConfig& cfg, const VsgConfigPatch& p) {
    if (p.center_freq_hz) cfg.center_freq_hz = *p.center_freq_hz;
    if (p.power_dbm) cfg.power_dbm = *p.power_dbm;
    if (p.repeat_count) cfg.repeat_count = *p.repeat_count;
    if (p.playing) cfg.playing = *p.playing;
    if (p.raw_uncalibrated) cfg.raw_uncalibrated = *p.raw_uncalibrated;
    if (p.channels) cfg.channels = *p.channels;
    if (p.fixture_id) cfg.fixture_id = *p.fixture_id;
    if (p.clear_path_loss_override) {
        cfg.path_loss_override_db.reset();
        cfg.channel_loss_override_db.clear();
    } else if (p.channel_loss_override_db) {
        cfg.path_loss_override_db.reset();
        cfg.channel_loss_override_db = *p.channel_loss_override_db;
    } else if (p.path_loss_override_db) {
        cfg.path_loss_override_db = *p.path_loss_override_db;
        cfg.channel_loss_override_db.clear();
    }
    if (p.clear_hw_gain_override) {
        cfg.hw_gain_override_db.reset();
    } else if (p.hw_gain_override_db) {
        cfg.hw_gain_override_db = *p.hw_gain_override_db;
    }
}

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

// Shared piecewise-linear fixture path loss interpolation across sorted frequency points.
[[nodiscard]] inline double interpolate_fixture_loss_db(
    std::span<const FixturePathLossPoint> losses,
    double freq_hz) noexcept {
    if (losses.empty() || !std::isfinite(freq_hz)) {
        return 0.0;
    }
    const FixturePathLossPoint* first_valid = nullptr;
    const FixturePathLossPoint* prev = nullptr;
    for (const auto& pt : losses) {
        if (!std::isfinite(pt.freq_hz) || !std::isfinite(pt.loss_db)) {
            continue;
        }
        if (!first_valid) {
            first_valid = &pt;
            if (freq_hz <= pt.freq_hz) {
                return pt.loss_db;
            }
        } else if (prev && freq_hz >= prev->freq_hz && freq_hz <= pt.freq_hz) {
            const double span = pt.freq_hz - prev->freq_hz;
            if (span <= 0.0) {
                return prev->loss_db;
            }
            const double t = (freq_hz - prev->freq_hz) / span;
            return prev->loss_db + t * (pt.loss_db - prev->loss_db);
        }
        prev = &pt;
    }
    return prev ? prev->loss_db : 0.0;
}

// Per-port fixture loss lookup without cross-contaminating VSA-only and VSG-only tables.
// When `fixture_id` is non-empty, only points belonging to that fixture are considered.
// Lookup rules for explicit port_id (e.g. "PORT1", "PORT2", "VSA1", "VSG2"):
//   1. Exact port_id match
//   2. If port_id is "VSA<n>" or "VSG<n>", check shared "PORT<n>"
//   3. Fallback to primary port of same instrument role ("VSA1"/"VSG1") or shared "PORT1"
[[nodiscard]] inline double interpolate_port_fixture_loss_db(
    std::span<const FixturePathLossPoint> losses,
    double freq_hz,
    std::string_view port_id,
    std::string_view fixture_id = "") {
    if (losses.empty()) {
        return 0.0;
    }
    auto match_exact = [&](std::string_view target) -> std::optional<double> {
        std::vector<FixturePathLossPoint> matched;
        matched.reserve(losses.size());
        for (const auto& pt : losses) {
            if (!fixture_id.empty() && pt.fixture_id != fixture_id) {
                continue;
            }
            if (pt.port_id == target) {
                matched.push_back(pt);
            }
        }
        if (matched.empty()) {
            return std::nullopt;
        }
        return interpolate_fixture_loss_db(matched, freq_hz);
    };

    if (!port_id.empty()) {
        if (auto v = match_exact(port_id)) {
            return *v;
        }
        if (port_id.size() > 3 &&
            (port_id.rfind("VSA", 0) == 0 || port_id.rfind("VSG", 0) == 0)) {
            const std::string shared_port = "PORT" + std::string(port_id.substr(3));
            if (auto v = match_exact(shared_port)) {
                return *v;
            }
            const std::string primary_role = std::string(port_id.substr(0, 3)) + "1";
            if (primary_role != port_id) {
                if (auto v = match_exact(primary_role)) {
                    return *v;
                }
            }
        }
    }

    if (auto v = match_exact("PORT1")) {
        return *v;
    }
    if (auto v = match_exact("")) {
        return *v;
    }
    return 0.0;
}

// Channel- and instrument-role-aware fixture loss lookup:
//   VSA channel c (n = c + 1): VSA<n> -> PORT<n> -> VSA1 -> PORT1 -> 0.0 dB
//   VSG channel c (n = c + 1): VSG<n> -> PORT<n> -> VSG1 -> PORT1 -> 0.0 dB
[[nodiscard]] inline double interpolate_channel_fixture_loss_db(
    std::span<const FixturePathLossPoint> losses,
    double freq_hz,
    std::size_t channel_idx,
    RfDirection dir,
    std::string_view fixture_id = "") {
    const std::string role_port =
        (dir == RfDirection::Rx ? "VSA" : "VSG") + std::to_string(channel_idx + 1);
    return interpolate_port_fixture_loss_db(losses, freq_hz, role_port, fixture_id);
}

// Resolve effective loss for channel position `ch_pos` (mapped to physical channel `phys_ch`):
//   1. Per-channel override in cfg.channel_loss_override_db[ch_pos]
//   2. Uniform per-test override in cfg.path_loss_override_db
//   3. Active fixture loss table via `table_lookup(phys_ch)`
template <typename ConfigT, typename TableLookupFn>
[[nodiscard]] inline double resolve_channel_loss_db(const ConfigT& cfg,
                                                    std::size_t ch_pos,
                                                    std::size_t phys_ch,
                                                    TableLookupFn&& table_lookup) {
    if (ch_pos < cfg.channel_loss_override_db.size() &&
        cfg.channel_loss_override_db[ch_pos].has_value()) {
        return *cfg.channel_loss_override_db[ch_pos];
    }
    if (cfg.path_loss_override_db.has_value()) {
        return *cfg.path_loss_override_db;
    }
    return table_lookup(phys_ch);
}

using ParameterMap = std::map<std::string, std::string>;

} // namespace astrolabe
