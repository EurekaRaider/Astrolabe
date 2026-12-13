#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace astrolabe {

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
    // True when `channels` was explicitly bound to an isolated INST or set via VSG:CHAN,
    // forbidding implicit multi-stream auto-expansion onto sibling station channels.
    bool channels_explicit{false};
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
    std::optional<bool> channels_explicit;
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
    if (p.channels_explicit) cfg.channels_explicit = *p.channels_explicit;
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

} // namespace astrolabe
