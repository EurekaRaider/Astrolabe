#pragma once

#include <astrolabe/core/fixture_loss.hpp>
#include <astrolabe/core/rf_config.hpp>
#include <astrolabe/core/types.hpp>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace astrolabe {

struct HardwareCapabilities {
    std::string backend_type; // e.g. "virtual_usrp", "uhd_b200", "uhd_x410"
    std::string model_name;
    std::string serial;
    std::size_t num_rx_channels{1};
    std::size_t num_tx_channels{1};
    double min_freq_hz{70e6};
    double max_freq_hz{6.0e9};
    double max_instantaneous_bw_hz{56e6};
    double usable_flat_bw_hz{40e6}; // Flat middle passband for SegmentedSpectrumStitcher
    double max_sample_rate_hz{61.44e6};
    bool supports_mimo_coherent{false};
    bool supports_multi_dut{false};
    bool supports_hw_replay{false};
    double typical_evm_floor_db{-38.0};

    // Hardware dynamic-range & RF attenuator/amplifier gain bounds (owned solely by HAL)
    double rx_min_ref_level_dbm{-60.0};
    double rx_max_ref_level_dbm{10.0};
    double rx_max_peak_input_dbm{15.0};  // Absolute linear peak ceiling (P1dB / ADC overload)
    double rx_noise_figure_db{8.0};      // Receiver noise figure (dB)
    double rx_instantaneous_dr_db{62.0}; // Usable instantaneous ADC dynamic range below full scale (dB)
    double rx_min_gain_db{0.0};
    double rx_max_gain_db{60.0};
    double rx_zero_dbfs_gain_db{36.0};   // Nominal RX gain (dB) where 0 dBm input hits 0 dBFS
    double tx_min_gain_db{0.0};
    double tx_max_gain_db{80.0};
    double tx_zero_dbm_gain_db{60.0};    // Nominal TX hardware gain yielding 0 dBm at 0 dBFS
};

// ---------------------------------------------------------------------------
// Immutable Hardware-Compiled Calibration Snapshot
//
// Each hardware backend compiles its own concrete subclass of this snapshot
// from its serialized SQLite payload + fixture path losses, then publishes it
// atomically via AtomicSnapshot<ICalibrationSnapshot> for zero-restart reload.
// ---------------------------------------------------------------------------
class ICalibrationSnapshot {
public:
    virtual ~ICalibrationSnapshot() = default;

    [[nodiscard]] virtual std::uint64_t version() const noexcept = 0;
    [[nodiscard]] virtual std::string backend_type() const = 0;
    [[nodiscard]] virtual std::string model_type() const = 0;
    [[nodiscard]] virtual std::string summary() const = 0;
    [[nodiscard]] virtual double freq_offset_ppm() const noexcept = 0;
    [[nodiscard]] virtual std::string active_fixture_id() const { return "DEFAULT"; }
    [[nodiscard]] virtual double lookup_fixture_loss_db(
        double /*freq_hz*/,
        std::size_t /*channel*/,
        RfDirection /*dir*/,
        std::string_view /*fixture_id*/ = "") const noexcept {
        return 0.0;
    }
    [[nodiscard]] virtual double lookup_port_fixture_loss_db(
        double /*freq_hz*/,
        std::string_view /*port_id*/,
        std::string_view /*fixture_id*/ = "") const noexcept {
        return 0.0;
    }
};

// ---------------------------------------------------------------------------
// Hardware-Owned Calibration Engine Interface
//
// High cohesion: each hardware platform (B200, X410, Virtual, future ADRV9009)
// implements its OWN calibration physics & payload serialization here.
// Changing or adding hardware calibration algorithms touches ZERO DSP/standard code.
// ---------------------------------------------------------------------------
struct CalRecordStatus {
    bool recorded{true};                      // False when skipped at/above gain saturation knee
    bool gain_saturated{false};               // True = linear usable gain sweep on this band is done
    std::optional<double> max_linear_gain_db; // Highest verified linear gain (dB) on this band
};

class IHardwareCalibrator {
public:
    virtual ~IHardwareCalibrator() = default;

    [[nodiscard]] virtual std::string backend_type() const = 0;
    [[nodiscard]] virtual std::string model_type() const = 0;

    // Record/stage a calibration point (e.g. from SCPI CAL:VSA:MEAS / CAL:VSG:MEAS / CAL:FREQ:MEAS)
    [[nodiscard]] virtual Result<void> record_point(const CalibrationPoint& pt) = 0;
    [[nodiscard]] virtual Result<CalRecordStatus> record_point_with_status(
        const CalibrationPoint& pt) {
        auto r = record_point(pt);
        if (!r) return std::unexpected(r.error());
        return CalRecordStatus{};
    }
    // If an automated gain sweep hits ADC clipping after calibrating lower linear gains on the
    // same (channel, freq_hz), lock the linear ceiling at the highest verified gain and return it.
    [[nodiscard]] virtual std::optional<double> mark_gain_saturated(
        RfDirection /*dir*/,
        std::size_t /*channel*/,
        double /*freq_hz*/,
        double /*saturated_gain_db*/) {
        return std::nullopt;
    }
    [[nodiscard]] virtual Result<void> clear_staged() = 0;

    // Hydrate the calibrator's baseline state from an active persisted payload so incremental
    // calibrations after process restart or CAL:ACTivate preserve existing tables.
    [[nodiscard]] virtual Result<void> load_baseline_payload(const std::string& /*payload_blob*/) {
        return {};
    }

    // Serialize active/staged hardware calibration model into an opaque payload
    // persisted by ICalibrationStore (Envelope + Payload pattern).
    [[nodiscard]] virtual Result<std::string> serialize_payload() const = 0;

    // Compile an immutable, fast runtime snapshot from persisted payload + fixture loss.
    [[nodiscard]] virtual Result<std::unique_ptr<const ICalibrationSnapshot>> compile_snapshot(
        std::uint64_t version,
        const std::string& payload_blob,
        const std::vector<FixturePathLossPoint>& fixture_losses,
        const std::string& active_fixture = "DEFAULT") const = 0;

    // Provide a default identity snapshot when no persisted calibration exists yet.
    [[nodiscard]] virtual std::unique_ptr<const ICalibrationSnapshot> make_default_snapshot(
        const std::vector<FixturePathLossPoint>& fixture_losses,
        const std::string& active_fixture = "DEFAULT") const = 0;
};

// ---------------------------------------------------------------------------
// Unified RF Hardware Abstraction Layer (HAL)
// ---------------------------------------------------------------------------
class IRfDevice {
public:
    virtual ~IRfDevice() = default;

    [[nodiscard]] virtual const HardwareCapabilities& capabilities() const noexcept = 0;
    [[nodiscard]] virtual IHardwareCalibrator& calibrator() noexcept = 0;

    // Atomically hot-swap the active calibration snapshot (zero restart, lock-free on RX/TX).
    virtual void publish_calibration_snapshot(
        std::unique_ptr<const ICalibrationSnapshot> snapshot) = 0;

    [[nodiscard]] virtual std::uint64_t active_calibration_version() const noexcept = 0;
    [[nodiscard]] virtual std::string active_calibration_summary() const = 0;
    [[nodiscard]] virtual double lookup_fixture_loss_db(double /*freq_hz*/,
                                                        std::size_t /*channel*/,
                                                        RfDirection /*dir*/,
                                                        std::string_view /*fixture_id*/ = "") const {
        return 0.0;
    }
    [[nodiscard]] virtual double lookup_port_fixture_loss_db(
        double /*freq_hz*/,
        std::string_view /*port_id*/,
        std::string_view /*fixture_id*/ = "") const {
        return 0.0;
    }
    [[nodiscard]] virtual double lookup_rx_cal_offset_db(double /*freq_hz*/,
                                                         double /*gain_db*/,
                                                         std::size_t /*channel*/ = 0) const {
        return 0.0;
    }

    // Validate whether a VSA capture configuration fits single-shot hardware capabilities.
    [[nodiscard]] virtual Result<void> validate_vsa_config(const VsaConfig& cfg) const = 0;

    // Nominal hardware RF gain (dB) selected by this HAL for a given VSA ref_level / VSG target power,
    // plus the exact inverse mappings and active calibrated RX linear ceiling lookup.
    [[nodiscard]] virtual double nominal_rx_gain_db(double ref_level_dbm) const noexcept {
        const auto& c = capabilities();
        return std::clamp((c.rx_zero_dbfs_gain_db - 6.0) - ref_level_dbm,
                          c.rx_min_gain_db, c.rx_max_gain_db);
    }
    [[nodiscard]] virtual double nominal_rx_ref_level_dbm_for_gain(double gain_db) const noexcept {
        return (capabilities().rx_zero_dbfs_gain_db - 6.0) - gain_db;
    }
    [[nodiscard]] virtual std::optional<double> calibrated_max_rx_gain_db(
        double /*freq_hz*/,
        std::size_t /*channel*/) const noexcept {
        return std::nullopt;
    }
    [[nodiscard]] virtual double nominal_tx_gain_db(double power_dbm) const noexcept {
        const auto& c = capabilities();
        return std::clamp(c.tx_zero_dbm_gain_db + power_dbm, c.tx_min_gain_db, c.tx_max_gain_db);
    }
    [[nodiscard]] virtual double nominal_tx_power_dbm_for_gain(double gain_db) const noexcept {
        return gain_db - capabilities().tx_zero_dbm_gain_db;
    }

    // Capture a RAW UNCALIBRATED baseband burst (bypasses active calibration snapshot & fixture loss;
    // used exclusively by Host-driven VSA / frequency calibration routines).
    [[nodiscard]] virtual Result<CalibratedIqBurst> capture_raw_uncalibrated_burst(
        const VsaConfig& cfg) = 0;

    // Capture a calibrated baseband burst (units = sqrt(mW) at DUT reference plane).
    // Hardware-specific calibration compensation is applied BEFORE returning!
    [[nodiscard]] virtual Result<CalibratedIqBurst> capture_calibrated_burst(
        const VsaConfig& cfg) = 0;

    // Start/stop TX playback of a normalized ideal baseband waveform.
    [[nodiscard]] virtual Result<void> start_tx_waveform(const IdealBasebandWaveform& waveform,
                                                         const VsgConfig& cfg) = 0;

    // Zero-copy shared TX playback overload (avoids copying multi-MB wideband waveforms).
    [[nodiscard]] virtual Result<void> start_tx_waveform_shared(
        std::shared_ptr<const IdealBasebandWaveform> waveform,
        const VsgConfig& cfg) {
        if (!waveform) {
            return make_error(ErrorCode::InvalidArgument, "Null shared TX waveform");
        }
        return start_tx_waveform(*waveform, cfg);
    }

    [[nodiscard]] virtual Result<void> stop_tx() = 0;
    // Stop TX playback ONLY on the specified physical TX channels (used by per-INST isolation).
    [[nodiscard]] virtual Result<void> stop_tx_channels(std::span<const std::size_t> /*channels*/) {
        return stop_tx();
    }
    [[nodiscard]] virtual bool is_tx_active() const noexcept = 0;
    [[nodiscard]] virtual bool is_tx_active_on_channels(
        std::span<const std::size_t> /*channels*/) const noexcept {
        return is_tx_active();
    }
};

namespace hal {

struct CalPoint2D {
    double freq_hz{0.0};
    double gain_db{0.0};
    double offset_db{0.0};
    std::size_t channel{0};
};

struct CalGainCeiling {
    double freq_hz{0.0};
    double max_linear_gain_db{1e9};
    std::size_t channel{0};
};

struct ChannelIqDc {
    std::size_t channel{0};
    ComplexF dc_offset{0.0f, 0.0f};
    double iq_gain{0.0};
    double iq_phase{0.0};
    double freq_hz{0.0}; // 0.0 = channel-wide baseline; > 0.0 = per-band frequency point
};

struct LinearIqCalState {
    double freq_ppm{0.0};
    ComplexF rx_dc_offset{0.0f, 0.0f};
    double rx_iq_gain{0.0};
    double rx_iq_phase{0.0};
    ComplexF tx_dc_offset{0.0f, 0.0f};
    double tx_iq_gain{0.0};
    double tx_iq_phase{0.0};
    std::vector<ChannelIqDc> rx_iq_channels;
    std::vector<ChannelIqDc> tx_iq_channels;
    std::vector<CalPoint2D> rx_table;
    std::vector<CalPoint2D> tx_table;
    std::vector<CalGainCeiling> rx_gain_ceilings;
    std::vector<CalGainCeiling> tx_gain_ceilings;
};

} // namespace hal

} // namespace astrolabe
