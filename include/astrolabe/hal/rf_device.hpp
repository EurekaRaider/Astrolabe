#pragma once

#include <astrolabe/core/types.hpp>

#include <cstddef>
#include <cstdint>
#include <memory>
#include <span>
#include <string>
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

    // Hardware dynamic-range performance envelope (owned solely by HAL)
    double rx_min_ref_level_dbm{-60.0};
    double rx_max_ref_level_dbm{10.0};
    double rx_max_peak_input_dbm{15.0};  // Absolute linear peak ceiling (P1dB / ADC overload)
    double rx_noise_figure_db{8.0};      // Receiver noise figure (dB)
    double rx_instantaneous_dr_db{62.0}; // Usable instantaneous ADC dynamic range below full scale (dB)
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
};

// ---------------------------------------------------------------------------
// Hardware-Owned Calibration Engine Interface
//
// High cohesion: each hardware platform (B200, X410, Virtual, future ADRV9009)
// implements its OWN calibration physics & payload serialization here.
// Changing or adding hardware calibration algorithms touches ZERO DSP/standard code.
// ---------------------------------------------------------------------------
class IHardwareCalibrator {
public:
    virtual ~IHardwareCalibrator() = default;

    [[nodiscard]] virtual std::string backend_type() const = 0;
    [[nodiscard]] virtual std::string model_type() const = 0;

    // Record/stage a calibration point (e.g. from SCPI CAL:RX:POIN / CAL:FREQ:PPM)
    virtual Result<void> record_point(const CalibrationPoint& pt) = 0;
    virtual Result<void> clear_staged() = 0;

    // Serialize active/staged hardware calibration model into an opaque payload
    // persisted by ICalibrationStore (Envelope + Payload pattern).
    [[nodiscard]] virtual Result<std::string> serialize_payload() const = 0;

    // Compile an immutable, fast runtime snapshot from persisted payload + fixture loss.
    [[nodiscard]] virtual Result<std::unique_ptr<const ICalibrationSnapshot>> compile_snapshot(
        std::uint64_t version,
        const std::string& payload_blob,
        const std::vector<FixturePathLossPoint>& fixture_losses) const = 0;

    // Provide a default identity snapshot when no persisted calibration exists yet.
    [[nodiscard]] virtual std::unique_ptr<const ICalibrationSnapshot> make_default_snapshot(
        const std::vector<FixturePathLossPoint>& fixture_losses) const = 0;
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

    // Validate whether a VSA capture configuration fits single-shot hardware capabilities.
    [[nodiscard]] virtual Result<void> validate_vsa_config(const VsaConfig& cfg) const = 0;

    // Capture a calibrated baseband burst (units = sqrt(mW) at DUT reference plane).
    // Hardware-specific calibration compensation is applied BEFORE returning!
    [[nodiscard]] virtual Result<CalibratedIqBurst> capture_calibrated_burst(
        const VsaConfig& cfg) = 0;

    // Start/stop TX playback of a normalized ideal baseband waveform.
    virtual Result<void> start_tx_waveform(const IdealBasebandWaveform& waveform,
                                           const VsgConfig& cfg) = 0;
    virtual Result<void> stop_tx() = 0;
    [[nodiscard]] virtual bool is_tx_active() const noexcept = 0;
};

} // namespace astrolabe
