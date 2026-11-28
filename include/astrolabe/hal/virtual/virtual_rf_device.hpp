#pragma once

#include <astrolabe/core/atomic_snapshot.hpp>
#include <astrolabe/hal/rf_device.hpp>

#include <atomic>
#include <mutex>
#include <string>
#include <vector>

namespace astrolabe::hal {

enum class VirtualUsrpProfile {
    B200, // 1x1 SISO, 70 MHz - 6 GHz, 56 MHz max BW (40 MHz flat)
    X410, // 4x4 MIMO/Multi-DUT, 1 MHz - 7.2 GHz, 400 MHz max BW (320 MHz flat)
};

struct VirtualRfTone {
    double rf_freq_hz{5.1800005e9}; // True RF frequency of virtual DUT signal
    double power_dbm{-10.0};        // True power at DUT port reference plane (dBm)
    double initial_phase_rad{0.3};
};

// Realistic simulated hardware impairments BEFORE calibration compensation.
// Demonstrates and verifies that hardware-specific calibration accurately removes
// hardware gain errors, DC offset, IQ imbalance, and LO frequency drift.
struct VirtualHwImpairments {
    double rx_gain_error_db{-3.25};       // Uncalibrated RX amplitude error (dB)
    double rx_gain_slope_db_per_ghz{0.0}; // Frequency-dependent flatness tilt
    double lo_freq_error_ppm{2.0};        // Simulated USRP TCXO/LO frequency drift (ppm)
    ComplexF rx_dc_offset{0.0f, 0.0f};    // Uncalibrated RX DC leakage (sqrt(mW))
    double rx_iq_gain_imbal{0.0};         // Fractional I/Q gain imbalance
    double rx_iq_phase_imbal_rad{0.0};    // Quadrature phase skew (rad)
    double noise_floor_dbm_hz{-155.0};    // Thermal + NF floor (dBm/Hz)
    bool simulate_edge_rolloff{true};     // Simulate passband attenuation outside usable_flat_bw
};

// Immutable compiled calibration snapshot owned exclusively by VirtualRfDevice.
struct VirtualCalPoint2D {
    double freq_hz{0.0};
    double gain_db{0.0};
    double offset_db{0.0};
};

class VirtualCalibrationSnapshot final : public ICalibrationSnapshot {
public:
    std::uint64_t ver{0};
    std::string backend{"virtual_usrp"};
    std::string model{"virtual_linear_iq_v1"};
    double freq_ppm{0.0};
    ComplexF rx_dc_offset{0.0f, 0.0f};
    float iq_m00{1.0f};
    float iq_m01{0.0f};
    float iq_m10{0.0f};
    float iq_m11{1.0f};
    std::vector<VirtualCalPoint2D> rx_power_table;
    std::vector<VirtualCalPoint2D> tx_power_table;
    std::vector<FixturePathLossPoint> fixture_losses;

    [[nodiscard]] std::uint64_t version() const noexcept override { return ver; }
    [[nodiscard]] std::string backend_type() const override { return backend; }
    [[nodiscard]] std::string model_type() const override { return model; }
    [[nodiscard]] double freq_offset_ppm() const noexcept override { return freq_ppm; }
    [[nodiscard]] std::string summary() const override;

    [[nodiscard]] double lookup_rx_offset_db(double freq_hz, double gain_db) const noexcept;
    [[nodiscard]] double lookup_tx_offset_db(double freq_hz, double gain_db) const noexcept;
    [[nodiscard]] double lookup_fixture_loss_db(double freq_hz) const noexcept;
};

class VirtualHardwareCalibrator final : public IHardwareCalibrator {
public:
    explicit VirtualHardwareCalibrator(std::string backend_type);

    [[nodiscard]] std::string backend_type() const override { return backend_type_; }
    [[nodiscard]] std::string model_type() const override { return "virtual_linear_iq_v1"; }

    Result<void> record_point(const CalibrationPoint& pt) override;
    Result<void> clear_staged() override;
    [[nodiscard]] Result<std::string> serialize_payload() const override;

    [[nodiscard]] Result<std::unique_ptr<const ICalibrationSnapshot>> compile_snapshot(
        std::uint64_t version,
        const std::string& payload_blob,
        const std::vector<FixturePathLossPoint>& fixture_losses) const override;

    [[nodiscard]] std::unique_ptr<const ICalibrationSnapshot> make_default_snapshot(
        const std::vector<FixturePathLossPoint>& fixture_losses) const override;

private:
    std::string backend_type_;
    mutable std::mutex mu_;
    std::vector<VirtualCalPoint2D> staged_rx_;
    std::vector<VirtualCalPoint2D> staged_tx_;
    double staged_freq_ppm_{0.0};
    ComplexF staged_dc_{0.0f, 0.0f};
    double staged_iq_gain_{0.0};
    double staged_iq_phase_{0.0};
};

// Virtual USRP RF Device (supports B200 & X410 profiles, multi-tone DUT simulation,
// TX-to-RX digital loopback, and wait-free Epoch-RCU calibration hot-reload).
class VirtualRfDevice final : public IRfDevice {
public:
    explicit VirtualRfDevice(VirtualUsrpProfile profile = VirtualUsrpProfile::X410,
                             std::string serial = "SIM-X410-0001",
                             VirtualHwImpairments impairments = {});

    [[nodiscard]] const HardwareCapabilities& capabilities() const noexcept override {
        return caps_;
    }
    [[nodiscard]] IHardwareCalibrator& calibrator() noexcept override { return calibrator_; }

    void publish_calibration_snapshot(
        std::unique_ptr<const ICalibrationSnapshot> snapshot) override;
    [[nodiscard]] std::uint64_t active_calibration_version() const noexcept override;
    [[nodiscard]] std::string active_calibration_summary() const override;

    [[nodiscard]] Result<void> validate_vsa_config(const VsaConfig& cfg) const override;
    [[nodiscard]] Result<CalibratedIqBurst> capture_calibrated_burst(
        const VsaConfig& cfg) override;

    Result<void> start_tx_waveform(const IdealBasebandWaveform& waveform,
                                   const VsgConfig& cfg) override;
    Result<void> stop_tx() override;
    [[nodiscard]] bool is_tx_active() const noexcept override {
        return tx_active_.load(std::memory_order_acquire);
    }

    // Virtual testbench controls (for unit/loopback tests & CLI simulation)
    void set_virtual_dut_tones(std::vector<VirtualRfTone> tones);
    void set_impairments(VirtualHwImpairments imp);
    void set_tx_loopback(bool enabled);
    // Set an N_rx x N_tx complex MIMO spatial channel matrix (row-major, up to 4x4)
    void set_mimo_channel_matrix(std::size_t n_rx,
                                 std::size_t n_tx,
                                 std::vector<ComplexF> matrix_row_major);
    [[nodiscard]] VirtualHwImpairments impairments() const;

    // Measure raw uncalibrated power (dBm) at a given frequency/gain (used by auto-cal helper)
    [[nodiscard]] Result<double> measure_raw_uncalibrated_power_dbm(const VsaConfig& cfg);

private:
    static HardwareCapabilities build_capabilities(VirtualUsrpProfile profile,
                                                   const std::string& serial);
    double select_rx_gain_db(double ref_level_dbm) const noexcept;
    Result<CalibratedIqBurst> synthesize_raw_burst(const VsaConfig& cfg, double rx_gain_db);

    HardwareCapabilities caps_;
    VirtualHardwareCalibrator calibrator_;
    AtomicSnapshot<ICalibrationSnapshot> active_cal_;

    mutable std::mutex sim_mu_;
    VirtualHwImpairments impairments_;
    std::vector<VirtualRfTone> dut_tones_;
    bool tx_loopback_{false};
    std::size_t mimo_h_rx_{0};
    std::size_t mimo_h_tx_{0};
    std::vector<ComplexF> mimo_h_;
    IdealBasebandWaveform tx_waveform_;
    VsgConfig tx_cfg_;
    std::atomic<bool> tx_active_{false};
    std::atomic<std::uint64_t> capture_seq_{0};
};

} // namespace astrolabe::hal
