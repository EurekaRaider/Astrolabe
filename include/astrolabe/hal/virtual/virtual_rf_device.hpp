#pragma once

#include <astrolabe/core/atomic_snapshot.hpp>
#include <astrolabe/core/fixture_loss.hpp>
#include <astrolabe/hal/hal_common.hpp>
#include <astrolabe/hal/linear_cal_table.hpp>
#include <astrolabe/hal/rf_device.hpp>

#include <atomic>
#include <chrono>
#include <memory>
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
struct VirtualHwImpairments {
    double rx_gain_error_db{-3.25};               // Uncalibrated RX amplitude error (dB)
    double rx_gain_slope_db_per_ghz{0.0};         // Frequency-dependent flatness tilt
    double rx_gain_nonlinear_db_per_10db{0.0};    // RX attenuator/LNA step slope relative to 30 dB
    double lo_freq_error_ppm{2.0};                // Simulated USRP TCXO/LO frequency drift (ppm)
    ComplexF rx_dc_offset{0.0f, 0.0f};            // Uncalibrated RX DC leakage (sqrt(mW))
    double rx_iq_gain_imbal{0.0};                 // Fractional I/Q gain imbalance
    double rx_iq_phase_imbal_rad{0.0};            // Quadrature phase skew (rad)
    double noise_floor_dbm_hz{-155.0};            // Thermal + NF floor (dBm/Hz)
    bool simulate_edge_rolloff{true};             // Simulate passband attenuation outside usable_flat_bw
    double tx_gain_error_db{0.0};                 // Uncalibrated TX amplitude error (dB)
    double tx_gain_nonlinear_db_per_10db{0.0};    // TX DSA step slope relative to 50 dB
    double rx_saturation_gain_db{1e9};            // Optional RX front-end compression knee (dB)
    double tx_saturation_gain_db{1e9};            // Optional TX PA compression knee (dB)
    ComplexF tx_dc_offset{0.0f, 0.0f};            // Uncalibrated TX LO carrier leakage (unit-RMS scale)
    double tx_iq_gain_imbal{0.0};         // Uncalibrated TX I/Q gain imbalance
    double tx_iq_phase_imbal_rad{0.0};    // Uncalibrated TX quadrature skew (rad)
};

using VirtualCalPoint2D = CalPoint2D;
using VirtualCalibrationSnapshot = LinearCalibrationSnapshot;

class VirtualHardwareCalibrator final : public LinearHardwareCalibrator {
public:
    explicit VirtualHardwareCalibrator(std::string backend_type);
};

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
    [[nodiscard]] double lookup_fixture_loss_db(double freq_hz,
                                                std::size_t channel,
                                                RfDirection dir,
                                                std::string_view fixture_id = "") const override;
    [[nodiscard]] double lookup_port_fixture_loss_db(
        double freq_hz,
        std::string_view port_id,
        std::string_view fixture_id = "") const override;
    [[nodiscard]] double lookup_rx_cal_offset_db(double freq_hz,
                                                 double gain_db,
                                                 std::size_t channel = 0) const override;

    [[nodiscard]] Result<void> validate_vsa_config(const VsaConfig& cfg) const override;
    [[nodiscard]] double nominal_rx_gain_db(double ref_level_dbm) const noexcept override {
        return select_rx_gain_db(ref_level_dbm);
    }
    [[nodiscard]] std::optional<double> calibrated_max_rx_gain_db(
        double freq_hz,
        std::size_t channel) const noexcept override;
    [[nodiscard]] double nominal_tx_gain_db(double power_dbm) const noexcept override {
        return std::clamp(caps_.tx_zero_dbm_gain_db + power_dbm,
                          caps_.tx_min_gain_db,
                          caps_.tx_max_gain_db);
    }
    [[nodiscard]] double nominal_tx_power_dbm_for_gain(double gain_db) const noexcept override {
        return gain_db - caps_.tx_zero_dbm_gain_db;
    }
    [[nodiscard]] Result<CalibratedIqBurst> capture_raw_uncalibrated_burst(
        const VsaConfig& cfg) override;
    [[nodiscard]] Result<CalibratedIqBurst> capture_calibrated_burst(
        const VsaConfig& cfg) override;

    [[nodiscard]] Result<void> start_tx_waveform(const IdealBasebandWaveform& waveform,
                                                 const VsgConfig& cfg) override;
    [[nodiscard]] Result<void> start_tx_waveform_shared(
        std::shared_ptr<const IdealBasebandWaveform> waveform,
        const VsgConfig& cfg) override;
    [[nodiscard]] Result<void> stop_tx() override;
    [[nodiscard]] Result<void> stop_tx_channels(std::span<const std::size_t> channels) override;
    [[nodiscard]] bool is_tx_active() const noexcept override;
    [[nodiscard]] bool is_tx_active_on_channels(
        std::span<const std::size_t> channels) const noexcept override;

    // Virtual testbench controls
    void set_virtual_dut_tones(std::vector<VirtualRfTone> tones);
    void set_impairments(VirtualHwImpairments imp);
    void set_tx_loopback(bool enabled);
    void set_mimo_channel_matrix(std::size_t n_rx,
                                 std::size_t n_tx,
                                 std::vector<ComplexF> matrix_row_major);
    [[nodiscard]] VirtualHwImpairments impairments() const;
    // Compute the effective SDR connector TX power (dBm) including TX cal + TX fixture loss/override.
    [[nodiscard]] double effective_tx_power_dbm(std::size_t phys_ch = 0) const;

private:
    static HardwareCapabilities build_capabilities(VirtualUsrpProfile profile,
                                                   const std::string& serial);
    [[nodiscard]] double select_rx_gain_db(double ref_level_dbm) const noexcept;
    [[nodiscard]] Result<CalibratedIqBurst> synthesize_raw_burst(const VsaConfig& cfg,
                                                                 double rx_gain_db);

    HardwareCapabilities caps_;
    VirtualHardwareCalibrator calibrator_;
    AtomicSnapshot<ICalibrationSnapshot> active_cal_;

    struct ActiveTxChannel {
        bool active{false};
        std::shared_ptr<const IdealBasebandWaveform> waveform;
        std::size_t waveform_stream_idx{0};
        std::size_t cfg_channel_pos{0};
        std::uint64_t remaining_repeats{0}; // 0 = continuous loop when cfg.repeat_count == 0
        std::chrono::steady_clock::time_point end_deadline{
            std::chrono::steady_clock::time_point::max()};
        VsgConfig cfg;
    };

    void refresh_wall_clock_tx_expiry_locked() const noexcept;

    // Guards impairments_, dut_tones_, tx_loopback_, mimo_h_*, and tx_channels_.
    mutable std::mutex sim_mu_;
    VirtualHwImpairments impairments_;
    std::vector<VirtualRfTone> dut_tones_;
    bool tx_loopback_{false};
    std::size_t mimo_h_rx_{0};
    std::size_t mimo_h_tx_{0};
    std::vector<ComplexF> mimo_h_;
    mutable std::vector<ActiveTxChannel> tx_channels_;
    mutable std::atomic<bool> tx_active_{false};
    std::atomic<std::uint64_t> capture_seq_{0};
};

} // namespace astrolabe::hal
