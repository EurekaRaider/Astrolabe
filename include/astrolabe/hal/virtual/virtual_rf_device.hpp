#pragma once

#include <astrolabe/core/atomic_snapshot.hpp>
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

class VirtualCalibrationSnapshot final : public ICalibrationSnapshot {
public:
    std::uint64_t ver{0};
    std::string backend{"virtual_usrp"};
    std::string model{"virtual_linear_iq_v1"};
    std::string fixture_id{"DEFAULT"};
    double freq_ppm{0.0};
    ComplexF rx_dc_offset{0.0f, 0.0f};
    double rx_iq_gain{0.0};
    double rx_iq_phase{0.0};
    float iq_m00{1.0f};
    float iq_m01{0.0f};
    float iq_m10{0.0f};
    float iq_m11{1.0f};
    ComplexF tx_dc_offset{0.0f, 0.0f};
    double tx_iq_gain{0.0};
    double tx_iq_phase{0.0};
    std::vector<ChannelIqDc> rx_iq_channels;
    std::vector<ChannelIqDc> tx_iq_channels;
    std::vector<VirtualCalPoint2D> rx_power_table;
    std::vector<VirtualCalPoint2D> tx_power_table;
    std::vector<CalGainCeiling> rx_gain_ceilings;
    std::vector<CalGainCeiling> tx_gain_ceilings;
    IndexedCalTable2D rx_index;
    IndexedCalTable2D tx_index;
    IndexedGainCeilingTable rx_ceiling_index;
    IndexedGainCeilingTable tx_ceiling_index;
    std::vector<FixturePathLossPoint> fixture_losses;

    [[nodiscard]] std::uint64_t version() const noexcept override { return ver; }
    [[nodiscard]] std::string backend_type() const override { return backend; }
    [[nodiscard]] std::string model_type() const override { return model; }
    [[nodiscard]] double freq_offset_ppm() const noexcept override { return freq_ppm; }
    [[nodiscard]] std::string active_fixture_id() const override { return fixture_id; }
    [[nodiscard]] std::string summary() const override;

    [[nodiscard]] double lookup_rx_offset_db(double freq_hz,
                                             double gain_db,
                                             std::size_t channel = 0) const noexcept;
    [[nodiscard]] double resolve_tx_offset_db(double freq_hz,
                                              double base_gain_db,
                                              double min_gain_db,
                                              double max_gain_db,
                                              std::size_t channel = 0) const noexcept;
    [[nodiscard]] double lookup_fixture_loss_db(double freq_hz,
                                                std::size_t channel,
                                                RfDirection dir,
                                                std::string_view fixture_id = "") const override;
    [[nodiscard]] double lookup_port_fixture_loss_db(
        double freq_hz,
        std::string_view port_id,
        std::string_view fixture_id = "") const override;
};

class VirtualHardwareCalibrator final : public IHardwareCalibrator {
public:
    explicit VirtualHardwareCalibrator(std::string backend_type);

    [[nodiscard]] std::string backend_type() const override { return backend_type_; }
    [[nodiscard]] std::string model_type() const override { return "virtual_linear_iq_v1"; }

    [[nodiscard]] Result<void> record_point(const CalibrationPoint& pt) override;
    [[nodiscard]] Result<CalRecordStatus> record_point_with_status(
        const CalibrationPoint& pt) override;
    [[nodiscard]] std::optional<double> mark_gain_saturated(
        RfDirection dir,
        std::size_t channel,
        double freq_hz,
        double saturated_gain_db) override;
    [[nodiscard]] Result<void> clear_staged() override;
    [[nodiscard]] Result<void> load_baseline_payload(const std::string& payload_blob) override;
    [[nodiscard]] Result<std::string> serialize_payload() const override;

    [[nodiscard]] Result<std::unique_ptr<const ICalibrationSnapshot>> compile_snapshot(
        std::uint64_t version,
        const std::string& payload_blob,
        const std::vector<FixturePathLossPoint>& fixture_losses,
        const std::string& active_fixture = "DEFAULT") const override;

    [[nodiscard]] std::unique_ptr<const ICalibrationSnapshot> make_default_snapshot(
        const std::vector<FixturePathLossPoint>& fixture_losses,
        const std::string& active_fixture = "DEFAULT") const override;

private:
    std::string backend_type_;
    mutable std::mutex mu_;
    LinearIqCalState staged_;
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
    [[nodiscard]] Result<double> measure_raw_uncalibrated_power_dbm(const VsaConfig& cfg);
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
