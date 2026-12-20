#pragma once

#include <astrolabe/core/fixture_loss.hpp>
#include <astrolabe/hal/linear_cal_codec.hpp>
#include <astrolabe/hal/linear_cal_table.hpp>
#include <astrolabe/hal/rf_device.hpp>

#include <cstddef>
#include <cstdint>
#include <memory>
#include <mutex>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace astrolabe::hal {

// Shared immutable 2D + per-band IQ/DC calibration snapshot used across Virtual & UHD SDR backends.
class LinearCalibrationSnapshot : public ICalibrationSnapshot {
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
    std::vector<CalPoint2D> rx_power_table;
    std::vector<CalPoint2D> tx_power_table;
    std::vector<CalGainCeiling> rx_gain_ceilings;
    std::vector<CalGainCeiling> tx_gain_ceilings;
    IndexedCalTable2D rx_index;
    IndexedCalTable2D tx_index;
    IndexedGainCeilingTable rx_ceiling_index;
    IndexedGainCeilingTable tx_ceiling_index;
    std::vector<FixturePathLossPoint> fixture_losses;
    IndexedFixtureLossTable fixture_loss_index;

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
    [[nodiscard]] double lookup_fixture_loss_db(
        double freq_hz,
        std::size_t channel,
        RfDirection dir,
        std::string_view req_fixture_id = "") const noexcept override;
    [[nodiscard]] double lookup_port_fixture_loss_db(
        double freq_hz,
        std::string_view port_id,
        std::string_view req_fixture_id = "") const noexcept override;
};

// Shared thread-safe hardware calibration compiler & payload store for linear-IQ SDR front-ends.
class LinearHardwareCalibrator : public IHardwareCalibrator {
public:
    LinearHardwareCalibrator(std::string backend_type, std::string model_type);

    [[nodiscard]] std::string backend_type() const override { return backend_type_; }
    [[nodiscard]] std::string model_type() const override { return model_type_; }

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
    std::string model_type_;
    mutable std::mutex mu_; // Guards staged_ across concurrent calibration operations.
    LinearIqCalState staged_;
};

[[nodiscard]] Result<void> validate_hal_unique_channels(std::span<const std::size_t> channels,
                                                        std::size_t max_channels,
                                                        bool allow_empty,
                                                        std::string_view dir_label,
                                                        std::string_view model_name);

[[nodiscard]] Result<void> validate_hal_loss_and_gain_overrides(
    const std::optional<double>& path_loss_override_db,
    std::span<const std::optional<double>> channel_loss_override_db,
    const std::optional<double>& hw_gain_override_db,
    double min_gain_db,
    double max_gain_db,
    std::string_view role_label,
    std::string_view model_name);

[[nodiscard]] Result<void> validate_common_vsa_config(const HardwareCapabilities& caps,
                                                      const VsaConfig& cfg);

[[nodiscard]] Result<void> validate_common_vsg_config(
    const HardwareCapabilities& caps,
    const std::shared_ptr<const IdealBasebandWaveform>& wf,
    const VsgConfig& cfg,
    bool check_sample_rate);

[[nodiscard]] std::vector<std::size_t> resolve_hal_tx_channels(const HardwareCapabilities& caps,
                                                               const VsgConfig& cfg,
                                                               std::size_t wf_ch);

[[nodiscard]] Error make_hal_rx_ceiling_error(const IRfDevice& dev,
                                              double rx_gain_db,
                                              double ceil_gain_db,
                                              std::size_t phys_ch);

[[nodiscard]] Error make_hal_tx_overload_error(const HardwareCapabilities& caps,
                                               const VsgConfig& cfg,
                                               std::size_t phys_ch,
                                               double target_gain_db,
                                               double eff_max_gain_db,
                                               double dig_backoff_db,
                                               double tx_loss_db,
                                               double tx_cal_db);

[[nodiscard]] Error make_hal_tx_underload_error(const HardwareCapabilities& caps,
                                                const VsgConfig& cfg,
                                                double target_gain_db,
                                                double dig_backoff_db,
                                                double tx_loss_db,
                                                double tx_cal_db);

[[nodiscard]] Result<double> apply_hal_rx_channel_cal(const IRfDevice& dev,
                                                      CalibratedIqBurst& burst,
                                                      const VsaConfig& cfg,
                                                      const LinearCalibrationSnapshot* cal,
                                                      std::size_t ch_pos,
                                                      double fallback_gain_db,
                                                      double dphi_rad,
                                                      double ceiling_tol_db,
                                                      float extra_amp_scale = 1.0f);

} // namespace astrolabe::hal
