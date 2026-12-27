#pragma once

#include <astrolabe/hal/rf_device.hpp>

#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <string_view>

namespace astrolabe::hal {

namespace detail {
struct UhdRfDeviceImpl;
} // namespace detail

// Optional Ettus UHD hardware backend (compiled ONLY when ASTROLABE_ENABLE_UHD=ON).
// Keeps physical SDR driver calls strictly behind the IRfDevice baseband contract.
class UhdRfDevice final : public IRfDevice {
public:
    [[nodiscard]] static Result<std::unique_ptr<UhdRfDevice>> open(const std::string& uhd_args);
    ~UhdRfDevice() override;

    [[nodiscard]] const HardwareCapabilities& capabilities() const noexcept override;
    [[nodiscard]] IHardwareCalibrator& calibrator() noexcept override;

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
    [[nodiscard]] std::optional<double> calibrated_max_rx_gain_db(
        double freq_hz,
        std::size_t channel) const noexcept override;
    [[nodiscard]] double nominal_tx_gain_db(double power_dbm) const noexcept override;
    [[nodiscard]] double nominal_tx_power_dbm_for_gain(double gain_db) const noexcept override;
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

private:
    explicit UhdRfDevice(std::unique_ptr<detail::UhdRfDeviceImpl> impl);
    std::unique_ptr<detail::UhdRfDeviceImpl> impl_;
};

} // namespace astrolabe::hal
