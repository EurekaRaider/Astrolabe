#pragma once

#include <astrolabe/core/atomic_snapshot.hpp>
#include <astrolabe/hal/rf_device.hpp>

#include <atomic>
#include <memory>
#include <mutex>
#include <string>

namespace astrolabe::hal {

// Strictly isolated Ettus UHD hardware backend (compiled ONLY when ASTROLABE_ENABLE_UHD=ON).
// Keeps GPLv3 libuhd cleanly separated from Astrolabe's MIT core and pure DSP modules.
class UhdRfDevice final : public IRfDevice {
public:
    static Result<std::unique_ptr<UhdRfDevice>> open(const std::string& uhd_args);
    ~UhdRfDevice() override;

    [[nodiscard]] const HardwareCapabilities& capabilities() const noexcept override;
    [[nodiscard]] IHardwareCalibrator& calibrator() noexcept override;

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
    [[nodiscard]] bool is_tx_active() const noexcept override;

private:
    struct Impl;
    explicit UhdRfDevice(std::unique_ptr<Impl> impl);
    std::unique_ptr<Impl> impl_;
};

} // namespace astrolabe::hal
