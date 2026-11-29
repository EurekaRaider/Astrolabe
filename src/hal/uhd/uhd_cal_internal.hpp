#pragma once

#include <astrolabe/hal/linear_cal_codec.hpp>

#include <mutex>
#include <string>
#include <vector>

namespace astrolabe::hal::detail {

class UhdCalibrationSnapshot final : public ICalibrationSnapshot {
public:
    std::uint64_t ver{0};
    std::string backend{"uhd"};
    std::string model{"uhd_linear_iq_v1"};
    std::string fixture_id{"DEFAULT"};
    double freq_ppm{0.0};
    ComplexF dc_offset{0.0f, 0.0f};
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
    std::vector<CalPoint2D> rx_table;
    std::vector<CalPoint2D> tx_table;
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
                                                std::string_view req_fixture_id = "") const override;
    [[nodiscard]] double lookup_port_fixture_loss_db(
        double freq_hz,
        std::string_view port_id,
        std::string_view req_fixture_id = "") const override;
};

class UhdHardwareCalibrator final : public IHardwareCalibrator {
public:
    explicit UhdHardwareCalibrator(std::string backend);

    [[nodiscard]] std::string backend_type() const override { return backend_; }
    [[nodiscard]] std::string model_type() const override { return "uhd_linear_iq_v1"; }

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
    std::string backend_;
    mutable std::mutex mu_;
    LinearIqCalState staged_;
};

} // namespace astrolabe::hal::detail
