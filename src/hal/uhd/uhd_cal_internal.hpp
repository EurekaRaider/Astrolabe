#pragma once

#include <astrolabe/core/atomic_snapshot.hpp>
#include <astrolabe/core/fixture_loss.hpp>
#include <astrolabe/hal/linear_cal_codec.hpp>
#include <astrolabe/hal/rf_device.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <iomanip>
#include <memory>
#include <mutex>
#include <optional>
#include <sstream>
#include <string>
#include <string_view>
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

struct UhdChTxIqCal {
    ComplexF dc{0.0f, 0.0f};
    float m10{0.0f};
    float m11{1.0f};
};

struct UhdTxGainPlan {
    std::vector<double> target_tx_gains_db;
    std::vector<UhdChTxIqCal> ch_tx_iq;
    double tx_freq_ppm{0.0};
};

} // namespace astrolabe::hal::detail

namespace astrolabe::hal {

[[nodiscard]] inline Error make_uhd_rx_ceiling_error(const IRfDevice& dev,
                                                     double ch_rx_gain_db,
                                                     double ceil_gain_db,
                                                     std::size_t phys_ch) {
    std::ostringstream oss;
    oss << std::fixed << std::setprecision(2)
        << "Signal overdriven (dynamic range overload): requested VSA hardware gain "
        << ch_rx_gain_db << " dB exceeds calibrated linear ceiling " << ceil_gain_db
        << " dB on channel " << phys_ch << ". How to fix: raise VSA:REFL to >= "
        << dev.nominal_rx_ref_level_dbm_for_gain(ceil_gain_db)
        << " dBm, or lower VSA:GAIN to <= " << ceil_gain_db
        << " dB, or add external attenuation.";
    return Error{ErrorCode::DynamicRangeOverload, oss.str()};
}

[[nodiscard]] inline Error make_uhd_tx_overload_error(const HardwareCapabilities& caps,
                                                      const VsgConfig& cfg,
                                                      std::size_t ch,
                                                      double target_gain_db,
                                                      double eff_max_gain_db,
                                                      double dig_backoff_db,
                                                      double tx_loss_db,
                                                      double tx_cal_db) {
    std::ostringstream oss;
    oss << std::fixed << std::setprecision(2)
        << "Signal overdriven (dynamic range overload / VSG TX saturation): ";
    if (cfg.hw_gain_override_db) {
        oss << "requested VSG hardware gain " << target_gain_db
            << " dB exceeds calibrated linear ceiling " << eff_max_gain_db
            << " dB on channel " << ch << ". How to fix: lower VSG:GAIN to <= " << eff_max_gain_db
            << " dB (or set VSG:GAIN AUTO), or add an external linear PA.";
    } else {
        const double max_pow_dbm =
            eff_max_gain_db - caps.tx_zero_dbm_gain_db - dig_backoff_db - tx_loss_db - tx_cal_db;
        oss << "requested VSG power " << cfg.power_dbm << " dBm (+ PAPR backoff " << dig_backoff_db
            << " dB + path loss " << tx_loss_db << " dB) requires TX gain " << target_gain_db
            << " dB, exceeding linear ceiling " << eff_max_gain_db
            << " dB. How to fix: lower VSG:POW to <= " << max_pow_dbm
            << " dBm, reduce external fixture/splitter loss, or add an external linear PA.";
    }
    return Error{ErrorCode::DynamicRangeOverload, oss.str()};
}

[[nodiscard]] inline Error make_uhd_tx_underload_error(const HardwareCapabilities& caps,
                                                       const VsgConfig& cfg,
                                                       double target_gain_db,
                                                       double dig_backoff_db,
                                                       double tx_loss_db,
                                                       double tx_cal_db) {
    const double min_pow_dbm = (caps.tx_min_gain_db - 30.0) - caps.tx_zero_dbm_gain_db -
                               dig_backoff_db - tx_loss_db - tx_cal_db;
    std::ostringstream oss;
    oss << std::fixed << std::setprecision(2)
        << "Signal underdriven (dynamic range underload / VSG DAC floor): requested "
        << "VSG power " << cfg.power_dbm << " dBm requires "
        << (caps.tx_min_gain_db - target_gain_db)
        << " dB of digital DAC backoff below minimum TX gain (" << caps.tx_min_gain_db
        << " dB), degrading SNR/EVM via DAC quantization & LO leakage. How to fix: "
        << "insert an external RF attenuator (e.g. 20-40 dB), configure it in "
        << "ROUT:VSG:LOSS, and raise VSG:POW to >= " << min_pow_dbm << " dBm.";
    return Error{ErrorCode::DynamicRangeUnderload, oss.str()};
}

[[nodiscard]] inline Result<void> plan_single_uhd_tx_channel(
    const HardwareCapabilities& caps,
    const detail::UhdCalibrationSnapshot* ucal,
    const VsgConfig& cfg,
    std::size_t c,
    std::size_t ch,
    double dig_backoff_db,
    detail::UhdTxGainPlan& plan) {
    const double tx_loss_db =
        cfg.raw_uncalibrated
            ? 0.0
            : resolve_channel_loss_db(cfg, c, ch, [&](std::size_t p) noexcept {
                  return ucal ? ucal->lookup_fixture_loss_db(cfg.center_freq_hz, p, RfDirection::Tx,
                                                             cfg.fixture_id)
                              : 0.0;
              });
    const double base_hw_gain_db =
        cfg.hw_gain_override_db
            ? *cfg.hw_gain_override_db
            : (caps.tx_zero_dbm_gain_db + cfg.power_dbm + dig_backoff_db + tx_loss_db);
    const double tx_cal_db =
        (!cfg.raw_uncalibrated && !cfg.hw_gain_override_db && ucal)
            ? ucal->resolve_tx_offset_db(cfg.center_freq_hz, base_hw_gain_db, caps.tx_min_gain_db,
                                         caps.tx_max_gain_db, ch)
            : 0.0;
    const double target_gain_db = base_hw_gain_db + tx_cal_db;
    if (!cfg.raw_uncalibrated) {
        const auto cal_ceil =
            ucal ? ucal->tx_ceiling_index.lookup(cfg.center_freq_hz, ch) : std::nullopt;
        const double eff_max_gain_db =
            cal_ceil ? std::min(caps.tx_max_gain_db, *cal_ceil) : (caps.tx_max_gain_db + 1.2);
        if (target_gain_db > eff_max_gain_db + 1e-3) {
            return std::unexpected(make_uhd_tx_overload_error(
                caps, cfg, ch, target_gain_db, eff_max_gain_db, dig_backoff_db, tx_loss_db,
                tx_cal_db));
        }
        if (target_gain_db < caps.tx_min_gain_db - 30.0) {
            return std::unexpected(make_uhd_tx_underload_error(
                caps, cfg, target_gain_db, dig_backoff_db, tx_loss_db, tx_cal_db));
        }
        if (ucal) {
            const auto ch_iq = lookup_channel_iq_dc(
                ucal->tx_iq_channels, ucal->tx_dc_offset, ucal->tx_iq_gain, ucal->tx_iq_phase, ch);
            plan.ch_tx_iq[c].dc = ch_iq.dc_offset;
            compute_iq_compensation_matrix(ch_iq.iq_phase, ch_iq.iq_gain, plan.ch_tx_iq[c].m10,
                                           plan.ch_tx_iq[c].m11);
        }
    }
    if (target_gain_db < caps.tx_min_gain_db - 60.0) {
        return make_error(ErrorCode::HardwareCapabilityExceeded,
                          "Requested VSG power below hardware attenuation floor");
    }
    plan.target_tx_gains_db[c] = target_gain_db;
    return {};
}

[[nodiscard]] inline Result<detail::UhdTxGainPlan> compute_uhd_tx_gain_and_iq_plan(
    const HardwareCapabilities& caps,
    AtomicSnapshot<ICalibrationSnapshot>& active_cal,
    const VsgConfig& cfg,
    const std::vector<std::size_t>& tx_chs,
    double dig_backoff_db) {
    detail::UhdTxGainPlan plan;
    plan.target_tx_gains_db.assign(tx_chs.size(), 0.0);
    plan.ch_tx_iq.resize(tx_chs.size());

    // Tightly scoped RCU ReadGuard: released BEFORE configuring UHD or starting the TX loop.
    auto cal_check = active_cal.acquire();
    const auto* ucal = cal_check
                           ? dynamic_cast<const detail::UhdCalibrationSnapshot*>(cal_check.get())
                           : nullptr;
    if (!cfg.raw_uncalibrated && ucal) {
        plan.tx_freq_ppm = ucal->freq_ppm;
    }
    for (std::size_t c = 0; c < tx_chs.size(); ++c) {
        if (auto ok =
                plan_single_uhd_tx_channel(caps, ucal, cfg, c, tx_chs[c], dig_backoff_db, plan);
            !ok) {
            return std::unexpected(ok.error());
        }
    }
    return plan;
}

} // namespace astrolabe::hal
