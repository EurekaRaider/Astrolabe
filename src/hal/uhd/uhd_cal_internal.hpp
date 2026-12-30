#pragma once

#include <astrolabe/core/atomic_snapshot.hpp>
#include <astrolabe/hal/hal_common.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <optional>
#include <string>
#include <vector>

namespace astrolabe::hal::detail {

using UhdCalibrationSnapshot = LinearCalibrationSnapshot;

class UhdHardwareCalibrator final : public LinearHardwareCalibrator {
public:
    explicit UhdHardwareCalibrator(std::string backend);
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
            return std::unexpected(make_hal_tx_overload_error(
                caps, cfg, ch, target_gain_db, eff_max_gain_db, dig_backoff_db, tx_loss_db,
                tx_cal_db));
        }
        if (target_gain_db < caps.tx_min_gain_db - 30.0) {
            return std::unexpected(make_hal_tx_underload_error(
                caps, cfg, target_gain_db, dig_backoff_db, tx_loss_db, tx_cal_db));
        }
        if (ucal) {
            const auto ch_iq = lookup_channel_iq_dc(
                ucal->tx_iq_channels, ucal->tx_dc_offset, ucal->tx_iq_gain, ucal->tx_iq_phase, ch,
                cfg.center_freq_hz);
            plan.ch_tx_iq[c].dc = ch_iq.dc_offset;
            compute_iq_compensation_matrix(ch_iq.iq_phase, ch_iq.iq_gain, plan.ch_tx_iq[c].m10,
                                           plan.ch_tx_iq[c].m11);
        }
    } else if (target_gain_db > caps.tx_max_gain_db + 1.2 + 1e-3) {
        return make_error(ErrorCode::HardwareCapabilityExceeded,
                          "Requested raw VSG power exceeds hardware TX gain ceiling");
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
