#pragma once

#include <astrolabe/hal/linear_cal_table.hpp>
#include <astrolabe/hal/virtual/virtual_rf_device.hpp>

#include <algorithm>
#include <cstddef>

namespace astrolabe::hal::virtual_detail {

[[nodiscard]] inline double compute_tx_compression_loss_db(
    const VirtualHwImpairments& imp,
    double hw_gain_db) noexcept {
    return (hw_gain_db > imp.tx_saturation_gain_db)
               ? (0.85 * (hw_gain_db - imp.tx_saturation_gain_db))
               : 0.0;
}

[[nodiscard]] inline double compute_effective_tx_power_dbm(
    const HardwareCapabilities& caps,
    const VirtualHwImpairments& imp,
    const VirtualCalibrationSnapshot* vcal,
    const VsgConfig& tx_cfg,
    std::size_t cfg_channel_pos,
    std::size_t phys_ch) {
    if (tx_cfg.hw_gain_override_db) {
        const double locked_g = *tx_cfg.hw_gain_override_db;
        const double step_err = imp.tx_gain_nonlinear_db_per_10db * ((locked_g - 50.0) / 10.0);
        const double nom_pow = locked_g - caps.tx_zero_dbm_gain_db;
        return nom_pow + imp.tx_gain_error_db + step_err -
               compute_tx_compression_loss_db(imp, locked_g);
    }
    if (tx_cfg.raw_uncalibrated) {
        const double raw_g = std::clamp(caps.tx_zero_dbm_gain_db + tx_cfg.power_dbm,
                                        caps.tx_min_gain_db, caps.tx_max_gain_db);
        const double step_err = imp.tx_gain_nonlinear_db_per_10db * ((raw_g - 50.0) / 10.0);
        return tx_cfg.power_dbm + imp.tx_gain_error_db + step_err -
               compute_tx_compression_loss_db(imp, raw_g);
    }
    const double tx_loss_db = resolve_channel_loss_db(
        tx_cfg, cfg_channel_pos, phys_ch, [&](std::size_t p) {
            return vcal ? vcal->lookup_fixture_loss_db(tx_cfg.center_freq_hz, p, RfDirection::Tx,
                                                       tx_cfg.fixture_id)
                        : 0.0;
        });
    const double base_gain_db = caps.tx_zero_dbm_gain_db + tx_cfg.power_dbm + tx_loss_db;
    const double tx_cal_db =
        vcal ? vcal->resolve_tx_offset_db(tx_cfg.center_freq_hz, base_gain_db, caps.tx_min_gain_db,
                                          caps.tx_max_gain_db, phys_ch)
             : 0.0;
    const double actual_hw_g =
        std::clamp(base_gain_db + tx_cal_db, caps.tx_min_gain_db, caps.tx_max_gain_db);
    const double step_err = imp.tx_gain_nonlinear_db_per_10db * ((actual_hw_g - 50.0) / 10.0);
    return tx_cfg.power_dbm + tx_cal_db + tx_loss_db + imp.tx_gain_error_db + step_err -
           compute_tx_compression_loss_db(imp, actual_hw_g);
}

} // namespace astrolabe::hal::virtual_detail
