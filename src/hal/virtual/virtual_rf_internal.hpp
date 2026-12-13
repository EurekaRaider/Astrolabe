#pragma once

#include <astrolabe/hal/linear_cal_table.hpp>
#include <astrolabe/hal/virtual/virtual_rf_device.hpp>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <random>
#include <span>
#include <vector>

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
        const double locked_g_db =
            std::clamp(*tx_cfg.hw_gain_override_db, caps.tx_min_gain_db, caps.tx_max_gain_db);
        const double step_err_db =
            imp.tx_gain_nonlinear_db_per_10db * ((locked_g_db - 50.0) / 10.0);
        const double nom_pow_dbm = locked_g_db - caps.tx_zero_dbm_gain_db;
        return nom_pow_dbm + imp.tx_gain_error_db + step_err_db -
                compute_tx_compression_loss_db(imp, locked_g_db);
    }
    if (tx_cfg.raw_uncalibrated) {
        const double raw_g_db = std::clamp(caps.tx_zero_dbm_gain_db + tx_cfg.power_dbm,
                                           caps.tx_min_gain_db, caps.tx_max_gain_db);
        const double max_raw_pow_dbm = caps.tx_max_gain_db - caps.tx_zero_dbm_gain_db;
        const double min_raw_pow_dbm = (caps.tx_min_gain_db - 60.0) - caps.tx_zero_dbm_gain_db;
        const double clamped_pow_dbm =
            std::clamp(tx_cfg.power_dbm, min_raw_pow_dbm, max_raw_pow_dbm);
        const double step_err_db = imp.tx_gain_nonlinear_db_per_10db * ((raw_g_db - 50.0) / 10.0);
        return clamped_pow_dbm + imp.tx_gain_error_db + step_err_db -
               compute_tx_compression_loss_db(imp, raw_g_db);
    }
    const double tx_loss_db = resolve_channel_loss_db(
        tx_cfg, cfg_channel_pos, phys_ch, [&](std::size_t p) noexcept {
            return vcal ? vcal->lookup_fixture_loss_db(tx_cfg.center_freq_hz, p, RfDirection::Tx,
                                                       tx_cfg.fixture_id)
                        : 0.0;
        });
    const double base_gain_db = caps.tx_zero_dbm_gain_db + tx_cfg.power_dbm + tx_loss_db;
    const double tx_cal_db =
        vcal ? vcal->resolve_tx_offset_db(tx_cfg.center_freq_hz, base_gain_db, caps.tx_min_gain_db,
                                          caps.tx_max_gain_db, phys_ch)
             : 0.0;
    const double actual_hw_g_db =
        std::clamp(base_gain_db + tx_cal_db, caps.tx_min_gain_db, caps.tx_max_gain_db);
    const double step_err_db =
        imp.tx_gain_nonlinear_db_per_10db * ((actual_hw_g_db - 50.0) / 10.0);
    return tx_cfg.power_dbm + tx_cal_db + tx_loss_db + imp.tx_gain_error_db + step_err_db -
           compute_tx_compression_loss_db(imp, actual_hw_g_db);
}

struct TxModulatorParams {
    ComplexF cal_dc{0.0f, 0.0f};
    float m10{0.0f};
    float m11{1.0f};
    ComplexF hw_dc{0.0f, 0.0f};
    double cos_p{1.0};
    double sin_p{0.0};
    double g_imp{1.0};
    bool active{false};

    [[nodiscard]] ComplexF apply(const ComplexF& s) const noexcept {
        if (!active) return s;
        const float z_re = s.real() - cal_dc.real();
        const float z_im = (m10 * s.real() + m11 * s.imag()) - cal_dc.imag();
        const float u_re = z_re + hw_dc.real();
        const float u_im = z_im + hw_dc.imag();
        const float mod_im = static_cast<float>(g_imp * (-sin_p * u_re + cos_p * u_im));
        return ComplexF(u_re, mod_im);
    }
};

[[nodiscard]] TxModulatorParams make_tx_modulator(const VirtualHwImpairments& imp,
                                                  const VirtualCalibrationSnapshot* tx_vcal,
                                                  const VsgConfig& tx_cfg,
                                                  std::size_t tx_phys_ch) noexcept;

[[nodiscard]] std::uint64_t compute_required_tx_samples(std::size_t n_samp,
                                                        double tx_fs_hz,
                                                        double rx_fs_hz) noexcept;

[[nodiscard]] std::uint64_t compute_max_tx_samples(const VsgConfig& tx_cfg,
                                                   std::uint64_t remaining_repeats,
                                                   std::size_t tx_ch_len,
                                                   std::uint64_t required_tx_samps) noexcept;

void mix_tx_exact_rate(std::span<ComplexF> out,
                       const ComplexF* src_data,
                       std::size_t tx_ch_len,
                       std::size_t emit_samp,
                       double dphi_rad,
                       ComplexF h_scaled,
                       const TxModulatorParams& mod) noexcept;

void mix_tx_resampled(std::span<ComplexF> out,
                      const ComplexF* src_data,
                      std::size_t tx_ch_len,
                      std::uint64_t repeat_count,
                      std::uint64_t max_tx_samp,
                      double freq_diff_hz,
                      double tx_fs_hz,
                      double rx_fs_hz,
                      ComplexF h_scaled,
                      const TxModulatorParams& mod) noexcept;

void mix_dut_tones(std::span<ComplexF> out,
                   const std::vector<VirtualRfTone>& tones,
                   const VirtualHwImpairments& imp,
                   double actual_lo_hz,
                   double sample_rate_hz,
                   double usable_flat_bw_hz,
                   double hw_gain_lin,
                   std::size_t phys_ch) noexcept;

void apply_rx_impairments_and_clip(std::span<ComplexF> out,
                                   const VirtualHwImpairments& imp,
                                   float adc_clip_amp,
                                   std::mt19937& rng,
                                   std::normal_distribution<float>& gauss,
                                   bool& is_saturated) noexcept;

} // namespace astrolabe::hal::virtual_detail
