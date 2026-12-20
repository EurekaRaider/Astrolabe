#include "virtual_rf_internal.hpp"

#include <astrolabe/hal/linear_cal_table.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <numbers>
#include <random>
#include <span>
#include <vector>

namespace astrolabe::hal::virtual_detail {

TxModulatorParams make_tx_modulator(const VirtualHwImpairments& imp,
                                    const VirtualCalibrationSnapshot* tx_vcal,
                                    const VsgConfig& tx_cfg,
                                    std::size_t tx_phys_ch) noexcept {
    TxModulatorParams p;
    if (!tx_cfg.raw_uncalibrated && tx_vcal) {
        const auto ch_iq = lookup_channel_iq_dc(
            tx_vcal->tx_iq_channels, tx_vcal->tx_dc_offset, tx_vcal->tx_iq_gain,
            tx_vcal->tx_iq_phase, tx_phys_ch, tx_cfg.center_freq_hz);
        p.cal_dc = ch_iq.dc_offset;
        compute_iq_compensation_matrix(ch_iq.iq_phase, ch_iq.iq_gain, p.m10, p.m11);
    }
    p.hw_dc = imp.tx_dc_offset;
    p.cos_p = std::cos(imp.tx_iq_phase_imbal_rad);
    p.sin_p = std::sin(imp.tx_iq_phase_imbal_rad);
    p.g_imp = 1.0 + imp.tx_iq_gain_imbal;
    p.active = (p.cal_dc != ComplexF{0.0f, 0.0f}) || (std::abs(p.m10) > 1e-7f) ||
               (std::abs(p.m11 - 1.0f) > 1e-7f) || (p.hw_dc != ComplexF{0.0f, 0.0f}) ||
               (std::abs(imp.tx_iq_gain_imbal) > 1e-9) ||
               (std::abs(imp.tx_iq_phase_imbal_rad) > 1e-9);
    return p;
}

void mix_dut_tones(std::span<ComplexF> out,
                   const std::vector<VirtualRfTone>& tones,
                   const VirtualHwImpairments& imp,
                   double actual_lo_hz,
                   double sample_rate_hz,
                   double usable_flat_bw_hz,
                   double hw_gain_lin,
                   std::size_t phys_ch) noexcept {
    const double half_fs_hz = 0.5 * sample_rate_hz;
    const double flat_half_bw_hz = 0.5 * usable_flat_bw_hz;
    constexpr std::size_t kAnchor = 256;

    for (const auto& tone : tones) {
        const double f_bb_hz = tone.rf_freq_hz - actual_lo_hz;
        if (std::abs(f_bb_hz) >= half_fs_hz * 0.98) continue;

        double edge_atten_db = 0.0;
        if (imp.simulate_edge_rolloff && std::abs(f_bb_hz) > flat_half_bw_hz) {
            const double frac = (std::abs(f_bb_hz) - flat_half_bw_hz) /
                                std::max(1.0, half_fs_hz - flat_half_bw_hz);
            edge_atten_db = -12.0 * frac * frac;
        }
        const double amp = std::pow(10.0, (tone.power_dbm + edge_atten_db) / 20.0) * hw_gain_lin;
        const double omega_rad = 2.0 * std::numbers::pi * f_bb_hz / sample_rate_hz;
        const double ph0_rad = tone.initial_phase_rad + 0.1 * static_cast<double>(phys_ch);
        const double step_re = std::cos(omega_rad);
        const double step_im = std::sin(omega_rad);

        for (std::size_t base = 0; base < out.size(); base += kAnchor) {
            const double aph_rad = ph0_rad + omega_rad * static_cast<double>(base);
            double ore = std::cos(aph_rad);
            double oim = std::sin(aph_rad);
            const std::size_t end = std::min(out.size(), base + kAnchor);
            for (std::size_t n = base; n < end; ++n) {
                out[n] += ComplexF(static_cast<float>(amp * ore), static_cast<float>(amp * oim));
                const double nre = ore * step_re - oim * step_im;
                const double nim = ore * step_im + oim * step_re;
                ore = nre;
                oim = nim;
            }
        }
    }
}

void apply_rx_impairments_and_clip(std::span<ComplexF> out,
                                   const VirtualHwImpairments& imp,
                                   float adc_clip_amp,
                                   std::mt19937& rng,
                                   std::normal_distribution<float>& gauss,
                                   bool& is_saturated) noexcept {
    const double g_imbal = imp.rx_iq_gain_imbal;
    const double cos_p = std::cos(imp.rx_iq_phase_imbal_rad);
    const double sin_p = std::sin(imp.rx_iq_phase_imbal_rad);

    for (auto& sample : out) {
        const float i_val = sample.real();
        const float q_val = sample.imag();
        float i_imp = i_val + imp.rx_dc_offset.real() + gauss(rng);
        float q_imp = static_cast<float>((1.0 + g_imbal) * (-sin_p * i_val + cos_p * q_val)) +
                      imp.rx_dc_offset.imag() + gauss(rng);
        if (std::abs(i_imp) > adc_clip_amp || std::abs(q_imp) > adc_clip_amp) {
            is_saturated = true;
            i_imp = std::clamp(i_imp, -adc_clip_amp, adc_clip_amp);
            q_imp = std::clamp(q_imp, -adc_clip_amp, adc_clip_amp);
        }
        sample = ComplexF(i_imp, q_imp);
    }
}

} // namespace astrolabe::hal::virtual_detail
