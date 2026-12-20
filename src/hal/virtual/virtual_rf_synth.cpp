#include "virtual_rf_internal.hpp"

#include <astrolabe/hal/virtual/virtual_rf_device.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <mutex>
#include <numbers>
#include <random>
#include <span>
#include <utility>
#include <vector>

namespace astrolabe::hal {

namespace {

template <typename ActiveTxVec>
void consume_finite_loopback_repeats_locked(ActiveTxVec& tx_channels,
                                            const VsaConfig& cfg,
                                            std::size_t n_samp,
                                            std::size_t h_rx,
                                            std::size_t h_tx,
                                            const std::vector<ComplexF>& h_mat) {
    std::vector<bool> touched(tx_channels.size(), false);
    for (std::size_t phys_ch : cfg.channels) {
        if (h_rx > phys_ch && h_tx > 0 && h_mat.size() >= h_rx * h_tx) {
            const std::size_t max_s = std::min(h_tx, tx_channels.size());
            for (std::size_t s = 0; s < max_s; ++s) {
                if (h_mat[phys_ch * h_tx + s] != ComplexF{0.0f, 0.0f}) {
                    touched[s] = true;
                }
            }
        } else if (phys_ch < tx_channels.size()) {
            touched[phys_ch] = true;
        }
    }

    for (std::size_t s = 0; s < touched.size(); ++s) {
        if (!touched[s] || !tx_channels[s].active || !tx_channels[s].waveform ||
            tx_channels[s].cfg.repeat_count == 0) {
            continue;
        }
        const std::size_t wf_cnt = std::max<std::size_t>(1, tx_channels[s].waveform->num_channels);
        const std::size_t ch_len = tx_channels[s].waveform->samples.size() / wf_cnt;
        if (ch_len == 0) continue;
        const double tx_fs_hz = (tx_channels[s].waveform->sample_rate_hz > 0.0)
                                    ? tx_channels[s].waveform->sample_rate_hz
                                    : cfg.sample_rate_hz;
        const std::uint64_t req_tx =
            virtual_detail::compute_required_tx_samples(n_samp, tx_fs_hz, cfg.sample_rate_hz);
        const std::uint64_t used = std::max<std::uint64_t>(
            1, (req_tx + static_cast<std::uint64_t>(ch_len) - 1) /
                   static_cast<std::uint64_t>(ch_len));
        if (tx_channels[s].remaining_repeats <= used) {
            tx_channels[s].remaining_repeats = 0;
            tx_channels[s].active = false;
            tx_channels[s].waveform.reset();
        } else {
            tx_channels[s].remaining_repeats -= used;
        }
    }
}

template <typename ActiveTxVec>
[[nodiscard]] std::vector<std::pair<std::size_t, ComplexF>> collect_loopback_contributors(
    const ActiveTxVec& tx_snapshot,
    std::size_t phys_ch,
    std::size_t h_rx,
    std::size_t h_tx,
    const std::vector<ComplexF>& h_mat) {
    std::vector<std::pair<std::size_t, ComplexF>> contribs;
    const bool has_custom_h = (h_rx > phys_ch && h_tx > 0 && h_mat.size() >= h_rx * h_tx);
    if (has_custom_h) {
        const std::size_t max_s = std::min(h_tx, tx_snapshot.size());
        for (std::size_t s = 0; s < max_s; ++s) {
            if (!tx_snapshot[s].active || !tx_snapshot[s].waveform ||
                tx_snapshot[s].waveform->samples.empty()) {
                continue;
            }
            const ComplexF h_rs = h_mat[phys_ch * h_tx + s];
            if (h_rs != ComplexF{0.0f, 0.0f}) {
                contribs.emplace_back(s, h_rs);
            }
        }
    } else if (phys_ch < tx_snapshot.size() && tx_snapshot[phys_ch].active &&
               tx_snapshot[phys_ch].waveform && !tx_snapshot[phys_ch].waveform->samples.empty()) {
        contribs.emplace_back(phys_ch, ComplexF{1.0f, 0.0f});
    }
    return contribs;
}

[[nodiscard]] double compute_loopback_freq_diff_hz(const VirtualHwImpairments& /*imp*/,
                                                   const VirtualCalibrationSnapshot* /*tx_vcal*/,
                                                   const VsgConfig& tx_c,
                                                   double actual_lo_hz) noexcept {
    // Virtual TX models an ideal reference DUT carrier at tx_c.center_freq_hz so uncalibrated RX
    // exhibits imp.lo_freq_error_ppm and calibrated RX (dphi_ppm_rad) compensates it to 0 Hz.
    return tx_c.center_freq_hz - actual_lo_hz;
}

template <typename ActiveTxItem>
void mix_loopback_contributor(std::span<ComplexF> out,
                              const HardwareCapabilities& caps,
                              const VirtualHwImpairments& imp,
                              const VirtualCalibrationSnapshot* tx_vcal,
                              const VsaConfig& rx_cfg,
                              double actual_lo_hz,
                              double hw_gain_lin,
                              std::size_t tx_phys_ch,
                              ComplexF h_rs,
                              const ActiveTxItem& tx_ch) {
    const auto& tx_wf = tx_ch.waveform;
    const auto& tx_c = tx_ch.cfg;
    const std::size_t wf_ch_cnt = std::max<std::size_t>(1, tx_wf->num_channels);
    const std::size_t tx_ch_len = tx_wf->samples.size() / wf_ch_cnt;
    if (tx_ch_len == 0) return;
    const std::size_t src_stream = std::min(tx_ch.waveform_stream_idx, wf_ch_cnt - 1);
    const ComplexF* src_data = tx_wf->samples.data() + src_stream * tx_ch_len;

    const double freq_diff_hz = compute_loopback_freq_diff_hz(imp, tx_vcal, tx_c, actual_lo_hz);
    const double tx_fs_hz =
        (tx_wf->sample_rate_hz > 0.0) ? tx_wf->sample_rate_hz : rx_cfg.sample_rate_hz;
    const double tx_occ_half_hz =
        (tx_wf->occupied_bw_hz > 0.0) ? (0.5 * tx_wf->occupied_bw_hz) : (0.5 * tx_fs_hz);
    const bool rx_outside_tx_nyquist =
        (std::abs(freq_diff_hz) >= 0.5 * tx_fs_hz) &&
        (std::abs(freq_diff_hz) - 0.5 * caps.usable_flat_bw_hz >= tx_occ_half_hz - 1e6);

    const double eff_tx_dbm = virtual_detail::compute_effective_tx_power_dbm(
        caps, imp, tx_vcal, tx_c, tx_ch.cfg_channel_pos, tx_phys_ch);
    const auto stream_amp = static_cast<float>(
        std::pow(10.0, eff_tx_dbm / 20.0) * hw_gain_lin * (rx_outside_tx_nyquist ? 1e-3 : 1.0));
    const ComplexF h_scaled = h_rs * stream_amp;
    const std::uint64_t req_tx_samps =
        virtual_detail::compute_required_tx_samples(out.size(), tx_fs_hz, rx_cfg.sample_rate_hz);
    const std::uint64_t max_tx_samp = virtual_detail::compute_max_tx_samples(
        tx_c, tx_ch.remaining_repeats, tx_ch_len, req_tx_samps);
    const auto mod = virtual_detail::make_tx_modulator(imp, tx_vcal, tx_c, tx_phys_ch);

    if (std::abs(tx_fs_hz / rx_cfg.sample_rate_hz - 1.0) < 1e-6) {
        const double dphi_rad = 2.0 * std::numbers::pi * freq_diff_hz / rx_cfg.sample_rate_hz;
        const auto emit_samp =
            static_cast<std::size_t>(std::min<std::uint64_t>(out.size(), max_tx_samp));
        virtual_detail::mix_tx_exact_rate(out, src_data, tx_ch_len, emit_samp, dphi_rad, h_scaled,
                                          mod);
    } else {
        virtual_detail::mix_tx_resampled(out, src_data, tx_ch_len, tx_c.repeat_count, max_tx_samp,
                                         freq_diff_hz, tx_fs_hz, rx_cfg.sample_rate_hz, h_scaled,
                                         mod);
    }
}

[[nodiscard]] CalibratedIqBurst init_raw_burst_envelope(const HardwareCapabilities& caps,
                                                        const VsaConfig& cfg,
                                                        std::size_t n_samp,
                                                        double rx_gain_db) {
    const std::size_t num_ch = cfg.channels.size();
    CalibratedIqBurst burst;
    burst.meta.center_freq_hz = cfg.center_freq_hz;
    burst.meta.sample_rate_hz = cfg.sample_rate_hz;
    burst.meta.bandwidth_hz = cfg.bandwidth_hz;
    burst.meta.num_channels = num_ch;
    burst.meta.samples_per_channel = n_samp;
    burst.meta.timestamp_ns = static_cast<std::uint64_t>(
        std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::steady_clock::now().time_since_epoch())
            .count());
    burst.meta.noise_floor_dbm_hz = -174.0 + caps.rx_noise_figure_db;
    burst.meta.hw_gain_db = rx_gain_db;
    burst.meta.channel_hw_gains_db.assign(num_ch, rx_gain_db);
    burst.meta.channel_saturated.assign(num_ch, 0u);
    burst.meta.adc_full_scale_dbm =
        std::min(caps.rx_max_peak_input_dbm, caps.rx_zero_dbfs_gain_db - rx_gain_db);
    burst.samples.assign(num_ch * n_samp, ComplexF{0.0f, 0.0f});
    return burst;
}

[[nodiscard]] double compute_virtual_rx_hw_gain_lin(const VirtualHwImpairments& imp,
                                                    double center_freq_hz,
                                                    double rx_gain_db) noexcept {
    const double rx_step_err_db = imp.rx_gain_nonlinear_db_per_10db * ((rx_gain_db - 30.0) / 10.0);
    const double rx_sat_comp_db = (rx_gain_db > imp.rx_saturation_gain_db)
                                      ? (0.80 * (rx_gain_db - imp.rx_saturation_gain_db))
                                      : 0.0;
    const double hw_gain_err_db = imp.rx_gain_error_db + rx_step_err_db - rx_sat_comp_db +
                                  imp.rx_gain_slope_db_per_ghz * (center_freq_hz / 1e9);
    return std::pow(10.0, hw_gain_err_db / 20.0);
}

template <typename ActiveTxVec>
void populate_raw_burst_channels(CalibratedIqBurst& burst,
                                 const HardwareCapabilities& caps,
                                 const VirtualHwImpairments& imp,
                                 const std::vector<VirtualRfTone>& tones,
                                 const VirtualCalibrationSnapshot* tx_vcal,
                                 const VsaConfig& cfg,
                                 bool loopback,
                                 const ActiveTxVec& tx_snapshot,
                                 std::size_t h_rx,
                                 std::size_t h_tx,
                                 const std::vector<ComplexF>& h_mat,
                                 std::uint64_t rng_seed) {
    const auto adc_clip_amp = static_cast<float>(std::pow(10.0, burst.meta.adc_full_scale_dbm / 20.0));
    const double actual_lo_hz = cfg.center_freq_hz * (1.0 + imp.lo_freq_error_ppm * 1e-6);
    const double hw_gain_lin =
        compute_virtual_rx_hw_gain_lin(imp, cfg.center_freq_hz, burst.meta.hw_gain_db);
    const double noise_power_mw =
        std::pow(10.0, (imp.noise_floor_dbm_hz + 10.0 * std::log10(cfg.sample_rate_hz)) / 10.0);
    std::mt19937 rng(static_cast<std::uint32_t>(rng_seed));
    std::normal_distribution<float> gauss(0.0f, static_cast<float>(std::sqrt(0.5 * noise_power_mw)));

    for (std::size_t ch = 0; ch < cfg.channels.size(); ++ch) {
        const std::size_t phys_ch = cfg.channels[ch];
        auto out = burst.channel_mutable_view(ch);
        const auto contribs =
            loopback ? collect_loopback_contributors(tx_snapshot, phys_ch, h_rx, h_tx, h_mat)
                     : std::vector<std::pair<std::size_t, ComplexF>>{};
        if (!contribs.empty()) {
            for (const auto& [tx_phys_ch, h_rs] : contribs) {
                mix_loopback_contributor(out, caps, imp, tx_vcal, cfg, actual_lo_hz, hw_gain_lin,
                                         tx_phys_ch, h_rs, tx_snapshot[tx_phys_ch]);
            }
        } else {
            virtual_detail::mix_dut_tones(out, tones, imp, actual_lo_hz, cfg.sample_rate_hz,
                                          caps.usable_flat_bw_hz, hw_gain_lin, phys_ch);
        }
        bool ch_sat = false;
        virtual_detail::apply_rx_impairments_and_clip(out, imp, adc_clip_amp, rng, gauss, ch_sat);
        if (ch_sat) {
            burst.meta.is_saturated = true;
            if (ch < burst.meta.channel_saturated.size()) {
                burst.meta.channel_saturated[ch] = 1u;
            }
        }
    }
}

} // namespace

Result<CalibratedIqBurst> VirtualRfDevice::synthesize_raw_burst(const VsaConfig& cfg,
                                                                double rx_gain_db) {
    const auto n_samp = static_cast<std::size_t>(
        std::max<double>(64.0, std::round(cfg.sample_rate_hz * cfg.capture_time_s)));

    VirtualHwImpairments imp;
    std::vector<VirtualRfTone> tones;
    bool loopback = false;
    std::vector<ActiveTxChannel> tx_snapshot;
    std::size_t h_rx = 0;
    std::size_t h_tx = 0;
    std::vector<ComplexF> h_mat;
    {
        std::lock_guard<std::mutex> lock(sim_mu_);
        imp = impairments_;
        tones = dut_tones_;
        loopback = tx_loopback_ && tx_active_.load(std::memory_order_acquire);
        if (loopback) {
            tx_snapshot = tx_channels_;
            h_rx = mimo_h_rx_;
            h_tx = mimo_h_tx_;
            h_mat = mimo_h_;
            consume_finite_loopback_repeats_locked(tx_channels_, cfg, n_samp, h_rx, h_tx, h_mat);
            const bool any_still_active =
                std::any_of(tx_channels_.begin(), tx_channels_.end(),
                            [](const ActiveTxChannel& c) { return c.active; });
            tx_active_.store(any_still_active, std::memory_order_release);
        }
    }

    auto burst = init_raw_burst_envelope(caps_, cfg, n_samp, rx_gain_db);
    const std::uint64_t seed = 0xA5701ABEu ^ capture_seq_.fetch_add(1, std::memory_order_relaxed);
    auto tx_cal_guard = active_cal_.acquire();
    const auto* tx_vcal =
        tx_cal_guard ? dynamic_cast<const VirtualCalibrationSnapshot*>(tx_cal_guard.get())
                     : nullptr;
    populate_raw_burst_channels(burst, caps_, imp, tones, tx_vcal, cfg, loopback, tx_snapshot,
                                h_rx, h_tx, h_mat, seed);
    return burst;
}

} // namespace astrolabe::hal
