#include "virtual_rf_internal.hpp"

#include <astrolabe/dsp/simd_ops.hpp>
#include <astrolabe/hal/linear_cal_table.hpp>
#include <astrolabe/hal/virtual/virtual_rf_device.hpp>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <numbers>
#include <random>
#include <vector>

namespace astrolabe::hal {

namespace {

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

TxModulatorParams make_tx_modulator(const VirtualHwImpairments& imp,
                                    const VirtualCalibrationSnapshot* tx_vcal,
                                    const VsgConfig& tx_cfg,
                                    std::size_t tx_phys_ch) noexcept {
    TxModulatorParams p;
    if (!tx_cfg.raw_uncalibrated && tx_vcal) {
        const auto ch_iq = lookup_channel_iq_dc(
            tx_vcal->tx_iq_channels, tx_vcal->tx_dc_offset, tx_vcal->tx_iq_gain,
            tx_vcal->tx_iq_phase, tx_phys_ch);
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

std::uint64_t compute_required_tx_samples(std::size_t n_samp,
                                          double tx_fs,
                                          double rx_fs) noexcept {
    if (!(tx_fs > 0.0) || !(rx_fs > 0.0) || !std::isfinite(tx_fs) || !std::isfinite(rx_fs)) {
        return static_cast<std::uint64_t>(n_samp);
    }
    const double req = std::ceil(static_cast<double>(n_samp) * (tx_fs / rx_fs));
    if (!std::isfinite(req) || req <= 1.0) {
        return 1;
    }
    return static_cast<std::uint64_t>(req);
}

std::uint64_t compute_max_tx_samples(const VsgConfig& tx_cfg,
                                     std::uint64_t remaining_repeats,
                                     std::size_t tx_ch_len,
                                     std::uint64_t required_tx_samps) noexcept {
    if (tx_cfg.repeat_count == 0) {
        return required_tx_samps;
    }
    const auto len64 = static_cast<std::uint64_t>(tx_ch_len);
    if (len64 == 0) return 0;
    if (remaining_repeats > required_tx_samps / len64) {
        return required_tx_samps;
    }
    return remaining_repeats * len64;
}

void mix_tx_exact_rate(std::span<ComplexF> out,
                       const ComplexF* src_data,
                       std::size_t tx_ch_len,
                       std::size_t emit_samp,
                       double dphi,
                       ComplexF h_scaled,
                       const TxModulatorParams& mod) noexcept {
    const double step_re = std::cos(dphi);
    const double step_im = std::sin(dphi);
    constexpr std::size_t kAnchor = 256;
    for (std::size_t base = 0; base < emit_samp; base += kAnchor) {
        const double aph = dphi * static_cast<double>(base);
        double ore = std::cos(aph);
        double oim = std::sin(aph);
        const std::size_t end = std::min(emit_samp, base + kAnchor);
        for (std::size_t n = base; n < end; ++n) {
            const ComplexF rot(static_cast<float>(ore), static_cast<float>(oim));
            out[n] += (mod.apply(src_data[n % tx_ch_len]) * h_scaled) * rot;
            const double nre = ore * step_re - oim * step_im;
            const double nim = ore * step_im + oim * step_re;
            ore = nre;
            oim = nim;
        }
    }
}

constexpr int kUpHalf = 16;
constexpr std::size_t kUpTaps = static_cast<std::size_t>(2 * kUpHalf + 1);
constexpr std::size_t kUpPhases = 256;

const std::array<float, kUpPhases * kUpTaps>& upsample_polyphase_table() {
    static const auto table = []() {
        std::array<float, kUpPhases * kUpTaps> poly{};
        constexpr double cutoff = 0.485;
        for (std::size_t p = 0; p < kUpPhases; ++p) {
            const double frac = static_cast<double>(p) / static_cast<double>(kUpPhases);
            double wsum = 0.0;
            for (int m = -kUpHalf; m <= kUpHalf; ++m) {
                const double d = static_cast<double>(m) - frac;
                const double sinc = (std::abs(d) < 1e-12)
                                        ? (2.0 * cutoff)
                                        : (std::sin(2.0 * std::numbers::pi * cutoff * d) /
                                           (std::numbers::pi * d));
                const double w = 0.42 + 0.50 * std::cos(std::numbers::pi * d / kUpHalf) +
                                 0.08 * std::cos(2.0 * std::numbers::pi * d / kUpHalf);
                poly[p * kUpTaps + static_cast<std::size_t>(m + kUpHalf)] =
                    static_cast<float>(sinc * w);
                wsum += sinc * w;
            }
            if (std::abs(wsum) > 1e-12) {
                const float inv = static_cast<float>(1.0 / wsum);
                for (std::size_t k = 0; k < kUpTaps; ++k) poly[p * kUpTaps + k] *= inv;
            }
        }
        return poly;
    }();
    return table;
}

void mix_tx_upsampled(std::span<ComplexF> out,
                      const ComplexF* src_data,
                      std::size_t tx_ch_len,
                      std::uint64_t repeat_count,
                      std::uint64_t max_tx_samp,
                      double freq_diff,
                      double tx_fs,
                      double rx_fs,
                      ComplexF h_scaled,
                      const TxModulatorParams& mod) {
    if (std::abs(freq_diff) > 0.48 * rx_fs + 0.5 * tx_fs) return;
    const auto& poly = upsample_polyphase_table();
    const double rate_ratio = tx_fs / rx_fs;
    const double dphi_rx = 2.0 * std::numbers::pi * freq_diff / rx_fs;
    const double step_re = std::cos(dphi_rx);
    const double step_im = std::sin(dphi_rx);
    const auto len_i64 = static_cast<std::int64_t>(tx_ch_len);
    constexpr std::size_t kAnchor = 256;

    for (std::size_t base = 0; base < out.size(); base += kAnchor) {
        const double aph = dphi_rx * static_cast<double>(base);
        double ore = std::cos(aph);
        double oim = std::sin(aph);
        const std::size_t end = std::min(out.size(), base + kAnchor);
        for (std::size_t n = base; n < end; ++n) {
            const double center_pos = static_cast<double>(n) * rate_ratio;
            if (repeat_count > 0 && center_pos >= static_cast<double>(max_tx_samp)) return;
            const auto c_idx = static_cast<std::int64_t>(std::floor(center_pos));
            const double frac = center_pos - static_cast<double>(c_idx);
            const auto p_idx = std::min<std::size_t>(
                kUpPhases - 1, static_cast<std::size_t>(frac * static_cast<double>(kUpPhases)));
            const float* taps = &poly[p_idx * kUpTaps];

            ComplexF bb{0.0f, 0.0f};
            for (int m = -kUpHalf; m <= kUpHalf; ++m) {
                const auto wrapped =
                    static_cast<std::size_t>(((c_idx + m) % len_i64 + len_i64) % len_i64);
                bb += mod.apply(src_data[wrapped]) * taps[static_cast<std::size_t>(m + kUpHalf)];
            }
            const ComplexF rot(static_cast<float>(ore), static_cast<float>(oim));
            out[n] += (bb * h_scaled) * rot;
            const double nre = ore * step_re - oim * step_im;
            const double nim = ore * step_im + oim * step_re;
            ore = nre;
            oim = nim;
        }
    }
}

void mix_tx_resampled(std::span<ComplexF> out,
                      const ComplexF* src_data,
                      std::size_t tx_ch_len,
                      std::uint64_t repeat_count,
                      std::uint64_t max_tx_samp,
                      double freq_diff,
                      double tx_fs,
                      double rx_fs,
                      ComplexF h_scaled,
                      const TxModulatorParams& mod) {
    if (tx_fs < rx_fs) {
        mix_tx_upsampled(out, src_data, tx_ch_len, repeat_count, max_tx_samp, freq_diff, tx_fs,
                         rx_fs, h_scaled, mod);
        return;
    }
    const double rate_ratio = tx_fs / rx_fs;
    const double dphi_tx = 2.0 * std::numbers::pi * freq_diff / tx_fs;
    const double step_re = std::cos(dphi_tx);
    const double step_im = std::sin(dphi_tx);
    const int aa_half = static_cast<int>(std::clamp(std::ceil(rate_ratio * 6.0), 8.0, 48.0));
    const double cutoff_norm = std::min(0.45, 0.42 * rx_fs / tx_fs);

    std::vector<float> aa_taps(static_cast<std::size_t>(2 * aa_half + 1));
    double wsum = 0.0;
    for (int m = -aa_half; m <= aa_half; ++m) {
        const double sinc = (m == 0) ? (2.0 * cutoff_norm)
                                     : (std::sin(2.0 * std::numbers::pi * cutoff_norm * m) /
                                        (std::numbers::pi * m));
        const double w = 0.54 + 0.46 * std::cos(std::numbers::pi * m / aa_half);
        aa_taps[static_cast<std::size_t>(m + aa_half)] = static_cast<float>(sinc * w);
        wsum += sinc * w;
    }
    if (std::abs(wsum) > 1e-12) {
        for (float& t : aa_taps) t /= static_cast<float>(wsum);
    }

    const auto len_i64 = static_cast<std::int64_t>(tx_ch_len);
    for (std::size_t n = 0; n < out.size(); ++n) {
        const double center_pos = static_cast<double>(n) * rate_ratio;
        if (repeat_count > 0 && center_pos >= static_cast<double>(max_tx_samp)) {
            break;
        }
        const auto c_idx = static_cast<std::int64_t>(std::llround(center_pos));
        const double start_ph = dphi_tx * static_cast<double>(c_idx - aa_half);
        double osc_re = std::cos(start_ph);
        double osc_im = std::sin(start_ph);

        ComplexF mixed{0.0f, 0.0f};
        for (int m = -aa_half; m <= aa_half; ++m) {
            const auto wrapped = static_cast<std::size_t>(((c_idx + m) % len_i64 + len_i64) % len_i64);
            const ComplexF rot(static_cast<float>(osc_re), static_cast<float>(osc_im));
            mixed += (mod.apply(src_data[wrapped]) * h_scaled) * rot *
                     aa_taps[static_cast<std::size_t>(m + aa_half)];
            const double nre = osc_re * step_re - osc_im * step_im;
            const double nim = osc_re * step_im + osc_im * step_re;
            osc_re = nre;
            osc_im = nim;
        }
        out[n] += mixed;
    }
}

void mix_dut_tones(std::span<ComplexF> out,
                   const std::vector<VirtualRfTone>& tones,
                   const VirtualHwImpairments& imp,
                   double actual_lo_hz,
                   double sample_rate_hz,
                   double usable_flat_bw_hz,
                   double hw_gain_lin,
                   std::size_t phys_ch) noexcept {
    const double half_fs = 0.5 * sample_rate_hz;
    const double flat_half_bw = 0.5 * usable_flat_bw_hz;
    constexpr std::size_t kAnchor = 256;

    for (const auto& tone : tones) {
        const double f_bb = tone.rf_freq_hz - actual_lo_hz;
        if (std::abs(f_bb) >= half_fs * 0.98) continue;

        double edge_atten_db = 0.0;
        if (imp.simulate_edge_rolloff && std::abs(f_bb) > flat_half_bw) {
            const double frac =
                (std::abs(f_bb) - flat_half_bw) / std::max(1.0, half_fs - flat_half_bw);
            edge_atten_db = -12.0 * frac * frac;
        }
        const double amp = std::pow(10.0, (tone.power_dbm + edge_atten_db) / 20.0) * hw_gain_lin;
        const double omega = 2.0 * std::numbers::pi * f_bb / sample_rate_hz;
        const double ph0 = tone.initial_phase_rad + 0.1 * static_cast<double>(phys_ch);
        const double step_re = std::cos(omega);
        const double step_im = std::sin(omega);

        for (std::size_t base = 0; base < out.size(); base += kAnchor) {
            const double aph = ph0 + omega * static_cast<double>(base);
            double ore = std::cos(aph);
            double oim = std::sin(aph);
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

} // namespace

Result<CalibratedIqBurst> VirtualRfDevice::synthesize_raw_burst(const VsaConfig& cfg,
                                                                double rx_gain_db) {
    const auto num_ch = cfg.channels.size();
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
            tx_snapshot = tx_channels_; // Zero-copy shared_ptr pin per channel.
            h_rx = mimo_h_rx_;
            h_tx = mimo_h_tx_;
            h_mat = mimo_h_;

            std::vector<bool> touched(tx_channels_.size(), false);
            for (std::size_t phys_ch : cfg.channels) {
                if (h_rx > phys_ch && h_tx > 0 && h_mat.size() >= h_rx * h_tx) {
                    const std::size_t max_s = std::min(h_tx, tx_channels_.size());
                    for (std::size_t s = 0; s < max_s; ++s) {
                        if (h_mat[phys_ch * h_tx + s] != ComplexF{0.0f, 0.0f}) touched[s] = true;
                    }
                } else if (phys_ch < tx_channels_.size()) {
                    touched[phys_ch] = true;
                }
            }
            for (std::size_t s = 0; s < touched.size(); ++s) {
                if (!touched[s] || !tx_channels_[s].active || !tx_channels_[s].waveform ||
                    tx_channels_[s].cfg.repeat_count == 0) {
                    continue;
                }
                const std::size_t wf_cnt =
                    std::max<std::size_t>(1, tx_channels_[s].waveform->num_channels);
                const std::size_t ch_len = tx_channels_[s].waveform->samples.size() / wf_cnt;
                if (ch_len == 0) continue;
                const double tx_fs = (tx_channels_[s].waveform->sample_rate_hz > 0.0)
                                         ? tx_channels_[s].waveform->sample_rate_hz
                                         : cfg.sample_rate_hz;
                const std::uint64_t req_tx =
                    compute_required_tx_samples(n_samp, tx_fs, cfg.sample_rate_hz);
                const std::uint64_t used = std::max<std::uint64_t>(
                    1, (req_tx + static_cast<std::uint64_t>(ch_len) - 1) /
                           static_cast<std::uint64_t>(ch_len));
                if (tx_channels_[s].remaining_repeats <= used) {
                    tx_channels_[s].remaining_repeats = 0;
                    tx_channels_[s].active = false;
                    tx_channels_[s].waveform.reset();
                } else {
                    tx_channels_[s].remaining_repeats -= used;
                }
            }
            const bool any_still_active =
                std::any_of(tx_channels_.begin(), tx_channels_.end(),
                            [](const ActiveTxChannel& c) { return c.active; });
            tx_active_.store(any_still_active, std::memory_order_release);
        }
    }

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
    burst.meta.noise_floor_dbm_hz = -174.0 + caps_.rx_noise_figure_db;
    burst.meta.hw_gain_db = rx_gain_db;
    burst.meta.channel_hw_gains_db.assign(num_ch, rx_gain_db);
    const double adc_fs_dbm =
        std::min(caps_.rx_max_peak_input_dbm, caps_.rx_zero_dbfs_gain_db - rx_gain_db);
    burst.meta.adc_full_scale_dbm = adc_fs_dbm;
    const float adc_clip_amp = static_cast<float>(std::pow(10.0, adc_fs_dbm / 20.0));
    burst.samples.assign(num_ch * n_samp, ComplexF{0.0f, 0.0f});

    const double actual_lo_hz = cfg.center_freq_hz * (1.0 + imp.lo_freq_error_ppm * 1e-6);
    const double rx_step_err_db = imp.rx_gain_nonlinear_db_per_10db * ((rx_gain_db - 30.0) / 10.0);
    const double rx_sat_comp_db = (rx_gain_db > imp.rx_saturation_gain_db)
                                      ? (0.80 * (rx_gain_db - imp.rx_saturation_gain_db))
                                      : 0.0;
    const double hw_gain_err_db = imp.rx_gain_error_db + rx_step_err_db - rx_sat_comp_db +
                                  imp.rx_gain_slope_db_per_ghz * (cfg.center_freq_hz / 1e9);
    const double hw_gain_lin = std::pow(10.0, hw_gain_err_db / 20.0);

    const double noise_power_mw =
        std::pow(10.0, (imp.noise_floor_dbm_hz + 10.0 * std::log10(cfg.sample_rate_hz)) / 10.0);
    const float noise_sigma = static_cast<float>(std::sqrt(0.5 * noise_power_mw));
    const std::uint64_t seed = 0xA5701ABEu ^ capture_seq_.fetch_add(1, std::memory_order_relaxed);
    std::mt19937 rng(static_cast<std::uint32_t>(seed));
    std::normal_distribution<float> gauss(0.0f, noise_sigma);

    auto tx_cal_guard = active_cal_.acquire();
    const auto* tx_vcal =
        tx_cal_guard ? dynamic_cast<const VirtualCalibrationSnapshot*>(tx_cal_guard.get())
                     : nullptr;

    for (std::size_t ch = 0; ch < num_ch; ++ch) {
        const std::size_t phys_ch = cfg.channels[ch];
        auto out = burst.channel_mutable_view(ch);

        std::vector<std::pair<std::size_t, ComplexF>> contribs;
        if (loopback) {
            const bool has_custom_h = (h_rx > phys_ch && h_tx > 0 && h_mat.size() >= h_rx * h_tx);
            if (has_custom_h) {
                const std::size_t max_s = std::min(h_tx, tx_snapshot.size());
                for (std::size_t s = 0; s < max_s; ++s) {
                    if (!tx_snapshot[s].active || !tx_snapshot[s].waveform ||
                        tx_snapshot[s].waveform->samples.empty()) {
                        continue;
                    }
                    const ComplexF h_rs = h_mat[phys_ch * h_tx + s];
                    if (h_rs != ComplexF{0.0f, 0.0f}) contribs.emplace_back(s, h_rs);
                }
            } else if (phys_ch < tx_snapshot.size() && tx_snapshot[phys_ch].active &&
                       tx_snapshot[phys_ch].waveform &&
                       !tx_snapshot[phys_ch].waveform->samples.empty()) {
                contribs.emplace_back(phys_ch, ComplexF{1.0f, 0.0f});
            }
        }

        if (!contribs.empty()) {
            for (const auto& [tx_phys_ch, h_rs] : contribs) {
                const auto& tx_ch = tx_snapshot[tx_phys_ch];
                const auto& tx_wf = tx_ch.waveform;
                const auto& tx_c = tx_ch.cfg;
                const std::size_t wf_ch_cnt = std::max<std::size_t>(1, tx_wf->num_channels);
                const std::size_t tx_ch_len = tx_wf->samples.size() / wf_ch_cnt;
                if (tx_ch_len == 0) continue;
                const std::size_t src_stream = std::min(tx_ch.waveform_stream_idx, wf_ch_cnt - 1);
                const ComplexF* src_data = tx_wf->samples.data() + src_stream * tx_ch_len;

                const double freq_diff = tx_c.center_freq_hz - actual_lo_hz;
                const double tx_fs =
                    (tx_wf->sample_rate_hz > 0.0) ? tx_wf->sample_rate_hz : cfg.sample_rate_hz;
                const double tx_occ_half =
                    (tx_wf->occupied_bw_hz > 0.0) ? (0.5 * tx_wf->occupied_bw_hz) : (0.5 * tx_fs);
                const bool rx_outside_tx_nyquist =
                    (std::abs(freq_diff) >= 0.5 * tx_fs) &&
                    (std::abs(freq_diff) - 0.5 * caps_.usable_flat_bw_hz >= tx_occ_half - 1e6);

                const double eff_tx_dbm = virtual_detail::compute_effective_tx_power_dbm(
                    caps_, imp, tx_vcal, tx_c, tx_ch.cfg_channel_pos, tx_phys_ch);
                const float stream_amp = static_cast<float>(
                    std::pow(10.0, eff_tx_dbm / 20.0) * hw_gain_lin *
                    (rx_outside_tx_nyquist ? 1e-3 : 1.0));
                const ComplexF h_scaled = h_rs * stream_amp;
                const std::uint64_t req_tx_samps =
                    compute_required_tx_samples(n_samp, tx_fs, cfg.sample_rate_hz);
                const std::uint64_t max_tx_samp =
                    compute_max_tx_samples(tx_c, tx_ch.remaining_repeats, tx_ch_len, req_tx_samps);
                const auto mod = make_tx_modulator(imp, tx_vcal, tx_c, tx_phys_ch);

                if (std::abs(tx_fs / cfg.sample_rate_hz - 1.0) < 1e-6) {
                    const double dphi = 2.0 * std::numbers::pi * freq_diff / cfg.sample_rate_hz;
                    const auto emit_samp =
                        static_cast<std::size_t>(std::min<std::uint64_t>(n_samp, max_tx_samp));
                    mix_tx_exact_rate(out, src_data, tx_ch_len, emit_samp, dphi, h_scaled, mod);
                } else {
                    mix_tx_resampled(out, src_data, tx_ch_len, tx_c.repeat_count, max_tx_samp,
                                     freq_diff, tx_fs, cfg.sample_rate_hz, h_scaled, mod);
                }
            }
        } else {
            mix_dut_tones(out, tones, imp, actual_lo_hz, cfg.sample_rate_hz,
                          caps_.usable_flat_bw_hz, hw_gain_lin, phys_ch);
        }

        apply_rx_impairments_and_clip(out, imp, adc_clip_amp, rng, gauss, burst.meta.is_saturated);
    }

    return burst;
}

} // namespace astrolabe::hal
