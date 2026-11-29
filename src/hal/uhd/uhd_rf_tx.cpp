#include "uhd_rf_internal.hpp"

#include <astrolabe/core/async_logger.hpp>
#include <astrolabe/hal/linear_cal_table.hpp>

#include <uhd/stream.hpp>
#include <uhd/types/metadata.hpp>
#include <uhd/types/tune_request.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <exception>
#include <iomanip>
#include <optional>
#include <sstream>
#include <utility>
#include <vector>

namespace astrolabe::hal {

using detail::UhdCalibrationSnapshot;

namespace {

struct ChTxIqCal {
    ComplexF dc{0.0f, 0.0f};
    float m10{0.0f};
    float m11{1.0f};
};

struct TxGainPlan {
    std::vector<double> target_tx_gains_db;
    std::vector<ChTxIqCal> ch_tx_iq;
    double tx_freq_ppm{0.0};
};

Result<void> validate_uhd_tx_request(const HardwareCapabilities& caps,
                                     const std::shared_ptr<const IdealBasebandWaveform>& waveform,
                                     const VsgConfig& cfg) {
    if (!waveform || waveform->samples.empty() || waveform->num_channels == 0 ||
        waveform->num_channels > 16 || (waveform->samples.size() % waveform->num_channels != 0)) {
        return make_error(ErrorCode::InvalidArgument, "Empty or misaligned TX waveform");
    }
    if (!std::isfinite(waveform->sample_rate_hz) || waveform->sample_rate_hz <= 0.0 ||
        waveform->sample_rate_hz > caps.max_sample_rate_hz) {
        return make_error(ErrorCode::HardwareCapabilityExceeded,
                          "TX waveform sample rate outside USRP limit");
    }
    if (!std::isfinite(cfg.center_freq_hz) || cfg.center_freq_hz < caps.min_freq_hz ||
        cfg.center_freq_hz > caps.max_freq_hz) {
        return make_error(ErrorCode::HardwareCapabilityExceeded,
                          "VSG frequency out of USRP tuning range");
    }
    if (!std::isfinite(cfg.power_dbm)) {
        return make_error(ErrorCode::InvalidArgument, "Non-finite VSG power_dbm");
    }
    if (cfg.path_loss_override_db && !std::isfinite(*cfg.path_loss_override_db)) {
        return make_error(ErrorCode::InvalidArgument, "Non-finite VSG path_loss_override_db");
    }
    for (const auto& ov : cfg.channel_loss_override_db) {
        if (ov && !std::isfinite(*ov)) {
            return make_error(ErrorCode::InvalidArgument,
                              "Non-finite VSG channel_loss_override_db");
        }
    }
    if (cfg.hw_gain_override_db) {
        if (!std::isfinite(*cfg.hw_gain_override_db)) {
            return make_error(ErrorCode::InvalidArgument, "Non-finite VSG hw_gain_override_db");
        }
        if (*cfg.hw_gain_override_db < caps.tx_min_gain_db ||
            *cfg.hw_gain_override_db > caps.tx_max_gain_db) {
            return make_error(ErrorCode::HardwareCapabilityExceeded,
                              "Requested VSG hardware gain outside USRP TX gain range");
        }
    }
    std::vector<bool> seen_tx_ch(caps.num_tx_channels, false);
    for (std::size_t ch : cfg.channels) {
        if (ch >= caps.num_tx_channels || seen_tx_ch[ch]) {
            return make_error(ErrorCode::HardwareCapabilityExceeded,
                              "Invalid or duplicate TX channel index for USRP");
        }
        seen_tx_ch[ch] = true;
    }
    return {};
}

Result<TxGainPlan> compute_tx_gain_and_iq_plan(const HardwareCapabilities& caps,
                                               AtomicSnapshot<ICalibrationSnapshot>& active_cal,
                                               const VsgConfig& cfg,
                                               const std::vector<std::size_t>& tx_chs,
                                               double dig_backoff_db) {
    TxGainPlan plan;
    plan.target_tx_gains_db.assign(tx_chs.size(), 0.0);
    plan.ch_tx_iq.resize(tx_chs.size());

    // Tightly scoped RCU ReadGuard: released BEFORE configuring UHD or starting the TX loop
    // so continuous VSG playback never pins an epoch or leaks CAL:COMMIT snapshots.
    auto cal_check = active_cal.acquire();
    const auto* ucal_check =
        cal_check ? dynamic_cast<const UhdCalibrationSnapshot*>(cal_check.get()) : nullptr;
    if (!cfg.raw_uncalibrated && ucal_check) {
        plan.tx_freq_ppm = ucal_check->freq_ppm;
    }
    for (std::size_t c = 0; c < tx_chs.size(); ++c) {
        const std::size_t ch = tx_chs[c];
        const double tx_loss_db =
            cfg.raw_uncalibrated
                ? 0.0
                : resolve_channel_loss_db(cfg, c, ch, [&](std::size_t p) {
                      return ucal_check
                                 ? ucal_check->lookup_fixture_loss_db(
                                       cfg.center_freq_hz, p, RfDirection::Tx, cfg.fixture_id)
                                 : 0.0;
                  });
        const double base_hw_gain_db =
            cfg.hw_gain_override_db
                ? *cfg.hw_gain_override_db
                : (caps.tx_zero_dbm_gain_db + cfg.power_dbm + dig_backoff_db + tx_loss_db);
        const double tx_cal_db =
            (!cfg.raw_uncalibrated && !cfg.hw_gain_override_db && ucal_check)
                ? ucal_check->resolve_tx_offset_db(cfg.center_freq_hz, base_hw_gain_db,
                                                   caps.tx_min_gain_db, caps.tx_max_gain_db, ch)
                : 0.0;
        const double target_gain = base_hw_gain_db + tx_cal_db;
        if (!cfg.raw_uncalibrated) {
            const auto cal_ceil =
                ucal_check ? ucal_check->tx_ceiling_index.lookup(cfg.center_freq_hz, ch)
                           : std::nullopt;
            const double eff_max_gain =
                cal_ceil ? std::min(caps.tx_max_gain_db, *cal_ceil) : (caps.tx_max_gain_db + 1.2);
            if (target_gain > eff_max_gain + 1e-3) {
                std::ostringstream oss;
                oss << std::fixed << std::setprecision(2)
                    << "Signal overdriven (dynamic range overload / VSG TX saturation): ";
                if (cfg.hw_gain_override_db) {
                    oss << "requested VSG hardware gain " << target_gain
                        << " dB exceeds calibrated linear ceiling " << eff_max_gain
                        << " dB on channel " << ch << ". How to fix: lower VSG:GAIN to <= "
                        << eff_max_gain
                        << " dB (or set VSG:GAIN AUTO), or add an external linear PA.";
                } else {
                    const double max_pow_dbm = eff_max_gain - caps.tx_zero_dbm_gain_db -
                                               dig_backoff_db - tx_loss_db - tx_cal_db;
                    oss << "requested VSG power " << cfg.power_dbm << " dBm (+ PAPR backoff "
                        << dig_backoff_db << " dB + path loss " << tx_loss_db
                        << " dB) requires TX gain " << target_gain
                        << " dB, exceeding linear ceiling " << eff_max_gain
                        << " dB. How to fix: lower VSG:POW to <= " << max_pow_dbm
                        << " dBm, reduce external fixture/splitter loss, or add an external "
                        << "linear PA.";
                }
                return make_error(ErrorCode::DynamicRangeOverload, oss.str());
            }
            if (target_gain < caps.tx_min_gain_db - 30.0) {
                const double min_pow_dbm = (caps.tx_min_gain_db - 30.0) - caps.tx_zero_dbm_gain_db -
                                           dig_backoff_db - tx_loss_db - tx_cal_db;
                std::ostringstream oss;
                oss << std::fixed << std::setprecision(2)
                    << "Signal underdriven (dynamic range underload / VSG DAC floor): requested "
                    << "VSG power " << cfg.power_dbm << " dBm requires "
                    << (caps.tx_min_gain_db - target_gain)
                    << " dB of digital DAC backoff below minimum TX gain (" << caps.tx_min_gain_db
                    << " dB), degrading SNR/EVM via DAC quantization & LO leakage. How to fix: "
                    << "insert an external RF attenuator (e.g. 20-40 dB), configure it in "
                    << "ROUT:VSG:LOSS, and raise VSG:POW to >= " << min_pow_dbm << " dBm.";
                return make_error(ErrorCode::DynamicRangeUnderload, oss.str());
            }
            if (ucal_check) {
                const auto ch_iq = lookup_channel_iq_dc(
                    ucal_check->tx_iq_channels, ucal_check->tx_dc_offset, ucal_check->tx_iq_gain,
                    ucal_check->tx_iq_phase, ch);
                plan.ch_tx_iq[c].dc = ch_iq.dc_offset;
                compute_iq_compensation_matrix(ch_iq.iq_phase, ch_iq.iq_gain, plan.ch_tx_iq[c].m10,
                                               plan.ch_tx_iq[c].m11);
            }
        }
        if (target_gain < caps.tx_min_gain_db - 60.0) {
            return make_error(ErrorCode::HardwareCapabilityExceeded,
                              "Requested VSG power below hardware attenuation floor");
        }
        plan.target_tx_gains_db[c] = target_gain;
    }
    return plan;
}

std::vector<ComplexF> prescale_tx_buffer(const IdealBasebandWaveform& waveform,
                                         std::size_t wf_ch,
                                         std::size_t samps_per_ch,
                                         const std::vector<float>& ch_dig_scale,
                                         const std::vector<ChTxIqCal>& ch_tx_iq) {
    const std::size_t n_tx = ch_dig_scale.size();
    std::vector<ComplexF> scaled_tx(n_tx * samps_per_ch);
    for (std::size_t c = 0; c < n_tx; ++c) {
        const std::size_t src_ch = std::min(c, wf_ch - 1);
        const float sc = ch_dig_scale[c];
        const ComplexF tx_dc = ch_tx_iq[c].dc;
        const float tx_m10 = ch_tx_iq[c].m10;
        const float tx_m11 = ch_tx_iq[c].m11;
        const ComplexF* src = waveform.samples.data() + src_ch * samps_per_ch;
        ComplexF* dst = scaled_tx.data() + c * samps_per_ch;
        for (std::size_t n = 0; n < samps_per_ch; ++n) {
            const float re = src[n].real() * sc;
            const float im = src[n].imag() * sc;
            const float comp_re = std::clamp(re - tx_dc.real(), -0.99f, 0.99f);
            const float comp_im =
                std::clamp((tx_m10 * re + tx_m11 * im) - tx_dc.imag(), -0.99f, 0.99f);
            dst[n] = ComplexF(comp_re, comp_im);
        }
    }
    return scaled_tx;
}

} // namespace

Result<void> UhdRfDevice::start_tx_waveform(const IdealBasebandWaveform& waveform,
                                            const VsgConfig& cfg) {
    return start_tx_waveform_shared(std::make_shared<const IdealBasebandWaveform>(waveform), cfg);
}

Result<void> UhdRfDevice::start_tx_waveform_shared(
    std::shared_ptr<const IdealBasebandWaveform> waveform,
    const VsgConfig& cfg) {
    if (auto v = validate_uhd_tx_request(impl_->caps, waveform, cfg); !v) {
        return v;
    }

    const std::size_t wf_ch = std::max<std::size_t>(1, waveform->num_channels);
    const std::size_t samps_per_ch = waveform->samples.size() / wf_ch;
    if (samps_per_ch == 0) {
        return make_error(ErrorCode::InvalidArgument, "Zero samples per TX channel");
    }

    std::vector<std::size_t> tx_chs;
    if (cfg.channels.empty()) {
        const std::size_t cnt = std::min(wf_ch, impl_->caps.num_tx_channels);
        for (std::size_t i = 0; i < cnt; ++i) tx_chs.push_back(i);
    } else if (cfg.channels.size() == 1 && wf_ch > 1) {
        const std::size_t base = cfg.channels[0];
        const std::size_t cnt = std::min(wf_ch, impl_->caps.num_tx_channels - base);
        for (std::size_t i = 0; i < cnt; ++i) tx_chs.push_back(base + i);
    } else {
        tx_chs = cfg.channels;
    }

    float peak_comp = 0.0f;
    for (const auto& s : waveform->samples) {
        peak_comp = std::max(peak_comp, std::max(std::abs(s.real()), std::abs(s.imag())));
    }
    const float dig_backoff_lin = 0.85f / std::max(1.0f, peak_comp);
    const double dig_backoff_db = -20.0 * std::log10(static_cast<double>(dig_backoff_lin));

    auto plan_res =
        compute_tx_gain_and_iq_plan(impl_->caps, impl_->active_cal, cfg, tx_chs, dig_backoff_db);
    if (!plan_res) {
        return std::unexpected(plan_res.error());
    }

    // Serialize concurrent start_tx calls while allowing stop_tx* to abort in-flight starts
    // instantly via per-channel ch_stop_epoch without blocking on UHD setup or prescaling.
    std::lock_guard<std::mutex> start_lock(impl_->tx_start_mu);
    std::vector<std::uint64_t> start_epochs(tx_chs.size(), 0);
    {
        std::vector<std::unique_ptr<Impl::TxRunner>> to_stop;
        {
            std::lock_guard<std::mutex> ctrl_lock(impl_->tx_ctrl_mu);
            for (std::size_t c = 0; c < tx_chs.size(); ++c) {
                if (tx_chs[c] < impl_->ch_stop_epoch.size()) {
                    start_epochs[c] = impl_->ch_stop_epoch[tx_chs[c]];
                }
            }
            to_stop = impl_->extract_overlapping_locked(tx_chs);
        }
        Impl::stop_runners(to_stop);
    }

    const double tx_bw_hz = std::max(
        1e6, waveform->occupied_bw_hz > 0.0 ? waveform->occupied_bw_hz : waveform->sample_rate_hz);
    const double max_tx_lo_off_hz =
        std::max(0.0, 0.5 * (impl_->caps.max_instantaneous_bw_hz - tx_bw_hz));
    const double tx_lo_off_hz =
        (tx_bw_hz <= 0.5 * impl_->caps.max_instantaneous_bw_hz)
            ? std::min(0.25 * waveform->sample_rate_hz, max_tx_lo_off_hz)
            : 0.0;
    const double analog_tx_bw_hz =
        std::min(impl_->caps.max_instantaneous_bw_hz, tx_bw_hz + 2.0 * std::abs(tx_lo_off_hz));
    // Positive freq_ppm means actual LO runs fast by (1 + ppm*1e-6); divide to pre-compensate.
    const double ppm_scale = 1.0 + plan_res->tx_freq_ppm * 1e-6;
    const double tuned_tx_freq_hz =
        (ppm_scale > 0.5) ? (cfg.center_freq_hz / ppm_scale) : cfg.center_freq_hz;

    std::vector<float> ch_dig_scale(tx_chs.size(), dig_backoff_lin);
    uhd::tx_streamer::sptr tx_stream;
    try {
        std::lock_guard<std::mutex> lock(impl_->hw_mu);
        for (std::size_t c = 0; c < tx_chs.size(); ++c) {
            const std::size_t ch = tx_chs[c];
            const double target_tx_gain_db = plan_res->target_tx_gains_db[c];
            const double clamped_tx_gain_db = std::clamp(
                target_tx_gain_db, impl_->caps.tx_min_gain_db, impl_->caps.tx_max_gain_db);
            impl_->usrp->set_tx_rate(waveform->sample_rate_hz, ch);
            impl_->usrp->set_tx_freq(uhd::tune_request_t(tuned_tx_freq_hz, tx_lo_off_hz), ch);
            impl_->usrp->set_tx_bandwidth(analog_tx_bw_hz, ch);
            impl_->usrp->set_tx_gain(clamped_tx_gain_db, ch);
            const double actual_tx_gain_db = impl_->usrp->get_tx_gain(ch);
            const double resid_db = std::clamp(target_tx_gain_db - actual_tx_gain_db, -60.0, 1.2);
            ch_dig_scale[c] = dig_backoff_lin * static_cast<float>(std::pow(10.0, resid_db / 20.0));
        }
        uhd::stream_args_t args("fc32", "sc16");
        args.channels = tx_chs;
        tx_stream = impl_->usrp->get_tx_stream(args);
    } catch (const std::exception& ex) {
        return make_error(ErrorCode::HardwareIoError,
                          std::string("Failed to configure UHD TX stream: ") + ex.what());
    }

    try {
        auto scaled_tx =
            prescale_tx_buffer(*waveform, wf_ch, samps_per_ch, ch_dig_scale, plan_res->ch_tx_iq);

        auto runner = std::make_unique<Impl::TxRunner>();
        runner->channels = tx_chs;
        runner->active.store(true, std::memory_order_release);
        auto* runner_raw = runner.get();
        const std::uint64_t repeat_count = cfg.repeat_count;

        std::lock_guard<std::mutex> ctrl_lock(impl_->tx_ctrl_mu);
        for (std::size_t c = 0; c < tx_chs.size(); ++c) {
            if (tx_chs[c] < impl_->ch_stop_epoch.size() &&
                impl_->ch_stop_epoch[tx_chs[c]] != start_epochs[c]) {
                // A concurrent stop_tx* superseded this start; keep RF muted cleanly.
                return {};
            }
        }
        // Reserve BEFORE launching thread so push_back cannot throw and trigger std::terminate().
        impl_->tx_runners.reserve(impl_->tx_runners.size() + 1);
        runner->worker = std::thread([runner_raw, tx_stream = std::move(tx_stream),
                                      scaled_tx = std::move(scaled_tx),
                                      num_tx_chs = tx_chs.size(), samps_per_ch, repeat_count]() {
            try {
                constexpr std::size_t kChunkSamples = 4096;
                std::vector<const void*> ch_ptrs(num_tx_chs);
                uhd::tx_metadata_t md;
                md.start_of_burst = true;
                md.end_of_burst = false;

                std::uint64_t loops = 0;
                bool tx_failed = false;
                while (runner_raw->active.load(std::memory_order_acquire) && !tx_failed) {
                    std::size_t offset = 0;
                    while (offset < samps_per_ch &&
                           runner_raw->active.load(std::memory_order_acquire)) {
                        const std::size_t chunk = std::min(kChunkSamples, samps_per_ch - offset);
                        for (std::size_t c = 0; c < num_tx_chs; ++c) {
                            ch_ptrs[c] =
                                static_cast<const void*>(scaled_tx.data() + c * samps_per_ch + offset);
                        }
                        const std::size_t sent = tx_stream->send(ch_ptrs, chunk, md, 0.2);
                        if (sent == 0) {
                            if (runner_raw->active.load(std::memory_order_acquire)) {
                                AsyncLogger::global().log(
                                    LogLevel::Error, "UHD_TX",
                                    "UHD TX send timed out (0 samples sent); stopping stream");
                                tx_failed = true;
                            }
                            break;
                        }
                        md.start_of_burst = false;
                        offset += sent;
                    }
                    if (tx_failed || (repeat_count > 0 && ++loops >= repeat_count)) break;
                }

                // Always send clean EOB packet so DAC/PA output mutes immediately upon stop.
                for (std::size_t c = 0; c < num_tx_chs; ++c) {
                    ch_ptrs[c] = static_cast<const void*>(scaled_tx.data() + c * samps_per_ch);
                }
                md.start_of_burst = false;
                md.end_of_burst = true;
                (void)tx_stream->send(ch_ptrs, 0, md, 0.1);
            } catch (const std::exception& ex) {
                AsyncLogger::global().log(LogLevel::Error, "UHD_TX", ex.what());
            } catch (...) {
                AsyncLogger::global().log(LogLevel::Error, "UHD_TX", "Unknown UHD TX thread exception");
            }
            runner_raw->active.store(false, std::memory_order_release);
        });
        impl_->tx_runners.push_back(std::move(runner));
        return {};
    } catch (const std::exception& ex) {
        return make_error(ErrorCode::HardwareIoError,
                          std::string("Failed to start UHD TX worker: ") + ex.what());
    }
}

Result<void> UhdRfDevice::stop_tx() {
    std::vector<std::unique_ptr<Impl::TxRunner>> to_stop;
    {
        std::lock_guard<std::mutex> ctrl_lock(impl_->tx_ctrl_mu);
        for (auto& ep : impl_->ch_stop_epoch) {
            ++ep;
        }
        to_stop = impl_->extract_overlapping_locked({});
    }
    Impl::stop_runners(to_stop);
    return {};
}

Result<void> UhdRfDevice::stop_tx_channels(std::span<const std::size_t> channels) {
    std::vector<std::unique_ptr<Impl::TxRunner>> to_stop;
    {
        std::lock_guard<std::mutex> ctrl_lock(impl_->tx_ctrl_mu);
        if (channels.empty()) {
            for (auto& ep : impl_->ch_stop_epoch) {
                ++ep;
            }
        } else {
            for (std::size_t ch : channels) {
                if (ch < impl_->ch_stop_epoch.size()) {
                    ++impl_->ch_stop_epoch[ch];
                }
            }
        }
        to_stop = impl_->extract_overlapping_locked(channels);
    }
    Impl::stop_runners(to_stop);
    return {};
}

bool UhdRfDevice::is_tx_active() const noexcept {
    std::lock_guard<std::mutex> ctrl_lock(impl_->tx_ctrl_mu);
    for (const auto& r : impl_->tx_runners) {
        if (r->active.load(std::memory_order_acquire)) {
            return true;
        }
    }
    return false;
}

bool UhdRfDevice::is_tx_active_on_channels(
    std::span<const std::size_t> channels) const noexcept {
    if (channels.empty()) {
        return is_tx_active();
    }
    std::lock_guard<std::mutex> ctrl_lock(impl_->tx_ctrl_mu);
    for (const auto& r : impl_->tx_runners) {
        if (r->active.load(std::memory_order_acquire) &&
            Impl::channels_overlap(r->channels, channels)) {
            return true;
        }
    }
    return false;
}

} // namespace astrolabe::hal
