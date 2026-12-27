#include "uhd_rf_internal.hpp"

#include <astrolabe/core/async_logger.hpp>
#include <astrolabe/dsp/rational_resampler.hpp>
#include <astrolabe/dsp/simd_ops.hpp>

#include <uhd/stream.hpp>
#include <uhd/types/metadata.hpp>
#include <uhd/types/tune_request.hpp>

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <memory>
#include <mutex>
#include <span>
#include <string>
#include <thread>
#include <utility>
#include <vector>

namespace astrolabe::hal {

using detail::UhdRfDeviceImpl;

namespace {

[[nodiscard]] Result<void> validate_uhd_tx_request(
    const HardwareCapabilities& caps,
    const std::shared_ptr<const IdealBasebandWaveform>& waveform,
    const VsgConfig& cfg) {
    return validate_common_vsg_config(caps, waveform, cfg, /*check_sample_rate=*/true);
}

[[nodiscard]] std::pair<float, double> compute_tx_digital_backoff(
    const IdealBasebandWaveform& waveform) noexcept {
    const float peak_mag =
        static_cast<float>(std::sqrt(dsp::compute_power_stats_mw(waveform.samples).peak_mw));
    const float dig_backoff_lin = 0.85f / std::max(1.0f, peak_mag);
    const double dig_backoff_db = -20.0 * std::log10(static_cast<double>(dig_backoff_lin));
    return {dig_backoff_lin, dig_backoff_db};
}

[[nodiscard]] Result<IdealBasebandWaveform> resample_tx_waveform_if_coerced(
    const IdealBasebandWaveform& waveform,
    double actual_tx_rate_hz) {
    const double req_rate_hz = waveform.sample_rate_hz;
    if (!std::isfinite(actual_tx_rate_hz) || actual_tx_rate_hz <= 0.0 ||
        (std::abs(actual_tx_rate_hz - req_rate_hz) / req_rate_hz <= 1e-6)) {
        return waveform;
    }
    const std::size_t wf_ch = std::max<std::size_t>(1, waveform.num_channels);
    const std::size_t in_per_ch = waveform.samples.size() / wf_ch;
    IdealBasebandWaveform out = waveform;
    out.sample_rate_hz = actual_tx_rate_hz;
    out.samples.clear();

    for (std::size_t c = 0; c < wf_ch; ++c) {
        const std::span<const ComplexF> src_span(waveform.samples.data() + c * in_per_ch, in_per_ch);
        auto resamp = dsp::resample_iq(src_span, req_rate_hz, actual_tx_rate_hz);
        if (!resamp) {
            return std::unexpected(resamp.error());
        }
        if (resamp->empty()) {
            return make_error(ErrorCode::InvalidArgument, "Resampled UHD TX waveform is empty");
        }
        if (c == 0) {
            out.samples.reserve(wf_ch * resamp->size());
        }
        out.samples.insert(out.samples.end(), resamp->begin(), resamp->end());
    }
    return out;
}

[[nodiscard]] std::vector<ComplexF> prescale_tx_buffer(
    const IdealBasebandWaveform& waveform,
    std::size_t wf_ch,
    std::size_t samps_per_ch,
    const std::vector<float>& ch_dig_scale,
    const std::vector<detail::UhdChTxIqCal>& ch_tx_iq) {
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
        // Note: On physical direct-conversion SDRs, analog mixer DC leakage sits between the DAC
        // and the RF VGA (whose gain increases by dig_backoff_db as sc decreases), so tx_dc stays
        // in DAC full-scale fc32 coordinates rather than scaling down with sc.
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

struct ConfiguredUhdTxStream {
    uhd::tx_streamer::sptr stream;
    double actual_tx_rate_hz{0.0};
    double analog_tx_bw_hz{0.0};
};

struct UhdTxRunnerTiming {
    double tuned_freq_hz{0.0};
    double req_sample_rate_hz{0.0};
    double actual_sample_rate_hz{0.0};
    double est_analog_bw_hz{0.0};
    double actual_analog_bw_hz{0.0};
    bool has_start_time{false};
    uhd::time_spec_t start_time{};
};

[[nodiscard]] Result<void> stamp_uhd_mimo_tx_start_time(UhdRfDeviceImpl& impl,
                                                        std::size_t num_tx_chs,
                                                        UhdTxRunnerTiming& timing) {
    if (num_tx_chs <= 1) {
        return {};
    }
    try {
        // Stamp timed MIMO SOB after CPU resampling/prescaling so FPGA never drops late bursts.
        std::lock_guard<std::mutex> lock(impl.hw_mu);
        timing.has_start_time = true;
        timing.start_time = impl.usrp->get_time_now() + uhd::time_spec_t(0.05);
        return {};
    } catch (const std::exception& ex) {
        return make_error(ErrorCode::HardwareIoError,
                          std::string("Failed to read UHD device time for MIMO TX: ") + ex.what());
    }
}

[[nodiscard]] Result<ConfiguredUhdTxStream> configure_uhd_tx_hardware(
    UhdRfDeviceImpl& impl,
    const IdealBasebandWaveform& waveform,
    const std::vector<std::size_t>& tx_chs,
    const detail::UhdTxGainPlan& plan,
    double tuned_tx_freq_hz,
    double tx_bw_hz,
    float dig_backoff_lin,
    std::vector<float>& ch_dig_scale) {
    try {
        std::lock_guard<std::mutex> lock(impl.hw_mu);
        ConfiguredUhdTxStream out;
        out.actual_tx_rate_hz = waveform.sample_rate_hz;
        for (std::size_t c = 0; c < tx_chs.size(); ++c) {
            const std::size_t ch = tx_chs[c];
            const double target_tx_gain_db = plan.target_tx_gains_db[c];
            const double clamped_tx_gain_db = std::clamp(
                target_tx_gain_db, impl.caps.tx_min_gain_db, impl.caps.tx_max_gain_db);
            impl.usrp->set_tx_rate(waveform.sample_rate_hz, ch);
            for (auto& st : impl.rx_tuned_state) {
                st.valid = false; // Shared-clock RFICs (e.g. AD9361 B200) couple TX/RX master clock
            }
            const double actual_tx_rate_hz = impl.usrp->get_tx_rate(ch);
            if (c == 0 && std::isfinite(actual_tx_rate_hz) && actual_tx_rate_hz > 0.0) {
                out.actual_tx_rate_hz = actual_tx_rate_hz;
            }
            const double tx_lo_off_hz =
                compute_uhd_auto_lo_offset_hz(impl.caps, out.actual_tx_rate_hz, tx_bw_hz);
            out.analog_tx_bw_hz = std::min(impl.caps.max_instantaneous_bw_hz,
                                           tx_bw_hz + 2.0 * std::abs(tx_lo_off_hz));
            impl.usrp->set_tx_freq(uhd::tune_request_t(tuned_tx_freq_hz, tx_lo_off_hz), ch);
            impl.usrp->set_tx_bandwidth(out.analog_tx_bw_hz, ch);
            impl.usrp->set_tx_gain(clamped_tx_gain_db, ch);
            const double actual_tx_gain_db = impl.usrp->get_tx_gain(ch);
            const double resid_db = std::clamp(target_tx_gain_db - actual_tx_gain_db, -60.0, 1.2);
            ch_dig_scale[c] =
                dig_backoff_lin * static_cast<float>(std::pow(10.0, resid_db / 20.0));
        }
        uhd::stream_args_t args("fc32", "sc16");
        args.channels = tx_chs;
        out.stream = impl.usrp->get_tx_stream(args);
        return out;
    } catch (const std::exception& ex) {
        return make_error(ErrorCode::HardwareIoError,
                          std::string("Failed to configure UHD TX stream: ") + ex.what());
    }
}

[[nodiscard]] bool send_uhd_tx_pass(std::atomic<bool>& active,
                                    const uhd::tx_streamer::sptr& tx_stream,
                                    const std::vector<ComplexF>& scaled_tx,
                                    std::size_t num_tx_chs,
                                    std::size_t samps_per_ch,
                                    std::vector<const void*>& ch_ptrs,
                                    uhd::tx_metadata_t& md) {
    constexpr std::size_t kChunkSamples = 4096;
    std::size_t offset = 0;
    while (offset < samps_per_ch && active.load(std::memory_order_acquire)) {
        const std::size_t chunk = std::min(kChunkSamples, samps_per_ch - offset);
        for (std::size_t c = 0; c < num_tx_chs; ++c) {
            ch_ptrs[c] = static_cast<const void*>(scaled_tx.data() + c * samps_per_ch + offset);
        }
        const std::size_t sent = tx_stream->send(ch_ptrs, chunk, md, 0.2);
        if (sent == 0) {
            if (active.load(std::memory_order_acquire)) {
                AsyncLogger::global().log(
                    LogLevel::Error, "UHD_TX",
                    "UHD TX send timed out (0 samples sent); stopping stream");
                return false;
            }
            break;
        }
        md.start_of_burst = false;
        md.has_time_spec = false;
        offset += sent;
    }
    return true;
}

void run_uhd_tx_stream_loop(std::atomic<bool>& active,
                            const uhd::tx_streamer::sptr& tx_stream,
                            const std::vector<ComplexF>& scaled_tx,
                            std::size_t num_tx_chs,
                            std::size_t samps_per_ch,
                            std::uint64_t repeat_count,
                            bool has_start_time,
                            uhd::time_spec_t start_time) noexcept {
    try {
        std::vector<const void*> ch_ptrs(num_tx_chs);
        uhd::tx_metadata_t md;
        md.start_of_burst = true;
        md.end_of_burst = false;
        md.has_time_spec = has_start_time;
        md.time_spec = start_time;

        std::uint64_t loops = 0;
        while (active.load(std::memory_order_acquire)) {
            if (!send_uhd_tx_pass(active, tx_stream, scaled_tx, num_tx_chs, samps_per_ch, ch_ptrs,
                                  md)) {
                break;
            }
            if (repeat_count > 0 && ++loops >= repeat_count) break;
        }

        // Always send clean EOB packet so DAC/PA output mutes immediately upon stop.
        for (std::size_t c = 0; c < num_tx_chs; ++c) {
            ch_ptrs[c] = static_cast<const void*>(scaled_tx.data() + c * samps_per_ch);
        }
        md.start_of_burst = false;
        md.has_time_spec = false;
        md.end_of_burst = true;
        (void)tx_stream->send(ch_ptrs, 0, md, 0.1);
    } catch (const std::exception& ex) {
        AsyncLogger::global().log(LogLevel::Error, "UHD_TX", ex.what());
    } catch (...) {
        AsyncLogger::global().log(LogLevel::Error, "UHD_TX", "Unknown UHD TX thread exception");
    }
    active.store(false, std::memory_order_release);
}

[[nodiscard]] Result<void> spawn_uhd_tx_runner(UhdRfDeviceImpl& impl,
                                               const std::vector<std::size_t>& tx_chs,
                                               const std::vector<std::uint64_t>& start_epochs,
                                               const UhdTxRunnerTiming& timing,
                                               uhd::tx_streamer::sptr tx_stream,
                                               std::vector<ComplexF> scaled_tx,
                                               std::size_t eff_samps_per_ch,
                                               std::uint64_t repeat_count) {
    try {
        auto runner = std::make_unique<UhdRfDeviceImpl::TxRunner>();
        runner->channels = tx_chs;
        runner->tuned_freq_hz = timing.tuned_freq_hz;
        runner->req_sample_rate_hz = timing.req_sample_rate_hz;
        runner->actual_sample_rate_hz = timing.actual_sample_rate_hz;
        runner->est_analog_bw_hz = timing.est_analog_bw_hz;
        runner->actual_analog_bw_hz = timing.actual_analog_bw_hz;
        runner->active.store(true, std::memory_order_release);
        auto* runner_raw = runner.get();

        std::lock_guard<std::mutex> ctrl_lock(impl.tx_ctrl_mu);
        for (std::size_t c = 0; c < tx_chs.size(); ++c) {
            if (tx_chs[c] < impl.ch_stop_epoch.size() &&
                impl.ch_stop_epoch[tx_chs[c]] != start_epochs[c]) {
                return {};
            }
        }
        impl.tx_runners.reserve(impl.tx_runners.size() + 1);
        runner->worker = std::thread([runner_raw, tx_stream = std::move(tx_stream),
                                      scaled_tx = std::move(scaled_tx),
                                      num_tx_chs = tx_chs.size(), eff_samps_per_ch, repeat_count,
                                      has_start_time = timing.has_start_time,
                                      start_time = timing.start_time]() {
            run_uhd_tx_stream_loop(runner_raw->active, tx_stream, scaled_tx, num_tx_chs,
                                   eff_samps_per_ch, repeat_count, has_start_time, start_time);
        });
        impl.tx_runners.push_back(std::move(runner));
        return {};
    } catch (const std::exception& ex) {
        return make_error(ErrorCode::HardwareIoError,
                          std::string("Failed to start UHD TX worker: ") + ex.what());
    }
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
    if (waveform->samples.size() / wf_ch == 0) {
        return make_error(ErrorCode::InvalidArgument, "Zero samples per TX channel");
    }
    const auto tx_chs = resolve_hal_tx_channels(impl_->caps, cfg, wf_ch);
    const auto [dig_backoff_lin, dig_backoff_db] = compute_tx_digital_backoff(*waveform);

    auto plan_res = compute_uhd_tx_gain_and_iq_plan(impl_->caps, impl_->active_cal, cfg, tx_chs,
                                                    dig_backoff_db);
    if (!plan_res) {
        return std::unexpected(plan_res.error());
    }

    const double ppm_scale = 1.0 + plan_res->tx_freq_ppm * 1e-6;
    const double tuned_tx_freq_hz =
        (ppm_scale > 0.5) ? (cfg.center_freq_hz / ppm_scale) : cfg.center_freq_hz;
    const double tx_bw_hz = std::max(
        1e6, waveform->occupied_bw_hz > 0.0 ? waveform->occupied_bw_hz : waveform->sample_rate_hz);
    const double est_lo_off_hz =
        compute_uhd_auto_lo_offset_hz(impl_->caps, waveform->sample_rate_hz, tx_bw_hz);
    const double est_analog_bw_hz =
        std::min(impl_->caps.max_instantaneous_bw_hz, tx_bw_hz + 2.0 * std::abs(est_lo_off_hz));

    std::lock_guard<std::mutex> start_lock(impl_->tx_start_mu);
    auto epochs_res = impl_->prepare_tx_start_channels(
        tx_chs, tuned_tx_freq_hz, waveform->sample_rate_hz, est_analog_bw_hz);
    if (!epochs_res) {
        return std::unexpected(epochs_res.error());
    }

    std::vector<float> ch_dig_scale(tx_chs.size(), dig_backoff_lin);
    auto hw_res = configure_uhd_tx_hardware(*impl_, *waveform, tx_chs, *plan_res, tuned_tx_freq_hz,
                                            tx_bw_hz, dig_backoff_lin, ch_dig_scale);
    if (!hw_res) {
        return std::unexpected(hw_res.error());
    }
    auto eff_wf_res = resample_tx_waveform_if_coerced(*waveform, hw_res->actual_tx_rate_hz);
    if (!eff_wf_res) {
        return std::unexpected(eff_wf_res.error());
    }

    const std::size_t eff_samps_per_ch = eff_wf_res->samples.size() / wf_ch;
    auto scaled_tx =
        prescale_tx_buffer(*eff_wf_res, wf_ch, eff_samps_per_ch, ch_dig_scale, plan_res->ch_tx_iq);
    UhdTxRunnerTiming timing{
        tuned_tx_freq_hz, waveform->sample_rate_hz, hw_res->actual_tx_rate_hz,
        est_analog_bw_hz, hw_res->analog_tx_bw_hz, false, uhd::time_spec_t{},
    };
    if (auto st = stamp_uhd_mimo_tx_start_time(*impl_, tx_chs.size(), timing); !st) {
        return std::unexpected(st.error());
    }
    return spawn_uhd_tx_runner(*impl_, tx_chs, *epochs_res, timing, std::move(hw_res->stream),
                               std::move(scaled_tx), eff_samps_per_ch, cfg.repeat_count);
}

Result<void> UhdRfDevice::stop_tx() { return stop_tx_channels({}); }

Result<void> UhdRfDevice::stop_tx_channels(std::span<const std::size_t> channels) {
    std::vector<std::unique_ptr<UhdRfDeviceImpl::TxRunner>> to_stop;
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
    impl_->teardown_extracted_runners(to_stop);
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
            UhdRfDeviceImpl::channels_overlap(r->channels, channels)) {
            return true;
        }
    }
    return false;
}

} // namespace astrolabe::hal
