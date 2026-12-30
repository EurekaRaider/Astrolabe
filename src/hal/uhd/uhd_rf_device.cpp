#include "uhd_rf_internal.hpp"

#include <astrolabe/dsp/simd_ops.hpp>

#include <uhd/stream.hpp>
#include <uhd/types/metadata.hpp>
#include <uhd/types/stream_cmd.hpp>
#include <uhd/types/time_spec.hpp>
#include <uhd/types/tune_request.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <memory>
#include <mutex>
#include <numbers>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace astrolabe::hal {

using detail::UhdCalibrationSnapshot;
using detail::UhdHardwareCalibrator;
using detail::UhdRfDeviceImpl;

namespace {

[[nodiscard]] float channel_fs_amp_sqrt_mw(const HardwareCapabilities& caps,
                                           double ch_gain_db,
                                           double& min_adc_fs_dbm) noexcept {
    const double linear_0dbfs_dbm = caps.rx_zero_dbfs_gain_db - ch_gain_db;
    min_adc_fs_dbm = std::min(min_adc_fs_dbm, linear_0dbfs_dbm);
    return static_cast<float>(std::pow(10.0, linear_0dbfs_dbm / 20.0));
}

[[nodiscard]] bool channel_exceeds_fc32_clip(std::span<const ComplexF> ch_iq) noexcept {
    const auto* fp = reinterpret_cast<const float*>(ch_iq.data());
    const std::size_t n_floats = ch_iq.size() * 2;
    constexpr std::size_t kChunk = 2048;
    for (std::size_t off = 0; off < n_floats; off += kChunk) {
        const std::size_t end = std::min(n_floats, off + kChunk);
        float chunk_max = 0.0f;
        for (std::size_t k = off; k < end; ++k) {
            chunk_max = std::max(chunk_max, std::abs(fp[k]));
        }
        if (chunk_max >= 0.999f) return true;
    }
    return false;
}

void detect_raw_fc32_saturation(const HardwareCapabilities& caps,
                                CalibratedIqBurst& burst,
                                std::vector<float>& ch_fs_amp) {
    const std::size_t num_ch = burst.meta.num_channels;
    burst.meta.channel_saturated.assign(num_ch, 0u);
    ch_fs_amp.resize(num_ch, 1.0f);
    double min_adc_fs_dbm = caps.rx_max_peak_input_dbm;

    for (std::size_t c = 0; c < num_ch; ++c) {
        ch_fs_amp[c] =
            channel_fs_amp_sqrt_mw(caps, burst.meta.channel_hw_gains_db[c], min_adc_fs_dbm);
        if (channel_exceeds_fc32_clip(burst.channel_view(c))) {
            burst.meta.channel_saturated[c] = 1u;
            burst.meta.is_saturated = true;
        }
    }
    burst.meta.adc_full_scale_dbm = min_adc_fs_dbm;
}

void invalidate_rx_sibling_if_diff(std::vector<UhdRfDeviceImpl::TunedRxChannelState>& states,
                                   std::size_t ch,
                                   double sibling_val,
                                   double target_val) noexcept {
    const std::size_t sib = ch ^ 1u;
    if (sib < states.size() && states[sib].valid && std::abs(sibling_val - target_val) > 1e-3) {
        states[sib].valid = false;
    }
}

[[nodiscard]] bool tune_rx_channel_cached_locked(
    uhd::usrp::multi_usrp& usrp,
    const HardwareCapabilities& caps,
    std::vector<UhdRfDeviceImpl::TunedRxChannelState>& states,
    std::size_t ch,
    const VsaConfig& cfg,
    double req_rx_gain_db) {
    auto& st = states[ch];
    const std::size_t sib = ch ^ 1u;
    const bool has_sib = sib < states.size();
    const bool was_valid = st.valid;
    st.valid = false;
    if (!was_valid || std::abs(st.req_rate_hz - cfg.sample_rate_hz) > 1e-3) {
        if (has_sib) invalidate_rx_sibling_if_diff(states, ch, states[sib].req_rate_hz, cfg.sample_rate_hz);
        usrp.set_rx_rate(cfg.sample_rate_hz, ch);
        st.req_rate_hz = cfg.sample_rate_hz;
        st.actual_rate_hz = usrp.get_rx_rate(ch);
    }
    const double eff_rate_hz = (st.actual_rate_hz > 0.0) ? st.actual_rate_hz : cfg.sample_rate_hz;
    const double rx_lo_off_hz = compute_uhd_auto_lo_offset_hz(caps, eff_rate_hz, cfg.bandwidth_hz);
    const double analog_rx_bw_hz =
        std::min(caps.max_instantaneous_bw_hz, cfg.bandwidth_hz + 2.0 * std::abs(rx_lo_off_hz));

    bool lo_retuned = false;
    if (!was_valid || std::abs(st.center_freq_hz - cfg.center_freq_hz) > 1e-3 ||
        std::abs(st.lo_offset_hz - rx_lo_off_hz) > 1e-3) {
        if (has_sib) {
            invalidate_rx_sibling_if_diff(states, ch, states[sib].center_freq_hz, cfg.center_freq_hz);
            invalidate_rx_sibling_if_diff(states, ch, states[sib].lo_offset_hz, rx_lo_off_hz);
        }
        usrp.set_rx_freq(uhd::tune_request_t(cfg.center_freq_hz, rx_lo_off_hz), ch);
        st.center_freq_hz = cfg.center_freq_hz;
        st.lo_offset_hz = rx_lo_off_hz;
        lo_retuned = true;
    }
    if (!was_valid || std::abs(st.analog_bw_hz - analog_rx_bw_hz) > 1e-3) {
        if (has_sib) invalidate_rx_sibling_if_diff(states, ch, states[sib].analog_bw_hz, analog_rx_bw_hz);
        usrp.set_rx_bandwidth(analog_rx_bw_hz, ch);
        st.analog_bw_hz = analog_rx_bw_hz;
    }
    if (!was_valid || std::abs(st.req_gain_db - req_rx_gain_db) > 1e-4) {
        usrp.set_rx_gain(req_rx_gain_db, ch);
        st.req_gain_db = req_rx_gain_db;
        st.actual_gain_db = usrp.get_rx_gain(ch);
    }
    st.valid = true;
    return lo_retuned;
}

[[nodiscard]] Result<uhd::rx_streamer::sptr> prepare_rx_burst_locked(UhdRfDeviceImpl& impl,
                                                                     const VsaConfig& cfg,
                                                                     double req_rx_gain_db,
                                                                     std::size_t& n_samp_out,
                                                                     CalibratedIqBurst& burst) {
    const std::size_t num_ch = cfg.channels.size();
    burst.meta.channel_hw_gains_db.resize(num_ch, req_rx_gain_db);
    bool any_lo_retuned = false;
    for (std::size_t c = 0; c < num_ch; ++c) {
        const std::size_t ch = cfg.channels[c];
        if (tune_rx_channel_cached_locked(*impl.usrp, impl.caps, impl.rx_tuned_state, ch, cfg,
                                          req_rx_gain_db)) {
            any_lo_retuned = true;
        }
        burst.meta.channel_hw_gains_db[c] = impl.rx_tuned_state[ch].actual_gain_db;
    }
    const double actual_rate_hz = impl.rx_tuned_state[cfg.channels[0]].actual_rate_hz;
    if (!std::isfinite(actual_rate_hz) || actual_rate_hz <= 0.0) {
        return make_error(ErrorCode::HardwareIoError,
                          "UHD reported invalid coerced RX sample rate");
    }
    // Size burst from coerced actual_rate_hz so hardware decimation coercion never truncates frames.
    n_samp_out = static_cast<std::size_t>(
        std::clamp<double>(std::round(actual_rate_hz * cfg.capture_time_s), 64.0, 67108864.0));
    burst.meta.sample_rate_hz = actual_rate_hz;
    burst.meta.samples_per_channel = n_samp_out;
    burst.meta.hw_gain_db = burst.meta.channel_hw_gains_db[0];
    burst.samples.resize(num_ch * n_samp_out);

    if (!impl.cached_rx_stream || impl.cached_rx_channels != cfg.channels) {
        // Release previous RFNoC streamer before reconnecting overlapping radio ports.
        impl.cached_rx_stream.reset();
        impl.cached_rx_channels.clear();
        uhd::stream_args_t stream_args("fc32", "sc16");
        stream_args.channels = cfg.channels;
        impl.cached_rx_stream = impl.usrp->get_rx_stream(stream_args);
        impl.cached_rx_channels = cfg.channels;
    }

    uhd::stream_cmd_t cmd(uhd::stream_cmd_t::STREAM_MODE_NUM_SAMPS_AND_DONE);
    cmd.num_samps = n_samp_out;
    cmd.stream_now = (num_ch == 1 && !any_lo_retuned);
    if (!cmd.stream_now) {
        const double settle_s = (num_ch > 1) ? 0.05 : 0.005;
        cmd.time_spec = impl.usrp->get_time_now() + uhd::time_spec_t(settle_s);
    }
    impl.cached_rx_stream->issue_stream_cmd(cmd);
    return impl.cached_rx_stream;
}

[[nodiscard]] Result<void> receive_rx_burst_samples(const uhd::rx_streamer::sptr& rx_stream,
                                                    CalibratedIqBurst& burst,
                                                    std::size_t num_ch,
                                                    std::size_t n_samp,
                                                    double actual_rate_hz) {
    std::size_t received = 0;
    uhd::rx_metadata_t md;
    std::vector<void*> ptrs(num_ch);
    const double burst_s =
        (actual_rate_hz > 0.0) ? (static_cast<double>(n_samp) / actual_rate_hz) : 0.0;
    const double recv_timeout_s = std::max(2.0, burst_s + 1.0);
    try {
        while (received < n_samp) {
            for (std::size_t c = 0; c < num_ch; ++c) {
                ptrs[c] = static_cast<void*>(burst.samples.data() + c * n_samp + received);
            }
            const std::size_t got =
                rx_stream->recv(ptrs, n_samp - received, md, recv_timeout_s, /*one_packet=*/true);
            if (md.error_code != uhd::rx_metadata_t::ERROR_CODE_NONE) {
                abort_and_drain_rx_stream(rx_stream, num_ch);
                return make_error(ErrorCode::HardwareIoError, "UHD RX error: " + md.strerror());
            }
            if (got == 0) {
                abort_and_drain_rx_stream(rx_stream, num_ch);
                return make_error(ErrorCode::HardwareIoError,
                                  "UHD RX recv returned 0 samples without completing burst");
            }
            received += got;
        }
        return {};
    } catch (const std::exception& ex) {
        abort_and_drain_rx_stream(rx_stream, num_ch);
        return make_error(ErrorCode::HardwareIoError,
                          std::string("UHD RX recv exception: ") + ex.what());
    }
}

[[nodiscard]] Result<CalibratedIqBurst> capture_raw_fc32_burst(const UhdRfDevice& dev,
                                                               UhdRfDeviceImpl& impl,
                                                               const VsaConfig& cfg,
                                                               std::vector<float>& ch_fs_amp) {
    if (auto v = dev.validate_vsa_config(cfg); !v) {
        return std::unexpected(v.error());
    }
    try {
        const std::size_t num_ch = cfg.channels.size();
        const double req_rx_gain_db = cfg.hw_gain_override_db
                                          ? *cfg.hw_gain_override_db
                                          : dev.nominal_rx_gain_db(cfg.ref_level_dbm);

        CalibratedIqBurst burst;
        burst.meta.center_freq_hz = cfg.center_freq_hz;
        burst.meta.bandwidth_hz = cfg.bandwidth_hz;
        burst.meta.num_channels = num_ch;
        burst.meta.timestamp_ns = static_cast<std::uint64_t>(
            std::chrono::duration_cast<std::chrono::nanoseconds>(
                std::chrono::steady_clock::now().time_since_epoch())
                .count());
        burst.meta.noise_floor_dbm_hz = -174.0 + impl.caps.rx_noise_figure_db;

        std::lock_guard<std::mutex> rx_lock(impl.rx_stream_mu);
        uhd::rx_streamer::sptr rx_stream;
        std::size_t n_samp = 0;
        {
            std::lock_guard<std::mutex> lock(impl.hw_mu);
            auto prep = prepare_rx_burst_locked(impl, cfg, req_rx_gain_db, n_samp, burst);
            if (!prep) return std::unexpected(prep.error());
            rx_stream = std::move(*prep);
        }

        // Perform blocking UHD sample receive OUTSIDE hw_mu so concurrent TX setup/stop never waits.
        if (auto rx_ok = receive_rx_burst_samples(rx_stream, burst, num_ch, n_samp,
                                                  burst.meta.sample_rate_hz);
            !rx_ok) {
            std::lock_guard<std::mutex> lock(impl.hw_mu);
            impl.cached_rx_stream.reset();
            impl.cached_rx_channels.clear();
            return std::unexpected(rx_ok.error());
        }
        detect_raw_fc32_saturation(impl.caps, burst, ch_fs_amp);
        return burst;
    } catch (const std::exception& ex) {
        return make_error(ErrorCode::HardwareIoError,
                          std::string("UHD capture exception: ") + ex.what());
    }
}

} // namespace

UhdRfDevice::UhdRfDevice(std::unique_ptr<UhdRfDeviceImpl> impl) : impl_(std::move(impl)) {}

UhdRfDevice::~UhdRfDevice() {
    (void)stop_tx();
    std::lock_guard<std::mutex> rx_lock(impl_->rx_stream_mu);
    std::lock_guard<std::mutex> hw_lock(impl_->hw_mu);
    impl_->cached_rx_stream.reset();
}

Result<std::unique_ptr<UhdRfDevice>> UhdRfDevice::open(const std::string& uhd_args) {
    try {
        auto impl = std::make_unique<UhdRfDeviceImpl>();
        impl->usrp = uhd::usrp::multi_usrp::make(uhd_args);
        if (auto ok = init_uhd_device_capabilities(*impl->usrp, impl->caps); !ok) {
            return std::unexpected(ok.error());
        }
        impl->ch_stop_epoch.assign(impl->caps.num_tx_channels, 0);
        impl->ch_stopping_count.assign(impl->caps.num_tx_channels, 0);
        impl->rx_tuned_state.assign(impl->caps.num_rx_channels,
                                    UhdRfDeviceImpl::TunedRxChannelState{});
        impl->calibrator = std::make_unique<UhdHardwareCalibrator>(impl->caps.backend_type);
        impl->active_cal.publish(impl->calibrator->make_default_snapshot({}));
        return std::unique_ptr<UhdRfDevice>(new UhdRfDevice(std::move(impl)));
    } catch (const std::exception& ex) {
        return make_error(ErrorCode::HardwareIoError,
                          std::string("Failed to open UHD USRP: ") + ex.what());
    }
}

const HardwareCapabilities& UhdRfDevice::capabilities() const noexcept { return impl_->caps; }
IHardwareCalibrator& UhdRfDevice::calibrator() noexcept { return *impl_->calibrator; }

void UhdRfDevice::publish_calibration_snapshot(
    std::unique_ptr<const ICalibrationSnapshot> snapshot) {
    impl_->active_cal.publish(std::move(snapshot));
}

std::uint64_t UhdRfDevice::active_calibration_version() const noexcept {
    auto g = impl_->active_cal.acquire();
    return g ? g->version() : 0;
}

std::string UhdRfDevice::active_calibration_summary() const {
    auto g = impl_->active_cal.acquire();
    return g ? g->summary() : "uncalibrated";
}

double UhdRfDevice::lookup_fixture_loss_db(double freq_hz,
                                           std::size_t channel,
                                           RfDirection dir,
                                           std::string_view fixture_id) const {
    auto g = impl_->active_cal.acquire();
    return g ? g->lookup_fixture_loss_db(freq_hz, channel, dir, fixture_id) : 0.0;
}

double UhdRfDevice::lookup_port_fixture_loss_db(double freq_hz,
                                                std::string_view port_id,
                                                std::string_view fixture_id) const {
    auto g = impl_->active_cal.acquire();
    return g ? g->lookup_port_fixture_loss_db(freq_hz, port_id, fixture_id) : 0.0;
}

double UhdRfDevice::lookup_rx_cal_offset_db(double freq_hz,
                                            double gain_db,
                                            std::size_t channel) const {
    auto cal_guard = impl_->active_cal.acquire();
    const auto* ucal =
        cal_guard ? dynamic_cast<const UhdCalibrationSnapshot*>(cal_guard.get()) : nullptr;
    return ucal ? ucal->lookup_rx_offset_db(freq_hz, gain_db, channel) : 0.0;
}

Result<void> UhdRfDevice::validate_vsa_config(const VsaConfig& cfg) const {
    return validate_common_vsa_config(impl_->caps, cfg);
}

std::optional<double> UhdRfDevice::calibrated_max_rx_gain_db(double freq_hz,
                                                             std::size_t channel) const noexcept {
    auto cal_guard = impl_->active_cal.acquire();
    const auto* ucal =
        cal_guard ? dynamic_cast<const UhdCalibrationSnapshot*>(cal_guard.get()) : nullptr;
    return ucal ? ucal->rx_ceiling_index.lookup(freq_hz, channel) : std::nullopt;
}

double UhdRfDevice::nominal_tx_gain_db(double power_dbm) const noexcept {
    // Account for the 0.85 full-scale DAC backoff applied to unit-RMS CW during CAL:VSG:CW.
    const double cw_backoff_db = -20.0 * std::log10(0.85);
    return std::clamp(impl_->caps.tx_zero_dbm_gain_db + power_dbm + cw_backoff_db,
                      impl_->caps.tx_min_gain_db, impl_->caps.tx_max_gain_db);
}

double UhdRfDevice::nominal_tx_power_dbm_for_gain(double gain_db) const noexcept {
    const double cw_backoff_db = -20.0 * std::log10(0.85);
    return gain_db - impl_->caps.tx_zero_dbm_gain_db - cw_backoff_db;
}

Result<CalibratedIqBurst> UhdRfDevice::capture_raw_uncalibrated_burst(const VsaConfig& cfg) {
    std::vector<float> ch_fs_amp;
    auto burst_res = capture_raw_fc32_burst(*this, *impl_, cfg, ch_fs_amp);
    if (!burst_res) {
        return std::unexpected(burst_res.error());
    }
    for (std::size_t c = 0; c < burst_res->meta.num_channels; ++c) {
        const float fs_amp = ch_fs_amp[c];
        for (auto& s : burst_res->channel_mutable_view(c)) {
            s *= fs_amp;
        }
    }
    return burst_res;
}

Result<CalibratedIqBurst> UhdRfDevice::capture_calibrated_burst(const VsaConfig& cfg) {
    std::vector<float> ch_fs_amp;
    auto burst_res = capture_raw_fc32_burst(*this, *impl_, cfg, ch_fs_amp);
    if (!burst_res) {
        return std::unexpected(burst_res.error());
    }
    auto burst = std::move(*burst_res);
    const std::size_t num_ch = burst.meta.num_channels;
    const double rx_gain_db = burst.meta.hw_gain_db;

    auto cal_guard = impl_->active_cal.acquire();
    const auto* ucal =
        cal_guard ? dynamic_cast<const UhdCalibrationSnapshot*>(cal_guard.get()) : nullptr;
    const double dphi_rad =
        (ucal && std::abs(ucal->freq_ppm) > 1e-12)
            ? (2.0 * std::numbers::pi * (cfg.center_freq_hz * ucal->freq_ppm * 1e-6) /
               burst.meta.sample_rate_hz)
            : 0.0;
    if (ucal) {
        burst.meta.calibration_version = ucal->version();
    }

    // Fold raw fc32 -> sqrt(mW) scaling directly into apply_hal_rx_channel_cal (single memory pass).
    // Allow +0.55 dB ceiling tolerance to absorb 1.0 dB UHD step-attenuator quantization round-trip.
    double applied_loss_db = 0.0;
    burst.meta.channel_fixture_loss_db.assign(num_ch, 0.0);
    for (std::size_t c = 0; c < num_ch; ++c) {
        auto loss_res = apply_hal_rx_channel_cal(*this, burst, cfg, ucal, c, rx_gain_db, dphi_rad,
                                                 /*ceiling_tol_db=*/0.55, ch_fs_amp[c]);
        if (!loss_res) {
            return std::unexpected(loss_res.error());
        }
        burst.meta.channel_fixture_loss_db[c] = *loss_res;
        applied_loss_db = (c == 0) ? *loss_res : std::max(applied_loss_db, *loss_res);
    }
    burst.meta.applied_fixture_loss_db = applied_loss_db;
    return burst;
}

} // namespace astrolabe::hal
