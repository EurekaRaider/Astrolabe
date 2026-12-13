#include "uhd_rf_internal.hpp"

#include <astrolabe/dsp/simd_ops.hpp>
#include <astrolabe/hal/linear_cal_table.hpp>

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
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace astrolabe::hal {

using detail::UhdCalibrationSnapshot;
using detail::UhdHardwareCalibrator;

namespace {

void scale_raw_fc32_to_sqrt_mw(const HardwareCapabilities& caps,
                               CalibratedIqBurst& burst) noexcept {
    for (const auto& s : burst.samples) {
        if (std::abs(s.real()) >= 0.999f || std::abs(s.imag()) >= 0.999f) {
            burst.meta.is_saturated = true;
            break;
        }
    }
    double min_adc_fs_dbm = caps.rx_max_peak_input_dbm;
    for (std::size_t c = 0; c < burst.meta.num_channels; ++c) {
        const double ch_gain_db = burst.meta.channel_hw_gains_db[c];
        const double linear_0dbfs_dbm = caps.rx_zero_dbfs_gain_db - ch_gain_db;
        min_adc_fs_dbm = std::min(min_adc_fs_dbm, linear_0dbfs_dbm);
        const auto fs_amp_sqrt_mw = static_cast<float>(std::pow(10.0, linear_0dbfs_dbm / 20.0));
        for (auto& s : burst.channel_mutable_view(c)) {
            s *= fs_amp_sqrt_mw;
        }
    }
    burst.meta.adc_full_scale_dbm = min_adc_fs_dbm;
}

[[nodiscard]] Result<double> apply_uhd_rx_channel_cal(const IRfDevice& dev,
                                                      CalibratedIqBurst& burst,
                                                      const VsaConfig& cfg,
                                                      const UhdCalibrationSnapshot* ucal,
                                                      std::size_t c,
                                                      double fallback_gain_db,
                                                      double dphi_rad) {
    const std::size_t phys_ch = cfg.channels[c];
    const double ch_rx_gain_db = (c < burst.meta.channel_hw_gains_db.size())
                                     ? burst.meta.channel_hw_gains_db[c]
                                     : fallback_gain_db;
    if (ucal) {
        // Allow +0.25 dB tolerance to absorb UHD step-attenuator quantization round-trip
        // when VSA:MASK:AGAI ON clamps outer-shoulder gain via nominal_rx_ref_level_dbm_for_gain.
        if (auto ceil_g = ucal->rx_ceiling_index.lookup(cfg.center_freq_hz, phys_ch);
            ceil_g && ch_rx_gain_db > *ceil_g + 0.25) {
            return std::unexpected(
                make_uhd_rx_ceiling_error(dev, ch_rx_gain_db, *ceil_g, phys_ch));
        }
    }
    const double rx_off_db =
        ucal ? ucal->lookup_rx_offset_db(cfg.center_freq_hz, ch_rx_gain_db, phys_ch) : 0.0;
    const double fixture_loss_db =
        resolve_channel_loss_db(cfg, c, phys_ch, [&](std::size_t p) noexcept {
            return ucal ? ucal->lookup_fixture_loss_db(cfg.center_freq_hz, p, RfDirection::Rx,
                                                       cfg.fixture_id)
                        : 0.0;
        });
    const auto scale = static_cast<float>(std::pow(10.0, (rx_off_db + fixture_loss_db) / 20.0));

    ComplexF ch_dc = ucal ? ucal->dc_offset : ComplexF{0.0f, 0.0f};
    const float iq00 = ucal ? ucal->iq_m00 : 1.0f;
    const float iq01 = ucal ? ucal->iq_m01 : 0.0f;
    float ch_m10 = ucal ? ucal->iq_m10 : 0.0f;
    float ch_m11 = ucal ? ucal->iq_m11 : 1.0f;
    if (ucal && !ucal->rx_iq_channels.empty()) {
        const auto ch_iq = lookup_channel_iq_dc(
            ucal->rx_iq_channels, ucal->dc_offset, ucal->rx_iq_gain, ucal->rx_iq_phase, phys_ch);
        ch_dc = ch_iq.dc_offset;
        compute_iq_compensation_matrix(ch_iq.iq_phase, ch_iq.iq_gain, ch_m10, ch_m11);
    }
    auto ch_view = burst.channel_mutable_view(c);
    dsp::apply_rx_linear_cal_inplace(ch_view, ch_dc, scale * iq00, scale * iq01, scale * ch_m10,
                                     scale * ch_m11);
    if (std::abs(dphi_rad) > 0.0) {
        dsp::frequency_shift_inplace(ch_view, dphi_rad);
    }
    return fixture_loss_db;
}

void invalidate_conflicting_rx_sibling_state(
    std::vector<UhdRfDevice::Impl::TunedRxChannelState>& states,
    std::size_t ch) noexcept {
    const std::size_t sib = ch ^ 1u;
    if (sib >= states.size() || !states[sib].valid) return;
    const auto& st = states[ch];
    const auto& s = states[sib];
    if (std::abs(s.req_rate_hz - st.req_rate_hz) > 1e-3 ||
        std::abs(s.center_freq_hz - st.center_freq_hz) > 1e-3 ||
        std::abs(s.lo_offset_hz - st.lo_offset_hz) > 1e-3 ||
        std::abs(s.analog_bw_hz - st.analog_bw_hz) > 1e-3) {
        states[sib].valid = false;
    }
}

void tune_rx_channel_cached_locked(uhd::usrp::multi_usrp& usrp,
                                   const HardwareCapabilities& caps,
                                   std::vector<UhdRfDevice::Impl::TunedRxChannelState>& states,
                                   std::size_t ch,
                                   const VsaConfig& cfg,
                                   double req_rx_gain_db) {
    auto& st = states[ch];
    const bool was_valid = st.valid;
    st.valid = false;
    if (!was_valid || std::abs(st.req_rate_hz - cfg.sample_rate_hz) > 1e-3) {
        usrp.set_rx_rate(cfg.sample_rate_hz, ch);
        st.req_rate_hz = cfg.sample_rate_hz;
        st.actual_rate_hz = usrp.get_rx_rate(ch);
    }
    const double eff_rate_hz = (st.actual_rate_hz > 0.0) ? st.actual_rate_hz : cfg.sample_rate_hz;
    const double rx_lo_off_hz = compute_uhd_auto_lo_offset_hz(caps, eff_rate_hz, cfg.bandwidth_hz);
    const double analog_rx_bw_hz =
        std::min(caps.max_instantaneous_bw_hz, cfg.bandwidth_hz + 2.0 * std::abs(rx_lo_off_hz));

    if (!was_valid || std::abs(st.center_freq_hz - cfg.center_freq_hz) > 1e-3 ||
        std::abs(st.lo_offset_hz - rx_lo_off_hz) > 1e-3) {
        usrp.set_rx_freq(uhd::tune_request_t(cfg.center_freq_hz, rx_lo_off_hz), ch);
        st.center_freq_hz = cfg.center_freq_hz;
        st.lo_offset_hz = rx_lo_off_hz;
    }
    if (!was_valid || std::abs(st.analog_bw_hz - analog_rx_bw_hz) > 1e-3) {
        usrp.set_rx_bandwidth(analog_rx_bw_hz, ch);
        st.analog_bw_hz = analog_rx_bw_hz;
    }
    if (!was_valid || std::abs(st.req_gain_db - req_rx_gain_db) > 1e-4) {
        usrp.set_rx_gain(req_rx_gain_db, ch);
        st.req_gain_db = req_rx_gain_db;
        st.actual_gain_db = usrp.get_rx_gain(ch);
    }
    st.valid = true;
    invalidate_conflicting_rx_sibling_state(states, ch);
}

[[nodiscard]] uhd::rx_streamer::sptr prepare_rx_burst_locked(UhdRfDevice::Impl& impl,
                                                             const VsaConfig& cfg,
                                                             double req_rx_gain_db,
                                                             std::size_t n_samp,
                                                             CalibratedIqBurst& burst) {
    const std::size_t num_ch = cfg.channels.size();
    burst.meta.channel_hw_gains_db.resize(num_ch, req_rx_gain_db);
    for (std::size_t c = 0; c < num_ch; ++c) {
        const std::size_t ch = cfg.channels[c];
        tune_rx_channel_cached_locked(*impl.usrp, impl.caps, impl.rx_tuned_state, ch, cfg,
                                      req_rx_gain_db);
        burst.meta.channel_hw_gains_db[c] = impl.rx_tuned_state[ch].actual_gain_db;
    }
    burst.meta.sample_rate_hz = impl.rx_tuned_state[cfg.channels[0]].actual_rate_hz;
    burst.meta.hw_gain_db = burst.meta.channel_hw_gains_db[0];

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
    cmd.num_samps = n_samp;
    cmd.stream_now = (num_ch == 1);
    if (!cmd.stream_now) {
        cmd.time_spec = impl.usrp->get_time_now() + uhd::time_spec_t(0.05);
    }
    impl.cached_rx_stream->issue_stream_cmd(cmd);
    return impl.cached_rx_stream;
}

[[nodiscard]] Result<void> receive_rx_burst_samples(const uhd::rx_streamer::sptr& rx_stream,
                                                    CalibratedIqBurst& burst,
                                                    std::size_t num_ch,
                                                    std::size_t n_samp) {
    std::size_t received = 0;
    uhd::rx_metadata_t md;
    std::vector<void*> ptrs(num_ch);
    try {
        while (received < n_samp) {
            for (std::size_t c = 0; c < num_ch; ++c) {
                ptrs[c] = static_cast<void*>(burst.samples.data() + c * n_samp + received);
            }
            const std::size_t got = rx_stream->recv(ptrs, n_samp - received, md, 2.0);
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

} // namespace

UhdRfDevice::UhdRfDevice(std::unique_ptr<Impl> impl) : impl_(std::move(impl)) {}

UhdRfDevice::~UhdRfDevice() {
    (void)stop_tx();
    std::lock_guard<std::mutex> rx_lock(impl_->rx_stream_mu);
    std::lock_guard<std::mutex> hw_lock(impl_->hw_mu);
    impl_->cached_rx_stream.reset();
}

Result<std::unique_ptr<UhdRfDevice>> UhdRfDevice::open(const std::string& uhd_args) {
    try {
        auto impl = std::make_unique<Impl>();
        impl->usrp = uhd::usrp::multi_usrp::make(uhd_args);
        if (auto ok = init_uhd_device_capabilities(*impl->usrp, impl->caps); !ok) {
            return std::unexpected(ok.error());
        }
        impl->ch_stop_epoch.assign(impl->caps.num_tx_channels, 0);
        impl->rx_tuned_state.assign(impl->caps.num_rx_channels, Impl::TunedRxChannelState{});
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

Result<void> UhdRfDevice::validate_vsa_config(const VsaConfig& cfg) const {
    if (!std::isfinite(cfg.center_freq_hz) || !std::isfinite(cfg.bandwidth_hz) ||
        !std::isfinite(cfg.sample_rate_hz) || !std::isfinite(cfg.ref_level_dbm) ||
        !std::isfinite(cfg.capture_time_s) || !std::isfinite(cfg.trigger_level_dbm)) {
        return make_error(ErrorCode::InvalidArgument, "Non-finite VSA numeric parameter");
    }
    if (cfg.center_freq_hz < impl_->caps.min_freq_hz ||
        cfg.center_freq_hz > impl_->caps.max_freq_hz) {
        return make_error(ErrorCode::HardwareCapabilityExceeded,
                          "Frequency out of USRP tuning range");
    }
    if (cfg.bandwidth_hz <= 0.0 || cfg.bandwidth_hz > impl_->caps.max_instantaneous_bw_hz) {
        return make_error(ErrorCode::HardwareCapabilityExceeded,
                          "Bandwidth exceeds USRP single-shot limit");
    }
    if (cfg.sample_rate_hz <= 0.0 || cfg.sample_rate_hz > impl_->caps.max_sample_rate_hz) {
        return make_error(ErrorCode::HardwareCapabilityExceeded, "Sample rate exceeds USRP limit");
    }
    if (cfg.capture_time_s <= 0.0 || cfg.capture_time_s > 1.0 ||
        (cfg.sample_rate_hz * cfg.capture_time_s) > 67108864.0) {
        return make_error(ErrorCode::InvalidArgument,
                          "capture_time_s out of range (max 1.0 s / 64M samples)");
    }
    if (cfg.trigger_source == TriggerSource::External) {
        return make_error(ErrorCode::NotSupported,
                          "Hardware EXTERNAL trigger input is not wired on UHD backend");
    }
    if (auto ch_ok = validate_uhd_unique_channels(cfg.channels, impl_->caps.num_rx_channels,
                                                  /*allow_empty=*/false, "RX");
        !ch_ok) {
        return ch_ok;
    }
    return validate_uhd_loss_and_gain_overrides(
        cfg.path_loss_override_db, cfg.channel_loss_override_db, cfg.hw_gain_override_db,
        impl_->caps.rx_min_gain_db, impl_->caps.rx_max_gain_db, "VSA", "RX");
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
    if (auto v = validate_vsa_config(cfg); !v) {
        return std::unexpected(v.error());
    }
    try {
        const std::size_t num_ch = cfg.channels.size();
        const auto n_samp = static_cast<std::size_t>(
            std::max<double>(64.0, std::round(cfg.sample_rate_hz * cfg.capture_time_s)));
        const double req_rx_gain_db = cfg.hw_gain_override_db
                                          ? *cfg.hw_gain_override_db
                                          : nominal_rx_gain_db(cfg.ref_level_dbm);

        CalibratedIqBurst burst;
        burst.meta.center_freq_hz = cfg.center_freq_hz;
        burst.meta.bandwidth_hz = cfg.bandwidth_hz;
        burst.meta.num_channels = num_ch;
        burst.meta.samples_per_channel = n_samp;
        burst.meta.timestamp_ns = static_cast<std::uint64_t>(
            std::chrono::duration_cast<std::chrono::nanoseconds>(
                std::chrono::steady_clock::now().time_since_epoch())
                .count());
        burst.meta.noise_floor_dbm_hz = -174.0 + impl_->caps.rx_noise_figure_db;
        burst.samples.resize(num_ch * n_samp);

        std::lock_guard<std::mutex> rx_lock(impl_->rx_stream_mu);
        uhd::rx_streamer::sptr rx_stream;
        {
            std::lock_guard<std::mutex> lock(impl_->hw_mu);
            rx_stream = prepare_rx_burst_locked(*impl_, cfg, req_rx_gain_db, n_samp, burst);
        }

        // Perform blocking UHD sample receive OUTSIDE hw_mu so concurrent TX setup/stop never waits.
        if (auto rx_ok = receive_rx_burst_samples(rx_stream, burst, num_ch, n_samp); !rx_ok) {
            return std::unexpected(rx_ok.error());
        }
        scale_raw_fc32_to_sqrt_mw(impl_->caps, burst);
        return burst;
    } catch (const std::exception& ex) {
        return make_error(ErrorCode::HardwareIoError,
                          std::string("UHD capture exception: ") + ex.what());
    }
}

Result<CalibratedIqBurst> UhdRfDevice::capture_calibrated_burst(const VsaConfig& cfg) {
    auto burst_res = capture_raw_uncalibrated_burst(cfg);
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

    double applied_loss_db = 0.0;
    burst.meta.channel_fixture_loss_db.assign(num_ch, 0.0);
    for (std::size_t c = 0; c < num_ch; ++c) {
        auto loss_res = apply_uhd_rx_channel_cal(*this, burst, cfg, ucal, c, rx_gain_db, dphi_rad);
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
