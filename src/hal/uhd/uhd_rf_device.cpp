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
#include <exception>
#include <iomanip>
#include <numbers>
#include <optional>
#include <sstream>
#include <utility>
#include <vector>

namespace astrolabe::hal {

using detail::UhdCalibrationSnapshot;
using detail::UhdHardwareCalibrator;

UhdRfDevice::UhdRfDevice(std::unique_ptr<Impl> impl) : impl_(std::move(impl)) {}

UhdRfDevice::~UhdRfDevice() {
    (void)stop_tx();
}

Result<std::unique_ptr<UhdRfDevice>> UhdRfDevice::open(const std::string& uhd_args) {
    try {
        auto impl = std::make_unique<Impl>();
        impl->usrp = uhd::usrp::multi_usrp::make(uhd_args);
        const std::string mboard = impl->usrp->get_mboard_name(0);
        auto info = impl->usrp->get_usrp_rx_info(0);

        impl->caps.model_name = "Ettus USRP " + mboard;
        impl->caps.serial = info.has_key("mboard_serial") ? info["mboard_serial"] : "UNKNOWN";
        impl->caps.num_rx_channels = impl->usrp->get_rx_num_channels();
        impl->caps.num_tx_channels = impl->usrp->get_tx_num_channels();
        if (impl->caps.num_rx_channels == 0 || impl->caps.num_tx_channels == 0) {
            return make_error(ErrorCode::HardwareIoError,
                              "UHD device reports zero RX or TX channels");
        }

        auto freq_range = impl->usrp->get_fe_rx_freq_range(0);
        impl->caps.min_freq_hz = freq_range.start();
        impl->caps.max_freq_hz = freq_range.stop();

        const auto rx_gain_range = impl->usrp->get_rx_gain_range(0);
        impl->caps.rx_min_gain_db = rx_gain_range.start();
        impl->caps.rx_max_gain_db = rx_gain_range.stop();
        const auto tx_gain_range = impl->usrp->get_tx_gain_range(0);
        impl->caps.tx_min_gain_db = tx_gain_range.start();
        impl->caps.tx_max_gain_db = tx_gain_range.stop();
        impl->caps.tx_zero_dbm_gain_db = std::clamp(
            impl->caps.tx_max_gain_db - 20.0,
            impl->caps.tx_min_gain_db,
            std::max(impl->caps.tx_min_gain_db, 70.0));
        impl->ch_stop_epoch.assign(impl->caps.num_tx_channels, 0);

        if (mboard.find("X410") != std::string::npos || mboard.find("x410") != std::string::npos) {
            impl->caps.backend_type = "uhd_x410";
            impl->caps.max_instantaneous_bw_hz = 400e6;
            impl->caps.usable_flat_bw_hz = 320e6;
            impl->caps.max_sample_rate_hz = 491.52e6;
            impl->caps.supports_mimo_coherent = (impl->caps.num_rx_channels >= 2);
            impl->caps.supports_multi_dut = (impl->caps.num_rx_channels >= 2);
            // Software host-side chunked streaming is used until RFNoC Replay block is wired.
            impl->caps.supports_hw_replay = false;
            impl->caps.typical_evm_floor_db = -50.0;
            impl->caps.rx_min_ref_level_dbm = -75.0;
            impl->caps.rx_max_ref_level_dbm = 15.0;
            impl->caps.rx_max_peak_input_dbm = 20.0;
            impl->caps.rx_zero_dbfs_gain_db = 20.0;
            impl->caps.rx_noise_figure_db = 6.0;
            impl->caps.rx_instantaneous_dr_db = 76.0;
        } else {
            impl->caps.backend_type = "uhd_b200";
            impl->caps.max_instantaneous_bw_hz = 56e6;
            impl->caps.usable_flat_bw_hz = 40e6;
            impl->caps.max_sample_rate_hz = 61.44e6;
            impl->caps.supports_mimo_coherent = false;
            impl->caps.supports_multi_dut = false;
            impl->caps.supports_hw_replay = false;
            impl->caps.typical_evm_floor_db = -38.0;
            impl->caps.rx_min_ref_level_dbm = -70.0;
            impl->caps.rx_max_ref_level_dbm = -5.0;
            impl->caps.rx_max_peak_input_dbm = 0.0;
            impl->caps.rx_zero_dbfs_gain_db = 16.0;
            impl->caps.rx_noise_figure_db = 8.0;
            impl->caps.rx_instantaneous_dr_db = 62.0;
        }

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
        return make_error(ErrorCode::HardwareCapabilityExceeded,
                          "Sample rate exceeds USRP limit");
    }
    if (cfg.channels.empty() || cfg.channels.size() > impl_->caps.num_rx_channels) {
        return make_error(ErrorCode::HardwareCapabilityExceeded,
                          "Invalid RX channel selection for USRP");
    }
    std::vector<bool> seen(impl_->caps.num_rx_channels, false);
    for (std::size_t ch : cfg.channels) {
        if (ch >= impl_->caps.num_rx_channels || seen[ch]) {
            return make_error(ErrorCode::HardwareCapabilityExceeded,
                              "Invalid or duplicate RX channel index for USRP");
        }
        seen[ch] = true;
    }
    if (cfg.path_loss_override_db && !std::isfinite(*cfg.path_loss_override_db)) {
        return make_error(ErrorCode::InvalidArgument, "Non-finite VSA path_loss_override_db");
    }
    for (const auto& ov : cfg.channel_loss_override_db) {
        if (ov && !std::isfinite(*ov)) {
            return make_error(ErrorCode::InvalidArgument,
                              "Non-finite VSA channel_loss_override_db");
        }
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
    if (cfg.hw_gain_override_db) {
        if (!std::isfinite(*cfg.hw_gain_override_db)) {
            return make_error(ErrorCode::InvalidArgument, "Non-finite VSA hw_gain_override_db");
        }
        if (*cfg.hw_gain_override_db < impl_->caps.rx_min_gain_db ||
            *cfg.hw_gain_override_db > impl_->caps.rx_max_gain_db) {
            return make_error(ErrorCode::HardwareCapabilityExceeded,
                              "Requested VSA hardware gain outside USRP RX gain range");
        }
    }
    return {};
}

std::optional<double> UhdRfDevice::calibrated_max_rx_gain_db(double freq_hz,
                                                             std::size_t channel) const noexcept {
    auto cal_guard = impl_->active_cal.acquire();
    const auto* ucal =
        cal_guard ? dynamic_cast<const UhdCalibrationSnapshot*>(cal_guard.get()) : nullptr;
    if (!ucal) {
        return std::nullopt;
    }
    return ucal->rx_ceiling_index.lookup(freq_hz, channel);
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
        const auto num_ch = cfg.channels.size();
        const auto n_samp = static_cast<std::size_t>(
            std::max<double>(64.0, std::round(cfg.sample_rate_hz * cfg.capture_time_s)));

        const double req_rx_gain_db = cfg.hw_gain_override_db
                                          ? *cfg.hw_gain_override_db
                                          : nominal_rx_gain_db(cfg.ref_level_dbm);
        double actual_rx_gain_db = req_rx_gain_db;
        const double max_rx_lo_off_hz =
            std::max(0.0, 0.5 * (impl_->caps.max_instantaneous_bw_hz - cfg.bandwidth_hz));
        const double rx_lo_off_hz =
            (cfg.bandwidth_hz <= 0.5 * impl_->caps.max_instantaneous_bw_hz)
                ? std::min(0.25 * cfg.sample_rate_hz, max_rx_lo_off_hz)
                : 0.0;
        const double analog_rx_bw_hz =
            std::min(impl_->caps.max_instantaneous_bw_hz,
                     cfg.bandwidth_hz + 2.0 * std::abs(rx_lo_off_hz));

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

        // Serialize RX tune + streaming across concurrent RX callers without blocking TX setup/stop.
        std::lock_guard<std::mutex> rx_lock(impl_->rx_stream_mu);
        uhd::rx_streamer::sptr rx_stream;
        {
            std::lock_guard<std::mutex> lock(impl_->hw_mu);
            for (std::size_t ch : cfg.channels) {
                impl_->usrp->set_rx_rate(cfg.sample_rate_hz, ch);
                impl_->usrp->set_rx_freq(uhd::tune_request_t(cfg.center_freq_hz, rx_lo_off_hz), ch);
                impl_->usrp->set_rx_bandwidth(analog_rx_bw_hz, ch);
                impl_->usrp->set_rx_gain(req_rx_gain_db, ch);
            }
            burst.meta.channel_hw_gains_db.resize(num_ch, req_rx_gain_db);
            for (std::size_t c = 0; c < num_ch; ++c) {
                burst.meta.channel_hw_gains_db[c] = impl_->usrp->get_rx_gain(cfg.channels[c]);
            }
            burst.meta.sample_rate_hz = impl_->usrp->get_rx_rate(cfg.channels[0]);
            actual_rx_gain_db = burst.meta.channel_hw_gains_db[0];

            uhd::stream_args_t stream_args("fc32", "sc16");
            stream_args.channels = cfg.channels;
            rx_stream = impl_->usrp->get_rx_stream(stream_args);

            uhd::stream_cmd_t cmd(uhd::stream_cmd_t::STREAM_MODE_NUM_SAMPS_AND_DONE);
            cmd.num_samps = n_samp;
            cmd.stream_now = (num_ch == 1);
            if (!cmd.stream_now) {
                cmd.time_spec = impl_->usrp->get_time_now() + uhd::time_spec_t(0.05);
            }
            rx_stream->issue_stream_cmd(cmd);
        }

        // Perform blocking UHD sample receive OUTSIDE hw_mu so concurrent TX setup/stop is never
        // blocked behind RX DMA waits.
        std::size_t received = 0;
        uhd::rx_metadata_t md;
        std::vector<void*> ptrs(num_ch);
        while (received < n_samp) {
            for (std::size_t c = 0; c < num_ch; ++c) {
                ptrs[c] = static_cast<void*>(burst.samples.data() + c * n_samp + received);
            }
            const std::size_t got = rx_stream->recv(ptrs, n_samp - received, md, 2.0);
            if (md.error_code != uhd::rx_metadata_t::ERROR_CODE_NONE) {
                return make_error(ErrorCode::HardwareIoError, "UHD RX error: " + md.strerror());
            }
            if (got == 0) {
                return make_error(ErrorCode::HardwareIoError,
                                  "UHD RX recv returned 0 samples without completing burst");
            }
            received += got;
        }

        burst.meta.hw_gain_db = actual_rx_gain_db;
        // 1. Detect full-scale ADC clipping on raw normalized fc32 samples ([-1.0, +1.0]).
        for (const auto& s : burst.samples) {
            if (std::abs(s.real()) >= 0.999f || std::abs(s.imag()) >= 0.999f) {
                burst.meta.is_saturated = true;
                break;
            }
        }

        // 2. Convert each channel's normalized full-scale fc32 into Sacred Baseband Contract
        //    sqrt(mW) using THAT channel's actual quantized hardware gain so multi-channel RX
        //    preserves exact DUT-plane power across heterogeneous gain steps.
        double min_adc_fs_dbm = impl_->caps.rx_max_peak_input_dbm;
        for (std::size_t c = 0; c < num_ch; ++c) {
            const double ch_gain_db = burst.meta.channel_hw_gains_db[c];
            const double linear_0dbfs_dbm = impl_->caps.rx_zero_dbfs_gain_db - ch_gain_db;
            min_adc_fs_dbm = std::min(min_adc_fs_dbm, linear_0dbfs_dbm);
            const auto fs_amp_sqrt_mw =
                static_cast<float>(std::pow(10.0, linear_0dbfs_dbm / 20.0));
            for (auto& s : burst.channel_mutable_view(c)) {
                s *= fs_amp_sqrt_mw;
            }
        }
        burst.meta.adc_full_scale_dbm = min_adc_fs_dbm;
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

    // Apply active RCU calibration snapshot via fused SIMD kernel
    auto cal_guard = impl_->active_cal.acquire();
    const auto* ucal =
        cal_guard ? dynamic_cast<const UhdCalibrationSnapshot*>(cal_guard.get()) : nullptr;
    const double dphi = (ucal && std::abs(ucal->freq_ppm) > 1e-12)
                            ? (2.0 * std::numbers::pi *
                               (cfg.center_freq_hz * ucal->freq_ppm * 1e-6) /
                               burst.meta.sample_rate_hz)
                            : 0.0;
    const ComplexF dc_off = ucal ? ucal->dc_offset : ComplexF{0.0f, 0.0f};
    const float iq00 = ucal ? ucal->iq_m00 : 1.0f;
    const float iq01 = ucal ? ucal->iq_m01 : 0.0f;
    const float iq10 = ucal ? ucal->iq_m10 : 0.0f;
    const float iq11 = ucal ? ucal->iq_m11 : 1.0f;
    if (ucal) {
        burst.meta.calibration_version = ucal->version();
    }
    double applied_loss_db = 0.0;
    burst.meta.channel_fixture_loss_db.assign(num_ch, 0.0);
    for (std::size_t c = 0; c < num_ch; ++c) {
        const std::size_t phys_ch = cfg.channels[c];
        const double ch_rx_gain_db = (c < burst.meta.channel_hw_gains_db.size())
                                         ? burst.meta.channel_hw_gains_db[c]
                                         : rx_gain_db;
        if (ucal) {
            // Allow +0.25 dB tolerance to absorb UHD step-attenuator quantization round-trip
            // when VSA:MASK:AGAI ON clamps outer-shoulder gain via nominal_rx_ref_level_dbm_for_gain.
            if (auto ceil_g = ucal->rx_ceiling_index.lookup(cfg.center_freq_hz, phys_ch);
                ceil_g && ch_rx_gain_db > *ceil_g + 0.25) {
                std::ostringstream oss;
                oss << std::fixed << std::setprecision(2)
                    << "Signal overdriven (dynamic range overload): requested VSA hardware gain "
                    << ch_rx_gain_db << " dB exceeds calibrated linear ceiling " << *ceil_g
                    << " dB on channel " << phys_ch << ". How to fix: raise VSA:REFL to >= "
                    << nominal_rx_ref_level_dbm_for_gain(*ceil_g)
                    << " dBm, or lower VSA:GAIN to <= " << *ceil_g
                    << " dB, or add external attenuation.";
                return make_error(ErrorCode::DynamicRangeOverload, oss.str());
            }
        }
        const double rx_off_db =
            ucal ? ucal->lookup_rx_offset_db(cfg.center_freq_hz, ch_rx_gain_db, phys_ch) : 0.0;
        const double fixture_loss_db = resolve_channel_loss_db(
            cfg, c, phys_ch, [&](std::size_t p) {
                return ucal
                           ? ucal->lookup_fixture_loss_db(cfg.center_freq_hz, p,
                                                          RfDirection::Rx, cfg.fixture_id)
                           : 0.0;
            });
        burst.meta.channel_fixture_loss_db[c] = fixture_loss_db;
        applied_loss_db = (c == 0) ? fixture_loss_db : std::max(applied_loss_db, fixture_loss_db);
        const double total_db = rx_off_db + fixture_loss_db;
        const float scale = static_cast<float>(std::pow(10.0, total_db / 20.0));
        ComplexF ch_dc = dc_off;
        float ch_m10 = iq10;
        float ch_m11 = iq11;
        if (ucal && !ucal->rx_iq_channels.empty()) {
            const auto ch_iq = lookup_channel_iq_dc(
                ucal->rx_iq_channels, dc_off, ucal->rx_iq_gain, ucal->rx_iq_phase, phys_ch);
            ch_dc = ch_iq.dc_offset;
            compute_iq_compensation_matrix(ch_iq.iq_phase, ch_iq.iq_gain, ch_m10, ch_m11);
        }
        auto ch_view = burst.channel_mutable_view(c);
        dsp::apply_rx_linear_cal_inplace(ch_view, ch_dc,
                                         scale * iq00, scale * iq01,
                                         scale * ch_m10, scale * ch_m11);
        if (std::abs(dphi) > 0.0) {
            dsp::frequency_shift_inplace(ch_view, dphi);
        }
    }
    burst.meta.applied_fixture_loss_db = applied_loss_db;
    return burst;
}

} // namespace astrolabe::hal
