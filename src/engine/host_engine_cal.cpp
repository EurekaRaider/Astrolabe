#include "host_engine_internal.hpp"

#include <astrolabe/core/string_utils.hpp>
#include <astrolabe/dsp/fft.hpp>
#include <astrolabe/dsp/simd_ops.hpp>
#include <astrolabe/engine/host_engine.hpp>

#include <algorithm>
#include <cmath>
#include <numbers>
#include <vector>

namespace astrolabe {

Result<void> HostEngine::record_calibration_point(const CalibrationPoint& pt) {
    auto r = record_calibration_point_with_status(pt);
    if (!r) {
        return std::unexpected(r.error());
    }
    return {};
}

Result<CalRecordStatus> HostEngine::record_calibration_point_with_status(
    const CalibrationPoint& pt) {
    std::lock_guard<std::mutex> cal_lock(cal_op_mu_);
    auto r = device_->calibrator().record_point_with_status(pt);
    if (r && (r->recorded || r->gain_saturated)) {
        staged_cal_points_.fetch_add(1, std::memory_order_acq_rel);
    }
    return r;
}

Result<void> HostEngine::clear_staged_calibration() {
    std::lock_guard<std::mutex> cal_lock(cal_op_mu_);
    auto r = device_->calibrator().clear_staged();
    if (r) {
        staged_cal_points_.store(0, std::memory_order_release);
    }
    return r;
}

Result<std::uint64_t> HostEngine::commit_calibration() {
    std::lock_guard<std::mutex> cal_lock(cal_op_mu_);
    auto& cal = device_->calibrator();
    const auto& caps = device_->capabilities();

    auto payload_res = cal.serialize_payload();
    if (!payload_res) {
        return std::unexpected(payload_res.error());
    }

    auto ver_res = cal_store_->save_and_activate(
        caps.backend_type, caps.serial, cal.model_type(), "kv_v1", *payload_res);
    if (!ver_res) {
        return std::unexpected(ver_res.error());
    }

    const std::string cur_fixture = active_fixture();
    auto losses_res = cal_store_->load_fixture_losses();
    if (!losses_res) {
        return std::unexpected(losses_res.error());
    }

    auto snap_res = cal.compile_snapshot(*ver_res, *payload_res, *losses_res, cur_fixture);
    if (!snap_res) {
        return std::unexpected(snap_res.error());
    }

    device_->publish_calibration_snapshot(std::move(*snap_res));
    staged_cal_points_.store(0, std::memory_order_release);
    return *ver_res;
}

Result<std::uint64_t> HostEngine::activate_calibration_version(std::uint64_t version) {
    std::lock_guard<std::mutex> cal_lock(cal_op_mu_);
    const auto& caps = device_->capabilities();
    auto rec_res = cal_store_->activate_version(caps.backend_type, caps.serial, version);
    if (!rec_res) {
        return std::unexpected(rec_res.error());
    }
    const std::string cur_fixture = active_fixture();
    auto losses_res = cal_store_->load_fixture_losses();
    if (!losses_res) {
        return std::unexpected(losses_res.error());
    }
    auto snap_res = device_->calibrator().compile_snapshot(
        rec_res->version, rec_res->payload_blob, *losses_res, cur_fixture);
    if (!snap_res) {
        return std::unexpected(snap_res.error());
    }
    if (auto hyd = device_->calibrator().load_baseline_payload(rec_res->payload_blob); !hyd) {
        return std::unexpected(hyd.error());
    }
    device_->publish_calibration_snapshot(std::move(*snap_res));
    staged_cal_points_.store(0, std::memory_order_release);
    return rec_res->version;
}

std::optional<double> HostEngine::cal_vsa_loss_override() const {
    std::lock_guard<std::mutex> lock(state_mu_);
    return cal_vsa_loss_override_db_;
}

void HostEngine::set_cal_vsa_loss_override(std::optional<double> loss_db) {
    std::lock_guard<std::mutex> lock(state_mu_);
    cal_vsa_loss_override_db_ = loss_db;
}

std::optional<double> HostEngine::cal_vsg_loss_override() const {
    std::lock_guard<std::mutex> lock(state_mu_);
    return cal_vsg_loss_override_db_;
}

void HostEngine::set_cal_vsg_loss_override(std::optional<double> loss_db) {
    std::lock_guard<std::mutex> lock(state_mu_);
    cal_vsg_loss_override_db_ = loss_db;
}

double HostEngine::effective_cal_vsa_loss_db_for(
    const VsaConfig& cfg,
    std::optional<double> cal_override_db) const {
    if (cal_override_db) {
        return *cal_override_db;
    }
    return effective_vsa_loss_db_for(cfg, 0);
}

double HostEngine::effective_cal_vsg_loss_db_for(
    const VsgConfig& cfg,
    std::optional<double> cal_override_db) const {
    if (cal_override_db) {
        return *cal_override_db;
    }
    return effective_vsg_loss_db_for(cfg, 0);
}

Result<VsaCalMeasureReport> HostEngine::calibrate_vsa_measure_with_config(
    VsaConfig cfg,
    double sg_power_dbm,
    std::optional<double> ext_loss_override_db,
    std::optional<double> hw_gain_override_db) {
    if (!std::isfinite(sg_power_dbm)) {
        return make_error(ErrorCode::InvalidArgument, "Non-finite signal generator power");
    }
    if (ext_loss_override_db && !std::isfinite(*ext_loss_override_db)) {
        return make_error(ErrorCode::InvalidArgument, "Non-finite external calibration loss");
    }
    if (hw_gain_override_db) {
        cfg.hw_gain_override_db = hw_gain_override_db;
    }
    if (auto v = device_->validate_vsa_config(cfg); !v) {
        return std::unexpected(v.error());
    }

    const double ext_loss_db = effective_cal_vsa_loss_db_for(cfg, ext_loss_override_db);
    auto raw_res = capture_burst_arbitrated(cfg, /*raw_uncalibrated=*/true);
    if (!raw_res) {
        return std::unexpected(raw_res.error());
    }

    const std::size_t phys_ch = cfg.channels.empty() ? 0 : cfg.channels[0];
    const auto stats = dsp::compute_power_stats_mw(raw_res->channel_view(0));
    const double raw_dbm = 10.0 * std::log10(std::max(1e-20, stats.mean_mw));
    const double port_ref_dbm = sg_power_dbm - ext_loss_db;
    const double offset_db = port_ref_dbm - raw_dbm;

    if (raw_res->meta.is_saturated) {
        std::optional<double> max_lin;
        {
            std::lock_guard<std::mutex> cal_lock(cal_op_mu_);
            max_lin = device_->calibrator().mark_gain_saturated(
                RfDirection::Rx, phys_ch, cfg.center_freq_hz, raw_res->meta.hw_gain_db);
            if (max_lin) {
                staged_cal_points_.fetch_add(1, std::memory_order_acq_rel);
            }
        }
        if (max_lin) {
            return VsaCalMeasureReport{
                phys_ch,
                cfg.center_freq_hz,
                raw_res->meta.hw_gain_db,
                sg_power_dbm,
                ext_loss_db,
                port_ref_dbm,
                raw_dbm,
                offset_db,
                true,
                max_lin,
            };
        }
        return make_error(
            ErrorCode::DynamicRangeOverload,
            "Signal overdriven (dynamic range overload): VSA calibration clipped ADC at initial "
            "gain=" +
                engine_detail::fmt_db(raw_res->meta.hw_gain_db) +
                " dB. How to fix: lower external signal generator power, add external "
                "attenuation, or start at a lower VSA:GAIN / higher VSA:REFL.");
    }

    const double thermal_bw_noise_dbm =
        raw_res->meta.noise_floor_dbm_hz +
        10.0 * std::log10(std::max(1.0, raw_res->meta.sample_rate_hz));
    if (raw_dbm < thermal_bw_noise_dbm + 10.0) {
        return make_error(
            ErrorCode::DynamicRangeUnderload,
            "Signal underdriven (dynamic range underload): VSA calibration reading (" +
                engine_detail::fmt_db(raw_dbm) +
                " dBm) is within 10 dB of thermal noise floor (" +
                engine_detail::fmt_db(thermal_bw_noise_dbm) +
                " dBm). How to fix: increase external signal generator power, check cable "
                "connection, or raise VSA:GAIN / lower VSA:REFL.");
    }

    CalibrationPoint pt;
    pt.type = CalEntryType::RxPower;
    pt.channel = phys_ch;
    pt.freq_hz = cfg.center_freq_hz;
    pt.gain_db = raw_res->meta.hw_gain_db;
    pt.bw_hz = cfg.bandwidth_hz;
    pt.reference_value = port_ref_dbm;
    pt.measured_value = raw_dbm;
    auto rec_st = record_calibration_point_with_status(pt);
    if (!rec_st) {
        return std::unexpected(rec_st.error());
    }

    return VsaCalMeasureReport{
        phys_ch,
        cfg.center_freq_hz,
        raw_res->meta.hw_gain_db,
        sg_power_dbm,
        ext_loss_db,
        port_ref_dbm,
        raw_dbm,
        offset_db,
        rec_st->gain_saturated,
        rec_st->max_linear_gain_db,
    };
}

Result<VsaCalMeasureReport> HostEngine::calibrate_vsa_measure(
    double sg_power_dbm,
    std::optional<double> ext_loss_override_db,
    std::optional<double> hw_gain_override_db) {
    const auto ov = ext_loss_override_db ? ext_loss_override_db : cal_vsa_loss_override();
    return calibrate_vsa_measure_with_config(vsa_config(), sg_power_dbm, ov, hw_gain_override_db);
}

Result<FreqCalMeasureReport> HostEngine::calibrate_freq_ppm_measure_with_config(
    VsaConfig cfg,
    double expected_tone_offset_hz) {
    if (!std::isfinite(expected_tone_offset_hz) || !std::isfinite(cfg.center_freq_hz) ||
        cfg.center_freq_hz <= 0.0) {
        return make_error(ErrorCode::InvalidArgument,
                          "Invalid frequency or expected tone offset for CAL:FREQ:MEAS");
    }
    if (auto v = device_->validate_vsa_config(cfg); !v) {
        return std::unexpected(v.error());
    }

    auto raw_res = capture_burst_arbitrated(cfg, /*raw_uncalibrated=*/true);
    if (!raw_res) {
        return std::unexpected(raw_res.error());
    }
    if (raw_res->meta.is_saturated) {
        return make_error(ErrorCode::DynamicRangeOverload,
                          "Frequency calibration capture saturated ADC; raise VSA:REFL");
    }

    auto fft = dsp::create_default_fft_backend();
    auto bb_res =
        dsp::estimate_cw_frequency_hz(raw_res->channel_view(0), raw_res->meta.sample_rate_hz, *fft);
    if (!bb_res) {
        return std::unexpected(bb_res.error());
    }

    const double measured_bb_hz = *bb_res;
    const double ppm = ((expected_tone_offset_hz - measured_bb_hz) / cfg.center_freq_hz) * 1e6;
    const std::size_t phys_ch = cfg.channels.empty() ? 0 : cfg.channels[0];

    CalibrationPoint pt;
    pt.type = CalEntryType::FreqPpm;
    pt.channel = phys_ch;
    pt.freq_hz = cfg.center_freq_hz;
    pt.reference_value = ppm;
    if (auto r = record_calibration_point(pt); !r) {
        return std::unexpected(r.error());
    }

    return FreqCalMeasureReport{
        phys_ch,
        cfg.center_freq_hz,
        expected_tone_offset_hz,
        measured_bb_hz,
        ppm,
    };
}

Result<FreqCalMeasureReport> HostEngine::calibrate_freq_ppm_measure(
    double expected_tone_offset_hz) {
    return calibrate_freq_ppm_measure_with_config(vsa_config(), expected_tone_offset_hz);
}

namespace {

Result<std::shared_ptr<const IdealBasebandWaveform>> build_cal_cw_waveform(
    const VsgConfig& cfg,
    double tone_offset_hz) {
    if (!std::isfinite(tone_offset_hz)) {
        return make_error(ErrorCode::InvalidArgument, "Non-finite CW tone offset");
    }
    constexpr double kCalFs = 10e6;
    if (std::abs(tone_offset_hz) >= 0.45 * kCalFs) {
        return make_error(ErrorCode::InvalidArgument,
                          "CAL:VSG:CW tone offset must be within +/-4.5 MHz");
    }
    const std::size_t n_ch = std::max<std::size_t>(1, cfg.channels.size());
    const std::size_t n_samp = (std::abs(tone_offset_hz) < 1e-6) ? 4096 : 10000;
    auto wf = std::make_shared<IdealBasebandWaveform>();
    wf->standard_name = "CAL_CW";
    wf->description = "Raw uncalibrated VSG calibration CW tone";
    wf->sample_rate_hz = kCalFs;
    wf->occupied_bw_hz = 1e3;
    wf->papr_db = 0.0;
    wf->num_channels = n_ch;
    wf->packet_samples = n_samp;
    wf->idle_samples = 0;
    wf->samples.resize(n_ch * n_samp);

    if (std::abs(tone_offset_hz) < 1e-6) {
        std::fill(wf->samples.begin(), wf->samples.end(), ComplexF{1.0f, 0.0f});
    } else {
        const double dphi = 2.0 * std::numbers::pi * tone_offset_hz / kCalFs;
        for (std::size_t c = 0; c < n_ch; ++c) {
            for (std::size_t n = 0; n < n_samp; ++n) {
                const double ph = dphi * static_cast<double>(n);
                wf->samples[c * n_samp + n] =
                    ComplexF(static_cast<float>(std::cos(ph)), static_cast<float>(std::sin(ph)));
            }
        }
    }
    return std::shared_ptr<const IdealBasebandWaveform>(std::move(wf));
}

} // namespace

Result<void> HostEngine::start_vsg_cal_cw_with_config(
    VsgConfig cfg,
    double tone_offset_hz,
    std::optional<double> hw_gain_override_db) {
    if (hw_gain_override_db) {
        cfg.hw_gain_override_db = hw_gain_override_db;
    }
    auto wf_res = build_cal_cw_waveform(cfg, tone_offset_hz);
    if (!wf_res) {
        return std::unexpected(wf_res.error());
    }

    cfg.playing = true;
    cfg.raw_uncalibrated = true;
    cfg.repeat_count = 0; // Continuous CW while external analyzer reads power
    cfg.path_loss_override_db.reset();
    cfg.channel_loss_override_db.clear();

    std::lock_guard<std::mutex> tx_lock(tx_op_mu_);
    return device_->start_tx_waveform_shared(std::move(*wf_res), cfg);
}

Result<void> HostEngine::start_vsg_cal_cw(double tone_offset_hz,
                                          std::optional<double> hw_gain_override_db) {
    VsgConfig cfg = vsg_config();
    if (hw_gain_override_db) {
        cfg.hw_gain_override_db = hw_gain_override_db;
    }
    auto wf_res = build_cal_cw_waveform(cfg, tone_offset_hz);
    if (!wf_res) {
        return std::unexpected(wf_res.error());
    }

    cfg.playing = true;
    cfg.raw_uncalibrated = true;
    cfg.repeat_count = 0;
    cfg.path_loss_override_db.reset();
    cfg.channel_loss_override_db.clear();

    // Hold tx_op_mu_ across hardware start AND vsg_cfg_.playing update so concurrent stop_tx()
    // cannot be overwritten, while querying device_->is_tx_active() outside state_mu_.
    std::lock_guard<std::mutex> tx_lock(tx_op_mu_);
    auto r = device_->start_tx_waveform_shared(std::move(*wf_res), cfg);
    const bool tx_now_active = r.has_value() ? true : device_->is_tx_active();
    {
        std::lock_guard<std::mutex> lock(state_mu_);
        vsg_cfg_.playing = tx_now_active;
    }
    return r;
}

Result<VsgCalMeasureReport> HostEngine::calibrate_vsg_measure_with_config(
    VsgConfig cfg,
    double sa_measured_dbm,
    std::optional<double> ext_loss_override_db,
    std::optional<double> hw_gain_override_db) {
    if (!std::isfinite(sa_measured_dbm)) {
        return make_error(ErrorCode::InvalidArgument,
                          "Non-finite external spectrum analyzer power reading");
    }
    if (ext_loss_override_db && !std::isfinite(*ext_loss_override_db)) {
        return make_error(ErrorCode::InvalidArgument, "Non-finite external calibration loss");
    }
    const auto& caps = device_->capabilities();
    if (!std::isfinite(cfg.center_freq_hz) || cfg.center_freq_hz < caps.min_freq_hz ||
        cfg.center_freq_hz > caps.max_freq_hz) {
        return make_error(ErrorCode::HardwareCapabilityExceeded,
                          "VSG frequency outside " + caps.model_name + " range");
    }
    if (!std::isfinite(cfg.power_dbm)) {
        return make_error(ErrorCode::InvalidArgument, "Non-finite VSG target power");
    }
    const std::size_t phys_ch = cfg.channels.empty() ? 0 : cfg.channels[0];
    if (phys_ch >= caps.num_tx_channels) {
        return make_error(ErrorCode::HardwareCapabilityExceeded,
                          "Invalid VSG channel index for " + caps.model_name);
    }

    const auto eff_gain_lock = hw_gain_override_db ? hw_gain_override_db : cfg.hw_gain_override_db;
    double gain_db = 0.0;
    double target_dbm = cfg.power_dbm;
    if (eff_gain_lock) {
        if (!std::isfinite(*eff_gain_lock)) {
            return make_error(ErrorCode::InvalidArgument, "Non-finite VSG calibration gain_db");
        }
        if (*eff_gain_lock < caps.tx_min_gain_db || *eff_gain_lock > caps.tx_max_gain_db) {
            return make_error(ErrorCode::HardwareCapabilityExceeded,
                              "Requested VSG calibration gain outside " + caps.model_name +
                                  " range");
        }
        gain_db = *eff_gain_lock;
        target_dbm = device_->nominal_tx_power_dbm_for_gain(gain_db);
    } else {
        const double max_nom_pow = device_->nominal_tx_power_dbm_for_gain(caps.tx_max_gain_db);
        const double min_nom_pow = device_->nominal_tx_power_dbm_for_gain(caps.tx_min_gain_db);
        if (target_dbm > max_nom_pow + 1e-6 || target_dbm < min_nom_pow - 1e-6) {
            return make_error(ErrorCode::HardwareCapabilityExceeded,
                              "Requested VSG calibration power (" + engine_detail::fmt_db(target_dbm) +
                                  " dBm) outside " + caps.model_name +
                                  " nominal hardware gain range [" +
                                  engine_detail::fmt_db(min_nom_pow) + ", " +
                                  engine_detail::fmt_db(max_nom_pow) + "] dBm");
        }
        gain_db = device_->nominal_tx_gain_db(target_dbm);
    }

    const double ext_loss_db = effective_cal_vsg_loss_db_for(cfg, ext_loss_override_db);
    const double port_actual_dbm = sa_measured_dbm + ext_loss_db;
    const double offset_db = target_dbm - port_actual_dbm;

    CalibrationPoint pt;
    pt.type = CalEntryType::TxPower;
    pt.channel = phys_ch;
    pt.freq_hz = cfg.center_freq_hz;
    pt.gain_db = gain_db;
    pt.reference_value = target_dbm;
    pt.measured_value = port_actual_dbm;
    auto rec_st = record_calibration_point_with_status(pt);
    if (!rec_st) {
        return std::unexpected(rec_st.error());
    }

    return VsgCalMeasureReport{
        phys_ch,
        cfg.center_freq_hz,
        gain_db,
        target_dbm,
        ext_loss_db,
        sa_measured_dbm,
        port_actual_dbm,
        offset_db,
        rec_st->gain_saturated,
        rec_st->max_linear_gain_db,
    };
}

Result<VsgCalMeasureReport> HostEngine::calibrate_vsg_measure(
    double sa_measured_dbm,
    std::optional<double> ext_loss_override_db,
    std::optional<double> hw_gain_override_db) {
    const auto ov = ext_loss_override_db ? ext_loss_override_db : cal_vsg_loss_override();
    return calibrate_vsg_measure_with_config(vsg_config(), sa_measured_dbm, ov,
                                             hw_gain_override_db);
}

} // namespace astrolabe
