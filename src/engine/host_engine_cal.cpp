#include "host_engine_internal.hpp"

#include <astrolabe/dsp/fft.hpp>
#include <astrolabe/dsp/simd_ops.hpp>
#include <astrolabe/engine/host_engine.hpp>

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <mutex>
#include <optional>
#include <string>
#include <utility>

namespace astrolabe {

namespace {

[[nodiscard]] Result<void> verify_raw_cal_snr(double raw_dbm,
                                              double noise_floor_dbm_hz,
                                              double eff_fs_hz,
                                              const char* cal_kind) {
    const double thermal_bw_noise_dbm =
        noise_floor_dbm_hz + 10.0 * std::log10(std::max(1.0, eff_fs_hz));
    if (raw_dbm < thermal_bw_noise_dbm + 10.0) {
        return make_error(
            ErrorCode::DynamicRangeUnderload,
            std::string("Signal underdriven (dynamic range underload): ") + cal_kind +
                " calibration reading (" + engine_detail::fmt_db(raw_dbm) +
                " dBm) is within 10 dB of thermal noise floor (" +
                engine_detail::fmt_db(thermal_bw_noise_dbm) +
                " dBm). How to fix: increase external signal generator power, check cable "
                "connection, or raise VSA:GAIN / lower VSA:REFL.");
    }
    return {};
}

void restrict_cal_config_to_primary_channel(VsaConfig& cfg) {
    if (!cfg.channels.empty()) {
        cfg.channels = {cfg.channels[0]};
        if (cfg.channel_loss_override_db.size() > 1) {
            cfg.channel_loss_override_db.resize(1);
        }
    }
}

[[nodiscard]] Result<void> validate_freq_cal_request(const VsaConfig& cfg,
                                                     double expected_tone_offset_hz) {
    if (!std::isfinite(expected_tone_offset_hz) || !std::isfinite(cfg.center_freq_hz) ||
        cfg.center_freq_hz <= 0.0 || !std::isfinite(cfg.sample_rate_hz) ||
        cfg.sample_rate_hz <= 0.0) {
        return make_error(
            ErrorCode::InvalidArgument,
            "Invalid frequency, sample rate, or expected tone offset for CAL:FREQ:MEAS");
    }
    if (std::abs(expected_tone_offset_hz) >= 0.48 * cfg.sample_rate_hz) {
        return make_error(
            ErrorCode::InvalidArgument,
            "Expected tone offset for CAL:FREQ:MEAS must be within +/-0.48 * VSA:SRAT");
    }
    return {};
}

} // namespace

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
    if (!std::isfinite(sg_power_dbm) || (ext_loss_override_db && !std::isfinite(*ext_loss_override_db))) {
        return make_error(ErrorCode::InvalidArgument,
                          "Non-finite signal generator power or external calibration loss");
    }
    if (hw_gain_override_db) cfg.hw_gain_override_db = hw_gain_override_db;
    restrict_cal_config_to_primary_channel(cfg);
    if (auto v = device_->validate_vsa_config(cfg); !v) return std::unexpected(v.error());

    const double ext_loss_db = effective_cal_vsa_loss_db_for(cfg, ext_loss_override_db);
    auto raw_res = capture_burst_arbitrated(cfg, /*raw_uncalibrated=*/true);
    if (!raw_res) return std::unexpected(raw_res.error());

    const std::size_t phys_ch = cfg.channels.empty() ? 0 : cfg.channels[0];
    const auto stats = dsp::compute_power_stats_mw(raw_res->channel_view(0));
    const double raw_dbm = 10.0 * std::log10(std::max(1e-20, stats.mean_mw));
    const double port_ref_dbm = sg_power_dbm - ext_loss_db;
    const double offset_db = port_ref_dbm - raw_dbm;

    if (raw_res->meta.is_saturated) {
        std::optional<double> max_lin_gain_db;
        {
            std::lock_guard<std::mutex> cal_lock(cal_op_mu_);
            max_lin_gain_db = device_->calibrator().mark_gain_saturated(
                RfDirection::Rx, phys_ch, cfg.center_freq_hz, raw_res->meta.hw_gain_db);
            if (max_lin_gain_db) staged_cal_points_.fetch_add(1, std::memory_order_acq_rel);
        }
        if (max_lin_gain_db) {
            return VsaCalMeasureReport{phys_ch, cfg.center_freq_hz, raw_res->meta.hw_gain_db,
                                       sg_power_dbm, ext_loss_db, port_ref_dbm, raw_dbm,
                                       offset_db, true, max_lin_gain_db};
        }
        return make_error(
            ErrorCode::DynamicRangeOverload,
            "Signal overdriven (dynamic range overload): VSA calibration clipped ADC at initial gain=" +
                engine_detail::fmt_db(raw_res->meta.hw_gain_db) +
                " dB. How to fix: lower external signal generator power, add external "
                "attenuation, or start at a lower VSA:GAIN / higher VSA:REFL.");
    }

    const double eff_fs_hz =
        (raw_res->meta.sample_rate_hz > 0.0) ? raw_res->meta.sample_rate_hz : cfg.sample_rate_hz;
    if (auto snr_ok = verify_raw_cal_snr(raw_dbm, raw_res->meta.noise_floor_dbm_hz, eff_fs_hz, "VSA");
        !snr_ok) {
        return std::unexpected(snr_ok.error());
    }

    const CalibrationPoint pt{.type = CalEntryType::RxPower,
                              .channel = phys_ch,
                              .freq_hz = cfg.center_freq_hz,
                              .gain_db = raw_res->meta.hw_gain_db,
                              .bw_hz = cfg.bandwidth_hz,
                              .reference_value = port_ref_dbm,
                              .measured_value = raw_dbm};
    auto rec_st = record_calibration_point_with_status(pt);
    if (!rec_st) return std::unexpected(rec_st.error());

    return VsaCalMeasureReport{phys_ch, cfg.center_freq_hz, raw_res->meta.hw_gain_db, sg_power_dbm,
                               ext_loss_db, port_ref_dbm, raw_dbm, offset_db,
                               rec_st->gain_saturated, rec_st->max_linear_gain_db};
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
    if (auto ok = validate_freq_cal_request(cfg, expected_tone_offset_hz); !ok) {
        return std::unexpected(ok.error());
    }
    restrict_cal_config_to_primary_channel(cfg);
    if (auto v = device_->validate_vsa_config(cfg); !v) return std::unexpected(v.error());

    auto raw_res = capture_burst_arbitrated(cfg, /*raw_uncalibrated=*/true);
    if (!raw_res) return std::unexpected(raw_res.error());
    if (raw_res->meta.is_saturated) {
        return make_error(ErrorCode::DynamicRangeOverload,
                          "Frequency calibration capture saturated ADC; raise VSA:REFL");
    }

    const auto stats = dsp::compute_power_stats_mw(raw_res->channel_view(0));
    const double raw_dbm = 10.0 * std::log10(std::max(1e-20, stats.mean_mw));
    const double eff_fs_hz =
        (raw_res->meta.sample_rate_hz > 0.0) ? raw_res->meta.sample_rate_hz : cfg.sample_rate_hz;
    if (auto snr = verify_raw_cal_snr(raw_dbm, raw_res->meta.noise_floor_dbm_hz, eff_fs_hz, "FREQ");
        !snr) {
        return std::unexpected(snr.error());
    }

    auto fft = dsp::create_default_fft_backend();
    auto bb_res = dsp::estimate_cw_frequency_hz(raw_res->channel_view(0), eff_fs_hz, *fft);
    if (!bb_res) return std::unexpected(bb_res.error());

    const double freq_ppm = ((expected_tone_offset_hz - *bb_res) / cfg.center_freq_hz) * 1e6;
    const std::size_t phys_ch = cfg.channels.empty() ? 0 : cfg.channels[0];
    const CalibrationPoint pt{
        .type = CalEntryType::FreqPpm, .channel = phys_ch, .freq_hz = cfg.center_freq_hz,
        .reference_value = freq_ppm};
    if (auto r = record_calibration_point(pt); !r) return std::unexpected(r.error());
    return FreqCalMeasureReport{phys_ch, cfg.center_freq_hz, expected_tone_offset_hz, *bb_res,
                                freq_ppm};
}

Result<FreqCalMeasureReport> HostEngine::calibrate_freq_ppm_measure(
    double expected_tone_offset_hz) {
    return calibrate_freq_ppm_measure_with_config(vsa_config(), expected_tone_offset_hz);
}

} // namespace astrolabe
