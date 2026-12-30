#include "host_engine_internal.hpp"

#include <astrolabe/core/string_utils.hpp>
#include <astrolabe/dsp/fft.hpp>
#include <astrolabe/dsp/simd_ops.hpp>
#include <astrolabe/dsp/spectrum_stitcher.hpp>
#include <astrolabe/engine/host_engine.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace astrolabe {

namespace {

[[nodiscard]] VsaConfig build_segment_vsa_config(const VsaConfig& base_cfg,
                                                 const HardwareCapabilities& caps,
                                                 const dsp::SegmentSpec& seg,
                                                 std::size_t fft_size,
                                                 std::size_t primary_ch,
                                                 const std::optional<double>& loss_override_db) {
    VsaConfig seg_cfg = base_cfg;
    seg_cfg.channels = {primary_ch};
    if (seg_cfg.channel_loss_override_db.size() > 1) {
        seg_cfg.channel_loss_override_db.resize(1);
    }
    seg_cfg.center_freq_hz = seg.center_freq_hz;
    seg_cfg.sample_rate_hz = seg.sample_rate_hz;
    seg_cfg.bandwidth_hz = std::min(caps.max_instantaneous_bw_hz, seg.sample_rate_hz);
    seg_cfg.trigger_source = TriggerSource::Immediate;
    const double max_seg_s =
        std::min(1.0, (67108864.0 * 0.999) / std::max(1.0, seg.sample_rate_hz));
    seg_cfg.capture_time_s = std::clamp(
        std::max(base_cfg.capture_time_s,
                 static_cast<double>(2 * fft_size) / seg.sample_rate_hz),
        1e-6, max_seg_s);
    if (loss_override_db) {
        seg_cfg.path_loss_override_db = *loss_override_db;
        seg_cfg.channel_loss_override_db.clear();
    }
    return seg_cfg;
}

[[nodiscard]] VsaConfig apply_outer_shoulder_auto_gain(const VsaConfig& unboosted_cfg,
                                                       const VsaConfig& base_cfg,
                                                       const HardwareCapabilities& caps,
                                                       const IRfDevice& device,
                                                       std::size_t primary_ch) {
    VsaConfig boosted_cfg = unboosted_cfg;
    double max_safe_gain_db = caps.rx_max_gain_db;
    if (auto ceil_gain_db =
            device.calibrated_max_rx_gain_db(unboosted_cfg.center_freq_hz, primary_ch)) {
        max_safe_gain_db = std::min(max_safe_gain_db, *ceil_gain_db);
    }
    if (boosted_cfg.hw_gain_override_db) {
        const double base_gain_db = *boosted_cfg.hw_gain_override_db;
        const double hi_gain_db = std::max({caps.rx_min_gain_db, base_gain_db, max_safe_gain_db});
        boosted_cfg.hw_gain_override_db =
            std::clamp(base_gain_db + 20.0, caps.rx_min_gain_db, hi_gain_db);
    } else {
        const double min_safe_refl_dbm =
            device.nominal_rx_ref_level_dbm_for_gain(max_safe_gain_db);
        boosted_cfg.ref_level_dbm =
            std::max(base_cfg.ref_level_dbm - 20.0,
                     std::min(base_cfg.ref_level_dbm, min_safe_refl_dbm));
    }
    return boosted_cfg;
}

[[nodiscard]] Result<void> verify_stitch_segment_saturation(const HardwareCapabilities& caps,
                                                            const CalibratedIqBurst& burst,
                                                            double seg_center_freq_hz) {
    bool overloaded = burst.meta.is_saturated ||
                      (!burst.meta.channel_saturated.empty() && burst.meta.channel_saturated[0] != 0u);
    if (!overloaded) {
        const auto pwr = dsp::compute_power_stats_mw(burst.channel_view(0));
        const double peak_dbm =
            (pwr.peak_mw > 1e-20) ? (10.0 * std::log10(pwr.peak_mw)) : -200.0;
        const double ch0_loss_db = !burst.meta.channel_fixture_loss_db.empty()
                                       ? burst.meta.channel_fixture_loss_db[0]
                                       : burst.meta.applied_fixture_loss_db;
        // Compare peak power at the SDR RF connector plane (subtracting DUT fixture path loss).
        if ((peak_dbm - ch0_loss_db) > caps.rx_max_peak_input_dbm) overloaded = true;
    }
    if (!overloaded) return {};
    return make_error(
        ErrorCode::DynamicRangeOverload,
        "Signal overdriven (dynamic range overload): stitched spectrum segment at " +
            engine_detail::fmt_db(seg_center_freq_hz / 1e6) +
            " MHz saturated ADC; raise VSA:REFL or lower VSA:GAIN");
}

[[nodiscard]] Result<void> validate_stitch_span_bounds(const VsaConfig& base_cfg,
                                                       const HardwareCapabilities& caps,
                                                       double center_freq_hz,
                                                       double total_span_hz,
                                                       const std::optional<double>& loss_override_db) {
    if (loss_override_db && !std::isfinite(*loss_override_db)) {
        return make_error(ErrorCode::InvalidArgument, "Non-finite stitched spectrum loss override");
    }
    if (!std::isfinite(center_freq_hz) || !std::isfinite(total_span_hz) ||
        center_freq_hz - 0.5 * total_span_hz < caps.min_freq_hz ||
        center_freq_hz + 0.5 * total_span_hz > caps.max_freq_hz) {
        return make_error(ErrorCode::HardwareCapabilityExceeded,
                          "Requested stitched spectrum span falls outside hardware frequency range");
    }
    if (base_cfg.stitch_mode == StitchMode::Off && total_span_hz > caps.usable_flat_bw_hz) {
        return make_error(ErrorCode::HardwareCapabilityExceeded,
                          "Requested spectrum span exceeds single-shot usable bandwidth and "
                          "VSA:MASK:STITCH is OFF");
    }
    return {};
}

[[nodiscard]] Result<void> maybe_replan_for_coerced_rate(
    const VsaConfig& base_cfg,
    const HardwareCapabilities& caps,
    double center_freq_hz,
    double total_span_hz,
    double rbw_hz,
    dsp::SpectrumSegmentPlan& plan,
    bool& out_need_recapture,
    const CalibratedIqBurst& burst0) {
    out_need_recapture = false;
    const double act_fs = burst0.meta.sample_rate_hz;
    if (!(act_fs > 0.0) || std::abs(act_fs - plan.segments[0].sample_rate_hz) <= 1.0) return {};
    auto coerced = dsp::SegmentedSpectrumStitcher::plan_segments(
        center_freq_hz, total_span_hz, std::min(caps.usable_flat_bw_hz, act_fs * 0.8), act_fs,
        rbw_hz, /*lock_sample_rate=*/true);
    if (!coerced) return std::unexpected(coerced.error());
    if (base_cfg.stitch_mode == StitchMode::Off && coerced->segments.size() > 1) {
        return make_error(ErrorCode::HardwareCapabilityExceeded,
                          "Coerced hardware sample rate cannot cover requested span while "
                          "VSA:MASK:STITCH is OFF");
    }
    out_need_recapture =
        std::abs(coerced->segments[0].center_freq_hz - plan.segments[0].center_freq_hz) > 1.0 ||
        burst0.meta.samples_per_channel < coerced->fft_size;
    plan = std::move(*coerced);
    return {};
}

template <typename CaptureFn>
[[nodiscard]] Result<CalibratedIqBurst> capture_stitched_segment_with_fallback(
    const VsaConfig& base_cfg,
    const HardwareCapabilities& caps,
    const IRfDevice& device,
    const dsp::SegmentSpec& seg,
    std::size_t fft_size,
    std::size_t primary_ch,
    const std::optional<double>& loss_override_db,
    CaptureFn&& capture_fn) {
    const VsaConfig unboost =
        build_segment_vsa_config(base_cfg, caps, seg, fft_size, primary_ch, loss_override_db);
    const bool boost = base_cfg.mask_auto_gain && seg.is_outer_shoulder;
    auto burst = capture_fn(
        boost ? apply_outer_shoulder_auto_gain(unboost, base_cfg, caps, device, primary_ch)
              : unboost);
    const bool need_unboost_retry =
        boost && ((burst && burst->meta.is_saturated) ||
                  (!burst && burst.error().code == ErrorCode::DynamicRangeOverload));
    if (need_unboost_retry) {
        burst = capture_fn(unboost);
    }
    return burst;
}

} // namespace

Result<SpectrumTrace> HostEngine::capture_stitched_spectrum_impl(
    const VsaConfig& base_cfg,
    double center_freq_hz,
    double total_span_hz,
    double rbw_hz,
    const std::optional<double>& loss_override_db,
    double* primary_hw_gain_db_out,
    std::uint64_t* primary_cal_ver_out) {
    const auto& caps = device_->capabilities();
    if (auto ok = validate_stitch_span_bounds(base_cfg, caps, center_freq_hz, total_span_hz,
                                              loss_override_db);
        !ok) {
        return std::unexpected(ok.error());
    }
    auto plan_res = dsp::SegmentedSpectrumStitcher::plan_segments(
        center_freq_hz, total_span_hz, caps.usable_flat_bw_hz, caps.max_sample_rate_hz, rbw_hz);
    if (!plan_res) return std::unexpected(plan_res.error());

    const std::size_t primary_ch = base_cfg.channels.empty() ? 0 : base_cfg.channels[0];
    auto fft = dsp::create_default_fft_backend();
    std::vector<dsp::SegmentPsd> seg_psds;
    double best_dist_hz = std::numeric_limits<double>::infinity();
    double selected_gain_db = 0.0;
    std::uint64_t selected_cal_ver = 0;

    const auto capture_seg = [&](const dsp::SegmentSpec& seg) {
        return capture_stitched_segment_with_fallback(
            base_cfg, caps, *device_, seg, plan_res->fft_size, primary_ch, loss_override_db,
            [&](const VsaConfig& c) { return capture_calibrated_burst_arbitrated(c); });
    };

    for (std::size_t i = 0; i < plan_res->segments.size(); ++i) {
        auto burst = capture_seg(plan_res->segments[i]);
        if (!burst) return std::unexpected(burst.error());
        if (i == 0) {
            bool recap = false;
            if (auto r = maybe_replan_for_coerced_rate(base_cfg, caps, center_freq_hz,
                                                       total_span_hz, rbw_hz, *plan_res, recap,
                                                       *burst);
                !r) {
                return std::unexpected(r.error());
            }
            if (recap) {
                burst = capture_seg(plan_res->segments[0]);
                if (!burst) return std::unexpected(burst.error());
            }
        }
        const auto& seg = plan_res->segments[i];
        if (auto sat = verify_stitch_segment_saturation(caps, *burst, seg.center_freq_hz); !sat) {
            return std::unexpected(sat.error());
        }
        if (std::abs(seg.center_freq_hz - center_freq_hz) + 1e-3 < best_dist_hz) {
            best_dist_hz = std::abs(seg.center_freq_hz - center_freq_hz);
            selected_gain_db = burst->meta.hw_gain_db;
            selected_cal_ver = burst->meta.calibration_version;
        }
        auto psd = dsp::SegmentedSpectrumStitcher::compute_segment_psd_dbm(
            burst->channel_view(0), seg.center_freq_hz, burst->meta.sample_rate_hz,
            plan_res->fft_size, *fft);
        if (!psd) return std::unexpected(psd.error());
        seg_psds.push_back(std::move(*psd));
    }
    if (primary_hw_gain_db_out) *primary_hw_gain_db_out = selected_gain_db;
    if (primary_cal_ver_out) *primary_cal_ver_out = selected_cal_ver;
    return dsp::SegmentedSpectrumStitcher::stitch(*plan_res, seg_psds);
}

Result<SpectrumTrace> HostEngine::capture_stitched_spectrum_with_config(
    const VsaConfig& base_cfg,
    double center_freq_hz,
    double total_span_hz,
    double rbw_hz,
    const std::optional<double>& loss_override_db) {
    return capture_stitched_spectrum_impl(base_cfg, center_freq_hz, total_span_hz, rbw_hz,
                                          loss_override_db, nullptr);
}

Result<SpectrumTrace> HostEngine::capture_stitched_spectrum(
    double center_freq_hz,
    double total_span_hz,
    double rbw_hz,
    const std::optional<double>& loss_override_db) {
    return capture_stitched_spectrum_with_config(vsa_config(), center_freq_hz, total_span_hz,
                                                 rbw_hz, loss_override_db);
}

Result<MeasurementResult> HostEngine::run_stitched_mask_with_config(
    const VsaConfig& base_cfg,
    const std::string& standard_prefix,
    double total_span_hz,
    double rbw_hz,
    const ParameterMap& params) {
    const std::string key = to_upper(standard_prefix);
    auto mod = standards_.find_by_prefix(key);
    if (!mod) {
        return make_error(ErrorCode::StandardNotFound, "Unknown standard prefix: " + key);
    }
    VsaConfig eff_cfg = base_cfg;
    if (auto r = engine_detail::apply_loss_override_from_params(
            params, RfDirection::Rx, eff_cfg.path_loss_override_db,
            eff_cfg.channel_loss_override_db);
        !r) {
        return std::unexpected(r.error());
    }
    engine_detail::apply_fixture_override_from_params(params, eff_cfg.fixture_id);

    double primary_hw_gain_db = 0.0;
    std::uint64_t primary_cal_ver = 0;
    auto trace_res = capture_stitched_spectrum_impl(
        eff_cfg, eff_cfg.center_freq_hz, total_span_hz, rbw_hz, std::nullopt, &primary_hw_gain_db,
        &primary_cal_ver);
    if (!trace_res) {
        return std::unexpected(trace_res.error());
    }
    auto res = mod->evaluate_stitched_mask(*trace_res, eff_cfg.center_freq_hz, params);
    if (res) {
        if (res->spectrum.power_dbm.empty()) {
            res->spectrum = std::move(*trace_res);
        }
        res->center_freq_hz = eff_cfg.center_freq_hz;
        res->hw_gain_db = primary_hw_gain_db;
        res->calibration_version = primary_cal_ver;
        res->applied_fixture_loss_db = effective_vsa_loss_db_for(eff_cfg, 0);
        res->timestamp_ms = engine_detail::utc_now_epoch_ms();
    }
    return res;
}

Result<MeasurementResult> HostEngine::run_stitched_mask(const std::string& standard_prefix,
                                                        double total_span_hz,
                                                        double rbw_hz,
                                                        const ParameterMap& params) {
    const std::string key = to_upper(standard_prefix);
    auto eval_res =
        run_stitched_mask_with_config(vsa_config(), key, total_span_hz, rbw_hz, params);
    if (!eval_res) {
        return eval_res;
    }
    auto shared_eval = std::make_shared<MeasurementResult>(std::move(*eval_res));
    {
        std::lock_guard<std::mutex> lock(state_mu_);
        last_results_[key] = shared_eval;
    }
    return *shared_eval;
}

} // namespace astrolabe
