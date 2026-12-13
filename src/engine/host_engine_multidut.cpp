#include "host_engine_internal.hpp"

#include <astrolabe/core/string_utils.hpp>
#include <astrolabe/dsp/fir_filter.hpp>
#include <astrolabe/engine/host_engine.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <future>
#include <iterator>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <span>
#include <string>
#include <utility>
#include <vector>

namespace astrolabe {

namespace {

constexpr double kMaxSharedAgcRefSpreadDb = 10.0;
constexpr double kMaxWidebandSamples = 67108864.0;
constexpr double kMaxDdcDecimation = 256.0;

struct ScheduleConstraints {
    bool channels_disjoint{true};
    bool uniform_fs_hz{true};
    bool uniform_gain_mode{true};
    bool single_capture_all{true};
    bool immediate_trigger_all{true};
    bool ref_level_compatible{true};
    bool wide_samples_fit{false};
};

[[nodiscard]] engine_detail::StationPlan build_station_plan(const StationBinding& st,
                                                            const VsaConfig& base_cfg) {
    engine_detail::StationPlan plan;
    plan.st = st;
    plan.scfg = st.vsa_override.value_or(base_cfg);
    plan.scfg.center_freq_hz = st.center_freq_hz;
    plan.scfg.channels = st.channels;
    if (!st.fixture_id.empty()) plan.scfg.fixture_id = st.fixture_id;
    plan.merged_params = st.inst_default_params;
    for (const auto& [k, v] : st.params) {
        const std::string ku = to_upper(trim_view(k));
        std::erase_if(plan.merged_params,
                      [&](const auto& kv) { return to_upper(trim_view(kv.first)) == ku; });
        plan.merged_params[k] = v;
    }
    engine_detail::apply_fixture_override_from_params(plan.merged_params, plan.scfg.fixture_id);
    return plan;
}

void accumulate_station_metrics(const engine_detail::StationPlan& plan,
                                std::size_t idx,
                                double& first_fs_hz,
                                double& max_cap_time_s,
                                std::vector<bool>& used_ch,
                                engine_detail::ParallelSchedulePlan& sp,
                                ScheduleConstraints& flags) {
    const double st_fs_hz = std::max(1e3, plan.scfg.sample_rate_hz);
    if (idx == 0) {
        first_fs_hz = st_fs_hz;
        sp.min_ref_level_dbm = plan.scfg.ref_level_dbm;
        sp.max_ref_level_dbm = plan.scfg.ref_level_dbm;
        sp.shared_gain_override_db = plan.scfg.hw_gain_override_db;
    } else {
        if (std::abs(st_fs_hz - first_fs_hz) > 1.0) flags.uniform_fs_hz = false;
        sp.min_ref_level_dbm = std::min(sp.min_ref_level_dbm, plan.scfg.ref_level_dbm);
        sp.max_ref_level_dbm = std::max(sp.max_ref_level_dbm, plan.scfg.ref_level_dbm);
        const bool gain_mismatch =
            plan.scfg.hw_gain_override_db.has_value() != sp.shared_gain_override_db.has_value() ||
            (sp.shared_gain_override_db &&
             std::abs(*plan.scfg.hw_gain_override_db - *sp.shared_gain_override_db) > 1e-3);
        if (gain_mismatch) flags.uniform_gain_mode = false;
    }
    if (plan.scfg.capture_count != 1) flags.single_capture_all = false;
    if (plan.scfg.trigger_source != TriggerSource::Immediate) flags.immediate_trigger_all = false;

    sp.fs_st_hz = std::max(sp.fs_st_hz, st_fs_hz);
    sp.bw_st_hz = std::max(sp.bw_st_hz, std::max(1e3, plan.scfg.bandwidth_hz));
    max_cap_time_s = std::max(max_cap_time_s, plan.scfg.capture_time_s);
    sp.min_freq_hz = std::min(sp.min_freq_hz, plan.st.center_freq_hz);
    sp.max_freq_hz = std::max(sp.max_freq_hz, plan.st.center_freq_hz);
    for (std::size_t ch : plan.st.channels) {
        if (ch >= used_ch.size() || used_ch[ch]) {
            flags.channels_disjoint = false;
        } else {
            used_ch[ch] = true;
            sp.all_channels.push_back(ch);
        }
    }
}

[[nodiscard]] std::string format_arbitration_note(const engine_detail::ParallelSchedulePlan& sp,
                                                  const ScheduleConstraints& flags,
                                                  const HardwareCapabilities& caps,
                                                  double lo_span_hz) {
    using engine_detail::fmt_db;
    if (sp.can_parallel) return "Parallel Multi-DUT capture (shared LO window OK)";
    if (!caps.supports_multi_dut) return "Serialized (hardware does not support Multi-DUT)";
    if (sp.plans.size() <= 1) return "Single station execution";
    if (!flags.channels_disjoint) return "Serialized (overlapping or invalid physical RF channels)";
    if (!flags.uniform_fs_hz) return "Serialized (stations have heterogeneous sample rates)";
    if (!flags.uniform_gain_mode) return "Serialized (stations have heterogeneous manual VSA:GAIN settings)";
    if (!flags.ref_level_compatible) {
        return "Serialized (station VSA:REFL spread " +
               fmt_db(sp.max_ref_level_dbm - sp.min_ref_level_dbm) +
               " dB exceeds 10.00 dB shared-AGC limit)";
    }
    if (!flags.single_capture_all) return "Serialized (parallel capture requires VSA:CAPT:COUN == 1)";
    if (!flags.immediate_trigger_all) return "Serialized (parallel capture requires IMMEDIATE trigger)";
    if (!flags.wide_samples_fit) return "Serialized (wideband capture exceeds 64M sample or 1.0 s limit)";
    if (!std::isfinite(lo_span_hz) || lo_span_hz > caps.usable_flat_bw_hz) {
        return "Serialized (LO span " + fmt_db(lo_span_hz / 1e6) +
               " MHz exceeds shared analog LO window " + fmt_db(caps.usable_flat_bw_hz / 1e6) + " MHz)";
    }
    if ((lo_span_hz + sp.bw_st_hz) > caps.max_instantaneous_bw_hz) {
        return "Serialized (combined RF span " + fmt_db((lo_span_hz + sp.bw_st_hz) / 1e6) +
               " MHz exceeds instantaneous BW " + fmt_db(caps.max_instantaneous_bw_hz / 1e6) + " MHz)";
    }
    if (sp.wide_fs_hz > caps.max_sample_rate_hz) {
        return "Serialized (wideband sample rate " + fmt_db(sp.wide_fs_hz / 1e6) +
               " MS/s exceeds hardware max " + fmt_db(caps.max_sample_rate_hz / 1e6) + " MS/s)";
    }
    return "Serialized (DDC decimation factor " + fmt_db(sp.decim_f) + " exceeds 256x limit)";
}

void finalize_schedule_geometry(engine_detail::ParallelSchedulePlan& sp,
                                ScheduleConstraints& flags,
                                const HardwareCapabilities& caps,
                                double max_cap_time_s) {
    const double lo_span_hz = sp.max_freq_hz - sp.min_freq_hz;
    if (lo_span_hz <= 1.0) {
        sp.decim_f = 1.0;
        sp.wide_fs_hz = sp.fs_st_hz;
        sp.wide_bw_hz = std::min(caps.max_instantaneous_bw_hz, sp.bw_st_hz);
    } else {
        sp.decim_f = std::max(1.0, std::ceil(((lo_span_hz + sp.fs_st_hz) * 1.25) / sp.fs_st_hz));
        sp.wide_fs_hz = sp.decim_f * sp.fs_st_hz;
        sp.wide_bw_hz = std::min(caps.max_instantaneous_bw_hz,
                                 std::max(lo_span_hz + sp.bw_st_hz, sp.wide_fs_hz * 0.8));
    }
    sp.wide_cap_time_s = std::max(max_cap_time_s, 64.0 / sp.fs_st_hz);
    flags.ref_level_compatible =
        sp.shared_gain_override_db.has_value() ||
        (std::isfinite(sp.min_ref_level_dbm) && std::isfinite(sp.max_ref_level_dbm) &&
         (sp.max_ref_level_dbm - sp.min_ref_level_dbm) <= kMaxSharedAgcRefSpreadDb);
    flags.wide_samples_fit =
        (sp.wide_cap_time_s <= 1.0) && ((sp.wide_fs_hz * sp.wide_cap_time_s) <= kMaxWidebandSamples);
    sp.can_parallel =
        caps.supports_multi_dut && sp.plans.size() > 1 && flags.channels_disjoint &&
        flags.uniform_fs_hz && flags.uniform_gain_mode && flags.ref_level_compatible &&
        flags.single_capture_all && flags.immediate_trigger_all && flags.wide_samples_fit &&
        std::isfinite(lo_span_hz) && (sp.decim_f <= kMaxDdcDecimation) &&
        (lo_span_hz <= caps.usable_flat_bw_hz) && (sp.wide_fs_hz <= caps.max_sample_rate_hz) &&
        ((lo_span_hz + sp.bw_st_hz) <= caps.max_instantaneous_bw_hz);
    sp.arbitration_note = format_arbitration_note(sp, flags, caps, lo_span_hz);
}

[[nodiscard]] engine_detail::ParallelSchedulePlan build_schedule_plan(
    const std::vector<StationBinding>& list,
    const VsaConfig& base_cfg,
    const HardwareCapabilities& caps) {
    engine_detail::ParallelSchedulePlan sp;
    sp.plans.reserve(list.size());
    sp.min_freq_hz = list.front().center_freq_hz;
    sp.max_freq_hz = list.front().center_freq_hz;
    sp.min_ref_level_dbm = base_cfg.ref_level_dbm;
    sp.max_ref_level_dbm = base_cfg.ref_level_dbm;

    ScheduleConstraints flags;
    double first_fs_hz = 0.0;
    double max_cap_time_s = 0.0;
    std::vector<bool> used_ch(caps.num_rx_channels, false);
    for (std::size_t idx = 0; idx < list.size(); ++idx) {
        auto plan = build_station_plan(list[idx], base_cfg);
        accumulate_station_metrics(plan, idx, first_fs_hz, max_cap_time_s, used_ch, sp, flags);
        sp.plans.push_back(std::move(plan));
    }
    finalize_schedule_geometry(sp, flags, caps, max_cap_time_s);
    return sp;
}

[[nodiscard]] Result<std::shared_ptr<IStandardModule>> validate_station_plan(
    const StandardRegistry& standards,
    const IRfDevice& device,
    engine_detail::StationPlan& plan) {
    const auto& st = plan.st;
    auto mod = standards.find_by_prefix(st.standard_prefix);
    if (!mod) {
        return make_error(ErrorCode::StandardNotFound,
                          "Unknown standard for station " + st.name + ": " + st.standard_prefix);
    }
    if (auto ov = engine_detail::apply_loss_override_from_params(
            plan.merged_params, RfDirection::Rx, plan.scfg.path_loss_override_db,
            plan.scfg.channel_loss_override_db);
        !ov) {
        return std::unexpected(ov.error());
    }
    if (auto v = device.validate_vsa_config(plan.scfg); !v) return std::unexpected(v.error());
    const auto sig = mod->signal_characteristics(plan.scfg, plan.merged_params);
    if (auto p = engine_detail::check_pre_capture_dynamic_range(device.capabilities(), plan.scfg, sig);
        !p) {
        return std::unexpected(p.error());
    }
    return mod;
}

[[nodiscard]] Result<MeasurementResult> demodulate_station_burst(
    const IStandardModule& mod,
    const CalibratedIqBurst& burst,
    const engine_detail::StationPlan& plan) {
    auto demod = mod.create_demodulator();
    if (!demod) {
        return make_error(ErrorCode::NotSupported,
                          "Standard does not provide demodulator: " + plan.st.standard_prefix);
    }
    auto r = demod->analyze(burst, plan.merged_params);
    if (r) engine_detail::attach_capture_visuals(*r, burst, plan.scfg);
    return r;
}

[[nodiscard]] Result<std::vector<std::optional<double>>> prepare_wideband_station_losses(
    engine_detail::ParallelSchedulePlan& sched,
    const StandardRegistry& standards,
    const IRfDevice& device) {
    std::vector<std::optional<double>> wide_ch_losses_db(sched.all_channels.size(), std::nullopt);
    for (auto& plan : sched.plans) {
        if (auto mod_res = validate_station_plan(standards, device, plan); !mod_res) {
            return std::unexpected(mod_res.error());
        }
        double st_loss_db = 0.0;
        for (std::size_t c = 0; c < plan.st.channels.size(); ++c) {
            const std::size_t phys_ch = plan.st.channels[c];
            const double ch_loss_db = resolve_channel_loss_db(plan.scfg, c, phys_ch, [&](std::size_t p) {
                return device.lookup_fixture_loss_db(plan.st.center_freq_hz, p, RfDirection::Rx,
                                                     plan.scfg.fixture_id);
            });
            st_loss_db = (c == 0) ? ch_loss_db : std::max(st_loss_db, ch_loss_db);
            const auto it = std::find(sched.all_channels.begin(), sched.all_channels.end(), phys_ch);
            if (it != sched.all_channels.end()) {
                wide_ch_losses_db[static_cast<std::size_t>(
                    std::distance(sched.all_channels.begin(), it))] = ch_loss_db;
            }
        }
        plan.applied_loss_db = st_loss_db;
    }
    return wide_ch_losses_db;
}

[[nodiscard]] VsaConfig build_wideband_vsa_config(
    const VsaConfig& base_cfg,
    const engine_detail::ParallelSchedulePlan& sched,
    double mid_freq_hz,
    std::vector<std::optional<double>> wide_ch_losses_db) {
    VsaConfig wide_cfg = base_cfg;
    wide_cfg.center_freq_hz = mid_freq_hz;
    wide_cfg.sample_rate_hz = sched.wide_fs_hz;
    wide_cfg.bandwidth_hz = sched.wide_bw_hz;
    wide_cfg.ref_level_dbm = sched.max_ref_level_dbm;
    wide_cfg.hw_gain_override_db = sched.shared_gain_override_db;
    wide_cfg.capture_time_s = sched.wide_cap_time_s;
    wide_cfg.capture_count = 1;
    wide_cfg.trigger_source = TriggerSource::Immediate;
    wide_cfg.channels = sched.all_channels;
    wide_cfg.path_loss_override_db.reset();
    wide_cfg.channel_loss_override_db = std::move(wide_ch_losses_db);
    return wide_cfg;
}

[[nodiscard]] std::shared_ptr<engine_detail::SharedDdcCtx> build_shared_ddc_ctx(
    CalibratedIqBurst wide_burst,
    std::vector<std::size_t> all_channels,
    std::size_t decim) {
    auto ctx = std::make_shared<engine_detail::SharedDdcCtx>();
    ctx->wide_burst = std::move(wide_burst);
    ctx->all_channels = std::move(all_channels);
    if (decim > 1) {
        const std::size_t lpf_taps = std::min<std::size_t>(2049, (decim * 8) | 1u);
        ctx->ddc_lpf = dsp::build_lowpass_fir(0.42 / static_cast<double>(decim), lpf_taps);
    }
    return ctx;
}

[[nodiscard]] Result<std::vector<std::pair<std::string, MeasurementResult>>>
collect_station_futures(std::span<const engine_detail::StationPlan> plans,
                        std::vector<std::future<Result<MeasurementResult>>>& futs) {
    std::vector<std::pair<std::string, MeasurementResult>> results;
    results.reserve(plans.size());
    std::optional<Error> first_err;
    for (std::size_t i = 0; i < plans.size(); ++i) {
        auto r = futs[i].get();
        if (!r) {
            if (!first_err) first_err = r.error();
        } else if (!first_err) {
            results.emplace_back(plans[i].st.name, std::move(*r));
        }
    }
    if (first_err) return std::unexpected(*first_err);
    return results;
}

} // namespace

Result<void> HostEngine::bind_station(const std::string& station_name,
                                      const std::vector<std::size_t>& channels) {
    const std::string trimmed_name = trim(station_name);
    if (trimmed_name.empty() || channels.empty()) {
        return make_error(ErrorCode::InvalidArgument, "Station name and channels cannot be empty");
    }
    const auto& caps = device_->capabilities();
    std::vector<bool> seen(caps.num_rx_channels, false);
    for (std::size_t ch : channels) {
        if (ch >= caps.num_rx_channels || seen[ch]) {
            return make_error(ErrorCode::HardwareCapabilityExceeded,
                              "Invalid or duplicate channel " + std::to_string(ch) + " for " +
                                  caps.model_name);
        }
        seen[ch] = true;
    }
    std::lock_guard<std::mutex> lock(state_mu_);
    const std::string key = to_upper(trimmed_name);
    auto& st = stations_[key];
    st.name = key;
    st.channels = channels;
    return {};
}

Result<void> HostEngine::configure_station(const std::string& station_name,
                                           const std::string& standard_prefix,
                                           double center_freq_hz,
                                           const ParameterMap& params) {
    const auto& caps = device_->capabilities();
    if (!std::isfinite(center_freq_hz) || center_freq_hz < caps.min_freq_hz ||
        center_freq_hz > caps.max_freq_hz) {
        return make_error(ErrorCode::HardwareCapabilityExceeded,
                          "Station frequency outside " + caps.model_name + " range");
    }
    std::lock_guard<std::mutex> lock(state_mu_);
    const std::string key = to_upper(trim_view(station_name));
    auto it = stations_.find(key);
    if (it == stations_.end()) return make_error(ErrorCode::InvalidArgument, "Station not bound: " + key);
    it->second.standard_prefix = to_upper(trim_view(standard_prefix));
    it->second.center_freq_hz = center_freq_hz;
    it->second.params = params;
    it->second.fixture_id.clear();
    engine_detail::apply_fixture_override_from_params(params, it->second.fixture_id);
    return {};
}

void HostEngine::sync_station_inst_context(const std::string& station_name,
                                           std::optional<VsaConfig> vsa_override,
                                           std::string fixture_id,
                                           ParameterMap inst_default_params) {
    std::lock_guard<std::mutex> lock(state_mu_);
    auto it = stations_.find(to_upper(trim_view(station_name)));
    if (it == stations_.end()) return;
    it->second.vsa_override = std::move(vsa_override);
    const std::string norm_fix = to_upper(trim(fixture_id));
    it->second.fixture_id = (norm_fix.empty() || norm_fix == "AUTO") ? std::string{} : norm_fix;
    it->second.inst_default_params = std::move(inst_default_params);
}

std::vector<StationBinding> HostEngine::list_stations() const {
    std::lock_guard<std::mutex> lock(state_mu_);
    std::vector<StationBinding> out;
    out.reserve(stations_.size());
    for (const auto& [_, st] : stations_) out.push_back(st);
    return out;
}

Result<std::vector<std::pair<std::string, MeasurementResult>>>
HostEngine::run_parallel_wideband_stations(engine_detail::ParallelSchedulePlan& sched,
                                           const VsaConfig& base_cfg) {
    auto losses_res = prepare_wideband_station_losses(sched, standards_, *device_);
    if (!losses_res) return std::unexpected(losses_res.error());
    const auto decim = std::max<std::size_t>(1, static_cast<std::size_t>(std::llround(sched.decim_f)));
    const double mid_freq_hz = 0.5 * (sched.min_freq_hz + sched.max_freq_hz);
    const VsaConfig wide_cfg =
        build_wideband_vsa_config(base_cfg, sched, mid_freq_hz, std::move(*losses_res));

    auto wide_burst_res = capture_calibrated_burst_arbitrated(wide_cfg);
    if (!wide_burst_res) return std::unexpected(wide_burst_res.error());
    // Heap-share read-only DDC context across worker futures so early errors never dangle.
    auto ctx = build_shared_ddc_ctx(std::move(*wide_burst_res), std::move(sched.all_channels), decim);

    std::vector<std::future<Result<MeasurementResult>>> futs;
    engine_detail::FutureDrainGuard<Result<MeasurementResult>> drain_guard{futs};
    futs.reserve(sched.plans.size());
    const double wide_fs_hz = sched.wide_fs_hz;
    const double fs_st_hz = sched.fs_st_hz;
    for (const auto& plan : sched.plans) {
        futs.push_back(pool_.submit([this, ctx, mid_freq_hz, wide_fs_hz, fs_st_hz, decim,
                                     plan]() -> Result<MeasurementResult> {
            auto mod = standards_.find_by_prefix(plan.st.standard_prefix);
            if (!mod) {
                return make_error(ErrorCode::StandardNotFound, "Unknown standard: " + plan.st.standard_prefix);
            }
            if (ctx->wide_burst.meta.samples_per_channel / decim < 64) {
                return make_error(ErrorCode::InvalidArgument, "Decimated station burst has fewer than 64 samples");
            }
            auto st_burst = engine_detail::extract_station_burst_ddc(
                *ctx, ddc_slab_pool_, plan, mid_freq_hz, wide_fs_hz, fs_st_hz, decim);
            const auto sig = mod->signal_characteristics(plan.scfg, plan.merged_params);
            if (auto p2 = engine_detail::check_post_capture_dynamic_range(
                    device_->capabilities(), plan.scfg, sig, st_burst);
                !p2) {
                return std::unexpected(p2.error());
            }
            return demodulate_station_burst(*mod, st_burst, plan);
        }));
    }
    return collect_station_futures(sched.plans, futs);
}

Result<std::vector<std::pair<std::string, MeasurementResult>>>
HostEngine::run_serialized_stations(std::span<engine_detail::StationPlan> plans) {
    std::vector<std::pair<std::string, MeasurementResult>> results;
    results.reserve(plans.size());
    for (const auto& plan : plans) {
        auto r = initiate_measurement_with_config(plan.scfg, plan.st.standard_prefix, plan.merged_params);
        if (!r) return std::unexpected(r.error());
        results.emplace_back(plan.st.name, std::move(*r));
    }
    return results;
}

Result<MultiDutRunReport> HostEngine::run_parallel_stations() {
    const auto list = list_stations();
    if (list.empty()) return make_error(ErrorCode::InvalidArgument, "No Multi-DUT stations bound");

    const VsaConfig base_cfg = vsa_config();
    auto sched = build_schedule_plan(list, base_cfg, device_->capabilities());

    MultiDutRunReport report;
    report.executed_in_parallel = sched.can_parallel;
    report.arbitration_note = std::move(sched.arbitration_note);

    auto res = sched.can_parallel ? run_parallel_wideband_stations(sched, base_cfg)
                                  : run_serialized_stations(sched.plans);
    if (!res) return std::unexpected(res.error());
    report.station_results = std::move(*res);

    {
        std::lock_guard<std::mutex> lock(state_mu_);
        for (const auto& [st_name, st_res] : report.station_results) {
            last_results_[st_name] = std::make_shared<const MeasurementResult>(st_res);
        }
    }
    return report;
}

} // namespace astrolabe
