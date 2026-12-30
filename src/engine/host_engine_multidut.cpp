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
    if (stations_.find(key) == stations_.end() && stations_.size() >= kMaxStations) {
        return make_error(ErrorCode::InvalidArgument,
                          "Maximum bound Multi-DUT station count (64) exceeded");
    }
    auto& st = stations_[key];
    st.name = key;
    st.channels = channels;
    return {};
}

Result<void> HostEngine::unbind_station(const std::string& station_name) {
    const std::string key = to_upper(trim_view(station_name));
    if (key.empty()) {
        return make_error(ErrorCode::InvalidArgument, "Station name cannot be empty");
    }
    std::lock_guard<std::mutex> lock(state_mu_);
    const auto erased = stations_.erase(key);
    last_station_results_.erase(key);
    if (erased == 0) {
        return make_error(ErrorCode::InvalidArgument, "Station not bound: " + key);
    }
    return {};
}

void HostEngine::clear_stations() {
    std::lock_guard<std::mutex> lock(state_mu_);
    stations_.clear();
    last_station_results_.clear();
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
    const double actual_wide_fs_hz = wide_burst_res->meta.sample_rate_hz;
    const double required_span_hz = (sched.max_freq_hz - sched.min_freq_hz) + sched.bw_st_hz;
    if (actual_wide_fs_hz > 0.0 &&
        (actual_wide_fs_hz + 1.0 < required_span_hz ||
         (actual_wide_fs_hz / static_cast<double>(decim)) + 1.0 < sched.bw_st_hz)) {
        // Hardware coerced wideband sample rate below required Nyquist/passband: serialize safely.
        return run_serialized_stations(sched.plans);
    }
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
                *ctx, *device_, ddc_slab_pool_, plan, mid_freq_hz, wide_fs_hz, fs_st_hz, decim);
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
    auto sched = engine_detail::build_multi_dut_schedule_plan(
        list, base_cfg, device_->capabilities(), standards_);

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
            if (last_station_results_.find(st_name) == last_station_results_.end() &&
                last_station_results_.size() >= kMaxStations) {
                last_station_results_.erase(last_station_results_.begin());
            }
            last_station_results_[st_name] = std::make_shared<const MeasurementResult>(st_res);
        }
    }
    return report;
}

} // namespace astrolabe
