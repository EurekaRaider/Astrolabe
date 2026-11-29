#include "host_engine_internal.hpp"

#include <astrolabe/core/string_utils.hpp>
#include <astrolabe/dsp/fir_filter.hpp>
#include <astrolabe/dsp/simd_ops.hpp>
#include <astrolabe/engine/host_engine.hpp>

#include <algorithm>
#include <cmath>
#include <future>
#include <numbers>
#include <vector>

namespace astrolabe {

namespace {

struct StationPlan {
    StationBinding st;
    VsaConfig scfg;
    ParameterMap merged_params;
    double applied_loss_db{0.0};
};

struct ParallelSchedulePlan {
    std::vector<StationPlan> plans;
    std::vector<std::size_t> all_channels;
    double min_freq_hz{0.0};
    double max_freq_hz{0.0};
    double fs_st{1e3};
    double bw_st{1e3};
    double decim_f{1.0};
    double wide_fs{1e3};
    double wide_bw{1e3};
    double wide_cap_time_s{0.0};
    double max_ref_level_dbm{0.0};
    std::optional<double> shared_gain_override_db;
    bool can_parallel{false};
    std::string arbitration_note;
};

struct SharedDdcCtx {
    CalibratedIqBurst wide_burst;
    std::vector<std::size_t> all_channels;
    std::vector<float> ddc_lpf;
};

ParallelSchedulePlan build_schedule_plan(const std::vector<StationBinding>& list,
                                         const VsaConfig& base_cfg,
                                         const HardwareCapabilities& caps) {
    ParallelSchedulePlan sp;
    sp.plans.reserve(list.size());
    sp.min_freq_hz = list.front().center_freq_hz;
    sp.max_freq_hz = list.front().center_freq_hz;
    sp.max_ref_level_dbm = base_cfg.ref_level_dbm;

    bool channels_disjoint = true;
    bool uniform_fs = true;
    bool uniform_gain_mode = true;
    double first_fs = 0.0;
    double max_cap_time_s = 0.0;
    std::vector<bool> used_ch(caps.num_rx_channels, false);

    for (std::size_t idx = 0; idx < list.size(); ++idx) {
        const auto& st = list[idx];
        StationPlan plan;
        plan.st = st;
        plan.scfg = st.vsa_override.value_or(base_cfg);
        plan.scfg.center_freq_hz = st.center_freq_hz;
        plan.scfg.channels = st.channels;
        if (!st.fixture_id.empty()) {
            plan.scfg.fixture_id = st.fixture_id;
        }
        plan.merged_params = st.inst_default_params;
        for (const auto& [k, v] : st.params) {
            plan.merged_params[k] = v;
        }
        if (auto fit = plan.merged_params.find("fixture");
            fit != plan.merged_params.end() && !trim_view(fit->second).empty()) {
            plan.scfg.fixture_id = to_upper(trim(fit->second));
        }

        const double st_fs = std::max(1e3, plan.scfg.sample_rate_hz);
        if (idx == 0) {
            first_fs = st_fs;
            sp.max_ref_level_dbm = plan.scfg.ref_level_dbm;
            sp.shared_gain_override_db = plan.scfg.hw_gain_override_db;
        } else {
            if (std::abs(st_fs - first_fs) > 1.0) uniform_fs = false;
            sp.max_ref_level_dbm = std::max(sp.max_ref_level_dbm, plan.scfg.ref_level_dbm);
            const bool gain_mismatch =
                plan.scfg.hw_gain_override_db.has_value() != sp.shared_gain_override_db.has_value() ||
                (sp.shared_gain_override_db &&
                 std::abs(*plan.scfg.hw_gain_override_db - *sp.shared_gain_override_db) > 1e-3);
            if (gain_mismatch) uniform_gain_mode = false;
        }
        sp.fs_st = std::max(sp.fs_st, st_fs);
        sp.bw_st = std::max(sp.bw_st, std::max(1e3, plan.scfg.bandwidth_hz));
        max_cap_time_s = std::max(max_cap_time_s, plan.scfg.capture_time_s);
        sp.min_freq_hz = std::min(sp.min_freq_hz, st.center_freq_hz);
        sp.max_freq_hz = std::max(sp.max_freq_hz, st.center_freq_hz);

        for (std::size_t ch : st.channels) {
            if (ch >= used_ch.size() || used_ch[ch]) {
                channels_disjoint = false;
            } else {
                used_ch[ch] = true;
                sp.all_channels.push_back(ch);
            }
        }
        sp.plans.push_back(std::move(plan));
    }

    const double lo_span_hz = sp.max_freq_hz - sp.min_freq_hz;
    sp.decim_f = std::max(1.0, std::ceil(((lo_span_hz + sp.fs_st) * 1.25) / sp.fs_st));
    sp.wide_fs = sp.decim_f * sp.fs_st;
    sp.wide_bw = std::min(caps.max_instantaneous_bw_hz,
                          std::max(lo_span_hz + sp.bw_st, sp.wide_fs * 0.8));
    sp.wide_cap_time_s = std::max(max_cap_time_s, 64.0 / sp.fs_st);

    const bool wide_samples_fit =
        (sp.wide_cap_time_s <= 1.0) && ((sp.wide_fs * sp.wide_cap_time_s) <= 67108864.0);
    sp.can_parallel =
        caps.supports_multi_dut && sp.plans.size() > 1 && channels_disjoint && uniform_fs &&
        uniform_gain_mode && wide_samples_fit && std::isfinite(lo_span_hz) &&
        (sp.decim_f <= 256.0) && (lo_span_hz <= caps.usable_flat_bw_hz) &&
        (sp.wide_fs <= caps.max_sample_rate_hz) &&
        ((lo_span_hz + sp.bw_st) <= caps.max_instantaneous_bw_hz);

    if (sp.can_parallel) {
        sp.arbitration_note = "Parallel Multi-DUT capture (shared LO window OK)";
    } else if (!caps.supports_multi_dut) {
        sp.arbitration_note = "Serialized (hardware does not support Multi-DUT)";
    } else if (!channels_disjoint) {
        sp.arbitration_note = "Serialized (overlapping physical RF channels)";
    } else if (!uniform_fs) {
        sp.arbitration_note = "Serialized (stations have heterogeneous sample rates)";
    } else if (!uniform_gain_mode) {
        sp.arbitration_note = "Serialized (stations have heterogeneous manual VSA:GAIN settings)";
    } else if (!wide_samples_fit) {
        sp.arbitration_note = "Serialized (combined wideband capture exceeds 64M sample limit)";
    } else if (lo_span_hz > caps.usable_flat_bw_hz || sp.wide_fs > caps.max_sample_rate_hz ||
               (lo_span_hz + sp.bw_st) > caps.max_instantaneous_bw_hz || sp.decim_f > 256.0) {
        sp.arbitration_note =
            "Serialized (LO span " + engine_detail::fmt_db(lo_span_hz / 1e6) +
            " MHz exceeds shared analog LO window " +
            engine_detail::fmt_db(caps.usable_flat_bw_hz / 1e6) + " MHz)";
    } else {
        sp.arbitration_note = "Single station execution";
    }
    return sp;
}

void decimate_shifted_channel(std::span<const ComplexF> shifted,
                              std::span<const float> ddc_lpf,
                              std::size_t decim,
                              std::span<ComplexF> out_ch) {
    if (decim == 1) {
        std::copy_n(shifted.data(), out_ch.size(), out_ch.data());
        return;
    }
    const std::size_t wide_n = shifted.size();
    const std::size_t half_tap = ddc_lpf.size() / 2;
    for (std::size_t k = 0; k < out_ch.size(); ++k) {
        const auto center = static_cast<std::int64_t>(k * decim);
        float acc_re = 0.0f;
        float acc_im = 0.0f;
        for (std::size_t m = 0; m < ddc_lpf.size(); ++m) {
            const std::int64_t idx =
                center + static_cast<std::int64_t>(m) - static_cast<std::int64_t>(half_tap);
            if (idx >= 0 && static_cast<std::size_t>(idx) < wide_n) {
                const auto& s = shifted[static_cast<std::size_t>(idx)];
                const float w = ddc_lpf[m];
                acc_re += s.real() * w;
                acc_im += s.imag() * w;
            }
        }
        out_ch[k] = ComplexF(acc_re, acc_im);
    }
}

CalibratedIqBurst extract_station_burst_ddc(const SharedDdcCtx& ctx,
                                            AlignedSlabPool<ComplexF>& slab_pool,
                                            const StationPlan& plan,
                                            double mid_freq_hz,
                                            double wide_fs,
                                            double fs_st,
                                            std::size_t decim) {
    const auto& st = plan.st;
    const std::size_t wide_n = ctx.wide_burst.meta.samples_per_channel;
    const std::size_t out_n = wide_n / decim;
    const double actual_wide_fs =
        (ctx.wide_burst.meta.sample_rate_hz > 0.0) ? ctx.wide_burst.meta.sample_rate_hz : wide_fs;
    const double actual_st_fs =
        (ctx.wide_burst.meta.sample_rate_hz > 0.0) ? (actual_wide_fs / static_cast<double>(decim))
                                                   : fs_st;

    CalibratedIqBurst st_burst;
    st_burst.meta = ctx.wide_burst.meta;
    st_burst.meta.center_freq_hz = st.center_freq_hz;
    st_burst.meta.sample_rate_hz = actual_st_fs;
    st_burst.meta.bandwidth_hz = std::max(1e3, plan.scfg.bandwidth_hz);
    st_burst.meta.num_channels = st.channels.size();
    st_burst.meta.samples_per_channel = out_n;
    st_burst.meta.applied_fixture_loss_db = plan.applied_loss_db;
    st_burst.meta.channel_fixture_loss_db.clear();
    st_burst.meta.channel_hw_gains_db.clear();
    st_burst.samples.resize(st.channels.size() * out_n);

    const double df_hz = st.center_freq_hz - mid_freq_hz;
    const double dphi = -2.0 * std::numbers::pi * df_hz / actual_wide_fs;

    for (std::size_t c = 0; c < st.channels.size(); ++c) {
        const auto it = std::find(ctx.all_channels.begin(), ctx.all_channels.end(), st.channels[c]);
        const auto wide_ch_idx =
            static_cast<std::size_t>(std::distance(ctx.all_channels.begin(), it));
        if (wide_ch_idx < ctx.wide_burst.meta.channel_fixture_loss_db.size()) {
            st_burst.meta.channel_fixture_loss_db.push_back(
                ctx.wide_burst.meta.channel_fixture_loss_db[wide_ch_idx]);
        }
        if (wide_ch_idx < ctx.wide_burst.meta.channel_hw_gains_db.size()) {
            st_burst.meta.channel_hw_gains_db.push_back(
                ctx.wide_burst.meta.channel_hw_gains_db[wide_ch_idx]);
        }
        const auto wide_ch = ctx.wide_burst.channel_view(wide_ch_idx);
        auto out_ch = st_burst.channel_mutable_view(c);

        if (decim == 1 && std::abs(df_hz) < 1e-3) {
            std::copy_n(wide_ch.data(), out_n, out_ch.data());
            continue;
        }

        auto lease = slab_pool.acquire();
        std::vector<ComplexF> fallback_buf;
        std::span<ComplexF> shifted;
        if (lease && lease.capacity() >= wide_n) {
            shifted = lease.span(wide_n);
        } else {
            fallback_buf.resize(wide_n);
            shifted = fallback_buf;
        }
        std::copy_n(wide_ch.data(), wide_n, shifted.data());
        dsp::frequency_shift_inplace(shifted, dphi);
        decimate_shifted_channel(shifted, ctx.ddc_lpf, decim, out_ch);
    }
    return st_burst;
}

Result<std::shared_ptr<IStandardModule>> validate_station_plan(
    const StandardRegistry& standards,
    const IRfDevice& device,
    StationPlan& plan) {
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
    if (auto v = device.validate_vsa_config(plan.scfg); !v) {
        return std::unexpected(v.error());
    }
    const auto sig = mod->signal_characteristics(plan.scfg, plan.merged_params);
    if (auto p = engine_detail::check_pre_capture_dynamic_range(device.capabilities(), plan.scfg,
                                                                sig);
        !p) {
        return std::unexpected(p.error());
    }
    return mod;
}

Result<MeasurementResult> demodulate_station_burst(
    const IStandardModule& mod,
    const CalibratedIqBurst& burst,
    const StationPlan& plan) {
    auto demod = mod.create_demodulator();
    if (!demod) {
        return make_error(ErrorCode::NotSupported,
                          "Standard does not provide demodulator: " + plan.st.standard_prefix);
    }
    auto r = demod->analyze(burst, plan.merged_params);
    if (r) {
        engine_detail::attach_capture_visuals(*r, burst, plan.scfg);
    }
    return r;
}

} // namespace

Result<void> HostEngine::bind_station(const std::string& station_name,
                                      const std::vector<std::size_t>& channels) {
    if (station_name.empty() || channels.empty()) {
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
    const std::string key = to_upper(station_name);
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
    const std::string key = to_upper(station_name);
    auto it = stations_.find(key);
    if (it == stations_.end()) {
        return make_error(ErrorCode::InvalidArgument, "Station not bound: " + key);
    }
    it->second.standard_prefix = to_upper(standard_prefix);
    it->second.center_freq_hz = center_freq_hz;
    it->second.params = params;
    if (auto fit = params.find("fixture"); fit != params.end() && !trim_view(fit->second).empty()) {
        it->second.fixture_id = to_upper(trim(fit->second));
    }
    return {};
}

void HostEngine::sync_station_inst_context(const std::string& station_name,
                                           std::optional<VsaConfig> vsa_override,
                                           std::string fixture_id,
                                           ParameterMap inst_default_params) {
    std::lock_guard<std::mutex> lock(state_mu_);
    auto it = stations_.find(to_upper(station_name));
    if (it == stations_.end()) return;
    it->second.vsa_override = std::move(vsa_override);
    if (!fixture_id.empty()) it->second.fixture_id = to_upper(trim(fixture_id));
    it->second.inst_default_params = std::move(inst_default_params);
}

std::vector<StationBinding> HostEngine::list_stations() const {
    std::lock_guard<std::mutex> lock(state_mu_);
    std::vector<StationBinding> out;
    out.reserve(stations_.size());
    for (const auto& [_, st] : stations_) out.push_back(st);
    return out;
}

Result<MultiDutRunReport> HostEngine::run_parallel_stations() {
    const auto list = list_stations();
    if (list.empty()) return make_error(ErrorCode::InvalidArgument, "No Multi-DUT stations bound");

    const auto& caps = device_->capabilities();
    const VsaConfig base_cfg = vsa_config();
    auto sched = build_schedule_plan(list, base_cfg, caps);

    MultiDutRunReport report;
    report.executed_in_parallel = sched.can_parallel;
    report.arbitration_note = std::move(sched.arbitration_note);

    if (sched.can_parallel) {
        std::vector<std::optional<double>> wide_ch_losses(sched.all_channels.size(), std::nullopt);
        for (auto& plan : sched.plans) {
            if (auto mod_res = validate_station_plan(standards_, *device_, plan); !mod_res) {
                return std::unexpected(mod_res.error());
            }
            double st_loss_db = 0.0;
            for (std::size_t c = 0; c < plan.st.channels.size(); ++c) {
                const std::size_t phys_ch = plan.st.channels[c];
                const double ch_loss = resolve_channel_loss_db(
                    plan.scfg, c, phys_ch, [&](std::size_t p) {
                        return device_->lookup_fixture_loss_db(
                            plan.st.center_freq_hz, p, RfDirection::Rx, plan.scfg.fixture_id);
                    });
                st_loss_db = (c == 0) ? ch_loss : std::max(st_loss_db, ch_loss);
                const auto it =
                    std::find(sched.all_channels.begin(), sched.all_channels.end(), phys_ch);
                if (it != sched.all_channels.end()) {
                    const auto wide_idx =
                        static_cast<std::size_t>(std::distance(sched.all_channels.begin(), it));
                    wide_ch_losses[wide_idx] = ch_loss;
                }
            }
            plan.applied_loss_db = st_loss_db;
        }

        const auto decim = static_cast<std::size_t>(sched.decim_f);
        const double mid_freq_hz = 0.5 * (sched.min_freq_hz + sched.max_freq_hz);
        VsaConfig wide_cfg = base_cfg;
        wide_cfg.center_freq_hz = mid_freq_hz;
        wide_cfg.sample_rate_hz = sched.wide_fs;
        wide_cfg.bandwidth_hz = sched.wide_bw;
        wide_cfg.ref_level_dbm = sched.max_ref_level_dbm;
        wide_cfg.hw_gain_override_db = sched.shared_gain_override_db;
        wide_cfg.capture_time_s = sched.wide_cap_time_s;
        wide_cfg.channels = sched.all_channels;
        wide_cfg.path_loss_override_db.reset();
        wide_cfg.channel_loss_override_db = std::move(wide_ch_losses);

        auto wide_burst_res = capture_calibrated_burst_arbitrated(wide_cfg);
        if (!wide_burst_res) {
            return std::unexpected(wide_burst_res.error());
        }

        // Heap-share read-only DDC context across worker futures so early errors never dangle.
        auto ctx = std::make_shared<SharedDdcCtx>();
        ctx->wide_burst = std::move(*wide_burst_res);
        ctx->all_channels = std::move(sched.all_channels);
        if (decim > 1) {
            const std::size_t lpf_taps = std::min<std::size_t>(2049, (decim * 8) | 1u);
            ctx->ddc_lpf = dsp::build_lowpass_fir(0.42 / static_cast<double>(decim), lpf_taps);
        }

        std::vector<std::future<Result<MeasurementResult>>> futs;
        engine_detail::FutureDrainGuard<Result<MeasurementResult>> drain_guard{futs};
        futs.reserve(sched.plans.size());
        const double wide_fs = sched.wide_fs;
        const double fs_st = sched.fs_st;
        for (const auto& plan : sched.plans) {
            futs.push_back(pool_.submit([this, ctx, mid_freq_hz, wide_fs, fs_st, decim,
                                         plan]() -> Result<MeasurementResult> {
                auto mod = standards_.find_by_prefix(plan.st.standard_prefix);
                if (!mod) {
                    return make_error(ErrorCode::StandardNotFound,
                                      "Unknown standard: " + plan.st.standard_prefix);
                }
                if (ctx->wide_burst.meta.samples_per_channel / decim < 64) {
                    return make_error(ErrorCode::InvalidArgument,
                                      "Decimated station burst has fewer than 64 samples");
                }
                auto st_burst = extract_station_burst_ddc(*ctx, ddc_slab_pool_, plan, mid_freq_hz,
                                                          wide_fs, fs_st, decim);
                const auto sig = mod->signal_characteristics(plan.scfg, plan.merged_params);
                if (auto p2 = engine_detail::check_post_capture_dynamic_range(
                        device_->capabilities(), plan.scfg, sig, st_burst);
                    !p2) {
                    return std::unexpected(p2.error());
                }
                return demodulate_station_burst(*mod, st_burst, plan);
            }));
        }

        // Drain EVERY worker future deterministically before returning.
        std::optional<Error> first_err;
        for (std::size_t i = 0; i < sched.plans.size(); ++i) {
            auto r = futs[i].get();
            if (!r) {
                if (!first_err) first_err = r.error();
            } else if (!first_err) {
                report.station_results.emplace_back(sched.plans[i].st.name, std::move(*r));
            }
        }
        if (first_err) return std::unexpected(*first_err);
    } else {
        // Safe serialized fallback when LO span or configs prevent a single shared capture.
        for (auto& plan : sched.plans) {
            auto mod_res = validate_station_plan(standards_, *device_, plan);
            if (!mod_res) return std::unexpected(mod_res.error());
            auto& mod = *mod_res;
            const auto sig = mod->signal_characteristics(plan.scfg, plan.merged_params);
            auto burst = capture_calibrated_burst_arbitrated(plan.scfg);
            if (!burst) return std::unexpected(burst.error());
            if (auto p2 = engine_detail::check_post_capture_dynamic_range(caps, plan.scfg, sig,
                                                                          *burst);
                !p2) {
                return std::unexpected(p2.error());
            }
            auto r = demodulate_station_burst(*mod, *burst, plan);
            if (!r) return std::unexpected(r.error());
            report.station_results.emplace_back(plan.st.name, std::move(*r));
        }
    }

    {
        std::lock_guard<std::mutex> lock(state_mu_);
        for (const auto& [st_name, st_res] : report.station_results) {
            last_results_[st_name] = std::make_shared<const MeasurementResult>(st_res);
        }
    }
    return report;
}

} // namespace astrolabe
