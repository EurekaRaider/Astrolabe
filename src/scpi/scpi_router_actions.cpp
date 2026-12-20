#include "scpi_internal.hpp"
#include "scpi_router_context.hpp"

#include <astrolabe/core/string_utils.hpp>
#include <astrolabe/scpi/scpi_router.hpp>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string>
#include <utility>
#include <vector>

namespace astrolabe::scpi {

namespace {

void erase_tx_override_keys(ParameterMap& params, bool clear_loss, bool clear_fixture) {
    for (auto it = params.begin(); it != params.end();) {
        const std::string ku = to_upper(trim_view(it->first));
        const bool is_loss_key = (ku == "VSG_LOSS_DB" || ku == "LOSS_DB" || ku == "LOSS");
        const bool is_fix_key = (ku == "FIXTURE");
        if ((clear_loss && is_loss_key) || (clear_fixture && is_fix_key)) {
            it = params.erase(it);
        } else {
            ++it;
        }
    }
}

[[nodiscard]] std::vector<std::size_t> compute_removed_channels(
    const std::vector<std::size_t>& prev_chs,
    const std::vector<std::size_t>& next_chs) {
    std::vector<std::size_t> removed;
    for (std::size_t ch : prev_chs) {
        if (std::find(next_chs.begin(), next_chs.end(), ch) == next_chs.end()) {
            removed.push_back(ch);
        }
    }
    return removed;
}

[[nodiscard]] std::vector<std::size_t> discover_active_hw_tx_channels(const IRfDevice& dev) {
    std::vector<std::size_t> active;
    const std::size_t n_tx = dev.capabilities().num_tx_channels;
    for (std::size_t c = 0; c < n_tx; ++c) {
        if (dev.is_tx_active_on_channels(std::span<const std::size_t>(&c, 1))) active.push_back(c);
    }
    return active;
}

} // namespace

ParameterMap ScpiRouter::seed_inst_standard_params(const InstContext& ctx,
                                                   const std::string& std_key,
                                                   const ParameterMap& extra_params) const {
    ParameterMap merged;
    {
        std::lock_guard<std::mutex> lock(ctx.state_mu);
        if (const auto sp_it = ctx.standard_params.find(std_key);
            sp_it != ctx.standard_params.end()) {
            merged = sp_it->second;
        }
    }
    if (auto mod = engine_.standards().find_by_prefix(std_key)) {
        mod->merge_param_map(merged, extra_params);
    } else {
        merge_plain_param_map(merged, extra_params);
    }
    return merged;
}

std::vector<std::size_t> ScpiRouter::expand_inst_tx_channels(const IdealBasebandWaveform* wf,
                                                             const VsgConfig& cfg) const {
    const std::size_t wf_ch = wf ? std::max<std::size_t>(1, wf->num_channels) : 1;
    const std::size_t num_tx = engine_.device().capabilities().num_tx_channels;
    if (cfg.channels.empty()) {
        const std::size_t cnt = (num_tx > 0) ? std::min(wf_ch, num_tx) : 1;
        std::vector<std::size_t> out(cnt);
        for (std::size_t i = 0; i < cnt; ++i) out[i] = i;
        return out;
    }
    if (cfg.channels.size() == 1 && !cfg.channels_explicit && wf_ch > 1 &&
        cfg.channels[0] < num_tx) {
        const std::size_t base = cfg.channels[0];
        const std::size_t cnt = std::min(wf_ch, num_tx - base);
        std::vector<std::size_t> out(cnt);
        for (std::size_t i = 0; i < cnt; ++i) out[i] = base + i;
        return out;
    }
    return cfg.channels;
}

Result<void> ScpiRouter::launch_ctx_tx_source(
    const InstContext& ctx,
    const VsgConfig& cfg,
    std::shared_ptr<const IdealBasebandWaveform>& wf,
    const std::string& target_std,
    const ParameterMap& params,
    std::shared_ptr<const IdealBasebandWaveform>& gen_wf_out) {
    if (ctx.is_global) {
        auto r = !target_std.empty() ? engine_.generate_and_play(target_std, params)
                                     : engine_.play_loaded_waveform(params);
        wf = engine_.loaded_waveform_ptr();
        return r;
    }
    if (!target_std.empty()) {
        auto r = engine_.generate_and_play_with_config(cfg, target_std, params);
        if (!r) return std::unexpected(r.error());
        gen_wf_out = std::move(*r);
        wf = gen_wf_out;
        return {};
    }
    return engine_.start_tx_with_config(wf, cfg, params);
}

void ScpiRouter::finalize_tx_launch(InstContext& ctx,
                                    std::uint64_t gen_seq_before,
                                    std::uint64_t stop_seq_before,
                                    const VsgConfig& cfg,
                                    const std::vector<std::size_t>& launched_chs,
                                    std::shared_ptr<const IdealBasebandWaveform> generated_wf) {
    std::vector<std::size_t> removed_chs;
    bool stopped_during_start = false;
    bool superseded_by_newer_tx = false;
    {
        std::lock_guard<std::mutex> lock(ctx.state_mu);
        if (ctx.tx_generation_seq == gen_seq_before) {
            removed_chs = compute_removed_channels(ctx.active_tx_channels, launched_chs);
            if (!ctx.is_global && generated_wf) ctx.loaded_waveform = std::move(generated_wf);
            ctx.vsg_cfg.playing = true;
            ctx.active_tx_channels = launched_chs;
        } else if (ctx.tx_stop_seq != stop_seq_before && !ctx.vsg_cfg.playing &&
                   !ctx.cal_vsg_cw_active) {
            stopped_during_start = true;
        } else {
            superseded_by_newer_tx = ctx.vsg_cfg.playing || ctx.cal_vsg_cw_active;
            removed_chs = compute_removed_channels(launched_chs, ctx.active_tx_channels);
        }
    }
    if (stopped_during_start) {
        if (ctx.is_global && !cfg.channels_explicit) {
            (void)engine_.stop_tx();
        } else if (!launched_chs.empty()) {
            (void)engine_.stop_tx_channels(launched_chs);
        }
    } else {
        if (!removed_chs.empty()) {
            (void)engine_.stop_tx_channels(removed_chs);
        }
        if (superseded_by_newer_tx) {
            (void)retune_active_tx_if_needed(ctx);
        }
    }
}

Result<void> ScpiRouter::stop_ctx_tx(InstContext& ctx) {
    const VsgConfig cur_cfg = get_vsg_config(ctx);
    std::vector<std::size_t> union_chs = cur_cfg.channels;
    {
        std::lock_guard<std::mutex> lock(ctx.state_mu);
        ++ctx.tx_generation_seq;
        ++ctx.tx_stop_seq;
        ctx.vsg_cfg.playing = false;
        ctx.cal_vsg_cw_active = false;
        ctx.cal_vsg_cw_tone_offset_hz = 0.0;
        ctx.cal_vsg_cw_gain_override_db.reset();
        for (std::size_t ch : ctx.active_tx_channels) {
            if (std::find(union_chs.begin(), union_chs.end(), ch) == union_chs.end()) {
                union_chs.push_back(ch);
            }
        }
        ctx.active_tx_channels.clear();
        ctx.active_tx_standard.clear();
        ctx.active_tx_params.clear();
    }
    if (ctx.is_global && !cur_cfg.channels_explicit) return engine_.stop_tx();
    return union_chs.empty() ? Result<void>{} : engine_.stop_tx_channels(union_chs);
}

Result<void> ScpiRouter::retune_active_tx_if_needed(InstContext& ctx,
                                                    bool clear_loss_params,
                                                    bool clear_fixture_param,
                                                    bool sync_cw_gain) {
    const VsgConfig cfg = get_vsg_config(ctx);
    std::uint64_t gen_seq_before = 0, stop_seq_before = 0;
    std::vector<std::size_t> prev_chs;
    bool is_cal_cw = false, should_retune = false;
    double cw_tone_hz = 0.0;
    std::optional<double> cw_gain_ov_db;
    std::string tx_std;
    ParameterMap tx_params;
    std::shared_ptr<const IdealBasebandWaveform> wf;
    {
        std::lock_guard<std::mutex> lock(ctx.state_mu);
        if (clear_loss_params || clear_fixture_param) {
            erase_tx_override_keys(ctx.active_tx_params, clear_loss_params, clear_fixture_param);
        }
        if (sync_cw_gain && ctx.cal_vsg_cw_active) {
            ctx.cal_vsg_cw_gain_override_db = cfg.hw_gain_override_db;
        }
        prev_chs = ctx.active_tx_channels;
        is_cal_cw = ctx.cal_vsg_cw_active;
        cw_tone_hz = ctx.cal_vsg_cw_tone_offset_hz;
        cw_gain_ov_db = ctx.cal_vsg_cw_gain_override_db;
        tx_std = ctx.active_tx_standard;
        tx_params = ctx.active_tx_params;
        wf = ctx.loaded_waveform;
        should_retune = is_cal_cw || ctx.vsg_cfg.playing || (ctx.is_global && cfg.playing);
        if (should_retune) {
            gen_seq_before = ++ctx.tx_generation_seq;
            stop_seq_before = ctx.tx_stop_seq;
        }
    }
    if (!should_retune) return {};
    if (ctx.is_global && prev_chs.empty()) prev_chs = discover_active_hw_tx_channels(engine_.device());
    if (prev_chs.empty() || !engine_.device().is_tx_active_on_channels(prev_chs)) return {};
    if (ctx.is_global) wf = engine_.loaded_waveform_ptr();

    const std::vector<std::size_t> new_chs =
        is_cal_cw ? (cfg.channels.empty() ? std::vector<std::size_t>{0} : cfg.channels)
                  : expand_inst_tx_channels(wf.get(), cfg);
    if (const auto removed = compute_removed_channels(prev_chs, new_chs); !removed.empty()) {
        (void)engine_.stop_tx_channels(removed);
    }
    std::shared_ptr<const IdealBasebandWaveform> gen_wf;
    const std::string eff_std = wf ? std::string{} : (tx_std.empty() ? std::string{"GPRF"} : tx_std);
    auto launch_res =
        is_cal_cw ? (ctx.is_global
                         ? engine_.start_vsg_cal_cw(cw_tone_hz, cw_gain_ov_db)
                         : engine_.start_vsg_cal_cw_with_config(cfg, cw_tone_hz, cw_gain_ov_db))
                  : launch_ctx_tx_source(ctx, cfg, wf, eff_std, tx_params, gen_wf);
    if (!launch_res) {
        (void)stop_ctx_tx(ctx);
        return launch_res;
    }
    finalize_tx_launch(ctx, gen_seq_before, stop_seq_before, cfg, new_chs, std::move(gen_wf));
    return {};
}

Result<void> ScpiRouter::retune_after_fixture_change(InstContext& ctx) {
    if (auto r = retune_active_tx_if_needed(ctx, false, true, false); !r) return r;
    if (!ctx.is_global) return {};
    std::vector<std::shared_ptr<InstContext>> followers;
    {
        std::lock_guard<std::mutex> lock(contexts_mu_);
        for (const auto& [_, c] : contexts_) {
            if (!c->is_global) followers.push_back(c);
        }
    }
    for (auto& follower : followers) {
        bool inherits_global = false;
        {
            std::lock_guard<std::mutex> st_lock(follower->state_mu);
            inherits_global = follower->fixture_id.empty();
        }
        if (inherits_global) {
            if (auto r = retune_active_tx_if_needed(*follower); !r) return r;
        }
    }
    return {};
}

Result<MeasurementResult> ScpiRouter::initiate_inst_measurement(std::string_view inst_id,
                                                                std::string_view std_prefix,
                                                                const ParameterMap& extra_params) {
    auto ctx = resolve_context(inst_id);
    if (!ctx) {
        return make_error(ErrorCode::InvalidArgument,
                          "Unknown INST context: " + std::string(inst_id));
    }
    const std::string std_key = to_upper(trim(std_prefix));
    const ParameterMap merged = seed_inst_standard_params(*ctx, std_key, extra_params);
    auto res =
        ctx->is_global
            ? engine_.initiate_measurement(std_key, merged)
            : engine_.initiate_measurement_with_config(get_vsa_config(*ctx), std_key, merged);
    if (!res) {
        push_error(*ctx, detail::map_cal_scpi_err(res.error().code), res.error().message);
        notify_change("error", ctx->inst_id, std_key);
        return res;
    }

    auto shared_res = ctx->is_global ? engine_.last_result_ptr(std_key)
                                     : std::make_shared<const MeasurementResult>(*res);
    if (!ctx->is_global) {
        std::lock_guard<std::mutex> lock(ctx->state_mu);
        ctx->last_results[std_key] = shared_res;
    }
    if (shared_res) record_history(ctx->inst_id, std_key, shared_res);
    notify_change("measurement", ctx->inst_id, std_key);
    return res;
}

Result<MeasurementResult> ScpiRouter::run_inst_stitched_mask(std::string_view inst_id,
                                                             std::string_view std_prefix,
                                                             double total_span_hz,
                                                             double rbw_hz,
                                                             const ParameterMap& extra_params) {
    auto ctx = resolve_context(inst_id);
    if (!ctx) {
        return make_error(ErrorCode::InvalidArgument,
                          "Unknown INST context: " + std::string(inst_id));
    }
    const std::string std_key = to_upper(trim(std_prefix));
    const ParameterMap merged = seed_inst_standard_params(*ctx, std_key, extra_params);
    auto res = ctx->is_global
                   ? engine_.run_stitched_mask(std_key, total_span_hz, rbw_hz, merged)
                   : engine_.run_stitched_mask_with_config(get_vsa_config(*ctx), std_key,
                                                           total_span_hz, rbw_hz, merged);
    if (!res) {
        push_error(*ctx, detail::map_cal_scpi_err(res.error().code), res.error().message);
        notify_change("error", ctx->inst_id, std_key);
        return res;
    }
    auto shared_res = ctx->is_global ? engine_.last_result_ptr(std_key)
                                     : std::make_shared<const MeasurementResult>(*res);
    {
        std::lock_guard<std::mutex> lock(ctx->state_mu);
        ctx->last_spectrum = res->spectrum;
        if (!ctx->is_global) ctx->last_results[std_key] = shared_res;
    }
    if (shared_res) record_history(ctx->inst_id, std_key, shared_res);
    notify_change("measurement", ctx->inst_id, std_key);
    return res;
}

Result<SpectrumTrace> ScpiRouter::capture_inst_stitched_spectrum(
    std::string_view inst_id,
    double total_span_hz,
    double rbw_hz,
    const std::optional<double>& loss_override_db) {
    auto ctx = resolve_context(inst_id);
    if (!ctx) {
        return make_error(ErrorCode::InvalidArgument,
                          "Unknown INST context: " + std::string(inst_id));
    }
    const auto cfg = get_vsa_config(*ctx);
    auto spec = engine_.capture_stitched_spectrum_with_config(cfg, cfg.center_freq_hz,
                                                              total_span_hz, rbw_hz,
                                                              loss_override_db);
    if (!spec) {
        push_error(*ctx, detail::map_cal_scpi_err(spec.error().code), spec.error().message);
        notify_change("error", ctx->inst_id);
        return spec;
    }
    {
        std::lock_guard<std::mutex> lock(ctx->state_mu);
        ctx->last_spectrum = *spec;
    }
    notify_change("spectrum", ctx->inst_id, "STITCHED");
    return spec;
}

Result<void> ScpiRouter::start_inst_vsg(std::string_view inst_id,
                                        std::string_view std_prefix,
                                        const ParameterMap& params) {
    auto ctx = resolve_context(inst_id);
    if (!ctx) {
        return make_error(ErrorCode::InvalidArgument,
                          "Unknown INST context: " + std::string(inst_id));
    }
    std::uint64_t gen_seq_before = 0;
    std::uint64_t stop_seq_before = 0;
    VsgConfig cfg;
    std::shared_ptr<const IdealBasebandWaveform> wf;
    {
        std::lock_guard<std::mutex> lock(ctx->state_mu);
        gen_seq_before = ++ctx->tx_generation_seq;
        stop_seq_before = ctx->tx_stop_seq;
        ctx->cal_vsg_cw_active = false;
        ctx->cal_vsg_cw_tone_offset_hz = 0.0;
        ctx->cal_vsg_cw_gain_override_db.reset();
        if (!ctx->is_global) {
            cfg = ctx->vsg_cfg;
            wf = ctx->loaded_waveform;
        }
    }
    if (ctx->is_global) {
        cfg = engine_.vsg_config();
        wf = engine_.loaded_waveform_ptr();
    }

    const std::string std_arg = to_upper(trim(std_prefix));
    const std::string target_std = !std_arg.empty() ? std_arg : (wf ? std::string{} : "GPRF");
    bool has_inline_std_params = false;
    for (const auto& [k, _] : params) {
        if (k != "vsg_loss_db" && k != "tx_loss_db") {
            has_inline_std_params = true;
            break;
        }
    }
    ParameterMap effective_params = params;
    if (!target_std.empty()) {
        if (!has_inline_std_params) {
            effective_params = seed_inst_standard_params(*ctx, target_std, params);
        } else if (const auto mod = engine_.standards().find_by_prefix(target_std)) {
            effective_params.clear();
            mod->merge_param_map(effective_params, params);
        }
    }

    std::shared_ptr<const IdealBasebandWaveform> generated_wf;
    if (auto r = launch_ctx_tx_source(*ctx, cfg, wf, target_std, effective_params, generated_wf);
        !r) {
        push_error(*ctx, detail::map_tx_scpi_err(r.error().code), r.error().message);
        return r;
    }
    {
        std::lock_guard<std::mutex> lock(ctx->state_mu);
        if (ctx->tx_generation_seq == gen_seq_before) {
            ctx->active_tx_standard = target_std;
            ctx->active_tx_params = std::move(effective_params);
        }
    }
    finalize_tx_launch(*ctx, gen_seq_before, stop_seq_before, cfg,
                       expand_inst_tx_channels(wf.get(), cfg), std::move(generated_wf));
    notify_change("vsg", ctx->inst_id, std_arg);
    return {};
}

Result<void> ScpiRouter::stop_inst_vsg(std::string_view inst_id) {
    auto ctx = resolve_context(inst_id);
    if (!ctx) {
        return make_error(ErrorCode::InvalidArgument,
                          "Unknown INST context: " + std::string(inst_id));
    }
    auto r = stop_ctx_tx(*ctx);
    notify_change("vsg", ctx->inst_id);
    return r;
}

} // namespace astrolabe::scpi
