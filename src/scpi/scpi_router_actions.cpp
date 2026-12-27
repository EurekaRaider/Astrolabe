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

std::uint64_t ScpiRouter::begin_tx_launch(
    InstContext& ctx,
    HostEngine::TxStopEpochs& eng_ep_out,
    VsgConfig* cfg_out,
    std::shared_ptr<const IdealBasebandWaveform>* wf_out,
    bool is_cw) {
    std::unique_lock<std::mutex> fence_lock(tx_fence_mu_);
    tx_fence_cv_.wait(fence_lock, [this]() { return tx_stops_in_flight_ == 0; });
    eng_ep_out = engine_.snapshot_tx_stop_epochs();
    const VsgConfig eng_cfg = ctx.is_global ? engine_.vsg_config_snapshot() : VsgConfig{};
    const auto eng_wf = ctx.is_global ? engine_.loaded_waveform_ptr() : nullptr;
    std::uint64_t gen_seq = 0;
    {
        std::lock_guard<std::mutex> st_lock(ctx.state_mu);
        gen_seq = ++ctx.tx_generation_seq;
        eng_ep_out.ctx_abort_epoch = &ctx.tx_abort_epoch;
        eng_ep_out.expected_ctx_abort_epoch = ctx.tx_abort_epoch.load(std::memory_order_acquire);
        const VsgConfig& snap_cfg = ctx.is_global ? eng_cfg : ctx.vsg_cfg;
        const auto& snap_wf = ctx.is_global ? eng_wf : ctx.loaded_waveform;
        ctx.tx_inflight_launches.emplace_back(
            gen_seq, expand_inst_tx_channels(is_cw ? nullptr : snap_wf.get(), snap_cfg));
        if (is_cw) ctx.tx_inflight_cw_gen_seqs.push_back(gen_seq);
        if (cfg_out) *cfg_out = snap_cfg;
        if (wf_out) *wf_out = snap_wf;
    }
    return gen_seq;
}

void ScpiRouter::clear_all_contexts_tx_state() {
    std::vector<std::shared_ptr<InstContext>> all_ctxs;
    {
        std::lock_guard<std::mutex> lock(contexts_mu_);
        all_ctxs.reserve(contexts_.size());
        for (const auto& [_, c] : contexts_) all_ctxs.push_back(c);
    }
    for (auto& c : all_ctxs) {
        std::lock_guard<std::mutex> st(c->state_mu);
        c->tx_last_stop_gen_seq = ++c->tx_generation_seq;
        c->tx_abort_epoch.fetch_add(1, std::memory_order_release);
        c->tx_stale_overwrite_seq = 0;
        reset_tx_override_watermarks_locked(*c);
        c->tx_stale_hw_channel_seqs.clear();
        reset_ctx_tx_fields_locked(*c);
    }
}

void ScpiRouter::prune_other_contexts_tx_channels_locked(
    const InstContext* exclude,
    std::span<const std::size_t> chs,
    std::optional<std::uint64_t> owner_hw_seq) {
    if (chs.empty()) return;
    std::vector<std::shared_ptr<InstContext>> all_ctxs;
    {
        std::lock_guard<std::mutex> lock(contexts_mu_);
        all_ctxs.reserve(contexts_.size());
        for (const auto& [_, c] : contexts_) {
            if (c.get() != exclude) all_ctxs.push_back(c);
        }
    }
    for (auto& c : all_ctxs) {
        std::lock_guard<std::mutex> st(c->state_mu);
        prune_ctx_tx_channels_locked(*c, chs, owner_hw_seq);
    }
}

void ScpiRouter::prune_other_contexts_tx_channels(const InstContext* exclude,
                                                  std::span<const std::size_t> chs,
                                                  std::optional<std::uint64_t> owner_hw_seq) {
    if (chs.empty()) return;
    std::lock_guard<std::mutex> fl(tx_fence_mu_);
    prune_other_contexts_tx_channels_locked(exclude, chs, owner_hw_seq);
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
    const HostEngine::TxStopEpochs& start_ep,
    std::shared_ptr<const IdealBasebandWaveform>& gen_wf_out,
    HostEngine::TxLaunchOutcome& outcome_out) {
    if (!target_std.empty()) {
        auto r = engine_.generate_and_play_with_config(
            cfg, target_std, params, &start_ep, ctx.is_global, &outcome_out);
        if (!r) return std::unexpected(r.error());
        gen_wf_out = std::move(*r);
        wf = gen_wf_out;
        return {};
    }
    return engine_.start_tx_with_config(wf, cfg, params, &start_ep, ctx.is_global, &outcome_out);
}

ScpiRouter::PostLaunchRetune ScpiRouter::finalize_tx_launch_once(
    InstContext& ctx,
    std::uint64_t gen_seq_before,
    const HostEngine::TxStopEpochs& start_ep,
    const HostEngine::TxLaunchOutcome& outcome,
    TxLaunchMeta meta,
    std::shared_ptr<const IdealBasebandWaveform> active_wf,
    std::shared_ptr<const IdealBasebandWaveform> generated_wf,
    std::span<const std::pair<std::size_t, std::uint64_t>> fallback_prev_ch_seqs) {
    std::vector<std::pair<std::size_t, std::uint64_t>> ch_seqs_to_stop;
    PostLaunchRetune post_action = PostLaunchRetune::None;
    ScopedTxStopFence stop_fence(*this, /*acquire_now=*/false);
    {
        std::unique_lock<std::mutex> fence_lock(tx_fence_mu_);
        tx_fence_cv_.wait(fence_lock, [this]() { return tx_stops_in_flight_ == 0; });
        const VsgConfig eng_cfg = ctx.is_global ? engine_.vsg_config_snapshot() : VsgConfig{};
        const bool eng_global_orig = ctx.is_global && engine_.global_tx_is_engine_originated_snapshot();
        if (!outcome.hw_committed && outcome.hw_rolled_back && !outcome.launched_channels.empty()) {
            prune_other_contexts_tx_channels_locked(nullptr, outcome.launched_channels, outcome.hw_launch_seq);
        }
        const bool any_stopped = outcome.hw_committed &&
                                 engine_.tx_stop_epochs_advanced(start_ep, outcome.launched_channels);
        const auto cur_hw_seqs = outcome.hw_committed ? engine_.tx_channel_launch_seqs(outcome.launched_channels)
                                                      : std::vector<std::pair<std::size_t, std::uint64_t>>{};
        const auto eff_fallback = build_effective_fallback_seqs(engine_, ctx.is_global, outcome, fallback_prev_ch_seqs);
        std::vector<std::size_t> owned_chs;
        for (const auto& [ch, seq] : cur_hw_seqs) {
            if (outcome.hw_launch_seq != 0 && seq == outcome.hw_launch_seq) owned_chs.push_back(ch);
        }
        bool committed = false, sync_global_wf = false;
        {
            std::lock_guard<std::mutex> lock(ctx.state_mu);
            std::erase_if(ctx.tx_inflight_launches, [gen_seq_before](const auto& e) { return e.first == gen_seq_before; });
            std::erase(ctx.tx_inflight_cw_gen_seqs, gen_seq_before);
            bool handled_winning = false, need_forced = false;
            if (outcome.hw_committed) {
                const bool ctx_stopped = ctx.tx_last_stop_gen_seq > gen_seq_before &&
                                         ctx.tx_last_stop_gen_seq > ctx.tx_last_committed_gen_seq;
                if (any_stopped || ctx_stopped) {
                    prune_ctx_tx_channels_locked(ctx, outcome.launched_channels, outcome.hw_launch_seq);
                    for (std::size_t ch : owned_chs) ch_seqs_to_stop.emplace_back(ch, outcome.hw_launch_seq);
                } else if (gen_seq_before > ctx.tx_last_committed_gen_seq) {
                    handled_winning = true;
                    committed = commit_winning_tx_launch_locked(
                        ctx, gen_seq_before, outcome.hw_launch_seq, cur_hw_seqs, meta, active_wf, generated_wf,
                        eff_fallback, eng_cfg.hw_gain_override_db, ch_seqs_to_stop, need_forced, sync_global_wf);
                } else {
                    reconcile_superseded_gen_locked(ctx, outcome.hw_launch_seq, owned_chs, ch_seqs_to_stop, need_forced);
                }
            }
            if (need_forced) post_action = PostLaunchRetune::Forced;
            if (!handled_winning) {
                bool need_deferred = false;
                consume_deferred_retune_locked(ctx, eng_global_orig, need_deferred);
                if (need_deferred && post_action == PostLaunchRetune::None) post_action = PostLaunchRetune::Deferred;
            }
            clear_idle_tx_state_locked(ctx);
        }
        if (!outcome.hw_committed) return post_action;
        if (committed && sync_global_wf) {
            engine_.set_loaded_waveform_ptr(generated_wf ? std::move(generated_wf) : std::move(active_wf));
        }
        if (!owned_chs.empty()) prune_other_contexts_tx_channels_locked(&ctx, owned_chs, outcome.hw_launch_seq);
        if (!ch_seqs_to_stop.empty()) stop_fence.arm_locked();
    }
    if (!ch_seqs_to_stop.empty()) (void)engine_.stop_tx_channels_if_owned(ch_seqs_to_stop);
    return post_action;
}

void ScpiRouter::finalize_tx_launch(InstContext& ctx,
                                    std::uint64_t gen_seq_before,
                                    const HostEngine::TxStopEpochs& start_ep,
                                    const HostEngine::TxLaunchOutcome& outcome,
                                    TxLaunchMeta meta,
                                    std::shared_ptr<const IdealBasebandWaveform> active_wf,
                                    std::shared_ptr<const IdealBasebandWaveform> generated_wf) {
    PostLaunchRetune action = finalize_tx_launch_once(ctx, gen_seq_before, start_ep, outcome,
                                                      std::move(meta), std::move(active_wf),
                                                      std::move(generated_wf));
    for (int attempt = 0; attempt < 8 && action != PostLaunchRetune::None; ++attempt) {
        auto r = retune_active_tx_step(ctx, action == PostLaunchRetune::Forced, false, false, false);
        action = r.has_value() ? *r : PostLaunchRetune::None;
    }
}

void ScpiRouter::abort_tx_launch(InstContext& ctx,
                                 std::uint64_t gen_seq_before,
                                 bool allow_recovery) {
    bool need_recover = false;
    {
        std::lock_guard<std::mutex> lock(ctx.state_mu);
        std::erase_if(ctx.tx_inflight_launches,
                      [gen_seq_before](const auto& e) { return e.first == gen_seq_before; });
        std::erase(ctx.tx_inflight_cw_gen_seqs, gen_seq_before);
        if (allow_recovery) {
            const bool eng_global_playing =
                ctx.is_global && engine_.global_tx_is_engine_originated_snapshot();
            consume_deferred_retune_locked(ctx, eng_global_playing, need_recover);
        }
        clear_idle_tx_state_locked(ctx);
    }
    if (need_recover) (void)retune_active_tx_if_needed(ctx);
}

Result<void> ScpiRouter::stop_ctx_tx(InstContext& ctx) {
    ScopedTxStopFence fence(*this);
    const VsgConfig cur_cfg = ctx.is_global ? engine_.vsg_config_snapshot() : get_vsg_config(ctx);
    if (ctx.is_global && !cur_cfg.channels_explicit) {
        clear_all_contexts_tx_state();
        return engine_.stop_tx();
    }
    std::vector<std::size_t> union_chs = cur_cfg.channels;
    if (ctx.is_global) append_unique_channels(union_chs, engine_.global_active_tx_channels());
    {
        std::lock_guard<std::mutex> lock(ctx.state_mu);
        ctx.tx_last_stop_gen_seq = ++ctx.tx_generation_seq;
        ctx.tx_abort_epoch.fetch_add(1, std::memory_order_release);
        ctx.tx_stale_overwrite_seq = 0;
        reset_tx_override_watermarks_locked(ctx);
        append_unique_channels(union_chs, ctx.physical_channels);
        append_unique_channels(union_chs, ctx.active_tx_channels);
        append_unique_channels_from_seqs(union_chs, ctx.tx_stale_hw_channel_seqs);
        for (const auto& [_, chs] : ctx.tx_inflight_launches) append_unique_channels(union_chs, chs);
        ctx.tx_stale_hw_channel_seqs.clear();
        reset_ctx_tx_fields_locked(ctx);
    }
    if (union_chs.empty()) return {};
    auto r = engine_.stop_tx_channels(union_chs);
    prune_other_contexts_tx_channels(&ctx, union_chs);
    return r;
}

struct RetuneTxSnapshot {
    std::uint64_t gen_seq_before{0};
    HostEngine::TxStopEpochs eng_ep;
    std::vector<std::size_t> prev_chs;
    std::vector<std::pair<std::size_t, std::uint64_t>> fallback_prev_ch_seqs;
    bool is_cal_cw{false};
    bool should_retune{false};
    bool used_engine_global{false};
    double cw_tone_hz{0.0};
    std::optional<double> cw_gain_ov_db;
    std::string tx_std;
    ParameterMap tx_params;
    std::shared_ptr<const IdealBasebandWaveform> wf;
};

template <typename InstCtxT, typename ExpandFn>
void populate_retune_snapshot_locked(InstCtxT& ctx,
                                     bool clear_loss_params,
                                     bool clear_fixture_param,
                                     bool sync_cw_gain,
                                     bool eng_global_orig,
                                     const std::vector<std::size_t>& eng_chs,
                                     const std::vector<std::size_t>& eng_engine_chs,
                                     const std::vector<std::pair<std::size_t, std::uint64_t>>& eng_ch_seqs,
                                     const std::shared_ptr<const IdealBasebandWaveform>& eng_wf,
                                     VsgConfig& cfg,
                                     RetuneTxSnapshot& snap,
                                     ExpandFn&& expand_chs) {
    if (!ctx.is_global) cfg = ctx.vsg_cfg;
    if (clear_loss_params) {
        ctx.tx_clear_loss_gen_seq = std::max(ctx.tx_clear_loss_gen_seq, ctx.tx_generation_seq);
    }
    if (clear_fixture_param) {
        ctx.tx_clear_fixture_gen_seq = std::max(ctx.tx_clear_fixture_gen_seq, ctx.tx_generation_seq);
    }
    if (clear_loss_params || clear_fixture_param) {
        erase_tx_override_keys(ctx.active_tx_params, clear_loss_params, clear_fixture_param);
    }
    if (sync_cw_gain) {
        ctx.tx_sync_cw_gain_gen_seq = std::max(ctx.tx_sync_cw_gain_gen_seq, ctx.tx_generation_seq);
        if (ctx.cal_vsg_cw_active) ctx.cal_vsg_cw_gain_override_db = cfg.hw_gain_override_db;
    }
    const bool engine_superseded =
        ctx.is_global && eng_global_orig && !ctx_still_owns_any_tx_channel_locked(ctx, eng_ch_seqs);
    snap.used_engine_global = engine_superseded;
    snap.prev_chs = engine_superseded ? (eng_engine_chs.empty() ? eng_chs : eng_engine_chs)
                                      : (ctx.active_tx_channels.empty() ? eng_chs : ctx.active_tx_channels);
    if (ctx.is_global && (engine_superseded || ctx.active_tx_channel_seqs.empty())) {
        snap.fallback_prev_ch_seqs = eng_ch_seqs;
    }
    if (ctx.vsg_cfg.playing && !engine_superseded) {
        snap.is_cal_cw = ctx.cal_vsg_cw_active;
        snap.cw_tone_hz = ctx.cal_vsg_cw_tone_offset_hz;
        snap.cw_gain_ov_db = ctx.cal_vsg_cw_gain_override_db;
        snap.tx_std = ctx.active_tx_standard;
        snap.tx_params = ctx.active_tx_params;
        snap.wf = ctx.active_tx_waveform ? ctx.active_tx_waveform
                                         : (ctx.is_global ? eng_wf : ctx.loaded_waveform);
    } else {
        snap.wf = ctx.is_global ? eng_wf : ctx.loaded_waveform;
    }
    const bool has_newer_inflight = has_newer_inflight_tx_locked(ctx);
    snap.should_retune = !has_newer_inflight && (ctx.vsg_cfg.playing || engine_superseded);
    if (snap.should_retune) {
        snap.gen_seq_before = ++ctx.tx_generation_seq;
        snap.eng_ep.ctx_abort_epoch = &ctx.tx_abort_epoch;
        snap.eng_ep.expected_ctx_abort_epoch = ctx.tx_abort_epoch.load(std::memory_order_acquire);
        const auto plan_chs = snap.is_cal_cw
                                  ? (cfg.channels.empty() ? std::vector<std::size_t>{0} : cfg.channels)
                                  : expand_chs(snap.wf.get(), cfg);
        ctx.tx_inflight_launches.emplace_back(snap.gen_seq_before, plan_chs);
        if (snap.is_cal_cw) ctx.tx_inflight_cw_gen_seqs.push_back(snap.gen_seq_before);
    } else if (has_newer_inflight) {
        ctx.tx_stale_overwrite_seq = std::max(ctx.tx_stale_overwrite_seq, ctx.tx_generation_seq);
    }
}

[[nodiscard]] Result<ScpiRouter::PostLaunchRetune> ScpiRouter::retune_active_tx_step(
    InstContext& ctx,
    bool is_recovery,
    bool clear_loss_params,
    bool clear_fixture_param,
    bool sync_cw_gain) {
    RetuneTxSnapshot snap;
    VsgConfig cfg;
    {
        std::unique_lock<std::mutex> fence_lock(tx_fence_mu_);
        tx_fence_cv_.wait(fence_lock, [this]() { return tx_stops_in_flight_ == 0; });
        snap.eng_ep = engine_.snapshot_tx_stop_epochs();
        const auto own = ctx.is_global ? engine_.snapshot_global_tx_ownership()
                                       : HostEngine::GlobalTxOwnershipSnapshot{};
        const auto eng_ch_seqs = extract_global_ch_seqs(own);
        if (ctx.is_global) cfg = engine_.vsg_config_snapshot();
        const auto eng_wf = ctx.is_global ? engine_.loaded_waveform_ptr() : nullptr;
        std::lock_guard<std::mutex> lock(ctx.state_mu);
        populate_retune_snapshot_locked(
            ctx, clear_loss_params, clear_fixture_param, sync_cw_gain, own.engine_originated,
            own.global_active_channels, own.global_engine_channels, eng_ch_seqs, eng_wf, cfg, snap,
            [this](const IdealBasebandWaveform* w, const VsgConfig& c) {
                return expand_inst_tx_channels(w, c);
            });
    }
    if (!snap.should_retune) return PostLaunchRetune::None;
    ScopedTxInflightGuard inflight_guard(*this, ctx, snap.gen_seq_before);
    const bool hw_live = snap.prev_chs.empty()
                             ? (snap.used_engine_global && engine_.device().is_tx_active())
                             : engine_.device().is_tx_active_on_channels(snap.prev_chs);
    if ((!is_recovery || snap.used_engine_global) && !hw_live) return PostLaunchRetune::None;
    std::shared_ptr<const IdealBasebandWaveform> gen_wf;
    HostEngine::TxLaunchOutcome outcome;
    const std::string eff_std = snap.wf ? std::string{} : (snap.tx_std.empty() ? std::string{"GPRF"} : snap.tx_std);
    auto launch_res = snap.is_cal_cw
        ? engine_.start_vsg_cal_cw_with_config(cfg, snap.cw_tone_hz, snap.cw_gain_ov_db, &snap.eng_ep, ctx.is_global, &outcome)
        : launch_ctx_tx_source(ctx, cfg, snap.wf, eff_std, snap.tx_params, snap.eng_ep, gen_wf, outcome);
    if (!launch_res) {
        inflight_guard.disarm();
        abort_tx_launch(ctx, snap.gen_seq_before);
        stop_retune_owner_if_unchanged(ctx, snap.gen_seq_before, snap.fallback_prev_ch_seqs);
        return std::unexpected(launch_res.error());
    }
    inflight_guard.disarm();
    TxLaunchMeta meta{
        .update_meta = true,
        .is_cal_cw = snap.is_cal_cw,
        .cw_tone_offset_hz = snap.cw_tone_hz,
        .cw_gain_override_db = snap.cw_gain_ov_db,
        .active_standard = std::move(snap.tx_std),
        .active_params = std::move(snap.tx_params),
    };
    return finalize_tx_launch_once(ctx, snap.gen_seq_before, snap.eng_ep, outcome, std::move(meta),
                                   snap.is_cal_cw ? nullptr : snap.wf, std::move(gen_wf),
                                   snap.fallback_prev_ch_seqs);
}

Result<void> ScpiRouter::retune_active_tx_if_needed(InstContext& ctx,
                                                   bool clear_loss_params,
                                                   bool clear_fixture_param,
                                                   bool sync_cw_gain) {
    auto r = retune_active_tx_step(ctx, false, clear_loss_params, clear_fixture_param, sync_cw_gain);
    if (!r) return std::unexpected(r.error());
    for (int attempt = 0; attempt < 8 && *r != PostLaunchRetune::None; ++attempt) {
        r = retune_active_tx_step(ctx, *r == PostLaunchRetune::Forced, false, false, false);
        if (!r) return std::unexpected(r.error());
    }
    return {};
}

void ScpiRouter::stop_retune_owner_if_unchanged(
    InstContext& ctx,
    std::uint64_t gen_seq_before,
    std::span<const std::pair<std::size_t, std::uint64_t>> fallback_prev_ch_seqs) {
    ScopedTxStopFence fence(*this);
    std::vector<std::pair<std::size_t, std::uint64_t>> ch_seqs_to_stop;
    {
        std::lock_guard<std::mutex> lock(ctx.state_mu);
        const bool has_newer_inflight = std::any_of(
            ctx.tx_inflight_launches.begin(), ctx.tx_inflight_launches.end(),
            [gen_seq_before](const auto& e) { return e.first > gen_seq_before; });
        if (!has_newer_inflight && ctx.tx_last_stop_gen_seq < gen_seq_before &&
            ctx.tx_last_committed_gen_seq < gen_seq_before) {
            ctx.tx_last_stop_gen_seq = ++ctx.tx_generation_seq;
            ctx.tx_abort_epoch.fetch_add(1, std::memory_order_release);
            ctx.tx_stale_overwrite_seq = 0;
            reset_tx_override_watermarks_locked(ctx);
            append_unique_channel_seqs(ch_seqs_to_stop, ctx.active_tx_channel_seqs);
            append_unique_channel_seqs(ch_seqs_to_stop, ctx.tx_stale_hw_channel_seqs);
            append_unique_channel_seqs(ch_seqs_to_stop, fallback_prev_ch_seqs);
            ctx.tx_stale_hw_channel_seqs.clear();
            reset_ctx_tx_fields_locked(ctx);
        }
    }
    if (!ch_seqs_to_stop.empty()) (void)engine_.stop_tx_channels_if_owned(ch_seqs_to_stop);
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

Result<void> ScpiRouter::retune_contexts_for_fixture_loss(std::string_view target_fixture,
                                                          bool all_fixtures) {
    const std::string norm_target = to_upper(trim(target_fixture));
    std::vector<std::shared_ptr<InstContext>> all_ctxs;
    {
        std::lock_guard<std::mutex> lock(contexts_mu_);
        all_ctxs.reserve(contexts_.size());
        for (const auto& [_, c] : contexts_) all_ctxs.push_back(c);
    }
    Result<void> first_err;
    for (auto& c : all_ctxs) {
        if (!all_fixtures && effective_fixture(*c) != norm_target) continue;
        if (auto r = retune_active_tx_if_needed(*c); !r && first_err.has_value()) {
            first_err = std::move(r);
        }
    }
    return first_err;
}

} // namespace astrolabe::scpi
