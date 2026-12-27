#pragma once

#include <astrolabe/scpi/scpi_router.hpp>

#include <algorithm>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <span>
#include <string>
#include <vector>

namespace astrolabe::scpi {

struct ScpiRouter::InstContext {
    std::string inst_id{"GLOBAL"};
    bool is_global{false};
    // Guarded by state_mu.
    std::vector<std::size_t> physical_channels;
    std::uint16_t bound_port{0};

    // Lock hierarchy: tx_fence_mu_ -> contexts_mu_ -> state_mu -> HostEngine::state_mu_ (leaf
    // snapshots only, never tx_op_mu_/cal_op_mu_/HW I/O); never acquire err_mu under state_mu.
    mutable std::mutex state_mu;
    // Guards error_queue, esr, ese, and sre.
    mutable std::mutex err_mu;
    VsaConfig vsa_cfg;
    bool vsa_explicitly_modified{false};
    VsgConfig vsg_cfg;
    std::vector<std::size_t> active_tx_channels;
    std::vector<std::pair<std::size_t, std::uint64_t>> active_tx_channel_seqs;
    std::string active_tx_standard;
    ParameterMap active_tx_params;
    std::shared_ptr<const IdealBasebandWaveform> active_tx_waveform;
    // tx_generation_seq increments on every TX start, CW start, retune, stop, and reset so
    // slower concurrent starts never overwrite newer TX metadata or leave stale waveforms playing.
    std::uint64_t tx_generation_seq{0};
    // tx_last_stop_gen_seq records the generation of the latest stop/reset/emergency-stop/rebind.
    std::uint64_t tx_last_stop_gen_seq{0};
    // Atomic mirror incremented on every per-context stop/reset/rebind/overdrive-stop so
    // HostEngine::launch_tx_waveform_checked cancels pre-stop launches without affecting siblings.
    std::atomic<std::uint64_t> tx_abort_epoch{0};
    // tx_last_committed_gen_seq records the highest generation that successfully committed HW TX.
    std::uint64_t tx_last_committed_gen_seq{0};
    // In-flight TX start/CW/retune launches (gen_seq -> planned HW channels) so stops/rebinds
    // advance stop epochs on every channel an in-flight start could key up.
    std::vector<std::pair<std::uint64_t, std::vector<std::size_t>>> tx_inflight_launches;
    // Subset of tx_inflight_launches corresponding to CAL:VSG:CW launches/retunes only.
    std::vector<std::uint64_t> tx_inflight_cw_gen_seqs;
    // Records a newer in-flight start generation (and superseded HW channels+seqs) that may have
    // been overwritten on HW by an older start finishing launch_ctx_tx_source first.
    std::uint64_t tx_stale_overwrite_seq{0};
    // Deferred override watermarks so VSG:GAIN / VSG:LOSS / CAL:FIXT racing with an in-flight
    // launch survive apply_tx_launch_meta_locked and take effect on recovery retune.
    std::uint64_t tx_clear_loss_gen_seq{0};
    std::uint64_t tx_clear_fixture_gen_seq{0};
    std::uint64_t tx_sync_cw_gain_gen_seq{0};
    bool tx_pending_global_wf_sync{false};
    std::vector<std::pair<std::size_t, std::uint64_t>> tx_stale_hw_channel_seqs;
    std::optional<double> cal_vsa_loss_override_db;
    std::optional<double> cal_vsg_loss_override_db;
    std::optional<double> cal_vsg_cw_gain_override_db;
    double cal_vsg_cw_tone_offset_hz{0.0};
    bool cal_vsg_cw_active{false};
    std::string fixture_id; // Empty = follow global active fixture
    std::shared_ptr<const IdealBasebandWaveform> loaded_waveform;
    std::map<std::string, ParameterMap> standard_params;
    std::map<std::string, std::shared_ptr<const MeasurementResult>> last_results;
    std::optional<SpectrumTrace> last_spectrum;
    std::deque<std::string> error_queue;
    std::uint8_t esr{0};
    std::uint8_t ese{0};
    std::uint8_t sre{0};
    bool rqs_latched{false};
    std::uint8_t prev_enabled_stb{0};
};

struct ScpiRouter::TxLaunchMeta {
    bool update_meta{false};
    bool is_cal_cw{false};
    double cw_tone_offset_hz{0.0};
    std::optional<double> cw_gain_override_db;
    std::string active_standard;
    ParameterMap active_params;
};

struct ScpiRouter::ScopedTxStopFence {
    ScpiRouter& router;
    bool armed{true};
    explicit ScopedTxStopFence(ScpiRouter& r, bool acquire_now = true)
        : router(r), armed(acquire_now) {
        if (armed) {
            std::lock_guard<std::mutex> lock(router.tx_fence_mu_);
            ++router.tx_stops_in_flight_;
        }
    }
    void arm_locked() noexcept {
        if (!armed) {
            ++router.tx_stops_in_flight_;
            armed = true;
        }
    }
    ~ScopedTxStopFence() {
        if (!armed) return;
        {
            std::lock_guard<std::mutex> lock(router.tx_fence_mu_);
            if (router.tx_stops_in_flight_ > 0) --router.tx_stops_in_flight_;
        }
        router.tx_fence_cv_.notify_all();
    }
    ScopedTxStopFence(const ScopedTxStopFence&) = delete;
    ScopedTxStopFence& operator=(const ScopedTxStopFence&) = delete;
};

struct ScpiRouter::ScopedTxInflightGuard {
    ScpiRouter& router;
    InstContext& ctx;
    std::uint64_t gen_seq{0};
    bool active{true};
    bool recover_on_abort{false};
    ScopedTxInflightGuard(ScpiRouter& r,
                          InstContext& c,
                          std::uint64_t seq,
                          bool recover = false) noexcept
        : router(r), ctx(c), gen_seq(seq), active(seq != 0), recover_on_abort(recover) {}
    void disarm() noexcept { active = false; }
    ~ScopedTxInflightGuard() {
        if (active) router.abort_tx_launch(ctx, gen_seq, recover_on_abort);
    }
    ScopedTxInflightGuard(const ScopedTxInflightGuard&) = delete;
    ScopedTxInflightGuard& operator=(const ScopedTxInflightGuard&) = delete;
};

inline void append_unique_channels(std::vector<std::size_t>& dst,
                                   std::span<const std::size_t> src) {
    for (std::size_t ch : src) {
        if (std::find(dst.begin(), dst.end(), ch) == dst.end()) dst.push_back(ch);
    }
}

inline void append_unique_channels_from_seqs(
    std::vector<std::size_t>& dst,
    std::span<const std::pair<std::size_t, std::uint64_t>> src) {
    for (const auto& [ch, _] : src) {
        if (std::find(dst.begin(), dst.end(), ch) == dst.end()) dst.push_back(ch);
    }
}

inline void upsert_channel_seq(std::vector<std::pair<std::size_t, std::uint64_t>>& dst,
                               std::size_t ch,
                               std::uint64_t seq) {
    for (auto& [c, s] : dst) {
        if (c == ch) {
            if (seq > s) s = seq;
            return;
        }
    }
    dst.emplace_back(ch, seq);
}

inline void append_unique_channel_seqs(
    std::vector<std::pair<std::size_t, std::uint64_t>>& dst,
    std::span<const std::pair<std::size_t, std::uint64_t>> src) {
    for (const auto& [ch, seq] : src) upsert_channel_seq(dst, ch, seq);
}

template <typename InstCtxT>
inline void reset_ctx_tx_fields_locked(InstCtxT& ctx) noexcept {
    ctx.vsg_cfg.playing = false;
    ctx.cal_vsg_cw_active = false;
    ctx.cal_vsg_cw_tone_offset_hz = 0.0;
    ctx.cal_vsg_cw_gain_override_db.reset();
    ctx.active_tx_channels.clear();
    ctx.active_tx_channel_seqs.clear();
    ctx.active_tx_standard.clear();
    ctx.active_tx_params.clear();
    ctx.active_tx_waveform.reset();
    ctx.tx_pending_global_wf_sync = false;
}

template <typename InstCtxT>
inline void reset_tx_override_watermarks_locked(InstCtxT& ctx) noexcept {
    ctx.tx_clear_loss_gen_seq = 0;
    ctx.tx_clear_fixture_gen_seq = 0;
    ctx.tx_sync_cw_gain_gen_seq = 0;
}

template <typename InstCtxT>
[[nodiscard]] inline bool has_newer_inflight_tx_locked(const InstCtxT& ctx) noexcept {
    const std::uint64_t high_water =
        std::max(ctx.tx_last_committed_gen_seq, ctx.tx_last_stop_gen_seq);
    return std::any_of(ctx.tx_inflight_launches.begin(), ctx.tx_inflight_launches.end(),
                       [high_water](const auto& e) { return e.first > high_water; });
}

template <typename InstCtxT>
inline void clear_idle_tx_state_locked(InstCtxT& ctx) noexcept {
    if (ctx.tx_inflight_launches.empty() && !ctx.vsg_cfg.playing &&
        ctx.active_tx_channels.empty()) {
        ctx.tx_stale_overwrite_seq = 0;
        reset_tx_override_watermarks_locked(ctx);
        ctx.tx_stale_hw_channel_seqs.clear();
        reset_ctx_tx_fields_locked(ctx);
    }
}

template <typename InstCtxT>
inline void consume_deferred_retune_locked(InstCtxT& ctx,
                                           bool eng_global_playing,
                                           bool& need_retune_out) noexcept {
    const bool tx_alive = ctx.vsg_cfg.playing || eng_global_playing;
    if (!has_newer_inflight_tx_locked(ctx) && tx_alive && ctx.tx_stale_overwrite_seq > 0) {
        ctx.tx_stale_overwrite_seq = 0;
        need_retune_out = true;
    }
}

template <typename InstCtxT>
inline void prune_ctx_tx_channels_locked(InstCtxT& ctx,
                                         std::span<const std::size_t> chs,
                                         std::optional<std::uint64_t> owner_hw_seq) {
    auto should_prune = [&](std::size_t ch) {
        if (std::find(chs.begin(), chs.end(), ch) == chs.end()) return false;
        if (!owner_hw_seq.has_value()) return true;
        for (const auto& [ec, es] : ctx.active_tx_channel_seqs) {
            if (ec == ch) return es < *owner_hw_seq;
        }
        return true;
    };
    const std::size_t erased = std::erase_if(ctx.active_tx_channels, should_prune);
    std::erase_if(ctx.active_tx_channel_seqs, [&](const auto& p) {
        return std::find(ctx.active_tx_channels.begin(), ctx.active_tx_channels.end(), p.first) ==
               ctx.active_tx_channels.end();
    });
    std::erase_if(ctx.tx_stale_hw_channel_seqs, [&](const auto& p) {
        return std::find(chs.begin(), chs.end(), p.first) != chs.end() &&
               (!owner_hw_seq.has_value() || p.second < *owner_hw_seq);
    });
    if (erased > 0 && ctx.active_tx_channels.empty()) {
        if (!has_newer_inflight_tx_locked(ctx)) ctx.tx_stale_overwrite_seq = 0;
        reset_ctx_tx_fields_locked(ctx);
    }
}

template <typename InstCtxT>
inline void apply_inst_channel_rebind_locked(InstCtxT& ctx,
                                             const InstEndpointConfig& cfg,
                                             bool is_new,
                                             const VsgConfig& eng_vsg,
                                             std::span<const std::size_t> eng_chs,
                                             bool& need_stop_out,
                                             bool& global_non_explicit_stop_out,
                                             std::vector<std::size_t>& old_chs_out) {
    if (!is_new && ctx.physical_channels != cfg.physical_channels) {
        const bool had_tx = ctx.vsg_cfg.playing || ctx.cal_vsg_cw_active ||
                            !ctx.active_tx_channels.empty() || !ctx.tx_inflight_launches.empty() ||
                            (ctx.is_global && eng_vsg.playing);
        need_stop_out = had_tx;
        global_non_explicit_stop_out =
            had_tx && ctx.is_global && !eng_vsg.channels_explicit &&
            ((eng_vsg.playing && eng_chs.empty()) || !ctx.tx_inflight_launches.empty());
        if (had_tx) {
            append_unique_channels(old_chs_out, ctx.physical_channels);
            append_unique_channels(old_chs_out, ctx.is_global ? eng_vsg.channels : ctx.vsg_cfg.channels);
            append_unique_channels(old_chs_out, eng_chs);
            append_unique_channels(old_chs_out, ctx.active_tx_channels);
            append_unique_channels_from_seqs(old_chs_out, ctx.tx_stale_hw_channel_seqs);
            for (const auto& [_, chs] : ctx.tx_inflight_launches) append_unique_channels(old_chs_out, chs);
        }
        ctx.tx_last_stop_gen_seq = ++ctx.tx_generation_seq;
        ctx.tx_abort_epoch.fetch_add(1, std::memory_order_release);
        ctx.tx_stale_overwrite_seq = 0;
        reset_tx_override_watermarks_locked(ctx);
        ctx.tx_stale_hw_channel_seqs.clear();
        reset_ctx_tx_fields_locked(ctx);
    }
    ctx.physical_channels = cfg.physical_channels;
    if (cfg.bound_port != 0) ctx.bound_port = cfg.bound_port;
    ctx.vsg_cfg.channels_explicit = !cfg.physical_channels.empty();
    if (!ctx.is_global && !cfg.physical_channels.empty()) {
        ctx.vsa_cfg.channels = cfg.physical_channels;
        ctx.vsg_cfg.channels = cfg.physical_channels;
    }
}

[[nodiscard]] inline bool ch_seq_list_contains(
    std::span<const std::pair<std::size_t, std::uint64_t>> list,
    std::size_t ch,
    std::uint64_t seq) noexcept {
    for (const auto& [c, s] : list) {
        if (c == ch && s == seq) return true;
    }
    return false;
}

template <typename InstCtxT>
[[nodiscard]] inline bool ctx_still_owns_any_tx_channel_locked(
    const InstCtxT& ctx,
    std::span<const std::pair<std::size_t, std::uint64_t>> cur_ch_seqs) noexcept {
    for (const auto& [ch, seq] : ctx.active_tx_channel_seqs) {
        if (ch_seq_list_contains(cur_ch_seqs, ch, seq)) return true;
    }
    return false;
}

template <typename InstCtxT, typename LaunchMetaT>
inline void apply_tx_launch_meta_locked(
    InstCtxT& ctx,
    LaunchMetaT& meta,
    const std::shared_ptr<const IdealBasebandWaveform>& active_wf,
    const std::shared_ptr<const IdealBasebandWaveform>& generated_wf) {
    if (active_wf) ctx.active_tx_waveform = active_wf;
    if (!ctx.is_global && generated_wf) ctx.loaded_waveform = generated_wf;
    if (!meta.update_meta) return;
    ctx.cal_vsg_cw_active = meta.is_cal_cw;
    ctx.cal_vsg_cw_tone_offset_hz = meta.is_cal_cw ? meta.cw_tone_offset_hz : 0.0;
    ctx.cal_vsg_cw_gain_override_db = meta.is_cal_cw ? meta.cw_gain_override_db : std::nullopt;
    ctx.active_tx_standard = std::move(meta.active_standard);
    ctx.active_tx_params = std::move(meta.active_params);
    if (meta.is_cal_cw) ctx.active_tx_waveform.reset();
}

inline void erase_tx_override_keys(ParameterMap& params, bool clear_loss, bool clear_fixture) {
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

template <typename InstCtxT>
inline void apply_deferred_override_watermarks_locked(
    InstCtxT& ctx,
    std::uint64_t gen_seq_before,
    const std::optional<double>& global_cfg_gain_ov_db) {
    const bool clear_loss = ctx.tx_clear_loss_gen_seq >= gen_seq_before;
    const bool clear_fix = ctx.tx_clear_fixture_gen_seq >= gen_seq_before;
    if (clear_loss || clear_fix) erase_tx_override_keys(ctx.active_tx_params, clear_loss, clear_fix);
    if (ctx.cal_vsg_cw_active && ctx.tx_sync_cw_gain_gen_seq >= gen_seq_before) {
        ctx.cal_vsg_cw_gain_override_db =
            ctx.is_global ? global_cfg_gain_ov_db : ctx.vsg_cfg.hw_gain_override_db;
    }
}

template <typename InstCtxT, typename LaunchMetaT>
inline void park_superseded_tx_launch_locked(
    InstCtxT& ctx,
    std::uint64_t gen_seq_before,
    LaunchMetaT& meta,
    std::shared_ptr<const IdealBasebandWaveform>& active_wf,
    std::shared_ptr<const IdealBasebandWaveform>& generated_wf,
    const std::optional<double>& global_cfg_gain_ov_db) {
    const bool has_older_inflight = std::any_of(
        ctx.tx_inflight_launches.begin(), ctx.tx_inflight_launches.end(),
        [gen_seq_before](const auto& e) { return e.first < gen_seq_before; });
    if (!has_older_inflight) { reset_ctx_tx_fields_locked(ctx); return; }
    const bool same_active_wf = active_wf != nullptr && active_wf == ctx.active_tx_waveform;
    const bool pending_sync = ctx.is_global &&
        (generated_wf != nullptr || (ctx.tx_pending_global_wf_sync && !meta.is_cal_cw && same_active_wf));
    ctx.vsg_cfg.playing = false;
    ctx.active_tx_channels.clear();
    ctx.active_tx_channel_seqs.clear();
    ctx.tx_last_committed_gen_seq = gen_seq_before;
    apply_tx_launch_meta_locked(ctx, meta, active_wf, generated_wf);
    apply_deferred_override_watermarks_locked(ctx, gen_seq_before, global_cfg_gain_ov_db);
    ctx.tx_pending_global_wf_sync = pending_sync;
    ctx.tx_stale_overwrite_seq = std::max(ctx.tx_stale_overwrite_seq, ctx.tx_generation_seq);
}

template <typename InstCtxT, typename LaunchMetaT>
inline bool commit_winning_tx_launch_locked(
    InstCtxT& ctx,
    std::uint64_t gen_seq_before,
    std::uint64_t outcome_hw_seq,
    std::span<const std::pair<std::size_t, std::uint64_t>> cur_hw_seqs,
    LaunchMetaT& meta,
    std::shared_ptr<const IdealBasebandWaveform>& active_wf,
    std::shared_ptr<const IdealBasebandWaveform>& generated_wf,
    std::span<const std::pair<std::size_t, std::uint64_t>> fallback_prev_ch_seqs,
    const std::optional<double>& global_cfg_gain_ov_db,
    std::vector<std::pair<std::size_t, std::uint64_t>>& ch_seqs_to_stop_out,
    bool& need_retune_out,
    bool& sync_global_wf_out) {
    std::vector<std::pair<std::size_t, std::uint64_t>> surviving;
    bool overwritten_by_same_ctx = false;
    for (const auto& [ch, hw_seq] : cur_hw_seqs) {
        if (outcome_hw_seq != 0 && hw_seq == outcome_hw_seq) {
            surviving.emplace_back(ch, hw_seq);
        } else if (hw_seq != 0 && (ch_seq_list_contains(ctx.active_tx_channel_seqs, ch, hw_seq) ||
                                   ch_seq_list_contains(ctx.tx_stale_hw_channel_seqs, ch, hw_seq))) {
            surviving.emplace_back(ch, hw_seq);
            overwritten_by_same_ctx = true;
        }
    }
    auto prev_ch_seqs = ctx.active_tx_channel_seqs;
    append_unique_channel_seqs(prev_ch_seqs, ctx.tx_stale_hw_channel_seqs);
    append_unique_channel_seqs(prev_ch_seqs, fallback_prev_ch_seqs);
    ctx.tx_stale_hw_channel_seqs.clear();
    for (const auto& [ch, seq] : prev_ch_seqs) {
        const bool kept = std::any_of(surviving.begin(), surviving.end(),
                                      [ch](const auto& p) { return p.first == ch; });
        if (!kept && seq != 0) ch_seqs_to_stop_out.emplace_back(ch, seq);
    }
    if (surviving.empty()) {
        park_superseded_tx_launch_locked(
            ctx, gen_seq_before, meta, active_wf, generated_wf, global_cfg_gain_ov_db);
        return false;
    }
    const bool same_active_wf = active_wf != nullptr && active_wf == ctx.active_tx_waveform;
    sync_global_wf_out = ctx.is_global &&
                         (generated_wf != nullptr ||
                          (ctx.tx_pending_global_wf_sync && !meta.is_cal_cw && same_active_wf));
    ctx.tx_pending_global_wf_sync = false;
    ctx.tx_last_committed_gen_seq = gen_seq_before;
    ctx.vsg_cfg.playing = true;
    ctx.active_tx_channel_seqs = surviving;
    ctx.active_tx_channels.clear();
    append_unique_channels_from_seqs(ctx.active_tx_channels, surviving);
    apply_tx_launch_meta_locked(ctx, meta, active_wf, generated_wf);
    apply_deferred_override_watermarks_locked(ctx, gen_seq_before, global_cfg_gain_ov_db);
    const bool has_newer_inflight = std::any_of(
        ctx.tx_inflight_launches.begin(), ctx.tx_inflight_launches.end(),
        [gen_seq_before](const auto& e) { return e.first > gen_seq_before; });
    if (has_newer_inflight) {
        ctx.tx_stale_overwrite_seq = std::max(ctx.tx_stale_overwrite_seq, ctx.tx_generation_seq);
        append_unique_channel_seqs(ctx.tx_stale_hw_channel_seqs, surviving);
    } else {
        need_retune_out = overwritten_by_same_ctx || (ctx.tx_stale_overwrite_seq >= gen_seq_before);
        ctx.tx_stale_overwrite_seq = 0;
    }
    return true;
}

template <typename InstCtxT>
inline void reconcile_superseded_gen_locked(
    InstCtxT& ctx,
    std::uint64_t outcome_hw_seq,
    std::span<const std::size_t> owned_chs,
    std::vector<std::pair<std::size_t, std::uint64_t>>& ch_seqs_to_stop_out,
    bool& need_retune_out) {
    if (owned_chs.empty()) return;
    const bool should_recover = ctx.vsg_cfg.playing ||
                                (ctx.tx_stale_overwrite_seq >= ctx.tx_last_committed_gen_seq &&
                                 ctx.tx_last_committed_gen_seq > 0);
    if (!should_recover) {
        for (std::size_t ch : owned_chs) ch_seqs_to_stop_out.emplace_back(ch, outcome_hw_seq);
        return;
    }
    need_retune_out = true;
    if (ctx.active_tx_channels.empty()) {
        ctx.vsg_cfg.playing = true;
        ctx.active_tx_channels.assign(owned_chs.begin(), owned_chs.end());
        ctx.active_tx_channel_seqs.clear();
        for (std::size_t ch : owned_chs) ctx.active_tx_channel_seqs.emplace_back(ch, outcome_hw_seq);
        return;
    }
    for (std::size_t ch : owned_chs) {
        if (std::find(ctx.active_tx_channels.begin(), ctx.active_tx_channels.end(), ch) ==
            ctx.active_tx_channels.end()) {
            ch_seqs_to_stop_out.emplace_back(ch, outcome_hw_seq);
        } else {
            upsert_channel_seq(ctx.active_tx_channel_seqs, ch, outcome_hw_seq);
        }
    }
}

[[nodiscard]] inline std::vector<std::pair<std::size_t, std::uint64_t>> extract_global_ch_seqs(
    const HostEngine::GlobalTxOwnershipSnapshot& own) {
    std::vector<std::pair<std::size_t, std::uint64_t>> out;
    out.reserve(own.global_active_channels.size());
    for (std::size_t ch : own.global_active_channels) {
        out.emplace_back(ch, ch < own.channel_launch_seqs.size() ? own.channel_launch_seqs[ch] : 0);
    }
    return out;
}

[[nodiscard]] inline std::vector<std::pair<std::size_t, std::uint64_t>> build_effective_fallback_seqs(
    const HostEngine& engine, bool is_global, const HostEngine::TxLaunchOutcome& outcome,
    std::span<const std::pair<std::size_t, std::uint64_t>> base_fallback) {
    std::vector<std::pair<std::size_t, std::uint64_t>> out(base_fallback.begin(), base_fallback.end());
    if (!outcome.hw_committed || !is_global) return out;
    for (const auto& [ch, seq] : extract_global_ch_seqs(engine.snapshot_global_tx_ownership())) {
        if (seq != 0 && seq < outcome.hw_launch_seq) upsert_channel_seq(out, ch, seq);
    }
    return out;
}

} // namespace astrolabe::scpi
