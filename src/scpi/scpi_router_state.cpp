#include "scpi_internal.hpp"
#include "scpi_router_context.hpp"

#include <astrolabe/core/string_utils.hpp>
#include <astrolabe/scpi/scpi_router.hpp>

#include <algorithm>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <string>
#include <utility>
#include <vector>

namespace astrolabe::scpi {

namespace {

constexpr std::size_t kMaxHistoryEntries = 48;

[[nodiscard]] std::uint64_t now_utc_ms() noexcept {
    const auto now = std::chrono::system_clock::now();
    return static_cast<std::uint64_t>(
        std::chrono::duration_cast<std::chrono::milliseconds>(now.time_since_epoch()).count());
}

void populate_snapshot_waveform_and_results(
    InstStateSnapshot& snap,
    const std::shared_ptr<const IdealBasebandWaveform>& wf,
    const std::vector<std::pair<std::string, std::shared_ptr<const MeasurementResult>>>& results,
    std::string (*headline_fn)(const MeasurementResult&)) {
    if (wf) {
        snap.has_loaded_waveform = true;
        snap.loaded_waveform_standard = wf->standard_name;
        snap.loaded_waveform_desc = wf->description;
        snap.loaded_waveform_sample_rate_hz = wf->sample_rate_hz;
        snap.loaded_waveform_bw_hz = wf->occupied_bw_hz;
        snap.loaded_waveform_papr_db = wf->papr_db;
    }
    snap.available_results.reserve(results.size());
    for (const auto& [std_key, res_ptr] : results) {
        snap.available_results.push_back(InstResultSummary{
            std_key,
            res_ptr->pass,
            res_ptr->timestamp_ms,
            res_ptr->center_freq_hz,
            headline_fn(*res_ptr),
        });
    }
}

} // namespace

std::string ScpiRouter::summarize_result_headline(const MeasurementResult& res) {
    std::string out;
    bool first = true;
    auto append = [&](const std::string& label, const MetricEntry* m, int prec = 2) {
        if (!m) return;
        if (!first) out.append(" · ");
        out.append(label).push_back(' ');
        out.append(detail::fmt_double(m->value, prec));
        if (!m->unit.empty()) {
            out.push_back(' ');
            out.append(m->unit);
        }
        first = false;
    };

    if (const auto* evm = res.find_metric("EVM_RMS_DB")) {
        append("EVM", evm, 2);
    } else if (const auto* devm = res.find_metric("DEVM_RMS_PCT")) {
        append("DEVM", devm, 2);
    } else if (const auto* evmp = res.find_metric("EVM_RMS_PCT")) {
        append("EVM", evmp, 2);
    } else if (const auto* mm = res.find_metric("MASK_MARGIN")) {
        append("Mask", mm, 2);
    }

    if (const auto* pwr = res.find_metric("POWER_RMS")) {
        append("Pwr", pwr, 2);
    } else if (const auto* pavg = res.find_metric("POWER_AVG")) {
        append("Pwr", pavg, 2);
    }

    if (first && !res.metrics.empty()) {
        append(res.metrics[0].name, &res.metrics[0], 2);
    }
    return out;
}

void ScpiRouter::record_history(const std::string& inst_id,
                                const std::string& std_key,
                                std::shared_ptr<const MeasurementResult> result) {
    if (!result) return;
    MeasurementHistoryEntry entry;
    entry.timestamp_ms = result->timestamp_ms != 0 ? result->timestamp_ms : now_utc_ms();
    entry.inst_id = inst_id;
    entry.standard = std_key;
    entry.pass = result->pass;
    entry.center_freq_hz = result->center_freq_hz;
    entry.headline_metric = summarize_result_headline(*result);
    entry.result = std::move(result);

    std::lock_guard<std::mutex> lock(history_mu_);
    entry.id = next_history_id_++;
    history_.push_front(std::move(entry));
    while (history_.size() > kMaxHistoryEntries) {
        history_.pop_back();
    }
}

void ScpiRouter::notify_change(std::string kind, std::string inst_id, std::string standard) {
    constexpr std::size_t kMaxEventRing = 64;
    {
        std::lock_guard<std::mutex> lock(event_mu_);
        const std::uint64_t next = event_seq_.fetch_add(1, std::memory_order_acq_rel) + 1;
        event_ring_.push_back(
            RouterChangeEvent{next, std::move(kind), std::move(inst_id), std::move(standard)});
        while (event_ring_.size() > kMaxEventRing) {
            event_ring_.pop_front();
        }
    }
    event_cv_.notify_all();
}

void ScpiRouter::wake_event_waiters() {
    // Acquire event_mu_ before notifying so waiters checking running() cannot miss the wakeup.
    {
        std::lock_guard<std::mutex> lock(event_mu_);
    }
    event_cv_.notify_all();
}

std::uint64_t ScpiRouter::event_seq() const noexcept {
    return event_seq_.load(std::memory_order_acquire);
}

bool ScpiRouter::wait_for_event(std::uint64_t last_seq,
                                std::chrono::milliseconds timeout,
                                const std::atomic<bool>& running,
                                RouterChangeEvent& out,
                                const std::atomic<bool>* stop_flag) const {
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    std::unique_lock<std::mutex> lock(event_mu_);
    while (running.load(std::memory_order_acquire) &&
           (!stop_flag || !stop_flag->load(std::memory_order_acquire))) {
        for (const auto& ev : event_ring_) {
            if (ev.seq > last_seq) {
                out = ev;
                return true;
            }
        }
        const auto now = std::chrono::steady_clock::now();
        if (now >= deadline) {
            return false;
        }
        const auto slice = std::min<std::chrono::milliseconds>(
            std::chrono::milliseconds(150),
            std::chrono::duration_cast<std::chrono::milliseconds>(deadline - now));
        event_cv_.wait_for(
            lock, std::max<std::chrono::milliseconds>(slice, std::chrono::milliseconds(10)));
    }
    return false;
}

std::uint8_t ScpiRouter::compute_base_stb_locked(const InstContext& ctx) noexcept {
    std::uint8_t stb = 0;
    if (!ctx.error_queue.empty()) stb = static_cast<std::uint8_t>(stb | 0x04u); // EAV
    if ((ctx.esr & ctx.ese) != 0) stb = static_cast<std::uint8_t>(stb | 0x20u); // ESB
    return stb;
}

std::optional<std::uint8_t> ScpiRouter::update_rqs_locked(InstContext& ctx,
                                                          bool force_new_event) noexcept {
    const std::uint8_t base = compute_base_stb_locked(ctx);
    const auto enabled = static_cast<std::uint8_t>(base & ctx.sre);
    if (enabled == 0) {
        ctx.rqs_latched = false;
        ctx.prev_enabled_stb = 0;
        return std::nullopt;
    }
    const bool newly_enabled = (enabled & static_cast<std::uint8_t>(~ctx.prev_enabled_stb)) != 0;
    ctx.prev_enabled_stb = enabled;
    if (!ctx.rqs_latched && (newly_enabled || force_new_event)) {
        ctx.rqs_latched = true;
        return static_cast<std::uint8_t>(base | 0x40u);
    }
    return std::nullopt;
}

std::uint8_t ScpiRouter::compute_status_byte(const InstContext& ctx) {
    std::lock_guard<std::mutex> lock(ctx.err_mu);
    const std::uint8_t base = compute_base_stb_locked(ctx);
    return ((base & ctx.sre) != 0) ? static_cast<std::uint8_t>(base | 0x40u) : base;
}

bool ScpiRouter::has_errors(std::string_view inst_id) const {
    auto ctx = resolve_context(inst_id);
    if (!ctx) return false;
    std::lock_guard<std::mutex> lock(ctx->err_mu);
    return !ctx->error_queue.empty();
}

std::uint8_t ScpiRouter::status_byte(std::string_view inst_id) const {
    auto ctx = resolve_context(inst_id);
    return ctx ? compute_status_byte(*ctx) : 0;
}

std::uint8_t ScpiRouter::read_serial_poll_stb(std::string_view inst_id) {
    auto ctx = resolve_context(inst_id);
    if (!ctx) return 0;
    std::lock_guard<std::mutex> lock(ctx->err_mu);
    const std::uint8_t base = compute_base_stb_locked(*ctx);
    const bool rqs = ctx->rqs_latched;
    ctx->rqs_latched = false;
    return rqs ? static_cast<std::uint8_t>(base | 0x40u) : base;
}

std::uint64_t ScpiRouter::add_srq_listener(SrqCallback cb) {
    std::lock_guard<std::mutex> lock(srq_mu_);
    const std::uint64_t id = next_srq_listener_id_++;
    srq_listeners_.emplace_back(id, std::move(cb));
    return id;
}

void ScpiRouter::remove_srq_listener(std::uint64_t listener_id) {
    std::unique_lock<std::mutex> lock(srq_mu_);
    std::erase_if(srq_listeners_,
                  [listener_id](const auto& entry) { return entry.first == listener_id; });
    srq_cv_.wait(lock, [this]() { return active_srq_callbacks_ == 0; });
}

void ScpiRouter::notify_srq(std::string_view inst_id, std::uint8_t stb) {
    std::vector<SrqCallback> cbs;
    {
        std::lock_guard<std::mutex> lock(srq_mu_);
        if (srq_listeners_.empty()) return;
        ++active_srq_callbacks_;
        cbs.reserve(srq_listeners_.size());
        for (const auto& [_, cb] : srq_listeners_) cbs.push_back(cb);
    }
    struct Guard {
        ScpiRouter& self;
        ~Guard() {
            std::lock_guard<std::mutex> lock(self.srq_mu_);
            if (--self.active_srq_callbacks_ == 0) self.srq_cv_.notify_all();
        }
    } guard{*this};
    for (const auto& cb : cbs) {
        if (cb) cb(inst_id, stb);
    }
}

Result<InstStateSnapshot> ScpiRouter::snapshot_inst(std::string_view inst_id) const {
    auto ctx = resolve_context(inst_id);
    if (!ctx) {
        return make_error(ErrorCode::InvalidArgument,
                          "Unknown INST context: " + std::string(inst_id));
    }
    InstStateSnapshot snap;
    snap.inst_id = ctx->inst_id;
    snap.is_global = ctx->is_global;
    snap.vsa_cfg = get_vsa_config(*ctx);
    snap.vsg_cfg = get_vsg_config(*ctx);
    snap.effective_fixture = effective_fixture(*ctx);
    snap.effective_vsa_loss_db = engine_.effective_vsa_loss_db_for(snap.vsa_cfg, 0);
    snap.effective_vsg_loss_db = engine_.effective_vsg_loss_db_for(snap.vsg_cfg, 0);
    snap.tx_active = is_ctx_tx_active(*ctx);
    snap.vsg_cfg.playing = snap.tx_active;

    std::optional<double> cw_gain_ov;
    snap.cal_vsg_cw_active = is_ctx_cal_cw_live(*ctx, &cw_gain_ov);
    if (snap.cal_vsg_cw_active) {
        snap.tx_active = true;
        snap.vsg_cfg.playing = true;
    }
    snap.cal_vsg_cw_gain_override_db = snap.cal_vsg_cw_active ? cw_gain_ov : std::nullopt;
    std::shared_ptr<const IdealBasebandWaveform> wf;
    std::vector<std::pair<std::string, std::shared_ptr<const MeasurementResult>>> results_copy;
    {
        std::lock_guard<std::mutex> lock(ctx->state_mu);
        snap.physical_channels = ctx->physical_channels;
        snap.bound_port = ctx->bound_port;
        snap.has_stitched_spectrum = ctx->last_spectrum.has_value();
        snap.standard_params = ctx->standard_params;
        if (!ctx->is_global) {
            snap.cal_vsa_loss_override_db = ctx->cal_vsa_loss_override_db;
            snap.cal_vsg_loss_override_db = ctx->cal_vsg_loss_override_db;
            wf = ctx->loaded_waveform;
            results_copy.reserve(ctx->last_results.size());
            for (const auto& [k, v] : ctx->last_results) {
                if (v && k != ctx->inst_id) results_copy.emplace_back(k, v);
            }
        }
    }
    if (ctx->is_global) {
        snap.cal_vsa_loss_override_db = engine_.cal_vsa_loss_override();
        snap.cal_vsg_loss_override_db = engine_.cal_vsg_loss_override();
        wf = engine_.loaded_waveform_ptr();
        results_copy = engine_.all_last_results_ptrs();
    }
    populate_snapshot_waveform_and_results(snap, wf, results_copy, &summarize_result_headline);
    {
        std::lock_guard<std::mutex> err_lock(ctx->err_mu);
        snap.error_queue.assign(ctx->error_queue.begin(), ctx->error_queue.end());
    }
    return snap;
}

std::shared_ptr<const MeasurementResult> ScpiRouter::last_result_for(
    std::string_view inst_id,
    std::string_view std_prefix) const {
    auto ctx = resolve_context(inst_id);
    if (!ctx) {
        return nullptr;
    }
    return get_last_result_ptr(*ctx, std::string(std_prefix));
}

std::optional<SpectrumTrace> ScpiRouter::last_spectrum_for(std::string_view inst_id) const {
    auto ctx = resolve_context(inst_id);
    if (!ctx) {
        return std::nullopt;
    }
    std::lock_guard<std::mutex> lock(ctx->state_mu);
    return ctx->last_spectrum;
}

std::vector<MeasurementHistoryEntry> ScpiRouter::recent_history(std::string_view inst_id,
                                                                std::size_t limit) const {
    const std::string norm = to_upper(trim(inst_id));
    std::lock_guard<std::mutex> lock(history_mu_);
    std::vector<MeasurementHistoryEntry> out;
    out.reserve(std::min(limit, history_.size()));
    for (const auto& h : history_) {
        if (!norm.empty() && norm != "ALL" && h.inst_id != norm) {
            continue;
        }
        out.push_back(h);
        if (out.size() >= limit) {
            break;
        }
    }
    return out;
}

std::shared_ptr<const MeasurementResult> ScpiRouter::history_result_by_id(
    std::uint64_t id,
    std::string_view inst_id) const {
    const std::string norm = to_upper(trim(inst_id));
    std::lock_guard<std::mutex> lock(history_mu_);
    for (const auto& entry : history_) {
        if (entry.id == id) {
            return (inst_id.empty() || entry.inst_id == norm) ? entry.result : nullptr;
        }
    }
    return nullptr;
}

Result<void> ScpiRouter::patch_inst_vsa(std::string_view inst_id, const VsaConfigPatch& patch) {
    auto ctx = resolve_context(inst_id);
    if (!ctx) {
        return make_error(ErrorCode::InvalidArgument,
                          "Unknown INST context: " + std::string(inst_id));
    }
    VsaConfigPatch resolved = patch;
    if (resolved.channels) {
        auto mapped = resolve_inst_channels(*ctx, *resolved.channels, false);
        if (!mapped) {
            return std::unexpected(mapped.error());
        }
        resolved.channels = std::move(*mapped);
    }
    patch_vsa_config(*ctx, resolved);
    notify_change("vsa", ctx->inst_id);
    return {};
}

Result<void> ScpiRouter::patch_inst_vsg(std::string_view inst_id, const VsgConfigPatch& patch) {
    auto ctx = resolve_context(inst_id);
    if (!ctx) {
        return make_error(ErrorCode::InvalidArgument,
                          "Unknown INST context: " + std::string(inst_id));
    }
    VsgConfigPatch resolved = patch;
    if (resolved.channels) {
        auto mapped = resolve_inst_channels(*ctx, *resolved.channels, true);
        if (!mapped) {
            return std::unexpected(mapped.error());
        }
        resolved.channels = std::move(*mapped);
        resolved.channels_explicit = true;
    }
    patch_vsg_config(*ctx, resolved);

    const bool loss_mutated = resolved.clear_path_loss_override ||
                              resolved.path_loss_override_db.has_value() ||
                              resolved.channel_loss_override_db.has_value();
    const bool fix_mutated = resolved.fixture_id.has_value();
    const bool gain_mutated =
        resolved.clear_hw_gain_override || resolved.hw_gain_override_db.has_value();
    auto r = retune_active_tx_if_needed(*ctx, loss_mutated, fix_mutated, gain_mutated);
    // Always notify SSE: the VSG config was persisted (and RF may have been halted on failure).
    notify_change("vsg", ctx->inst_id);
    return r;
}

Result<void> ScpiRouter::set_inst_fixture(std::string_view inst_id,
                                          const std::string& fixture_id) {
    auto ctx = resolve_context(inst_id);
    if (!ctx) {
        return make_error(ErrorCode::InvalidArgument,
                          "Unknown INST context: " + std::string(inst_id));
    }
    if (detail::contains_ascii_control(fixture_id)) {
        return make_error(ErrorCode::InvalidArgument, "Fixture ID cannot contain control characters");
    }
    const std::string norm = to_upper(trim(fixture_id));
    if (norm.empty()) {
        return make_error(ErrorCode::InvalidArgument, "Fixture ID cannot be empty");
    }
    if (ctx->is_global) {
        if (auto r = engine_.set_active_fixture(norm); !r) {
            return r;
        }
    } else {
        std::lock_guard<std::mutex> lock(ctx->state_mu);
        ctx->fixture_id = norm;
        ctx->vsa_cfg.fixture_id = norm;
        ctx->vsg_cfg.fixture_id = norm;
    }
    auto r = retune_after_fixture_change(*ctx);
    // Always notify SSE: the active fixture changed (and RF may have been halted on failure).
    notify_change("fixture", ctx->inst_id);
    return r;
}

Result<void> ScpiRouter::notify_global_fixture_loss_changed(std::string_view fixture_id) {
    const std::string norm_fix = to_upper(trim(fixture_id));
    auto r = retune_contexts_for_fixture_loss(norm_fix, norm_fix.empty());
    notify_change("fixture", "GLOBAL");
    return r;
}

Result<void> ScpiRouter::set_inst_standard_params(std::string_view inst_id,
                                                  std::string_view std_prefix,
                                                  const ParameterMap& params,
                                                  bool replace) {
    auto ctx = resolve_context(inst_id);
    if (!ctx) {
        return make_error(ErrorCode::InvalidArgument,
                          "Unknown INST context: " + std::string(inst_id));
    }
    const std::string std_key = to_upper(trim(std_prefix));
    auto mod = engine_.standards().find_by_prefix(std_key);
    if (!mod) {
        return make_error(ErrorCode::StandardNotFound, "Unknown standard: " + std_key);
    }
    for (const auto& [k, v] : params) {
        if (detail::contains_ascii_control(k) || detail::contains_ascii_control(v)) {
            return make_error(ErrorCode::InvalidArgument,
                              "Standard parameter key/value cannot contain ASCII control characters");
        }
    }
    {
        std::lock_guard<std::mutex> lock(ctx->state_mu);
        if (replace) {
            ParameterMap normalized;
            mod->merge_param_map(normalized, params);
            ctx->standard_params[std_key] = std::move(normalized);
        } else {
            mod->merge_param_map(ctx->standard_params[std_key], params);
        }
    }
    notify_change("standard_params", ctx->inst_id, std_key);
    return {};
}

} // namespace astrolabe::scpi
