#include "scpi_internal.hpp"
#include "scpi_router_context.hpp"

#include <astrolabe/core/async_logger.hpp>
#include <astrolabe/core/string_utils.hpp>
#include <astrolabe/scpi/scpi_router.hpp>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <string>
#include <utility>
#include <vector>

namespace astrolabe::scpi {

namespace {

thread_local bool g_suppress_error_queue_push = false;
thread_local std::uint64_t g_line_error_count = 0;

struct ScopedLineErrorTracker {
    std::uint64_t prev_count;
    ScopedLineErrorTracker() noexcept : prev_count(g_line_error_count) { g_line_error_count = 0; }
    ~ScopedLineErrorTracker() noexcept { g_line_error_count = prev_count; }
};
struct ScopedErrorQueueSuppressor {
    bool prev;
    ScopedErrorQueueSuppressor() noexcept : prev(g_suppress_error_queue_push) { g_suppress_error_queue_push = true; }
    ~ScopedErrorQueueSuppressor() noexcept { g_suppress_error_queue_push = prev; }
};

[[nodiscard]] std::uint8_t scpi_error_to_esr_bit(int scpi_code) noexcept {
    if (scpi_code <= -100 && scpi_code > -200) return 0x20u; // CME
    if (scpi_code <= -200 && scpi_code > -300) return 0x10u; // EXE
    if (scpi_code <= -300 && scpi_code > -400) return 0x08u; // DDE
    if (scpi_code <= -400 && scpi_code > -500) return 0x04u; // QYE
    return 0x00u;
}

} // namespace

std::optional<std::string> validate_fixture_port_id(std::string_view raw_port_id,
                                                    std::size_t max_ports) {
    return detail::normalize_fixture_port_token(raw_port_id, 0, max_ports);
}

ScpiRouter::ScpiRouter(HostEngine& engine) : engine_(engine) {
    global_ctx_ = std::make_shared<InstContext>();
    global_ctx_->inst_id = "GLOBAL";
    global_ctx_->is_global = true;
    contexts_["GLOBAL"] = global_ctx_;
}

ScpiRouter::~ScpiRouter() = default;

Result<void> ScpiRouter::register_inst(const InstEndpointConfig& cfg) {
    const std::string norm_id = to_upper(trim(cfg.inst_id));
    if (norm_id.empty()) return make_error(ErrorCode::InvalidArgument, "INST endpoint ID cannot be empty");
    const auto& caps = engine_.device().capabilities();
    if (!cfg.physical_channels.empty()) {
        const std::size_t max_ch = std::max(caps.num_rx_channels, caps.num_tx_channels);
        std::vector<bool> seen(max_ch, false);
        for (std::size_t ch : cfg.physical_channels) {
            if (ch >= max_ch || seen[ch]) {
                return make_error(ErrorCode::HardwareCapabilityExceeded,
                                  "Invalid or duplicate physical channel " + std::to_string(ch) +
                                      " for " + norm_id + " on " + caps.model_name);
            }
            seen[ch] = true;
        }
    }
    bool need_stop = false;
    bool global_non_explicit_stop = false;
    std::vector<std::size_t> old_chs_to_stop;
    const bool is_global_ctx = (norm_id == "GLOBAL");
    ScopedTxStopFence fence(*this);
    const VsgConfig eng_vsg = is_global_ctx ? engine_.vsg_config_snapshot() : VsgConfig{};
    const auto eng_chs = is_global_ctx ? engine_.global_active_tx_channels() : std::vector<std::size_t>{};
    {
        std::lock_guard<std::mutex> lock(contexts_mu_);
        auto& slot = contexts_[norm_id];
        const bool is_new = !slot;
        if (is_new) {
            slot = std::make_shared<InstContext>();
            slot->inst_id = norm_id;
            slot->is_global = is_global_ctx;
        }
        std::lock_guard<std::mutex> st_lock(slot->state_mu);
        apply_inst_channel_rebind_locked(*slot, cfg, is_new, eng_vsg, eng_chs, need_stop,
                                         global_non_explicit_stop, old_chs_to_stop);
    }
    if (is_global_ctx) {
        VsgConfigPatch p;
        if (!cfg.physical_channels.empty()) p.channels = cfg.physical_channels;
        p.channels_explicit = !cfg.physical_channels.empty();
        engine_.patch_vsg_config(p);
    }
    if (need_stop) {
        if (global_non_explicit_stop) { clear_all_contexts_tx_state(); (void)engine_.stop_tx(); }
        else if (!old_chs_to_stop.empty()) {
            (void)engine_.stop_tx_channels(old_chs_to_stop);
            prune_other_contexts_tx_channels(nullptr, old_chs_to_stop);
        }
    }
    return {};
}

bool ScpiRouter::has_inst(std::string_view inst_id) const {
    const std::string norm_id = to_upper(trim(inst_id));
    if (norm_id.empty()) return false;
    std::lock_guard<std::mutex> lock(contexts_mu_);
    return contexts_.contains(norm_id);
}

std::vector<InstEndpointConfig> ScpiRouter::list_inst_endpoints() const {
    std::lock_guard<std::mutex> lock(contexts_mu_);
    std::vector<InstEndpointConfig> out;
    out.reserve(contexts_.size());
    for (const auto& [id, ctx] : contexts_) {
        std::lock_guard<std::mutex> st_lock(ctx->state_mu);
        out.push_back(InstEndpointConfig{id, ctx->physical_channels, ctx->bound_port});
    }
    return out;
}

std::shared_ptr<ScpiRouter::InstContext> ScpiRouter::resolve_context(
    std::string_view inst_id) const {
    if (inst_id.empty()) return global_ctx_;
    const std::string norm_id = to_upper(trim(inst_id));
    if (norm_id == "GLOBAL") return global_ctx_;
    if (norm_id.empty()) return nullptr;
    std::lock_guard<std::mutex> lock(contexts_mu_);
    const auto it = contexts_.find(norm_id);
    return (it != contexts_.end()) ? it->second : nullptr;
}

VsaConfig ScpiRouter::get_vsa_config(const InstContext& ctx) const {
    if (ctx.is_global) return engine_.vsa_config();
    std::lock_guard<std::mutex> lock(ctx.state_mu);
    return ctx.vsa_cfg;
}

void ScpiRouter::patch_vsa_config(InstContext& ctx, const VsaConfigPatch& patch) {
    if (ctx.is_global) {
        engine_.patch_vsa_config(patch);
        return;
    }
    std::lock_guard<std::mutex> lock(ctx.state_mu);
    apply_vsa_config_patch(ctx.vsa_cfg, patch);
    ctx.vsa_explicitly_modified = true;
}

VsgConfig ScpiRouter::get_vsg_config(const InstContext& ctx) const {
    if (ctx.is_global) return engine_.vsg_config();
    std::lock_guard<std::mutex> lock(ctx.state_mu);
    return ctx.vsg_cfg;
}

void ScpiRouter::patch_vsg_config(InstContext& ctx, const VsgConfigPatch& patch) {
    if (ctx.is_global) {
        engine_.patch_vsg_config(patch);
        return;
    }
    std::lock_guard<std::mutex> lock(ctx.state_mu);
    apply_vsg_config_patch(ctx.vsg_cfg, patch);
}

std::string ScpiRouter::effective_fixture(const InstContext& ctx) const {
    if (!ctx.is_global) {
        std::lock_guard<std::mutex> lock(ctx.state_mu);
        if (!ctx.fixture_id.empty()) return ctx.fixture_id;
    }
    return engine_.active_fixture();
}

std::string ScpiRouter::format_inst_summary(const InstContext& ctx) const {
    std::vector<std::size_t> chs;
    std::uint16_t port = 0;
    if (ctx.is_global) {
        chs = engine_.vsa_config().channels;
        std::lock_guard<std::mutex> lock(ctx.state_mu);
        port = ctx.bound_port;
    } else {
        std::lock_guard<std::mutex> lock(ctx.state_mu);
        chs = ctx.physical_channels;
        port = ctx.bound_port;
    }
    return ctx.inst_id + ",ch=" + detail::format_channels_plus(chs) + ",port=" +
           std::to_string(port) + ",fixture=" + effective_fixture(ctx);
}

Result<std::vector<std::size_t>> ScpiRouter::resolve_inst_channels(
    const InstContext& ctx,
    const std::vector<std::size_t>& requested,
    bool is_tx) const {
    if (requested.empty()) {
        return make_error(ErrorCode::InvalidArgument, "Channel list cannot be empty");
    }
    const auto& caps = engine_.device().capabilities();
    const std::size_t hw_max = is_tx ? caps.num_tx_channels : caps.num_rx_channels;

    std::vector<std::size_t> allowed;
    if (!ctx.is_global) {
        std::lock_guard<std::mutex> lock(ctx.state_mu);
        allowed = ctx.physical_channels;
    }
    if (ctx.is_global || allowed.empty()) {
        std::vector<std::size_t> seen;
        seen.reserve(requested.size());
        for (std::size_t ch : requested) {
            if (ch >= hw_max) {
                return make_error(ErrorCode::HardwareCapabilityExceeded,
                                  "Channel index " + std::to_string(ch) + " exceeds hardware limit");
            }
            if (std::find(seen.begin(), seen.end(), ch) != seen.end()) {
                return make_error(ErrorCode::InvalidArgument,
                                  "Duplicate channel in " + ctx.inst_id + " channel list");
            }
            seen.push_back(ch);
        }
        return requested;
    }

    const bool all_physical = std::all_of(requested.begin(), requested.end(), [&](std::size_t ch) {
        return std::find(allowed.begin(), allowed.end(), ch) != allowed.end();
    });
    const bool all_relative =
        !all_physical && std::all_of(requested.begin(), requested.end(),
                                     [&](std::size_t ch) { return ch < allowed.size(); });
    if (!all_physical && !all_relative) {
        return make_error(ErrorCode::HardwareCapabilityExceeded,
                          "Requested channel list is not assigned to " + ctx.inst_id);
    }

    std::vector<std::size_t> mapped;
    mapped.reserve(requested.size());
    for (std::size_t ch : requested) {
        const std::size_t phys = all_physical ? ch : allowed[ch];
        if (phys >= hw_max) {
            return make_error(ErrorCode::HardwareCapabilityExceeded,
                              "Mapped physical channel " + std::to_string(phys) +
                                  " exceeds hardware limit");
        }
        if (std::find(mapped.begin(), mapped.end(), phys) != mapped.end()) {
            return make_error(ErrorCode::InvalidArgument,
                              "Duplicate channel in " + ctx.inst_id + " channel list");
        }
        mapped.push_back(phys);
    }
    return mapped;
}

bool ScpiRouter::resolve_cal_channel_arg(InstContext& ctx,
                                         std::string_view raw_arg,
                                         bool is_tx,
                                         const char* cmd_label,
                                         std::size_t& ch_out) {
    const auto parsed = detail::parse_scpi_int(raw_arg);
    if (!parsed) {
        push_error(ctx, parsed.scpi_error,
                   parsed.scpi_error == -131 ? parsed.error_msg
                                             : std::string("Invalid channel index in ") + cmd_label);
        return false;
    }
    if (*parsed < 0) {
        push_error(ctx, -222, std::string("Channel index out of range in ") + cmd_label);
        return false;
    }
    auto mapped = resolve_inst_channels(ctx, {static_cast<std::size_t>(*parsed)}, is_tx);
    if (!mapped) {
        push_error(ctx, -222, mapped.error().message);
        return false;
    }
    ch_out = (*mapped)[0];
    return true;
}

bool ScpiRouter::reject_extra_args(InstContext& ctx,
                                   const ScpiCommand& cmd,
                                   std::size_t max_args,
                                   std::optional<std::string>* out) {
    if (cmd.args.size() <= max_args) return false;
    const std::string hdr = cmd.header_nodes.empty() ? std::string{"SCPI"} : cmd.header_nodes.back();
    push_error(ctx, -108,
               std::string(max_args == 0 ? "Parameter not allowed for " : "Too many arguments for ") +
                   hdr);
    if (cmd.is_query && out != nullptr) *out = "ERROR";
    return true;
}

std::shared_ptr<const MeasurementResult> ScpiRouter::get_last_result_ptr(
    const InstContext& ctx,
    const std::string& std_prefix) const {
    const std::string key = to_upper(std_prefix);
    if (key != "GLOBAL") {
        if (const auto target = resolve_context(key); target && !target->is_global) {
            std::lock_guard<std::mutex> lock(target->state_mu);
            const auto it = target->last_results.find(target->inst_id);
            return (it != target->last_results.end()) ? it->second : nullptr;
        }
    }
    if (ctx.is_global) return engine_.last_result_ptr(std_prefix);
    std::lock_guard<std::mutex> lock(ctx.state_mu);
    const auto it = ctx.last_results.find(key);
    return (it != ctx.last_results.end()) ? it->second : nullptr;
}

void ScpiRouter::report_protocol_error(std::string_view inst_id,
                                       int scpi_code,
                                       std::string_view msg) {
    if (auto ctx = resolve_context(inst_id)) {
        push_error(*ctx, scpi_code, std::string(msg));
    }
}

void ScpiRouter::push_error(InstContext& ctx, int scpi_code, const std::string& msg) {
    if (g_suppress_error_queue_push) return;
    ++g_line_error_count;
    std::string clean = msg;
    for (char& c : clean) {
        if (c == '"') c = '\'';
        else if (static_cast<unsigned char>(c) < 0x20u) c = ' ';
    }
    AsyncLogger::global().log(LogLevel::Warn, "SCPI_ERR",
                              "[" + ctx.inst_id + "] " + std::to_string(scpi_code) + ": " + clean);
    std::string entry = std::to_string(scpi_code) + ",\"" + clean + "\"";
    std::optional<std::uint8_t> srq_stb;
    {
        std::lock_guard<std::mutex> lock(ctx.err_mu);
        ctx.esr = static_cast<std::uint8_t>(ctx.esr | scpi_error_to_esr_bit(scpi_code));
        if (ctx.error_queue.size() < 63) {
            ctx.error_queue.push_back(std::move(entry));
        } else if (ctx.error_queue.size() == 63) {
            ctx.error_queue.emplace_back("-350,\"Queue overflow\"");
        }
        srq_stb = update_rqs_locked(ctx, /*force_new_event=*/true);
    }
    if (srq_stb) notify_srq(ctx.inst_id, *srq_stb);
    notify_change("errors", ctx.inst_id);
}

std::string ScpiRouter::pop_error(InstContext& ctx) {
    std::string front;
    {
        std::lock_guard<std::mutex> lock(ctx.err_mu);
        if (ctx.error_queue.empty()) return "0,\"No error\"";
        front = std::move(ctx.error_queue.front());
        ctx.error_queue.pop_front();
        (void)update_rqs_locked(ctx, /*force_new_event=*/false);
    }
    if (!g_suppress_error_queue_push) notify_change("errors", ctx.inst_id);
    return front;
}

Result<void> ScpiRouter::clear_inst_errors(std::string_view inst_id) {
    auto ctx = resolve_context(inst_id);
    if (!ctx) {
        return make_error(ErrorCode::InvalidArgument,
                          "Unknown INST context: " + std::string(inst_id));
    }
    {
        std::lock_guard<std::mutex> lock(ctx->err_mu);
        ctx->error_queue.clear();
        (void)update_rqs_locked(*ctx, /*force_new_event=*/false);
    }
    notify_change("errors", ctx->inst_id);
    return {};
}

Result<void> ScpiRouter::reset_inst(std::string_view inst_id) {
    if (!resolve_context(inst_id)) {
        return make_error(ErrorCode::InvalidArgument, "Unknown INST context: " + std::string(inst_id));
    }
    (void)execute_line("*RST", inst_id);
    return {};
}

Result<void> ScpiRouter::emergency_stop_all_rf() {
    Result<void> r;
    {
        ScopedTxStopFence fence(*this);
        clear_all_contexts_tx_state();
        r = engine_.stop_tx();
    }
    notify_change("rf_emergency_stop", "GLOBAL");
    return r;
}

std::optional<std::string> ScpiRouter::execute_line(std::string_view line) { return execute_line(line, "GLOBAL"); }

std::optional<std::string> ScpiRouter::execute_read_only_line(std::string_view line, std::string_view inst_id) {
    if (!is_read_only_line(line)) return std::nullopt;
    ScopedErrorQueueSuppressor guard;
    return execute_line(line, inst_id);
}

void ScpiRouter::dispatch_resolved_command(InstContext& ctx, const ScpiCommand& resolved,
                                           std::vector<std::string>& responses, bool& mutated) {
    if (resolved.syntax_error) {
        push_error(ctx, resolved.block_data_error ? -161 : -102,
                   resolved.error_detail.empty() ? "SCPI syntax error" : resolved.error_detail);
        if (resolved.is_query) responses.emplace_back("ERROR");
        return;
    }
    if (!resolved.is_query) mutated = true;
    try {
        std::optional<std::string> out;
        const bool handled =
            handle_system_and_hw(ctx, resolved, out) || handle_route(ctx, resolved, out) ||
            handle_calibration(ctx, resolved, out) || handle_vsa(ctx, resolved, out) ||
            handle_vsg(ctx, resolved, out) || handle_standard(ctx, resolved, out) ||
            handle_fetch(ctx, resolved, out);
        if (handled && resolved.is_query && !out) {
            push_error(ctx, -113, "Command is not a query: " + resolved.header_nodes[0]);
            responses.emplace_back("ERROR");
        } else if (handled && out) {
            responses.push_back(std::move(*out));
        } else if (!handled) {
            push_error(ctx, -113, "Undefined SCPI header: " + resolved.header_nodes[0]);
            if (resolved.is_query) responses.emplace_back("ERROR");
        }
    } catch (const std::exception& ex) {
        push_error(ctx, -200, std::string("Execution error: ") + ex.what());
        if (resolved.is_query) responses.emplace_back("ERROR");
    }
}

std::optional<std::string> ScpiRouter::execute_line(std::string_view line,
                                                    std::string_view inst_id) {
    auto ctx = resolve_context(inst_id);
    if (!ctx) return std::nullopt;
    if (!g_suppress_error_queue_push) {
        AsyncLogger::global().log(LogLevel::Info, "SCPI_RX",
                                  "[" + ctx->inst_id + "] " + std::string(line));
    }
    const auto cmds = ScpiParser::resolve_compound_commands(ScpiParser::parse_line(line));
    if (cmds.empty()) return std::nullopt;

    ScopedLineErrorTracker err_tracker;
    std::vector<std::string> responses;
    bool mutated = false;
    bool line_had_error = false;
    for (const auto& resolved : cmds) {
        if (line_had_error) {
            if (!resolved.is_query) continue;
            if (!is_compound_error_safe_query(resolved)) {
                responses.emplace_back("ERROR");
                continue;
            }
        }
        const std::uint64_t errs_before = g_line_error_count;
        dispatch_resolved_command(*ctx, resolved, responses, mutated);
        if (g_line_error_count != errs_before) line_had_error = true;
    }
    if (mutated && !g_suppress_error_queue_push) notify_change("state", ctx->inst_id);
    if (responses.empty()) return std::nullopt;
    std::string joined;
    for (std::size_t i = 0; i < responses.size(); ++i) {
        if (i > 0) joined.push_back(';');
        joined.append(responses[i]);
    }
    return joined;
}

} // namespace astrolabe::scpi
