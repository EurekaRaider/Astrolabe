#include "scpi_internal.hpp"

#include <astrolabe/core/async_logger.hpp>
#include <astrolabe/core/string_utils.hpp>
#include <astrolabe/dsp/fft.hpp>
#include <astrolabe/dsp/simd_ops.hpp>
#include <astrolabe/scpi/scpi_router.hpp>

#include <algorithm>
#include <sstream>

namespace astrolabe::scpi {

using detail::fmt_double;
using detail::format_channels_plus;
using detail::match;

ScpiRouter::ScpiRouter(HostEngine& engine) : engine_(engine) {
    global_ctx_ = std::make_shared<InstContext>();
    global_ctx_->inst_id = "GLOBAL";
    global_ctx_->is_global = true;
    contexts_["GLOBAL"] = global_ctx_;
}

Result<void> ScpiRouter::register_inst(const InstEndpointConfig& cfg) {
    const std::string norm_id = to_upper(trim(cfg.inst_id));
    if (norm_id.empty()) {
        return make_error(ErrorCode::InvalidArgument, "INST endpoint ID cannot be empty");
    }

    const auto& caps = engine_.device().capabilities();
    if (!cfg.physical_channels.empty()) {
        const std::size_t max_ch =
            (caps.num_tx_channels > 0) ? std::min(caps.num_rx_channels, caps.num_tx_channels)
                                       : caps.num_rx_channels;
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

    std::lock_guard<std::mutex> lock(contexts_mu_);
    auto it = contexts_.find(norm_id);
    std::shared_ptr<InstContext> ctx;
    if (it != contexts_.end()) {
        ctx = it->second;
    } else {
        ctx = std::make_shared<InstContext>();
        ctx->inst_id = norm_id;
        ctx->is_global = (norm_id == "GLOBAL");
        contexts_[norm_id] = ctx;
    }

    {
        std::lock_guard<std::mutex> st_lock(ctx->state_mu);
        ctx->physical_channels = cfg.physical_channels;
        if (cfg.bound_port != 0) {
            ctx->bound_port = cfg.bound_port;
        }
        if (!ctx->is_global && !cfg.physical_channels.empty()) {
            ctx->vsa_cfg.channels = cfg.physical_channels;
            ctx->vsg_cfg.channels = cfg.physical_channels;
        }
    }
    return {};
}

bool ScpiRouter::has_inst(std::string_view inst_id) const {
    const std::string norm_id = to_upper(trim(inst_id));
    if (norm_id.empty()) return true;
    std::lock_guard<std::mutex> lock(contexts_mu_);
    return contexts_.find(norm_id) != contexts_.end();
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
    const std::string norm_id = to_upper(trim(inst_id));
    if (norm_id.empty() || norm_id == "GLOBAL") {
        return global_ctx_;
    }
    std::lock_guard<std::mutex> lock(contexts_mu_);
    auto it = contexts_.find(norm_id);
    if (it != contexts_.end()) {
        return it->second;
    }
    return global_ctx_;
}

VsaConfig ScpiRouter::get_vsa_config(const InstContext& ctx) const {
    if (ctx.is_global) {
        return engine_.vsa_config();
    }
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
    if (ctx.is_global) {
        return engine_.vsg_config();
    }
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
        if (!ctx.fixture_id.empty()) {
            return ctx.fixture_id;
        }
    }
    return engine_.active_fixture();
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
        for (std::size_t ch : requested) {
            if (ch >= hw_max) {
                return make_error(ErrorCode::HardwareCapabilityExceeded,
                                  "Channel index " + std::to_string(ch) + " exceeds hardware limit");
            }
        }
        return requested;
    }

    std::vector<std::size_t> mapped;
    mapped.reserve(requested.size());
    for (std::size_t ch : requested) {
        std::size_t phys = 0;
        if (ch < allowed.size()) {
            phys = allowed[ch];
        } else if (std::find(allowed.begin(), allowed.end(), ch) != allowed.end()) {
            phys = ch;
        } else {
            return make_error(ErrorCode::HardwareCapabilityExceeded,
                              "Channel " + std::to_string(ch) + " is not assigned to " +
                                  ctx.inst_id);
        }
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

std::shared_ptr<const MeasurementResult> ScpiRouter::get_last_result_ptr(
    const InstContext& ctx,
    const std::string& std_prefix) const {
    if (ctx.is_global) {
        return engine_.last_result_ptr(std_prefix);
    }
    const std::string key = to_upper(std_prefix);
    std::lock_guard<std::mutex> lock(ctx.state_mu);
    auto it = ctx.last_results.find(key);
    if (it != ctx.last_results.end()) {
        return it->second;
    }
    return nullptr;
}

namespace {

thread_local bool g_suppress_error_queue_push = false;

struct ScopedErrorQueueSuppressor {
    bool prev;
    ScopedErrorQueueSuppressor() noexcept : prev(g_suppress_error_queue_push) {
        g_suppress_error_queue_push = true;
    }
    ~ScopedErrorQueueSuppressor() noexcept { g_suppress_error_queue_push = prev; }
};

} // namespace

void ScpiRouter::push_error(InstContext& ctx, int scpi_code, const std::string& msg) {
    if (g_suppress_error_queue_push) {
        return;
    }
    AsyncLogger::global().log(LogLevel::Warn, "SCPI_ERR",
                              "[" + ctx.inst_id + "] " + std::to_string(scpi_code) + ": " + msg);
    std::string clean = msg;
    for (char& c : clean) {
        if (c == '"') c = '\'';
    }
    std::lock_guard<std::mutex> lock(ctx.err_mu);
    if (ctx.error_queue.size() < 64) {
        ctx.error_queue.push_back(std::to_string(scpi_code) + ",\"" + clean + "\"");
    }
}

std::string ScpiRouter::pop_error(InstContext& ctx) {
    std::lock_guard<std::mutex> lock(ctx.err_mu);
    if (ctx.error_queue.empty()) {
        return "0,\"No error\"";
    }
    std::string front = std::move(ctx.error_queue.front());
    ctx.error_queue.pop_front();
    return front;
}

std::optional<std::string> ScpiRouter::execute_line(std::string_view line) {
    return execute_line(line, "GLOBAL");
}

std::optional<std::string> ScpiRouter::execute_read_only_line(std::string_view line,
                                                              std::string_view inst_id) {
    if (!is_read_only_line(line)) {
        return std::nullopt;
    }
    ScopedErrorQueueSuppressor guard;
    return execute_line(line, inst_id);
}

std::optional<std::string> ScpiRouter::execute_line(std::string_view line,
                                                    std::string_view inst_id) {
    auto ctx = resolve_context(inst_id);
    if (!g_suppress_error_queue_push) {
        AsyncLogger::global().log(LogLevel::Info, "SCPI_RX",
                                  "[" + ctx->inst_id + "] " + std::string(line));
    }
    const auto cmds = ScpiParser::resolve_compound_commands(ScpiParser::parse_line(line));
    if (cmds.empty()) {
        return std::nullopt;
    }

    auto try_dispatch = [&](const ScpiCommand& c, std::optional<std::string>& out) -> bool {
        return handle_system_and_hw(*ctx, c, out) || handle_route(*ctx, c, out) ||
               handle_calibration(*ctx, c, out) || handle_vsa(*ctx, c, out) ||
               handle_vsg(*ctx, c, out) || handle_standard(*ctx, c, out) ||
               handle_fetch(*ctx, c, out);
    };

    std::vector<std::string> responses;
    bool mutated = false;
    for (const auto& resolved : cmds) {
        if (resolved.syntax_error) {
            push_error(*ctx, -102,
                       resolved.error_detail.empty() ? "SCPI syntax error" : resolved.error_detail);
            if (resolved.is_query) {
                responses.emplace_back("ERROR");
            }
            continue;
        }
        if (!resolved.is_query) {
            mutated = true;
        }
        try {
            std::optional<std::string> out;
            if (try_dispatch(resolved, out)) {
                if (resolved.is_query && !out) {
                    push_error(*ctx, -113,
                               "Command is not a query: " + resolved.header_nodes[0]);
                    responses.emplace_back("ERROR");
                } else if (out) {
                    responses.push_back(std::move(*out));
                }
            } else {
                push_error(*ctx, -113, "Undefined SCPI header: " + resolved.header_nodes[0]);
                if (resolved.is_query) {
                    responses.emplace_back("ERROR");
                }
            }
        } catch (const std::exception& ex) {
            push_error(*ctx, -200, std::string("Execution error: ") + ex.what());
            if (resolved.is_query) {
                responses.emplace_back("ERROR");
            }
        }
    }
    if (mutated && !g_suppress_error_queue_push) {
        notify_change("state", ctx->inst_id);
    }

    if (responses.empty()) {
        return std::nullopt;
    }
    std::ostringstream oss;
    for (std::size_t i = 0; i < responses.size(); ++i) {
        if (i > 0) oss << ';';
        oss << responses[i];
    }
    return oss.str();
}


} // namespace astrolabe::scpi
