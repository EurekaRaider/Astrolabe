#include "scpi_internal.hpp"
#include "scpi_router_context.hpp"

#include <astrolabe/core/string_utils.hpp>
#include <astrolabe/scpi/scpi_router.hpp>

#include <algorithm>
#include <cstddef>
#include <optional>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

namespace astrolabe::scpi {

using detail::fmt_double;
using detail::is_auto_loss_mode;
using detail::map_tx_scpi_err;
using detail::match;
using detail::match_leaf;

namespace {

[[nodiscard]] std::string format_vsg_loss_override_query(
    const std::optional<double>& scalar_loss_db,
    const std::vector<std::optional<double>>& chan_loss_db) {
    if (!chan_loss_db.empty()) {
        std::ostringstream oss;
        for (std::size_t i = 0; i < chan_loss_db.size(); ++i) {
            if (i > 0) oss << ',';
            oss << (chan_loss_db[i] ? fmt_double(*chan_loss_db[i], 4) : "AUTO");
        }
        return oss.str();
    }
    return scalar_loss_db ? fmt_double(*scalar_loss_db, 4) : "AUTO";
}

[[nodiscard]] bool parse_vsg_loss_override_patch(const std::vector<std::string>& args,
                                                 VsgConfigPatch& patch_out,
                                                 std::string& err_msg_out) {
    if (args.size() == 1) {
        if (is_auto_loss_mode(args[0])) {
            patch_out.clear_path_loss_override = true;
            return true;
        }
        const auto loss_db = parse_double(args[0]);
        if (!loss_db) {
            err_msg_out = loss_db.error().message;
            return false;
        }
        patch_out.path_loss_override_db = *loss_db;
        return true;
    }
    std::vector<std::optional<double>> ch_ov_db;
    ch_ov_db.reserve(args.size());
    for (const auto& a : args) {
        if (is_auto_loss_mode(a)) {
            ch_ov_db.emplace_back(std::nullopt);
            continue;
        }
        const auto loss_db = parse_double(a);
        if (!loss_db) {
            err_msg_out = loss_db.error().message;
            return false;
        }
        ch_ov_db.emplace_back(*loss_db);
    }
    patch_out.channel_loss_override_db = std::move(ch_ov_db);
    return true;
}

} // namespace

Result<void> ScpiRouter::load_inst_waveform(std::string_view inst_id, const std::string& path) {
    auto ctx = resolve_context(inst_id);
    if (!ctx) {
        return make_error(ErrorCode::InvalidArgument,
                          "Unknown INST context: " + std::string(inst_id));
    }
    if (ctx->is_global) {
        auto r = engine_.load_waveform_file(path);
        if (r) notify_change("vsg", ctx->inst_id);
        return r;
    }
    auto r = engine_.load_waveform_file_isolated(path);
    if (!r) return std::unexpected(r.error());
    {
        std::lock_guard<std::mutex> lock(ctx->state_mu);
        ctx->loaded_waveform = std::move(*r);
    }
    notify_change("vsg", ctx->inst_id);
    return {};
}

bool ScpiRouter::handle_vsg_basic_rf(InstContext& ctx,
                                     const ScpiCommand& cmd,
                                     std::optional<std::string>& out) {
    if (match_leaf(cmd, 1, "FREQuency") ||
        (match(cmd, 1, "FREQuency") && match_leaf(cmd, 2, "CENTer"))) {
        if (cmd.is_query) {
            out = fmt_double(get_vsg_config(ctx).center_freq_hz, 2);
            return true;
        }
        if (cmd.args.empty()) {
            push_error(ctx, -109, "Missing VSG freq");
            return true;
        }
        const auto freq_hz = parse_double(cmd.args[0]);
        const auto& caps = engine_.device().capabilities();
        if (!freq_hz) {
            push_error(ctx, -104, freq_hz.error().message);
        } else if (*freq_hz <= 0.0 || *freq_hz < caps.min_freq_hz || *freq_hz > caps.max_freq_hz) {
            push_error(ctx, -222, "VSG:FREQ outside hardware frequency range");
        } else {
            VsgConfigPatch p;
            p.center_freq_hz = *freq_hz;
            patch_vsg_config(ctx, p);
            if (auto r = retune_active_tx_if_needed(ctx); !r) {
                push_error(ctx, map_tx_scpi_err(r.error().code), r.error().message);
            }
        }
        return true;
    }
    if (!match_leaf(cmd, 1, "POWer") &&
        !(match(cmd, 1, "POWer") && match_leaf(cmd, 2, "LEVel"))) {
        return false;
    }
    if (cmd.is_query) {
        out = fmt_double(get_vsg_config(ctx).power_dbm, 3);
    } else if (cmd.args.empty()) {
        push_error(ctx, -109, "Missing VSG power");
    } else if (const auto power_dbm = parse_double(cmd.args[0]); !power_dbm) {
        push_error(ctx, -104, power_dbm.error().message);
    } else {
        VsgConfigPatch p;
        p.power_dbm = *power_dbm;
        patch_vsg_config(ctx, p);
        if (auto r = retune_active_tx_if_needed(ctx); !r) {
            push_error(ctx, map_tx_scpi_err(r.error().code), r.error().message);
        }
    }
    return true;
}

bool ScpiRouter::handle_vsg_gain(InstContext& ctx,
                                 const ScpiCommand& cmd,
                                 std::optional<std::string>& out) {
    if (match_leaf(cmd, 2, "EFFective") && cmd.is_query) {
        const auto cfg = get_vsg_config(ctx);
        const double eff_gain_db =
            cfg.hw_gain_override_db
                ? *cfg.hw_gain_override_db
                : engine_.device().nominal_tx_gain_db(
                      cfg.power_dbm + engine_.effective_vsg_loss_db_for(cfg, 0));
        out = fmt_double(eff_gain_db, 2);
        return true;
    }
    if (!match_leaf(cmd, 1, "GAIN")) return false;
    if (cmd.is_query) {
        const auto cfg = get_vsg_config(ctx);
        out = cfg.hw_gain_override_db ? fmt_double(*cfg.hw_gain_override_db, 2) : "AUTO";
        return true;
    }
    if (cmd.args.empty()) {
        push_error(ctx, -109, "VSG:GAIN requires <gain_db> or AUTO|OFF");
        return true;
    }
    const std::string mode = to_upper(trim(cmd.args[0]));
    VsgConfigPatch p;
    if (mode == "AUTO" || mode == "OFF") {
        p.clear_hw_gain_override = true;
    } else {
        const auto gain_db = parse_double(cmd.args[0]);
        const auto& caps = engine_.device().capabilities();
        if (!gain_db) {
            push_error(ctx, -104, gain_db.error().message);
            return true;
        }
        if (*gain_db < caps.tx_min_gain_db || *gain_db > caps.tx_max_gain_db) {
            push_error(ctx, -222, "VSG:GAIN outside hardware TX gain range");
            return true;
        }
        p.hw_gain_override_db = *gain_db;
    }
    patch_vsg_config(ctx, p);
    if (auto r = retune_active_tx_if_needed(ctx, false, false, true); !r) {
        push_error(ctx, map_tx_scpi_err(r.error().code), r.error().message);
    }
    return true;
}

bool ScpiRouter::handle_vsg_channels(InstContext& ctx,
                                     const ScpiCommand& cmd,
                                     std::optional<std::string>& out) {
    if (cmd.is_query) {
        const auto cfg = get_vsg_config(ctx);
        std::ostringstream oss;
        for (std::size_t i = 0; i < cfg.channels.size(); ++i) {
            if (i > 0) oss << ',';
            oss << cfg.channels[i];
        }
        out = oss.str();
        return true;
    }
    if (cmd.args.empty()) {
        push_error(ctx, -109, "Missing VSG channel list");
        return true;
    }
    std::vector<std::size_t> chs;
    chs.reserve(cmd.args.size());
    for (const auto& a : cmd.args) {
        const auto ch = parse_int(a);
        if (!ch) {
            push_error(ctx, -104, ch.error().message);
            return true;
        }
        if (*ch < 0) {
            push_error(ctx, -222, "Channel index must be >= 0");
            return true;
        }
        chs.push_back(static_cast<std::size_t>(*ch));
    }
    auto mapped = resolve_inst_channels(ctx, chs, true);
    if (!mapped) {
        push_error(ctx, -222, mapped.error().message);
        return true;
    }
    VsgConfigPatch p;
    p.channels = std::move(*mapped);
    p.channels_explicit = true;
    patch_vsg_config(ctx, p);
    if (auto r = retune_active_tx_if_needed(ctx); !r) {
        push_error(ctx, map_tx_scpi_err(r.error().code), r.error().message);
    }
    return true;
}

bool ScpiRouter::handle_vsg_loss(InstContext& ctx,
                                 const ScpiCommand& cmd,
                                 std::optional<std::string>& out) {
    if (match_leaf(cmd, 2, "EFFective") && cmd.is_query) {
        const auto cfg = get_vsg_config(ctx);
        const std::size_t n = std::max<std::size_t>(1, cfg.channels.size());
        std::ostringstream oss;
        for (std::size_t i = 0; i < n; ++i) {
            if (i > 0) oss << ',';
            oss << fmt_double(engine_.effective_vsg_loss_db_for(cfg, i), 4);
        }
        out = oss.str();
        return true;
    }
    if (!match_leaf(cmd, 1, "LOSS")) return false;
    if (cmd.is_query) {
        const auto cfg = get_vsg_config(ctx);
        out =
            format_vsg_loss_override_query(cfg.path_loss_override_db, cfg.channel_loss_override_db);
        return true;
    }
    if (cmd.args.empty()) {
        push_error(ctx, -109, "VSG:LOSS requires <loss_db>[,<ch1_db>,...] or AUTO|TABLE|OFF");
        return true;
    }
    VsgConfigPatch p;
    std::string err_msg;
    if (!parse_vsg_loss_override_patch(cmd.args, p, err_msg)) {
        push_error(ctx, -104, err_msg);
        return true;
    }
    patch_vsg_config(ctx, p);
    if (auto r = retune_active_tx_if_needed(ctx, true, false, false); !r) {
        push_error(ctx, map_tx_scpi_err(r.error().code), r.error().message);
    }
    return true;
}

bool ScpiRouter::handle_vsg_waveform(InstContext& ctx,
                                     const ScpiCommand& cmd,
                                     std::optional<std::string>& out) {
    if (match_leaf(cmd, 2, "LOAD") && !cmd.is_query) {
        if (cmd.args.empty()) {
            push_error(ctx, -109, "VSG:WAVE:LOAD requires \"<path>\"");
        } else if (auto r = load_inst_waveform(ctx.inst_id, cmd.args[0]); !r) {
            push_error(ctx, -200, r.error().message);
        }
        return true;
    }
    if (!match_leaf(cmd, 2, "GENerate")) return false;
    if (cmd.args.size() < 2) {
        push_error(ctx, -109, "VSG:WAVE:GEN requires \"<path>\",<STD>[,\"<k=v;...>\"]");
        if (cmd.is_query) out = "ERROR";
        return true;
    }
    const std::string target_std = to_upper(trim(cmd.args[1]));
    const auto mod = engine_.standards().find_by_prefix(target_std);
    ParameterMap inline_params;
    for (std::size_t i = 2; i < cmd.args.size(); ++i) {
        detail::merge_semicolon_kv_tokens(cmd.args[i], inline_params, mod.get());
    }
    ParameterMap gen_params = inline_params.empty()
                                  ? seed_inst_standard_params(ctx, target_std, {})
                                  : std::move(inline_params);
    if (ctx.is_global) {
        auto r = engine_.generate_waveform_file(cmd.args[0], target_std, gen_params);
        if (!r) {
            push_error(ctx, -200, r.error().message);
            if (cmd.is_query) out = "ERROR";
            return true;
        }
        if (cmd.is_query) out = *r;
    } else {
        auto r = engine_.generate_waveform_file_isolated(cmd.args[0], target_std, gen_params);
        if (!r) {
            push_error(ctx, -200, r.error().message);
            if (cmd.is_query) out = "ERROR";
            return true;
        }
        {
            std::lock_guard<std::mutex> lock(ctx.state_mu);
            ctx.loaded_waveform = std::move(r->second);
        }
        if (cmd.is_query) out = std::move(r->first);
    }
    notify_change("vsg", ctx.inst_id);
    return true;
}

bool ScpiRouter::handle_vsg_play(InstContext& ctx,
                                 const ScpiCommand& cmd,
                                 std::optional<std::string>& out) {
    if (match_leaf(cmd, 2, "COUNt")) {
        if (cmd.is_query) {
            out = std::to_string(get_vsg_config(ctx).repeat_count);
            return true;
        }
        if (cmd.args.empty()) {
            push_error(ctx, -109, "Missing repeat count");
            return true;
        }
        const auto trimmed = trim_view(cmd.args[0]);
        if (!trimmed.empty() && trimmed.front() == '-') {
            push_error(ctx, parse_int(trimmed) ? -222 : -104, "Repeat count must be >= 0");
            return true;
        }
        if (const auto count = parse_u64(trimmed); !count) {
            push_error(ctx, -104, count.error().message);
        } else {
            VsgConfigPatch p;
            p.repeat_count = *count;
            patch_vsg_config(ctx, p);
        }
        return true;
    }
    if (!match_leaf(cmd, 1, "PLAY") && !match_leaf(cmd, 2, "STATe")) return false;
    if (cmd.is_query) {
        out = is_ctx_tx_active(ctx) ? "1" : "0";
        return true;
    }
    if (cmd.args.empty()) {
        push_error(ctx, -109, "Missing VSG state");
        return true;
    }
    const auto enable = detail::parse_scpi_bool(cmd.args[0]);
    if (!enable) {
        push_error(ctx, -224, "VSG:PLAY:STAT requires ON|OFF|1|0, got: " + cmd.args[0]);
        return true;
    }
    if (!*enable) {
        if (auto r = stop_inst_vsg(ctx.inst_id); !r) push_error(ctx, -200, r.error().message);
        return true;
    }
    std::string std_arg;
    for (std::size_t i = 1; i < cmd.args.size(); ++i) {
        if (cmd.args[i].find('=') == std::string::npos && std_arg.empty()) std_arg = cmd.args[i];
    }
    const auto mod = !std_arg.empty() ? engine_.standards().find_by_prefix(to_upper(trim(std_arg)))
                                      : nullptr;
    ParameterMap play_params;
    for (std::size_t i = 1; i < cmd.args.size(); ++i) {
        if (cmd.args[i].find('=') != std::string::npos) {
            detail::merge_semicolon_kv_tokens(cmd.args[i], play_params, mod.get());
        }
    }
    (void)start_inst_vsg(ctx.inst_id, std_arg, play_params);
    return true;
}

bool ScpiRouter::handle_vsg(InstContext& ctx,
                            const ScpiCommand& cmd,
                            std::optional<std::string>& out) {
    if (!match(cmd, 0, "VSG")) return false;
    if (handle_vsg_basic_rf(ctx, cmd, out)) return true;
    if (match(cmd, 1, "GAIN")) return handle_vsg_gain(ctx, cmd, out);
    if (match_leaf(cmd, 1, "CHANnels")) return handle_vsg_channels(ctx, cmd, out);
    if (match(cmd, 1, "LOSS")) return handle_vsg_loss(ctx, cmd, out);
    if (match(cmd, 1, "WAVEform")) return handle_vsg_waveform(ctx, cmd, out);
    if (match(cmd, 1, "PLAY")) return handle_vsg_play(ctx, cmd, out);
    return false;
}

} // namespace astrolabe::scpi
