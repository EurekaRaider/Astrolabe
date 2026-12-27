#include "scpi_internal.hpp"
#include "scpi_router_context.hpp"

#include <astrolabe/core/string_utils.hpp>
#include <astrolabe/scpi/scpi_router.hpp>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

namespace astrolabe::scpi {

using detail::fmt_double;
using detail::match;
using detail::match_leaf;

namespace {

[[nodiscard]] bool is_ambiguous_rx_tx_port(const std::string& port_id) noexcept {
    return port_id == "RX" || port_id == "TX" ||
           (port_id.size() > 2 && (port_id.rfind("RX", 0) == 0 || port_id.rfind("TX", 0) == 0));
}

[[nodiscard]] std::string serialize_fixture_loss_points(
    const std::vector<FixturePathLossPoint>& pts) {
    std::ostringstream oss;
    for (std::size_t i = 0; i < pts.size(); ++i) {
        if (i > 0) oss << ',';
        oss << fmt_double(pts[i].freq_hz, 2) << ',' << fmt_double(pts[i].loss_db, 4);
    }
    return oss.str();
}

[[nodiscard]] int parse_fixture_loss_pairs(const std::vector<std::string>& args,
                                           const std::string& port_id,
                                           const std::string& fixture_id,
                                           const char* cmd_label,
                                           std::vector<FixturePathLossPoint>& pts_out,
                                           std::string& err_msg_out) {
    if (args.size() < 2 || (args.size() % 2) != 0) {
        err_msg_out = std::string(cmd_label) + " requires even pairs <freq_hz>,<loss_db>[,...]";
        return -109;
    }
    pts_out.reserve(args.size() / 2);
    for (std::size_t i = 0; i < args.size(); i += 2) {
        const auto freq_hz = detail::parse_scpi_freq_hz(args[i]);
        if (!freq_hz) {
            err_msg_out = freq_hz.scpi_error == -131 ? freq_hz.error_msg
                                                     : std::string("Invalid numeric pair for ") + cmd_label;
            return freq_hz.scpi_error;
        }
        const auto loss_db = detail::parse_scpi_db(args[i + 1]);
        if (!loss_db) {
            err_msg_out = loss_db.scpi_error == -131 ? loss_db.error_msg
                                                     : std::string("Invalid numeric pair for ") + cmd_label;
            return loss_db.scpi_error;
        }
        if (*freq_hz < 0.0) {
            err_msg_out = std::string("Frequency out of range for ") + cmd_label;
            return -222;
        }
        pts_out.push_back(FixturePathLossPoint{port_id, fixture_id, *freq_hz, *loss_db});
    }
    return 0;
}

} // namespace

void ScpiRouter::sync_stations_from_contexts() {
    for (const auto& st : engine_.list_stations()) {
        auto ctx = resolve_context(st.name);
        if (!ctx || ctx->is_global) continue;
        std::optional<VsaConfig> vsa_ov;
        std::string fix_ov;
        ParameterMap def_params;
        {
            std::lock_guard<std::mutex> lock(ctx->state_mu);
            if (ctx->vsa_explicitly_modified) vsa_ov = ctx->vsa_cfg;
            fix_ov = ctx->fixture_id;
            const auto pit = ctx->standard_params.find(to_upper(st.standard_prefix));
            if (pit != ctx->standard_params.end()) def_params = pit->second;
        }
        engine_.sync_station_inst_context(st.name, std::move(vsa_ov), std::move(fix_ov),
                                          std::move(def_params));
    }
}

Result<MultiDutRunReport> ScpiRouter::run_parallel_stations_and_record() {
    sync_stations_from_contexts();
    auto rep = engine_.run_parallel_stations();
    if (!rep) return rep;

    const auto stations = engine_.list_stations();
    const auto eps = list_inst_endpoints();
    for (const auto& [st_name, st_res] : rep->station_results) {
        std::string std_key = to_upper(st_res.standard);
        std::vector<std::size_t> chs;
        for (const auto& st : stations) {
            if (st.name == st_name) {
                std_key = to_upper(st.standard_prefix);
                chs = st.channels;
                break;
            }
        }
        if (!has_inst(st_name)) {
            std::uint16_t keep_port = 0;
            for (const auto& ep : eps) {
                if (ep.inst_id == st_name) {
                    keep_port = ep.bound_port;
                    break;
                }
            }
            if (auto r = register_inst(InstEndpointConfig{st_name, chs, keep_port}); !r) {
                return std::unexpected(r.error());
            }
        }
        auto ctx = resolve_context(st_name);
        if (!ctx) continue;
        auto shared_res = std::make_shared<const MeasurementResult>(st_res);
        {
            std::lock_guard<std::mutex> lock(ctx->state_mu);
            ctx->last_results[std_key] = shared_res;
            ctx->last_results[ctx->inst_id] = shared_res;
            if (!st_res.spectrum.power_dbm.empty()) ctx->last_spectrum = st_res.spectrum;
        }
        record_history(st_name, std_key, shared_res);
        notify_change("measurement", st_name, std_key);
    }
    notify_change("parallel_run", "GLOBAL");
    return rep;
}

bool ScpiRouter::handle_route_fixture_select(InstContext& ctx,
                                             const ScpiCommand& cmd,
                                             std::optional<std::string>& out) {
    if (reject_extra_args(ctx, cmd, cmd.is_query ? 0u : 1u, &out)) return true;
    if (cmd.is_query) {
        out = effective_fixture(ctx);
        return true;
    }
    if (cmd.args.empty()) {
        push_error(ctx, -109, "ROUT:FIXT requires <fixture_id>");
        return true;
    }
    if (detail::contains_ascii_control(cmd.args[0])) {
        push_error(ctx, -104, "Fixture ID cannot contain control characters");
        return true;
    }
    const std::string norm_fix = to_upper(trim(cmd.args[0]));
    if (norm_fix.empty()) {
        push_error(ctx, -104, "Fixture ID cannot be empty");
        return true;
    }
    if (ctx.is_global) {
        if (auto r = engine_.set_active_fixture(norm_fix); !r) {
            push_error(ctx, -104, r.error().message);
            return true;
        }
    } else {
        std::lock_guard<std::mutex> lock(ctx.state_mu);
        ctx.fixture_id = norm_fix;
        ctx.vsa_cfg.fixture_id = norm_fix;
        ctx.vsg_cfg.fixture_id = norm_fix;
    }
    if (auto r = retune_after_fixture_change(ctx); !r) {
        push_error(ctx, detail::map_tx_scpi_err(r.error().code), r.error().message);
    }
    notify_change("fixture", ctx.inst_id);
    return true;
}

bool ScpiRouter::handle_route_fixture(InstContext& ctx,
                                      const ScpiCommand& cmd,
                                      std::optional<std::string>& out) {
    if (match_leaf(cmd, 1, "FIXTure") || match_leaf(cmd, 2, "SELect")) {
        return handle_route_fixture_select(ctx, cmd, out);
    }
    if (match_leaf(cmd, 2, "LIST") && cmd.is_query) {
        if (reject_extra_args(ctx, cmd, 0u, &out)) return true;
        auto list = engine_.list_fixtures();
        if (!list) {
            push_error(ctx, -200, list.error().message);
            out = "ERROR";
            return true;
        }
        const std::string cur = effective_fixture(ctx);
        if (std::find(list->begin(), list->end(), cur) == list->end()) {
            list->push_back(cur);
            std::sort(list->begin(), list->end());
        }
        std::ostringstream oss;
        for (std::size_t i = 0; i < list->size(); ++i) {
            if (i > 0) oss << ',';
            oss << (*list)[i];
        }
        out = oss.str();
        return true;
    }
    if (match_leaf(cmd, 2, "CLEar") && !cmd.is_query) {
        if (reject_extra_args(ctx, cmd, 1u)) return true;
        if (!cmd.args.empty() && detail::contains_ascii_control(cmd.args[0])) {
            push_error(ctx, -104, "Fixture ID cannot contain control characters");
            return true;
        }
        const std::string target_fix =
            cmd.args.empty() ? effective_fixture(ctx) : to_upper(trim(cmd.args[0]));
        if (target_fix.empty()) {
            push_error(ctx, -104, "Invalid fixture ID for ROUT:FIXT:CLE");
            return true;
        }
        if (auto r = engine_.clear_fixture_losses("", target_fix); !r) {
            push_error(ctx, -200, r.error().message);
        } else if (auto rt = retune_contexts_for_fixture_loss(target_fix, false); !rt) {
            push_error(ctx, detail::map_tx_scpi_err(rt.error().code), rt.error().message);
        }
        notify_change("fixture", ctx.inst_id);
        return true;
    }
    return false;
}

bool ScpiRouter::handle_route_port_loss_mutate(InstContext& ctx,
                                               const ScpiCommand& cmd,
                                               const std::string& port_id,
                                               const std::string& active_fix) {
    Result<void> mut_res;
    bool clear_all = false;
    if (match_leaf(cmd, 3, "TABLe") || match_leaf(cmd, 3, "ADD")) {
        const bool is_replace = match_leaf(cmd, 3, "TABLe");
        std::vector<FixturePathLossPoint> pts;
        std::string err_msg;
        const int err_code = parse_fixture_loss_pairs(
            cmd.args, port_id, active_fix,
            is_replace ? "ROUT:PORT:LOSS:TABL" : "ROUT:PORT:LOSS:ADD", pts, err_msg);
        if (err_code != 0) {
            push_error(ctx, err_code, err_msg);
            return true;
        }
        mut_res = is_replace ? engine_.replace_fixture_losses(port_id, active_fix, pts)
                             : engine_.upsert_fixture_losses(pts);
    } else {
        if (reject_extra_args(ctx, cmd, 1u)) return true;
        if (!cmd.args.empty()) {
            const std::string arg_u = to_upper(trim(cmd.args[0]));
            if (arg_u != "ALL") {
                push_error(ctx, -224,
                           "ROUT:PORT:LOSS:CLE accepts only optional ALL: " + cmd.args[0]);
                return true;
            }
            clear_all = true;
        }
        mut_res = engine_.clear_fixture_losses(port_id, clear_all ? "" : active_fix);
    }
    if (!mut_res) {
        push_error(ctx, -200, mut_res.error().message);
    } else if (auto rt = retune_contexts_for_fixture_loss(clear_all ? "" : active_fix, clear_all);
               !rt) {
        push_error(ctx, detail::map_tx_scpi_err(rt.error().code), rt.error().message);
    }
    notify_change("fixture", ctx.inst_id);
    return true;
}

bool ScpiRouter::handle_route_port_loss(InstContext& ctx,
                                        const ScpiCommand& cmd,
                                        std::optional<std::string>& out) {
    const std::string& raw_port = cmd.header_nodes[1];
    if (is_ambiguous_rx_tx_port(raw_port)) {
        push_error(ctx, -113,
                   "Port name '" + raw_port +
                       "' is not supported to avoid DUT/instrument ambiguity; use VSA<n>, "
                       "VSG<n>, or PORT<n>");
        if (cmd.is_query) out = "ERROR";
        return true;
    }
    const bool valid_leaf =
        (match_leaf(cmd, 2, "LOSS") && cmd.is_query) || match_leaf(cmd, 3, "TABLe") ||
        (match_leaf(cmd, 3, "ADD") && !cmd.is_query) ||
        (match_leaf(cmd, 3, "CLEar") && !cmd.is_query);
    if (!valid_leaf) return false;

    const bool is_vsg_default = ScpiParser::match_mnemonic(raw_port, "VSG");
    const std::size_t def_idx =
        is_vsg_default
            ? ((get_vsg_config(ctx).channels.empty() ? 0 : get_vsg_config(ctx).channels[0]) + 1)
            : ((get_vsa_config(ctx).channels.empty() ? 0 : get_vsa_config(ctx).channels[0]) + 1);
    const auto canon_port = detail::normalize_fixture_port_token(raw_port, def_idx);
    if (!canon_port) return false;
    const std::string& port_id = *canon_port;
    const std::string active_fix = effective_fixture(ctx);
    if (!cmd.is_query) return handle_route_port_loss_mutate(ctx, cmd, port_id, active_fix);

    if (match_leaf(cmd, 2, "LOSS") && !cmd.args.empty()) {
        if (reject_extra_args(ctx, cmd, 1u, &out)) return true;
        const auto freq_hz = detail::parse_scpi_freq_hz(cmd.args[0]);
        if (!freq_hz || *freq_hz < 0.0) {
            push_error(ctx, !freq_hz ? freq_hz.scpi_error : -222,
                       (!freq_hz && freq_hz.scpi_error == -131)
                           ? freq_hz.error_msg
                           : (!freq_hz ? "Invalid frequency argument for ROUT:PORT:LOSS?"
                                       : "Frequency out of range for ROUT:PORT:LOSS?"));
            out = "NAN";
            return true;
        }
        out = fmt_double(engine_.device().lookup_port_fixture_loss_db(*freq_hz, port_id, active_fix),
                         4);
        return true;
    }
    if (reject_extra_args(ctx, cmd, 0u, &out)) return true;
    auto pts = engine_.load_fixture_losses(port_id, active_fix);
    if (!pts) {
        push_error(ctx, -200, pts.error().message);
        out = "ERROR";
    } else {
        out = serialize_fixture_loss_points(*pts);
    }
    return true;
}

bool ScpiRouter::handle_route_inst_bind(InstContext& ctx,
                                        const std::string& inst_tok,
                                        const ScpiCommand& cmd) {
    if (cmd.args.empty()) {
        push_error(ctx, -109, "ROUT:INST:BIND requires <ch0>[,<ch1>,...]");
        return true;
    }
    std::vector<std::size_t> chs;
    chs.reserve(cmd.args.size());
    for (const auto& a : cmd.args) {
        const auto ch = detail::parse_scpi_int(a);
        if (!ch) {
            push_error(ctx, ch.scpi_error,
                       ch.scpi_error == -131 ? ch.error_msg : "Invalid channel index in ROUT:INST:BIND");
            return true;
        }
        if (*ch < 0) {
            push_error(ctx, -222, "Channel index out of range in ROUT:INST:BIND");
            return true;
        }
        chs.push_back(static_cast<std::size_t>(*ch));
    }
    if (auto r = engine_.bind_station(inst_tok, chs); !r) {
        push_error(ctx, -222, r.error().message);
        return true;
    }
    std::uint16_t keep_port = 0;
    for (const auto& ep : list_inst_endpoints()) {
        if (ep.inst_id == inst_tok) {
            keep_port = ep.bound_port;
            break;
        }
    }
    if (auto r = register_inst(InstEndpointConfig{inst_tok, chs, keep_port}); !r) {
        push_error(ctx, detail::map_cal_scpi_err(r.error().code), r.error().message);
    }
    return true;
}

bool ScpiRouter::handle_route_inst_conf(InstContext& ctx,
                                        const std::string& inst_tok,
                                        const ScpiCommand& cmd) {
    if (cmd.args.size() < 2) {
        push_error(ctx, -109, "ROUT:INST:CONF requires <STD>,<freq_hz>[,\"<k=v;...>\"]");
        return true;
    }
    for (const auto& a : cmd.args) {
        if (detail::contains_ascii_control(a)) {
            push_error(ctx, -104, "ROUT:INST:CONF parameter cannot contain control characters");
            return true;
        }
    }
    const auto freq_hz = detail::parse_scpi_freq_hz(cmd.args[1]);
    if (!freq_hz) {
        push_error(ctx, freq_hz.scpi_error,
                   freq_hz.scpi_error == -131 ? freq_hz.error_msg
                                              : "Invalid frequency in ROUT:INST:CONF");
        return true;
    }
    if (*freq_hz <= 0.0) {
        push_error(ctx, -222, "Frequency in ROUT:INST:CONF must be > 0");
        return true;
    }
    const auto mod = engine_.standards().find_by_prefix(to_upper(trim(cmd.args[0])));
    ParameterMap st_params;
    for (std::size_t i = 2; i < cmd.args.size(); ++i) {
        detail::merge_semicolon_kv_tokens(cmd.args[i], st_params, mod.get());
    }
    if (auto r = engine_.configure_station(inst_tok, cmd.args[0], *freq_hz, st_params); !r) {
        push_error(ctx, detail::map_cal_scpi_err(r.error().code), r.error().message);
    }
    return true;
}

bool ScpiRouter::handle_route_inst(InstContext& ctx,
                                   const ScpiCommand& cmd,
                                   std::optional<std::string>& out) {
    const std::string& raw_tok = cmd.header_nodes[1];
    const bool is_generic_inst = ScpiParser::match_mnemonic(raw_tok, "INSTance");
    const auto parsed_idx = ScpiParser::match_indexed_mnemonic(raw_tok, "INSTance");
    const bool valid_numbered_inst =
        !is_generic_inst && parsed_idx && *parsed_idx >= 1 && *parsed_idx <= 64;
    const std::string inst_tok =
        valid_numbered_inst ? ("INST" + std::to_string(*parsed_idx)) : raw_tok;

    if (valid_numbered_inst && match_leaf(cmd, 2, "BIND") && !cmd.is_query) {
        return handle_route_inst_bind(ctx, inst_tok, cmd);
    }
    if (valid_numbered_inst && match_leaf(cmd, 2, "CONFig") && !cmd.is_query) {
        return handle_route_inst_conf(ctx, inst_tok, cmd);
    }
    if (is_generic_inst && match_leaf(cmd, 2, "LIST") && cmd.is_query) {
        if (reject_extra_args(ctx, cmd, 0u, &out)) return true;
        const auto sts = engine_.list_stations();
        std::ostringstream oss;
        for (std::size_t i = 0; i < sts.size(); ++i) {
            if (i > 0) oss << ';';
            oss << sts[i].name << ':' << sts[i].standard_prefix << '@'
                << fmt_double(sts[i].center_freq_hz, 0);
        }
        out = oss.str();
        return true;
    }
    if (is_generic_inst && match(cmd, 2, "PARallel") && match_leaf(cmd, 3, "RUN")) {
        if (reject_extra_args(ctx, cmd, 0u, &out)) return true;
        auto rep = run_parallel_stations_and_record();
        if (!rep) {
            push_error(ctx, detail::map_cal_scpi_err(rep.error().code), rep.error().message);
            if (cmd.is_query) out = "ERROR";
            return true;
        }
        if (cmd.is_query) {
            out = std::string(rep->executed_in_parallel ? "1" : "0") + "," +
                  std::to_string(rep->station_results.size()) + "," + rep->arbitration_note;
        }
        return true;
    }
    return false;
}

bool ScpiRouter::handle_route(InstContext& ctx,
                              const ScpiCommand& cmd,
                              std::optional<std::string>& out) {
    if (!match(cmd, 0, "ROUTe")) return false;
    if (match_leaf(cmd, 1, "INSTance") && cmd.is_query) {
        if (!reject_extra_args(ctx, cmd, 0u, &out)) out = format_inst_summary(ctx);
        return true;
    }
    if (match(cmd, 1, "FIXTure")) return handle_route_fixture(ctx, cmd, out);
    if (match(cmd, 2, "LOSS")) return handle_route_port_loss(ctx, cmd, out);
    if (cmd.header_nodes.size() >= 2 && cmd.header_nodes[1].rfind("INST", 0) == 0) {
        return handle_route_inst(ctx, cmd, out);
    }
    return false;
}

} // namespace astrolabe::scpi
