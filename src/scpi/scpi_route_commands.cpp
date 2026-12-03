#include "scpi_internal.hpp"

#include <astrolabe/core/string_utils.hpp>
#include <astrolabe/scpi/scpi_router.hpp>

#include <algorithm>
#include <sstream>

namespace astrolabe::scpi {

using detail::fmt_double;
using detail::format_channels_plus;
using detail::match;

bool ScpiRouter::handle_route(InstContext& ctx,
                              const ScpiCommand& cmd,
                              std::optional<std::string>& out) {
    if (!match(cmd, 0, "ROUTe")) {
        return false;
    }

    if (cmd.header_nodes.size() == 2 && match(cmd, 1, "INSTance") && cmd.is_query) {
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
        out = ctx.inst_id + ",ch=" + format_channels_plus(chs) + ",port=" +
              std::to_string(port) + ",fixture=" + effective_fixture(ctx);
        return true;
    }

    if (match(cmd, 1, "FIXTure")) {
        if (cmd.header_nodes.size() == 2 || match(cmd, 2, "SELect")) {
            if (cmd.is_query) {
                out = effective_fixture(ctx);
                return true;
            }
            if (cmd.args.empty()) {
                push_error(ctx, -109, "ROUT:FIXT requires <fixture_id>");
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
                }
            } else {
                std::lock_guard<std::mutex> lock(ctx.state_mu);
                ctx.fixture_id = norm_fix;
                ctx.vsa_cfg.fixture_id = norm_fix;
                ctx.vsg_cfg.fixture_id = norm_fix;
            }
            notify_change("fixture", ctx.inst_id);
            return true;
        }
        if (match(cmd, 2, "LIST") && cmd.is_query) {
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
        if (match(cmd, 2, "CLEar") && !cmd.is_query) {
            const std::string target_fix =
                cmd.args.empty() ? effective_fixture(ctx) : to_upper(trim(cmd.args[0]));
            if (target_fix.empty()) {
                push_error(ctx, -104, "Invalid fixture ID for ROUT:FIXT:CLE");
                return true;
            }
            if (auto r = engine_.clear_fixture_losses("", target_fix); !r) {
                push_error(ctx, -200, r.error().message);
            }
            notify_change("fixture", ctx.inst_id);
            return true;
        }
        return false;
    }

    if (match(cmd, 2, "LOSS")) {
        std::string port_id = cmd.header_nodes[1];
        if (port_id == "RX" || port_id == "TX" ||
            (port_id.size() > 2 &&
             (port_id.rfind("RX", 0) == 0 || port_id.rfind("TX", 0) == 0))) {
            push_error(ctx, -113,
                       "Port name '" + port_id +
                           "' is not supported to avoid DUT/instrument ambiguity; use VSA<n>, "
                           "VSG<n>, or PORT<n>");
            if (cmd.is_query) out = "ERROR";
            return true;
        }
        if (port_id == "PORT" || port_id == "VSA") {
            const auto vsa_cfg = get_vsa_config(ctx);
            const std::size_t primary_ch = vsa_cfg.channels.empty() ? 0 : vsa_cfg.channels[0];
            port_id += std::to_string(primary_ch + 1);
        } else if (port_id == "VSG") {
            const auto vsg_cfg = get_vsg_config(ctx);
            const std::size_t primary_ch = vsg_cfg.channels.empty() ? 0 : vsg_cfg.channels[0];
            port_id += std::to_string(primary_ch + 1);
        }
        const std::string active_fix = effective_fixture(ctx);

        auto format_loss_table = [&](const std::string& p_id, const std::string& f_id) -> bool {
            auto pts = engine_.load_fixture_losses(p_id, f_id);
            if (!pts) {
                push_error(ctx, -200, pts.error().message);
                out = "ERROR";
                return true;
            }
            std::ostringstream oss;
            for (std::size_t i = 0; i < pts->size(); ++i) {
                if (i > 0) oss << ',';
                oss << fmt_double((*pts)[i].freq_hz, 2) << ',' << fmt_double((*pts)[i].loss_db, 4);
            }
            out = oss.str();
            return true;
        };

        auto parse_loss_pairs = [&](const char* cmd_label,
                                    std::vector<FixturePathLossPoint>& pts_out) -> bool {
            if (cmd.args.size() < 2 || (cmd.args.size() % 2) != 0) {
                push_error(ctx, -109,
                           std::string(cmd_label) + " requires even pairs <freq_hz>,<loss_db>[,...]");
                return false;
            }
            pts_out.reserve(cmd.args.size() / 2);
            for (std::size_t i = 0; i < cmd.args.size(); i += 2) {
                auto f = parse_double(cmd.args[i]);
                auto l = parse_double(cmd.args[i + 1]);
                if (!f || !l || *f < 0.0) {
                    push_error(ctx, -104, std::string("Invalid numeric pair for ") + cmd_label);
                    return false;
                }
                pts_out.push_back(FixturePathLossPoint{port_id, active_fix, *f, *l});
            }
            return true;
        };

        if (cmd.header_nodes.size() == 3 && cmd.is_query) {
            if (!cmd.args.empty()) {
                auto f = parse_double(cmd.args[0]);
                if (!f || *f < 0.0) {
                    push_error(ctx, -104, "Invalid frequency argument for ROUT:PORT:LOSS?");
                    out = "NAN";
                    return true;
                }
                out = fmt_double(
                    engine_.device().lookup_port_fixture_loss_db(*f, port_id, active_fix), 4);
                return true;
            }
            return format_loss_table(port_id, active_fix);
        }

        if (match(cmd, 3, "TABLe")) {
            if (cmd.is_query) {
                return format_loss_table(port_id, active_fix);
            }
            std::vector<FixturePathLossPoint> pts;
            if (!parse_loss_pairs("ROUT:PORT:LOSS:TABL", pts)) return true;
            if (auto r = engine_.replace_fixture_losses(port_id, active_fix, pts); !r) {
                push_error(ctx, -200, r.error().message);
            }
            notify_change("fixture", ctx.inst_id);
            return true;
        }
        if (match(cmd, 3, "ADD") && !cmd.is_query) {
            std::vector<FixturePathLossPoint> pts;
            if (!parse_loss_pairs("ROUT:PORT:LOSS:ADD", pts)) return true;
            if (auto r = engine_.upsert_fixture_losses(pts); !r) {
                push_error(ctx, -200, r.error().message);
            }
            notify_change("fixture", ctx.inst_id);
            return true;
        }
        if (match(cmd, 3, "CLEar") && !cmd.is_query) {
            const bool clear_all = !cmd.args.empty() && to_upper(trim(cmd.args[0])) == "ALL";
            if (auto r = engine_.clear_fixture_losses(port_id, clear_all ? "" : active_fix); !r) {
                push_error(ctx, -200, r.error().message);
            }
            notify_change("fixture", ctx.inst_id);
            return true;
        }
    }

    if (cmd.header_nodes.size() >= 2 && cmd.header_nodes[1].rfind("INST", 0) == 0) {
        const std::string& raw_tok = cmd.header_nodes[1];
        const bool is_generic_inst = ScpiParser::match_mnemonic(raw_tok, "INSTance");
        const auto parsed_idx = ScpiParser::match_indexed_mnemonic(raw_tok, "INSTance");
        const bool valid_numbered_inst =
            !is_generic_inst && parsed_idx && *parsed_idx >= 1 && *parsed_idx <= 64;
        const std::string inst_tok =
            valid_numbered_inst ? ("INST" + std::to_string(*parsed_idx)) : raw_tok;
        if (valid_numbered_inst && match(cmd, 2, "BIND") && !cmd.is_query) {
            if (cmd.args.empty()) {
                push_error(ctx, -109, "ROUT:INST:BIND requires <ch0>[,<ch1>,...]");
                return true;
            }
            std::vector<std::size_t> chs;
            chs.reserve(cmd.args.size());
            for (const auto& a : cmd.args) {
                auto ch = parse_size(a);
                if (!ch) {
                    push_error(ctx, -104, "Invalid channel index in ROUT:INST:BIND");
                    return true;
                }
                chs.push_back(*ch);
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
                push_error(ctx, -200, r.error().message);
            }
            return true;
        }
        if (valid_numbered_inst && match(cmd, 2, "CONFig") && !cmd.is_query) {
            if (cmd.args.size() < 2) {
                push_error(ctx, -109, "ROUT:INST:CONF requires <STD>,<freq_hz>[,\"<k=v;...>\"]");
                return true;
            }
            auto freq = parse_double(cmd.args[1]);
            if (!freq) {
                push_error(ctx, -104, "Invalid frequency in ROUT:INST:CONF");
                return true;
            }
            if (*freq <= 0.0) {
                push_error(ctx, -222, "Frequency in ROUT:INST:CONF must be > 0");
                return true;
            }
            ParameterMap st_params;
            if (cmd.args.size() >= 3) {
                std::istringstream iss(cmd.args[2]);
                std::string tok;
                while (std::getline(iss, tok, ';')) {
                    const auto eq = tok.find('=');
                    if (eq != std::string::npos) {
                        st_params[tok.substr(0, eq)] = tok.substr(eq + 1);
                    }
                }
            }
            if (auto r = engine_.configure_station(inst_tok, cmd.args[0], *freq, st_params); !r) {
                push_error(ctx, -200, r.error().message);
            }
            return true;
        }
        if (is_generic_inst && match(cmd, 2, "LIST") && cmd.is_query) {
            const auto sts = engine_.list_stations();
            std::ostringstream oss;
            for (std::size_t i = 0; i < sts.size(); ++i) {
                if (i > 0) oss << ';';
                oss << sts[i].name << ":" << sts[i].standard_prefix << "@"
                    << fmt_double(sts[i].center_freq_hz, 0);
            }
            out = oss.str();
            return true;
        }
        if (is_generic_inst && match(cmd, 2, "PARallel") && match(cmd, 3, "RUN")) {
            auto rep = run_parallel_stations_and_record();
            if (!rep) {
                push_error(ctx, -200, rep.error().message);
                if (cmd.is_query) out = "ERROR";
                return true;
            }
            if (cmd.is_query) {
                out = std::string(rep->executed_in_parallel ? "1" : "0") + "," +
                      std::to_string(rep->station_results.size()) + "," + rep->arbitration_note;
            }
            return true;
        }
    }
    return false;
}

} // namespace astrolabe::scpi
