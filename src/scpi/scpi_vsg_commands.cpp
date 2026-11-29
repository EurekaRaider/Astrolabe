#include "scpi_internal.hpp"

#include <astrolabe/core/string_utils.hpp>
#include <astrolabe/scpi/scpi_router.hpp>

#include <algorithm>
#include <sstream>

namespace astrolabe::scpi {

using detail::fmt_double;
using detail::match;

bool ScpiRouter::handle_vsg(InstContext& ctx,
                            const ScpiCommand& cmd,
                            std::optional<std::string>& out) {
    if (!match(cmd, 0, "VSG")) {
        return false;
    }
    if (match(cmd, 1, "FREQuency")) {
        if (cmd.is_query) { out = fmt_double(get_vsg_config(ctx).center_freq_hz, 2); return true; }
        if (cmd.args.empty()) { push_error(ctx, -109, "Missing VSG freq"); return true; }
        auto v = parse_double(cmd.args[0]);
        if (!v) { push_error(ctx, -104, v.error().message); return true; }
        if (*v <= 0.0) { push_error(ctx, -222, "VSG:FREQ must be > 0"); return true; }
        VsgConfigPatch p;
        p.center_freq_hz = *v;
        patch_vsg_config(ctx, p);
        return true;
    }
    if (match(cmd, 1, "POWer")) {
        if (cmd.is_query) { out = fmt_double(get_vsg_config(ctx).power_dbm, 3); return true; }
        if (cmd.args.empty()) { push_error(ctx, -109, "Missing VSG power"); return true; }
        auto v = parse_double(cmd.args[0]);
        if (!v) { push_error(ctx, -104, v.error().message); return true; }
        VsgConfigPatch p;
        p.power_dbm = *v;
        patch_vsg_config(ctx, p);
        return true;
    }
    if (match(cmd, 1, "GAIN")) {
        if (match(cmd, 2, "EFFective") && cmd.is_query) {
            const auto cfg = get_vsg_config(ctx);
            const double eff_g =
                cfg.hw_gain_override_db
                    ? *cfg.hw_gain_override_db
                    : engine_.device().nominal_tx_gain_db(
                          cfg.power_dbm + engine_.effective_vsg_loss_db_for(cfg, 0));
            out = fmt_double(eff_g, 2);
            return true;
        }
        if (cmd.header_nodes.size() == 2) {
            if (cmd.is_query) {
                const auto cfg = get_vsg_config(ctx);
                out = cfg.hw_gain_override_db ? fmt_double(*cfg.hw_gain_override_db, 2) : "AUTO";
                return true;
            }
            if (cmd.args.empty()) {
                push_error(ctx, -109, "VSG:GAIN requires <gain_db> or AUTO|OFF");
                return true;
            }
            const std::string m = to_upper(trim(cmd.args[0]));
            if (m == "AUTO" || m == "OFF") {
                VsgConfigPatch p;
                p.clear_hw_gain_override = true;
                patch_vsg_config(ctx, p);
                return true;
            }
            auto v = parse_double(cmd.args[0]);
            if (!v) {
                push_error(ctx, -104, v.error().message);
                return true;
            }
            const auto& caps = engine_.device().capabilities();
            if (*v < caps.tx_min_gain_db || *v > caps.tx_max_gain_db) {
                push_error(ctx, -222, "VSG:GAIN outside hardware TX gain range");
                return true;
            }
            VsgConfigPatch p;
            p.hw_gain_override_db = *v;
            patch_vsg_config(ctx, p);
            return true;
        }
    }
    if (match(cmd, 1, "CHANnels")) {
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
        if (cmd.args.empty()) { push_error(ctx, -109, "Missing VSG channel list"); return true; }
        std::vector<std::size_t> chs;
        chs.reserve(cmd.args.size());
        for (const auto& a : cmd.args) {
            auto ch = parse_size(a);
            if (!ch) { push_error(ctx, -104, ch.error().message); return true; }
            chs.push_back(*ch);
        }
        auto mapped = resolve_inst_channels(ctx, chs, true);
        if (!mapped) {
            push_error(ctx, -222, mapped.error().message);
            return true;
        }
        VsgConfigPatch p;
        p.channels = std::move(*mapped);
        patch_vsg_config(ctx, p);
        return true;
    }
    if (match(cmd, 1, "LOSS")) {
        if (match(cmd, 2, "EFFective") && cmd.is_query) {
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
        if (cmd.header_nodes.size() == 2) {
            if (cmd.is_query) {
                const auto cfg = get_vsg_config(ctx);
                if (!cfg.channel_loss_override_db.empty()) {
                    std::ostringstream oss;
                    for (std::size_t i = 0; i < cfg.channel_loss_override_db.size(); ++i) {
                        if (i > 0) oss << ',';
                        if (cfg.channel_loss_override_db[i]) {
                            oss << fmt_double(*cfg.channel_loss_override_db[i], 4);
                        } else {
                            oss << "AUTO";
                        }
                    }
                    out = oss.str();
                } else if (cfg.path_loss_override_db) {
                    out = fmt_double(*cfg.path_loss_override_db, 4);
                } else {
                    out = "AUTO";
                }
                return true;
            }
            if (cmd.args.empty()) {
                push_error(ctx, -109,
                           "VSG:LOSS requires <loss_db>[,<ch1_db>,...] or AUTO|TABLE|OFF");
                return true;
            }
            if (cmd.args.size() == 1) {
                const std::string mode = to_upper(trim(cmd.args[0]));
                if (mode == "AUTO" || mode == "TABLE" || mode == "TABL" || mode == "OFF") {
                    VsgConfigPatch p;
                    p.clear_path_loss_override = true;
                    patch_vsg_config(ctx, p);
                    return true;
                }
                auto v = parse_double(cmd.args[0]);
                if (!v) {
                    push_error(ctx, -104, v.error().message);
                    return true;
                }
                VsgConfigPatch p;
                p.path_loss_override_db = *v;
                patch_vsg_config(ctx, p);
                return true;
            }
            std::vector<std::optional<double>> ch_ov;
            ch_ov.reserve(cmd.args.size());
            for (const auto& a : cmd.args) {
                const std::string u = to_upper(trim(a));
                if (u == "AUTO" || u == "TABLE" || u == "TABL" || u == "OFF") {
                    ch_ov.push_back(std::nullopt);
                } else {
                    auto v = parse_double(a);
                    if (!v) {
                        push_error(ctx, -104, v.error().message);
                        return true;
                    }
                    ch_ov.push_back(*v);
                }
            }
            VsgConfigPatch p;
            p.channel_loss_override_db = std::move(ch_ov);
            patch_vsg_config(ctx, p);
            return true;
        }
    }
    if (match(cmd, 1, "WAVEform")) {
        if (match(cmd, 2, "GENerate")) {
            if (cmd.args.size() < 2) {
                push_error(ctx, -109,
                           "VSG:WAVE:GEN requires \"<path>\",<STD>[,\"<k=v;...>\"]");
                if (cmd.is_query) out = "ERROR";
                return true;
            }
            ParameterMap gen_params;
            if (cmd.args.size() >= 3) {
                std::istringstream iss(cmd.args[2]);
                std::string tok;
                while (std::getline(iss, tok, ';')) {
                    const auto eq = tok.find('=');
                    if (eq != std::string::npos) {
                        gen_params[tok.substr(0, eq)] = tok.substr(eq + 1);
                    }
                }
            }
            if (ctx.is_global) {
                auto r = engine_.generate_waveform_file(cmd.args[0], cmd.args[1], gen_params);
                if (!r) {
                    push_error(ctx, -200, r.error().message);
                    if (cmd.is_query) out = "ERROR";
                    return true;
                }
                if (cmd.is_query) out = *r;
            } else {
                auto r =
                    engine_.generate_waveform_file_isolated(cmd.args[0], cmd.args[1], gen_params);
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
        if (match(cmd, 2, "LOAD") && !cmd.is_query) {
            if (cmd.args.empty()) {
                push_error(ctx, -109, "VSG:WAVE:LOAD requires \"<path>\"");
                return true;
            }
            if (ctx.is_global) {
                if (auto r = engine_.load_waveform_file(cmd.args[0]); !r) {
                    push_error(ctx, -200, r.error().message);
                } else {
                    notify_change("vsg", ctx.inst_id);
                }
            } else {
                auto r = engine_.load_waveform_file_isolated(cmd.args[0]);
                if (!r) {
                    push_error(ctx, -200, r.error().message);
                } else {
                    {
                        std::lock_guard<std::mutex> lock(ctx.state_mu);
                        ctx.loaded_waveform = std::move(*r);
                    }
                    notify_change("vsg", ctx.inst_id);
                }
            }
            return true;
        }
    }
    if (match(cmd, 1, "PLAY")) {
        if (match(cmd, 2, "COUNt")) {
            if (cmd.is_query) { out = std::to_string(get_vsg_config(ctx).repeat_count); return true; }
            if (cmd.args.empty()) { push_error(ctx, -109, "Missing repeat count"); return true; }
            auto v = parse_u64(cmd.args[0]);
            if (!v) { push_error(ctx, -104, v.error().message); return true; }
            VsgConfigPatch p;
            p.repeat_count = *v;
            patch_vsg_config(ctx, p);
            return true;
        }
        if (match(cmd, 2, "STATe")) {
            if (cmd.is_query) {
                if (ctx.is_global) {
                    out = engine_.device().is_tx_active() ? "1" : "0";
                } else {
                    const auto cfg = get_vsg_config(ctx);
                    out = engine_.device().is_tx_active_on_channels(cfg.channels) ? "1" : "0";
                }
                return true;
            }
            if (cmd.args.empty()) { push_error(ctx, -109, "Missing VSG state"); return true; }
            const auto enable = detail::parse_scpi_bool(cmd.args[0]);
            if (!enable) {
                push_error(ctx, -108, "VSG:PLAY:STAT requires ON|OFF|1|0, got: " + cmd.args[0]);
                return true;
            }
            auto map_vsg_err = [](ErrorCode c) noexcept {
                return (c == ErrorCode::DynamicRangeOverload ||
                        c == ErrorCode::DynamicRangeUnderload ||
                        c == ErrorCode::HardwareCapabilityExceeded)
                           ? -222
                           : -200;
            };
            if (!*enable) {
                if (ctx.is_global) {
                    if (auto r = engine_.stop_tx(); !r) {
                        push_error(ctx, -200, r.error().message);
                    }
                    std::lock_guard<std::mutex> lock(ctx.state_mu);
                    ctx.cal_vsg_cw_active = false;
                    ctx.cal_vsg_cw_gain_override_db.reset();
                } else {
                    const auto cfg = get_vsg_config(ctx);
                    if (auto r = engine_.stop_tx_channels(cfg.channels); !r) {
                        push_error(ctx, -200, r.error().message);
                    }
                    std::lock_guard<std::mutex> lock(ctx.state_mu);
                    ctx.vsg_cfg.playing = false;
                    ctx.cal_vsg_cw_active = false;
                    ctx.cal_vsg_cw_gain_override_db.reset();
                }
            } else {
                {
                    std::lock_guard<std::mutex> lock(ctx.state_mu);
                    ctx.cal_vsg_cw_active = false;
                    ctx.cal_vsg_cw_gain_override_db.reset();
                }
                std::string std_arg;
                ParameterMap play_params;
                for (std::size_t i = 1; i < cmd.args.size(); ++i) {
                    if (cmd.args[i].find('=') != std::string::npos) {
                        std::istringstream iss(cmd.args[i]);
                        std::string tok;
                        while (std::getline(iss, tok, ';')) {
                            const auto eq = tok.find('=');
                            if (eq != std::string::npos) {
                                play_params[trim(tok.substr(0, eq))] = trim(tok.substr(eq + 1));
                            }
                        }
                    } else if (std_arg.empty()) {
                        std_arg = cmd.args[i];
                    }
                }
                if (ctx.is_global) {
                    if (!std_arg.empty()) {
                        if (auto r = engine_.generate_and_play(std_arg, play_params); !r) {
                            push_error(ctx, map_vsg_err(r.error().code), r.error().message);
                        }
                    } else if (engine_.has_loaded_waveform()) {
                        if (auto r = engine_.play_loaded_waveform(play_params); !r) {
                            push_error(ctx, map_vsg_err(r.error().code), r.error().message);
                        }
                    } else {
                        if (auto r = engine_.generate_and_play("GPRF", play_params); !r) {
                            push_error(ctx, map_vsg_err(r.error().code), r.error().message);
                        }
                    }
                } else {
                    VsgConfig cfg;
                    std::shared_ptr<const IdealBasebandWaveform> wf;
                    {
                        std::lock_guard<std::mutex> lock(ctx.state_mu);
                        cfg = ctx.vsg_cfg;
                        wf = ctx.loaded_waveform;
                    }
                    if (!std_arg.empty()) {
                        auto r = engine_.generate_and_play_with_config(cfg, std_arg, play_params);
                        if (!r) {
                            push_error(ctx, map_vsg_err(r.error().code), r.error().message);
                        } else {
                            std::lock_guard<std::mutex> lock(ctx.state_mu);
                            ctx.loaded_waveform = std::move(*r);
                            ctx.vsg_cfg.playing = true;
                        }
                    } else if (wf) {
                        if (auto r = engine_.start_tx_with_config(std::move(wf), cfg, play_params);
                            !r) {
                            push_error(ctx, map_vsg_err(r.error().code), r.error().message);
                        } else {
                            std::lock_guard<std::mutex> lock(ctx.state_mu);
                            ctx.vsg_cfg.playing = true;
                        }
                    } else {
                        auto r = engine_.generate_and_play_with_config(cfg, "GPRF", play_params);
                        if (!r) {
                            push_error(ctx, map_vsg_err(r.error().code), r.error().message);
                        } else {
                            std::lock_guard<std::mutex> lock(ctx.state_mu);
                            ctx.loaded_waveform = std::move(*r);
                            ctx.vsg_cfg.playing = true;
                        }
                    }
                }
            }
            return true;
        }
    }
    return false;
}

} // namespace astrolabe::scpi
