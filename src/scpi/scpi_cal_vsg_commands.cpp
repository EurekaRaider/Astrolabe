#include "scpi_internal.hpp"

#include <astrolabe/core/string_utils.hpp>
#include <astrolabe/scpi/scpi_router.hpp>

#include <optional>
#include <string>

namespace astrolabe::scpi {

using detail::fmt_double;
using detail::is_auto_loss_mode;
using detail::map_cal_scpi_err;
using detail::match;

bool ScpiRouter::handle_cal_vsg(InstContext& ctx,
                                const ScpiCommand& cmd,
                                std::optional<std::string>& out) {
    auto get_ov = [&]() -> std::optional<double> {
        if (ctx.is_global) return engine_.cal_vsg_loss_override();
        std::lock_guard<std::mutex> lock(ctx.state_mu);
        return ctx.cal_vsg_loss_override_db;
    };
    auto set_ov = [&](std::optional<double> ov) {
        if (ctx.is_global) {
            engine_.set_cal_vsg_loss_override(ov);
            return;
        }
        std::lock_guard<std::mutex> lock(ctx.state_mu);
        ctx.cal_vsg_loss_override_db = ov;
    };

    if (match(cmd, 2, "LOSS")) {
        if (match(cmd, 3, "EFFective") && cmd.is_query) {
            out = fmt_double(engine_.effective_cal_vsg_loss_db_for(get_vsg_config(ctx), get_ov()),
                             4);
            return true;
        }
        if (cmd.header_nodes.size() == 3) {
            if (cmd.is_query) {
                const auto ov = get_ov();
                out = ov ? fmt_double(*ov, 4) : "AUTO";
                return true;
            }
            if (cmd.args.empty()) {
                push_error(ctx, -109, "CAL:VSG:LOSS requires <loss_db> or AUTO|TABLE|OFF");
                return true;
            }
            if (is_auto_loss_mode(cmd.args[0])) {
                set_ov(std::nullopt);
                return true;
            }
            auto v = parse_double(cmd.args[0]);
            if (!v) {
                push_error(ctx, -104, v.error().message);
                return true;
            }
            set_ov(*v);
            return true;
        }
    }
    if (match(cmd, 2, "CW")) {
        if (cmd.is_query) {
            bool flagged = false;
            {
                std::lock_guard<std::mutex> lock(ctx.state_mu);
                flagged = ctx.cal_vsg_cw_active;
            }
            const bool hw_on =
                ctx.is_global
                    ? engine_.device().is_tx_active()
                    : engine_.device().is_tx_active_on_channels(get_vsg_config(ctx).channels);
            out = (flagged && hw_on) ? "1" : "0";
            return true;
        }
        if (cmd.args.empty()) {
            push_error(ctx, -109,
                       "CAL:VSG:CW requires ON|OFF|1|0[,<tone_offset_hz>[,<gain_db>]]");
            return true;
        }
        const auto parsed_en = detail::parse_scpi_bool(cmd.args[0]);
        if (!parsed_en) {
            push_error(ctx, -108, "CAL:VSG:CW requires ON|OFF|1|0, got: " + cmd.args[0]);
            return true;
        }
        const bool en = *parsed_en;
        double tone_off_hz = 0.0;
        std::optional<double> gain_ov;
        if (en) {
            for (std::size_t i = 1; i < cmd.args.size(); ++i) {
                const auto eq = cmd.args[i].find('=');
                if (eq != std::string::npos) {
                    const std::string k = to_upper(trim(cmd.args[i].substr(0, eq)));
                    const std::string v = trim(cmd.args[i].substr(eq + 1));
                    if ((k == "GAIN" || k == "GAIN_DB") && !is_auto_loss_mode(v)) {
                        auto g = parse_double(v);
                        if (!g) {
                            push_error(ctx, -104, "Invalid gain_db for CAL:VSG:CW");
                            return true;
                        }
                        gain_ov = *g;
                    }
                    continue;
                }
                if (i == 1) {
                    auto off = parse_double(cmd.args[1]);
                    if (!off) {
                        push_error(ctx, -104, "Invalid tone_offset_hz for CAL:VSG:CW");
                        return true;
                    }
                    tone_off_hz = *off;
                } else if (i == 2 && !is_auto_loss_mode(cmd.args[2])) {
                    auto g = parse_double(cmd.args[2]);
                    if (!g) {
                        push_error(ctx, -104, "Invalid gain_db for CAL:VSG:CW");
                        return true;
                    }
                    gain_ov = *g;
                }
            }
        }
        if (auto r = set_inst_cal_cw(ctx.inst_id, en, tone_off_hz, gain_ov); !r) {
            push_error(ctx, map_cal_scpi_err(r.error().code), r.error().message);
        }
        return true;
    }
    if (match(cmd, 2, "MEASure")) {
        if (cmd.args.empty()) {
            push_error(
                ctx, -109,
                "CAL:VSG:MEAS requires <sa_measured_dbm>[,<ext_loss_db>[,<gain_db>]]");
            if (cmd.is_query) out = "ERROR";
            return true;
        }
        auto sa_pwr = parse_double(cmd.args[0]);
        if (!sa_pwr) {
            push_error(ctx, -104, "Invalid sa_measured_dbm for CAL:VSG:MEAS");
            if (cmd.is_query) out = "ERROR";
            return true;
        }
        std::optional<double> ext_ov = get_ov();
        std::optional<double> gain_ov;
        {
            std::lock_guard<std::mutex> lock(ctx.state_mu);
            if (ctx.cal_vsg_cw_active && ctx.cal_vsg_cw_gain_override_db) {
                gain_ov = ctx.cal_vsg_cw_gain_override_db;
            }
        }
        for (std::size_t i = 1; i < cmd.args.size(); ++i) {
            const auto eq = cmd.args[i].find('=');
            if (eq != std::string::npos) {
                const std::string k = to_upper(trim(cmd.args[i].substr(0, eq)));
                const std::string v = trim(cmd.args[i].substr(eq + 1));
                if (k == "GAIN" || k == "GAIN_DB") {
                    if (is_auto_loss_mode(v)) {
                        gain_ov.reset();
                    } else {
                        auto g = parse_double(v);
                        if (!g) {
                            push_error(ctx, -104, "Invalid gain_db for CAL:VSG:MEAS");
                            if (cmd.is_query) out = "ERROR";
                            return true;
                        }
                        gain_ov = *g;
                    }
                }
                continue;
            }
            if (i == 1) {
                if (is_auto_loss_mode(cmd.args[1])) {
                    ext_ov.reset();
                } else {
                    auto l = parse_double(cmd.args[1]);
                    if (!l) {
                        push_error(ctx, -104, "Invalid ext_loss_db for CAL:VSG:MEAS");
                        if (cmd.is_query) out = "ERROR";
                        return true;
                    }
                    ext_ov = *l;
                }
            } else if (i == 2) {
                if (is_auto_loss_mode(cmd.args[2])) {
                    gain_ov.reset();
                } else {
                    auto g = parse_double(cmd.args[2]);
                    if (!g) {
                        push_error(ctx, -104, "Invalid gain_db for CAL:VSG:MEAS");
                        if (cmd.is_query) out = "ERROR";
                        return true;
                    }
                    gain_ov = *g;
                }
            }
        }
        auto rep = engine_.calibrate_vsg_measure_with_config(get_vsg_config(ctx), *sa_pwr, ext_ov,
                                                             gain_ov);
        if (!rep) {
            push_error(ctx, map_cal_scpi_err(rep.error().code), rep.error().message);
            if (cmd.is_query) out = "ERROR";
            return true;
        }
        notify_change("calibration", ctx.inst_id);
        if (cmd.is_query) {
            std::string line = fmt_double(rep->offset_db, 4) + "," +
                               fmt_double(rep->port_actual_dbm, 4) + "," +
                               fmt_double(rep->target_power_dbm, 4) + "," +
                               fmt_double(rep->ext_loss_db, 4) + "," + fmt_double(rep->gain_db, 2);
            if (rep->gain_saturated) {
                line += ",SATURATED," +
                        fmt_double(rep->max_linear_gain_db.value_or(rep->gain_db), 2);
            } else {
                line += ",LINEAR";
            }
            out = std::move(line);
        }
        return true;
    }
    if ((match(cmd, 2, "POINt") || match(cmd, 2, "OFFSet")) && !cmd.is_query) {
        const bool is_offs = match(cmd, 2, "OFFSet");
        if (cmd.args.size() < (is_offs ? 3u : 4u)) {
            push_error(
                ctx, -109,
                is_offs
                    ? "CAL:VSG:OFFS requires <freq_hz>,<gain_db>,<offset_db>[,<ch>]"
                    : "CAL:VSG:POIN requires <freq_hz>,<gain_db>,<target_dbm>,<port_meas_dbm>[,<ch>]");
            return true;
        }
        auto f = parse_double(cmd.args[0]);
        auto g = parse_double(cmd.args[1]);
        auto ref = parse_double(cmd.args[2]);
        if (!f || !g || !ref || *f <= 0.0) {
            push_error(ctx, -104, "Invalid numeric argument for CAL:VSG");
            return true;
        }
        const auto vsg_cfg = get_vsg_config(ctx);
        std::size_t ch = vsg_cfg.channels.empty() ? 0 : vsg_cfg.channels[0];
        const std::size_t max_tx = engine_.device().capabilities().num_tx_channels;
        CalibrationPoint pt;
        pt.type = CalEntryType::TxPower;
        pt.freq_hz = *f;
        pt.gain_db = *g;
        pt.reference_value = *ref;
        if (is_offs) {
            if (cmd.args.size() >= 4) {
                auto c = parse_size(cmd.args[3]);
                if (!c || *c >= max_tx) {
                    push_error(ctx, -222, "Invalid channel in CAL:VSG:OFFS");
                    return true;
                }
                ch = *c;
            }
        } else {
            auto meas = parse_double(cmd.args[3]);
            if (!meas) {
                push_error(ctx, -104, "Invalid port_meas_dbm in CAL:VSG:POIN");
                return true;
            }
            pt.measured_value = *meas;
            if (cmd.args.size() >= 5) {
                auto c = parse_size(cmd.args[4]);
                if (!c || *c >= max_tx) {
                    push_error(ctx, -222, "Invalid channel in CAL:VSG:POIN");
                    return true;
                }
                ch = *c;
            }
        }
        pt.channel = ch;
        if (auto r = engine_.record_calibration_point(pt); !r) {
            push_error(ctx, -200, r.error().message);
        }
        notify_change("calibration", ctx.inst_id);
        return true;
    }
    return false;
}


} // namespace astrolabe::scpi
