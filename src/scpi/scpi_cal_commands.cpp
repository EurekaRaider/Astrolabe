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

bool ScpiRouter::handle_cal_vsa(InstContext& ctx,
                                const ScpiCommand& cmd,
                                std::optional<std::string>& out) {
    auto get_ov = [&]() -> std::optional<double> {
        if (ctx.is_global) return engine_.cal_vsa_loss_override();
        std::lock_guard<std::mutex> lock(ctx.state_mu);
        return ctx.cal_vsa_loss_override_db;
    };
    auto set_ov = [&](std::optional<double> ov) {
        if (ctx.is_global) {
            engine_.set_cal_vsa_loss_override(ov);
            return;
        }
        std::lock_guard<std::mutex> lock(ctx.state_mu);
        ctx.cal_vsa_loss_override_db = ov;
    };

    if (match(cmd, 2, "LOSS")) {
        if (match(cmd, 3, "EFFective") && cmd.is_query) {
            out = fmt_double(engine_.effective_cal_vsa_loss_db_for(get_vsa_config(ctx), get_ov()),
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
                push_error(ctx, -109, "CAL:VSA:LOSS requires <loss_db> or AUTO|TABLE|OFF");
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
    if (match(cmd, 2, "MEASure")) {
        if (cmd.args.empty()) {
            push_error(
                ctx, -109,
                "CAL:VSA:MEAS requires <sg_power_dbm>[,<ext_loss_db>[,<gain_db>]]");
            if (cmd.is_query) out = "ERROR";
            return true;
        }
        auto sg_pwr = parse_double(cmd.args[0]);
        if (!sg_pwr) {
            push_error(ctx, -104, "Invalid sg_power_dbm for CAL:VSA:MEAS");
            if (cmd.is_query) out = "ERROR";
            return true;
        }
        std::optional<double> ext_ov = get_ov();
        std::optional<double> gain_ov;
        for (std::size_t i = 1; i < cmd.args.size(); ++i) {
            const auto eq = cmd.args[i].find('=');
            if (eq != std::string::npos) {
                const std::string k = to_upper(trim(cmd.args[i].substr(0, eq)));
                const std::string v = trim(cmd.args[i].substr(eq + 1));
                if (k == "GAIN" || k == "GAIN_DB") {
                    if (!is_auto_loss_mode(v)) {
                        auto g = parse_double(v);
                        if (!g) {
                            push_error(ctx, -104, "Invalid gain_db for CAL:VSA:MEAS");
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
                        push_error(ctx, -104, "Invalid ext_loss_db for CAL:VSA:MEAS");
                        if (cmd.is_query) out = "ERROR";
                        return true;
                    }
                    ext_ov = *l;
                }
            } else if (i == 2 && !is_auto_loss_mode(cmd.args[2])) {
                auto g = parse_double(cmd.args[2]);
                if (!g) {
                    push_error(ctx, -104, "Invalid gain_db for CAL:VSA:MEAS");
                    if (cmd.is_query) out = "ERROR";
                    return true;
                }
                gain_ov = *g;
            }
        }
        auto rep = engine_.calibrate_vsa_measure_with_config(get_vsa_config(ctx), *sg_pwr, ext_ov,
                                                             gain_ov);
        if (!rep) {
            push_error(ctx, map_cal_scpi_err(rep.error().code), rep.error().message);
            if (cmd.is_query) out = "ERROR";
            return true;
        }
        notify_change("calibration", ctx.inst_id);
        if (cmd.is_query) {
            std::string line = fmt_double(rep->offset_db, 4) + "," +
                               fmt_double(rep->raw_measured_dbm, 4) + "," +
                               fmt_double(rep->port_ref_dbm, 4) + "," +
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
        if (cmd.args.size() < 3) {
            push_error(
                ctx, -109,
                is_offs
                    ? "CAL:VSA:OFFS requires <freq_hz>,<gain_db>,<offset_db>[,<ch>]"
                    : "CAL:VSA:POIN requires <freq_hz>,<gain_db>,<port_ref_dbm>[,<raw_meas_dbm>[,<ch>]]");
            return true;
        }
        auto f = parse_double(cmd.args[0]);
        auto g = parse_double(cmd.args[1]);
        auto v2 = parse_double(cmd.args[2]);
        if (!f || !g || !v2 || *f <= 0.0) {
            push_error(ctx, -104, "Invalid numeric argument for CAL:VSA");
            return true;
        }
        const auto vsa_cfg = get_vsa_config(ctx);
        std::size_t ch = vsa_cfg.channels.empty() ? 0 : vsa_cfg.channels[0];
        const std::size_t max_rx = engine_.device().capabilities().num_rx_channels;
        CalibrationPoint pt;
        pt.type = CalEntryType::RxPower;
        pt.freq_hz = *f;
        pt.gain_db = *g;
        pt.reference_value = *v2;
        if (is_offs) {
            if (cmd.args.size() >= 4) {
                auto c = parse_size(cmd.args[3]);
                if (!c || *c >= max_rx) {
                    push_error(ctx, -222, "Invalid channel in CAL:VSA:OFFS");
                    return true;
                }
                ch = *c;
            }
        } else {
            if (cmd.args.size() >= 4) {
                auto m = parse_double(cmd.args[3]);
                if (!m) {
                    push_error(ctx, -104, "Invalid raw_meas_dbm in CAL:VSA:POIN");
                    return true;
                }
                pt.measured_value = *m;
            }
            if (cmd.args.size() >= 5) {
                auto c = parse_size(cmd.args[4]);
                if (!c || *c >= max_rx) {
                    push_error(ctx, -222, "Invalid channel in CAL:VSA:POIN");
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

bool ScpiRouter::handle_cal_freq(InstContext& ctx,
                                 const ScpiCommand& cmd,
                                 std::optional<std::string>& out) {
    if (match(cmd, 2, "MEASure")) {
        double expected_off_hz = 0.0;
        if (!cmd.args.empty()) {
            auto v = parse_double(cmd.args[0]);
            if (!v) {
                push_error(ctx, -104, "Invalid expected_offset_hz for CAL:FREQ:MEAS");
                if (cmd.is_query) out = "ERROR";
                return true;
            }
            expected_off_hz = *v;
        }
        auto rep =
            engine_.calibrate_freq_ppm_measure_with_config(get_vsa_config(ctx), expected_off_hz);
        if (!rep) {
            push_error(ctx, map_cal_scpi_err(rep.error().code), rep.error().message);
            if (cmd.is_query) out = "ERROR";
            return true;
        }
        notify_change("calibration", ctx.inst_id);
        if (cmd.is_query) {
            out = fmt_double(rep->freq_ppm, 6) + "," + fmt_double(rep->measured_bb_hz, 3);
        }
        return true;
    }
    if (match(cmd, 2, "PPM") && !cmd.is_query) {
        if (cmd.args.empty()) {
            push_error(ctx, -109, "CAL:FREQ:PPM requires <ppm>");
            return true;
        }
        auto ppm = parse_double(cmd.args[0]);
        if (!ppm) {
            push_error(ctx, -104, "Invalid numeric argument for CAL:FREQ:PPM");
            return true;
        }
        CalibrationPoint pt;
        pt.type = CalEntryType::FreqPpm;
        pt.reference_value = *ppm;
        if (auto r = engine_.record_calibration_point(pt); !r) {
            push_error(ctx, -200, r.error().message);
        }
        notify_change("calibration", ctx.inst_id);
        return true;
    }
    return false;
}

bool ScpiRouter::handle_cal_iqdc(InstContext& ctx, const ScpiCommand& cmd, bool is_tx) {
    const char* label = is_tx ? "CAL:TXIQDC" : "CAL:IQDC";
    if (cmd.args.size() < 4) {
        push_error(ctx, -109,
                   std::string(label) +
                       " requires <dc_i>,<dc_q>,<phase_rad>,<gain_imbal>[,<channel>]");
        return true;
    }
    auto dci = parse_double(cmd.args[0]);
    auto dcq = parse_double(cmd.args[1]);
    auto ph = parse_double(cmd.args[2]);
    auto gi = parse_double(cmd.args[3]);
    if (!dci || !dcq || !ph || !gi) {
        push_error(ctx, -104, std::string("Invalid numeric argument for ") + label);
        return true;
    }
    std::size_t ch = 0;
    if (is_tx) {
        const auto vsg_c = get_vsg_config(ctx);
        ch = vsg_c.channels.empty() ? 0 : vsg_c.channels[0];
    } else {
        const auto vsa_c = get_vsa_config(ctx);
        ch = vsa_c.channels.empty() ? 0 : vsa_c.channels[0];
    }
    if (cmd.args.size() >= 5) {
        const std::size_t max_chs = is_tx ? engine_.device().capabilities().num_tx_channels
                                          : engine_.device().capabilities().num_rx_channels;
        auto parsed_ch = parse_size(cmd.args[4]);
        if (!parsed_ch || *parsed_ch >= max_chs) {
            push_error(ctx, -222, std::string("Invalid channel index for ") + label);
            return true;
        }
        ch = *parsed_ch;
    }
    CalibrationPoint pt;
    pt.type = is_tx ? CalEntryType::TxIqDc : CalEntryType::RxIqDc;
    pt.channel = ch;
    pt.reference_value = *dci;
    pt.measured_value = *dcq;
    pt.extra_a = *ph;
    pt.extra_b = *gi;
    if (auto r = engine_.record_calibration_point(pt); !r) {
        push_error(ctx, -200, r.error().message);
    }
    notify_change("calibration", ctx.inst_id);
    return true;
}

bool ScpiRouter::handle_calibration(InstContext& ctx,
                                    const ScpiCommand& cmd,
                                    std::optional<std::string>& out) {
    if (!match(cmd, 0, "CALibration")) {
        return false;
    }
    if (match(cmd, 1, "RX") || match(cmd, 1, "TX")) {
        push_error(ctx, -113,
                   "CAL:RX/CAL:TX is replaced by CAL:VSA/CAL:VSG to avoid DUT/instrument ambiguity");
        if (cmd.is_query) out = "ERROR";
        return true;
    }
    if (match(cmd, 1, "STATus") && cmd.is_query) {
        out = engine_.device().active_calibration_summary();
        return true;
    }
    if (match(cmd, 1, "CLEar") && !cmd.is_query) {
        if (auto r = engine_.clear_staged_calibration(); !r) {
            push_error(ctx, -200, r.error().message);
        }
        notify_change("calibration", ctx.inst_id);
        return true;
    }
    if (match(cmd, 1, "VSA")) return handle_cal_vsa(ctx, cmd, out);
    if (match(cmd, 1, "VSG")) return handle_cal_vsg(ctx, cmd, out);
    if (match(cmd, 1, "FREQuency")) return handle_cal_freq(ctx, cmd, out);
    if (match(cmd, 1, "IQDC") && !cmd.is_query) return handle_cal_iqdc(ctx, cmd, false);
    if (match(cmd, 1, "TXIQdc") && !cmd.is_query) return handle_cal_iqdc(ctx, cmd, true);
    if (match(cmd, 1, "COMMit")) {
        auto r = engine_.commit_calibration();
        if (!r) {
            push_error(ctx, -200, r.error().message);
            if (cmd.is_query) out = "0";
            return true;
        }
        notify_change("calibration", ctx.inst_id);
        if (cmd.is_query) out = std::to_string(*r);
        return true;
    }
    if (match(cmd, 1, "ACTivate") && !cmd.is_query) {
        if (cmd.args.empty()) {
            push_error(ctx, -109, "CAL:ACT requires <version>");
            return true;
        }
        auto ver = parse_u64(cmd.args[0]);
        if (!ver) {
            push_error(ctx, -104, "Invalid version in CAL:ACT");
            return true;
        }
        if (auto r = engine_.activate_calibration_version(*ver); !r) {
            push_error(ctx, -200, r.error().message);
        } else {
            notify_change("calibration", ctx.inst_id);
        }
        return true;
    }
    return false;
}

} // namespace astrolabe::scpi
