#include "scpi_internal.hpp"
#include "scpi_router_context.hpp"

#include <astrolabe/core/string_utils.hpp>
#include <astrolabe/scpi/scpi_router.hpp>

#include <cstddef>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <utility>

namespace astrolabe::scpi {

using detail::fmt_double;
using detail::is_auto_loss_mode;
using detail::map_cal_scpi_err;
using detail::match;
using detail::match_leaf;

namespace {

[[nodiscard]] int parse_vsa_meas_kv_token(std::string_view tok,
                                          std::optional<double>& ext_loss_ov_db,
                                          std::optional<double>& gain_ov_db,
                                          std::string& err_msg_out) {
    const std::size_t eq = tok.find('=');
    if (eq == std::string_view::npos) {
        err_msg_out = "Malformed key=value token in CAL:VSA:MEAS";
        return -108;
    }
    const std::string key = to_upper(trim(tok.substr(0, eq)));
    const std::string_view val = trim_view(tok.substr(eq + 1));
    if (key == "EXT_LOSS_DB" || key == "LOSS_DB" || key == "VSA_LOSS_DB" ||
        key == "EXT_LOSS" || key == "LOSS") {
        return detail::parse_optional_scpi_db(val, "Invalid ext_loss_db for CAL:VSA:MEAS",
                                              ext_loss_ov_db, err_msg_out);
    }
    if (key == "GAIN_DB" || key == "GAIN" || key == "HW_GAIN_DB") {
        return detail::parse_optional_scpi_db(val, "Invalid gain_db for CAL:VSA:MEAS", gain_ov_db,
                                              err_msg_out);
    }
    err_msg_out = "Unrecognized parameter key in CAL:VSA:MEAS: " + key;
    return -108;
}

[[nodiscard]] int parse_vsa_meas_optional_args(std::span<const std::string> extra_args,
                                               std::optional<double>& ext_loss_ov_db,
                                               std::optional<double>& gain_ov_db,
                                               std::string& err_msg_out) {
    std::size_t pos_idx = 1;
    for (const auto& arg : extra_args) {
        if (arg.find('=') != std::string::npos) {
            std::size_t pos = 0;
            while (pos <= arg.size()) {
                const std::size_t semi = arg.find(';', pos);
                const std::string_view tok = trim_view(
                    (semi == std::string::npos) ? std::string_view(arg).substr(pos)
                                                : std::string_view(arg).substr(pos, semi - pos));
                if (!tok.empty()) {
                    const int rc =
                        parse_vsa_meas_kv_token(tok, ext_loss_ov_db, gain_ov_db, err_msg_out);
                    if (rc != 0) return rc;
                }
                if (semi == std::string::npos) break;
                pos = semi + 1;
            }
            continue;
        }
        if (pos_idx == 1) {
            const int rc = detail::parse_optional_scpi_db(arg, "Invalid ext_loss_db for CAL:VSA:MEAS",
                                                          ext_loss_ov_db, err_msg_out);
            if (rc != 0) return rc;
        } else if (pos_idx == 2) {
            const int rc = detail::parse_optional_scpi_db(arg, "Invalid gain_db for CAL:VSA:MEAS",
                                                          gain_ov_db, err_msg_out);
            if (rc != 0) return rc;
        } else {
            err_msg_out = "Too many arguments for CAL:VSA:MEAS";
            return -108;
        }
        ++pos_idx;
    }
    return 0;
}

[[nodiscard]] std::string format_vsa_cal_report(const VsaCalMeasureReport& rep) {
    std::string line = fmt_double(rep.offset_db, 4) + "," +
                       fmt_double(rep.raw_measured_dbm, 4) + "," +
                       fmt_double(rep.port_ref_dbm, 4) + "," +
                       fmt_double(rep.ext_loss_db, 4) + "," + fmt_double(rep.gain_db, 2);
    if (rep.gain_saturated) {
        line += ",SATURATED," + fmt_double(rep.max_linear_gain_db.value_or(rep.gain_db), 2);
    } else {
        line += ",LINEAR";
    }
    return line;
}

} // namespace

bool ScpiRouter::handle_cal_vsa_loss(InstContext& ctx,
                                     const ScpiCommand& cmd,
                                     std::optional<std::string>& out) {
    auto get_ov_db = [&]() -> std::optional<double> {
        if (ctx.is_global) return engine_.cal_vsa_loss_override();
        std::lock_guard<std::mutex> lock(ctx.state_mu);
        return ctx.cal_vsa_loss_override_db;
    };
    auto set_ov_db = [&](std::optional<double> loss_db) {
        if (ctx.is_global) {
            engine_.set_cal_vsa_loss_override(loss_db);
            return;
        }
        std::lock_guard<std::mutex> lock(ctx.state_mu);
        ctx.cal_vsa_loss_override_db = loss_db;
    };

    if (match_leaf(cmd, 3, "EFFective") && cmd.is_query) {
        if (reject_extra_args(ctx, cmd, 0u, &out)) return true;
        out = fmt_double(engine_.effective_cal_vsa_loss_db_for(get_vsa_config(ctx), get_ov_db()),
                         4);
        return true;
    }
    if (!match_leaf(cmd, 2, "LOSS")) return false;
    if (reject_extra_args(ctx, cmd, cmd.is_query ? 0u : 1u, &out)) return true;
    if (cmd.is_query) {
        const auto ov_db = get_ov_db();
        out = ov_db ? fmt_double(*ov_db, 4) : "AUTO";
        return true;
    }
    if (cmd.args.empty()) {
        push_error(ctx, -109, "CAL:VSA:LOSS requires <loss_db> or AUTO|TABLE|OFF");
    } else if (is_auto_loss_mode(cmd.args[0])) {
        set_ov_db(std::nullopt);
    } else if (const auto loss_db = detail::parse_scpi_db(cmd.args[0]); !loss_db) {
        push_error(ctx, loss_db.scpi_error, loss_db.error_msg);
    } else {
        set_ov_db(*loss_db);
    }
    return true;
}

bool ScpiRouter::handle_cal_vsa_measure(InstContext& ctx,
                                        const ScpiCommand& cmd,
                                        std::optional<std::string>& out) {
    if (cmd.args.empty()) {
        push_error(ctx, -109, "CAL:VSA:MEAS requires <sg_power_dbm>[,<ext_loss_db>[,<gain_db>]]");
        if (cmd.is_query) out = "ERROR";
        return true;
    }
    const auto sg_power_dbm = detail::parse_scpi_dbm(cmd.args[0]);
    if (!sg_power_dbm) {
        push_error(ctx, sg_power_dbm.scpi_error,
                   sg_power_dbm.scpi_error == -131 ? sg_power_dbm.error_msg
                                                   : "Invalid sg_power_dbm for CAL:VSA:MEAS");
        if (cmd.is_query) out = "ERROR";
        return true;
    }
    std::optional<double> ext_loss_ov_db = ctx.is_global ? engine_.cal_vsa_loss_override()
                                                         : std::nullopt;
    if (!ctx.is_global) {
        std::lock_guard<std::mutex> lock(ctx.state_mu);
        ext_loss_ov_db = ctx.cal_vsa_loss_override_db;
    }
    std::optional<double> gain_ov_db;
    std::string err_msg;
    const std::span<const std::string> tail(cmd.args.data() + 1, cmd.args.size() - 1);
    if (const int rc = parse_vsa_meas_optional_args(tail, ext_loss_ov_db, gain_ov_db, err_msg);
        rc != 0) {
        push_error(ctx, rc, err_msg);
        if (cmd.is_query) out = "ERROR";
        return true;
    }
    auto rep = engine_.calibrate_vsa_measure_with_config(get_vsa_config(ctx), *sg_power_dbm,
                                                         ext_loss_ov_db, gain_ov_db);
    if (!rep) {
        push_error(ctx, map_cal_scpi_err(rep.error().code), rep.error().message);
        if (cmd.is_query) out = "ERROR";
        return true;
    }
    notify_change("calibration", ctx.inst_id);
    if (cmd.is_query) out = format_vsa_cal_report(*rep);
    return true;
}

bool ScpiRouter::handle_cal_vsa_point(InstContext& ctx, const ScpiCommand& cmd, bool is_offs) {
    const std::size_t min_args = is_offs ? 3u : 4u;
    const std::size_t max_args = is_offs ? 4u : 5u;
    if (cmd.args.size() < min_args) {
        push_error(
            ctx, -109,
            is_offs
                ? "CAL:VSA:OFFS requires <freq_hz>,<gain_db>,<offset_db>[,<ch>]"
                : "CAL:VSA:POIN requires <freq_hz>,<gain_db>,<port_ref_dbm>,<raw_meas_dbm>[,<ch>]");
        return true;
    }
    if (cmd.args.size() > max_args) {
        push_error(ctx, -108, is_offs ? "Too many arguments for CAL:VSA:OFFS"
                                      : "Too many arguments for CAL:VSA:POIN");
        return true;
    }
    const auto freq_hz = detail::parse_scpi_freq_hz(cmd.args[0]);
    const auto gain_db = detail::parse_scpi_db(cmd.args[1]);
    const auto ref_db = is_offs ? detail::parse_scpi_db(cmd.args[2])
                                : detail::parse_scpi_dbm(cmd.args[2]);
    if (!freq_hz || !gain_db || !ref_db) {
        const auto& bad = !freq_hz ? freq_hz : (!gain_db ? gain_db : ref_db);
        push_error(ctx, bad.scpi_error,
                   bad.scpi_error == -131 ? bad.error_msg : "Invalid numeric argument for CAL:VSA");
        return true;
    }
    if (*freq_hz <= 0.0) {
        push_error(ctx, -222, "Frequency in CAL:VSA must be > 0");
        return true;
    }

    const auto vsa_cfg = get_vsa_config(ctx);
    std::size_t ch = vsa_cfg.channels.empty() ? 0 : vsa_cfg.channels[0];
    CalibrationPoint pt;
    pt.type = CalEntryType::RxPower;
    pt.freq_hz = *freq_hz;
    pt.gain_db = *gain_db;
    pt.reference_value = *ref_db;
    if (!is_offs) {
        const auto raw_meas_dbm = detail::parse_scpi_dbm(cmd.args[3]);
        if (!raw_meas_dbm) {
            push_error(ctx, raw_meas_dbm.scpi_error,
                       raw_meas_dbm.scpi_error == -131 ? raw_meas_dbm.error_msg
                                                       : "Invalid raw_meas_dbm in CAL:VSA:POIN");
            return true;
        }
        pt.measured_value = *raw_meas_dbm;
    }
    if (cmd.args.size() == max_args &&
        !resolve_cal_channel_arg(ctx, cmd.args[max_args - 1], false,
                                 is_offs ? "CAL:VSA:OFFS" : "CAL:VSA:POIN", ch)) {
        return true;
    }
    pt.channel = ch;
    if (auto r = engine_.record_calibration_point(pt); !r) {
        push_error(ctx, -200, r.error().message);
    }
    notify_change("calibration", ctx.inst_id);
    return true;
}

bool ScpiRouter::handle_cal_vsa(InstContext& ctx,
                                const ScpiCommand& cmd,
                                std::optional<std::string>& out) {
    if (match(cmd, 2, "LOSS")) return handle_cal_vsa_loss(ctx, cmd, out);
    if (match_leaf(cmd, 2, "MEASure")) return handle_cal_vsa_measure(ctx, cmd, out);
    if (match_leaf(cmd, 2, "POINt") && !cmd.is_query) return handle_cal_vsa_point(ctx, cmd, false);
    if (match_leaf(cmd, 2, "OFFSet") && !cmd.is_query) return handle_cal_vsa_point(ctx, cmd, true);
    return false;
}

bool ScpiRouter::handle_cal_freq(InstContext& ctx,
                                 const ScpiCommand& cmd,
                                 std::optional<std::string>& out) {
    if (match_leaf(cmd, 2, "MEASure")) {
        if (reject_extra_args(ctx, cmd, 1u, &out)) return true;
        double expected_offset_hz = 0.0;
        if (!cmd.args.empty()) {
            const auto off_hz = detail::parse_scpi_freq_hz(cmd.args[0]);
            if (!off_hz) {
                push_error(ctx, off_hz.scpi_error,
                           off_hz.scpi_error == -131 ? off_hz.error_msg
                                                     : "Invalid expected_offset_hz for CAL:FREQ:MEAS");
                if (cmd.is_query) out = "ERROR";
                return true;
            }
            expected_offset_hz = *off_hz;
        }
        auto rep = engine_.calibrate_freq_ppm_measure_with_config(get_vsa_config(ctx),
                                                                  expected_offset_hz);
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
    if (!match_leaf(cmd, 2, "PPM") || cmd.is_query) return false;
    if (reject_extra_args(ctx, cmd, 1u)) return true;
    if (cmd.args.empty()) {
        push_error(ctx, -109, "CAL:FREQ:PPM requires <ppm>");
        return true;
    }
    const auto freq_ppm = detail::parse_scpi_ppm(cmd.args[0]);
    if (!freq_ppm) {
        push_error(ctx, freq_ppm.scpi_error,
                   freq_ppm.scpi_error == -131 ? freq_ppm.error_msg
                                               : "Invalid numeric argument for CAL:FREQ:PPM");
        return true;
    }
    CalibrationPoint pt;
    pt.type = CalEntryType::FreqPpm;
    pt.reference_value = *freq_ppm;
    if (auto r = engine_.record_calibration_point(pt); !r) push_error(ctx, -200, r.error().message);
    notify_change("calibration", ctx.inst_id);
    return true;
}

bool ScpiRouter::handle_cal_iqdc(InstContext& ctx, const ScpiCommand& cmd, bool is_tx) {
    const char* label = is_tx ? "CAL:TXIQDC" : "CAL:IQDC";
    if (cmd.args.size() < 4) {
        push_error(ctx, -109,
                   std::string(label) +
                       " requires <dc_i>,<dc_q>,<phase_rad>,<gain_imbal>[,<channel>[,<freq_hz>]]");
        return true;
    }
    if (cmd.args.size() > 6) {
        push_error(ctx, -108, std::string("Too many arguments for ") + label);
        return true;
    }
    const auto dc_i = parse_double(cmd.args[0]);
    const auto dc_q = parse_double(cmd.args[1]);
    const auto phase_rad = parse_double(cmd.args[2]);
    const auto gain_imbal = parse_double(cmd.args[3]);
    if (!dc_i || !dc_q || !phase_rad || !gain_imbal) {
        push_error(ctx, -104, std::string("Invalid numeric argument for ") + label);
        return true;
    }
    const auto vsa_cfg = get_vsa_config(ctx);
    const auto vsg_cfg = get_vsg_config(ctx);
    const auto& ch_list = is_tx ? vsg_cfg.channels : vsa_cfg.channels;
    std::size_t ch = ch_list.empty() ? 0 : ch_list[0];
    if (cmd.args.size() >= 5 && !resolve_cal_channel_arg(ctx, cmd.args[4], is_tx, label, ch)) {
        return true;
    }
    double freq_hz = is_tx ? vsg_cfg.center_freq_hz : vsa_cfg.center_freq_hz;
    if (cmd.args.size() == 6) {
        const auto parsed_freq = detail::parse_scpi_freq_hz(cmd.args[5]);
        if (!parsed_freq) {
            push_error(ctx, parsed_freq.scpi_error,
                       parsed_freq.scpi_error == -131 ? parsed_freq.error_msg
                                                      : std::string("Invalid freq_hz argument for ") +
                                                            label);
            return true;
        }
        if (*parsed_freq < 0.0) {
            push_error(ctx, -222, std::string("freq_hz must be >= 0 for ") + label);
            return true;
        }
        freq_hz = *parsed_freq;
    }
    CalibrationPoint pt;
    pt.type = is_tx ? CalEntryType::TxIqDc : CalEntryType::RxIqDc;
    pt.channel = ch;
    pt.freq_hz = freq_hz;
    pt.reference_value = *dc_i;
    pt.measured_value = *dc_q;
    pt.extra_a = *phase_rad;
    pt.extra_b = *gain_imbal;
    if (auto r = engine_.record_calibration_point(pt); !r) push_error(ctx, -200, r.error().message);
    notify_change("calibration", ctx.inst_id);
    return true;
}

bool ScpiRouter::handle_calibration(InstContext& ctx,
                                    const ScpiCommand& cmd,
                                    std::optional<std::string>& out) {
    if (!match(cmd, 0, "CALibration")) return false;
    if (match(cmd, 1, "RX") || match(cmd, 1, "TX")) {
        push_error(ctx, -113,
                   "CAL:RX/CAL:TX is replaced by CAL:VSA/CAL:VSG to avoid DUT/instrument ambiguity");
        if (cmd.is_query) out = "ERROR";
        return true;
    }
    if (match_leaf(cmd, 1, "STATus") && cmd.is_query) {
        if (!reject_extra_args(ctx, cmd, 0u, &out)) out = engine_.device().active_calibration_summary();
        return true;
    }
    if (match_leaf(cmd, 1, "CLEar") && !cmd.is_query) {
        if (reject_extra_args(ctx, cmd, 0u)) return true;
        if (auto r = engine_.clear_staged_calibration(); !r) push_error(ctx, -200, r.error().message);
        notify_change("calibration", ctx.inst_id);
        return true;
    }
    if (match(cmd, 1, "VSA")) return handle_cal_vsa(ctx, cmd, out);
    if (match(cmd, 1, "VSG")) return handle_cal_vsg(ctx, cmd, out);
    if (match(cmd, 1, "FREQuency")) return handle_cal_freq(ctx, cmd, out);
    if (match_leaf(cmd, 1, "IQDC") && !cmd.is_query) return handle_cal_iqdc(ctx, cmd, false);
    if (match_leaf(cmd, 1, "TXIQdc") && !cmd.is_query) return handle_cal_iqdc(ctx, cmd, true);
    if (match_leaf(cmd, 1, "COMMit")) {
        if (reject_extra_args(ctx, cmd, 0u, &out)) return true;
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
    if (match_leaf(cmd, 1, "ACTivate") && !cmd.is_query) {
        if (reject_extra_args(ctx, cmd, 1u)) return true;
        if (cmd.args.empty()) {
            push_error(ctx, -109, "CAL:ACT requires <version>");
        } else if (const auto ver = detail::parse_scpi_u64(cmd.args[0]); !ver) {
            push_error(ctx, ver.scpi_error,
                       ver.scpi_error == -131 ? ver.error_msg : "Invalid version in CAL:ACT");
        } else if (auto r = engine_.activate_calibration_version(*ver); !r) {
            push_error(ctx, -200, r.error().message);
        } else {
            notify_change("calibration", ctx.inst_id);
        }
        return true;
    }
    return false;
}

} // namespace astrolabe::scpi
