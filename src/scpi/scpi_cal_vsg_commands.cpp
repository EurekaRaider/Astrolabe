#include "scpi_internal.hpp"
#include "scpi_router_context.hpp"

#include <astrolabe/core/string_utils.hpp>
#include <astrolabe/scpi/scpi_router.hpp>

#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace astrolabe::scpi {

using detail::fmt_double;
using detail::is_auto_loss_mode;
using detail::map_cal_scpi_err;
using detail::match;
using detail::match_leaf;

namespace {

[[nodiscard]] int parse_optional_db_value(std::string_view raw,
                                          const char* err_msg,
                                          std::optional<double>& dst_db,
                                          std::string& err_msg_out) {
    if (is_auto_loss_mode(raw)) {
        dst_db.reset();
        return 0;
    }
    const auto val_db = parse_double(raw);
    if (!val_db) {
        err_msg_out = err_msg;
        return -104;
    }
    dst_db = *val_db;
    return 0;
}

[[nodiscard]] int parse_vsg_cw_kv_token(std::string_view tok,
                                        double& tone_offset_hz,
                                        std::optional<double>& gain_ov_db,
                                        std::string& err_msg_out) {
    const std::size_t eq = tok.find('=');
    if (eq == std::string_view::npos) {
        err_msg_out = "Malformed key=value token in CAL:VSG:CW";
        return -108;
    }
    const std::string key = to_upper(trim(tok.substr(0, eq)));
    const std::string_view val = trim_view(tok.substr(eq + 1));
    if (key == "TONE_OFFSET_HZ" || key == "OFFSET_HZ" || key == "FREQ_OFFSET_HZ" ||
        key == "TONE_HZ" || key == "OFFSET") {
        const auto off_hz = parse_double(val);
        if (!off_hz) {
            err_msg_out = "Invalid tone_offset_hz for CAL:VSG:CW";
            return -104;
        }
        tone_offset_hz = *off_hz;
        return 0;
    }
    if (key == "GAIN_DB" || key == "GAIN" || key == "HW_GAIN_DB") {
        return parse_optional_db_value(val, "Invalid gain_db for CAL:VSG:CW", gain_ov_db,
                                       err_msg_out);
    }
    err_msg_out = "Unrecognized parameter key in CAL:VSG:CW: " + key;
    return -108;
}

[[nodiscard]] int parse_vsg_cw_optional_args(std::span<const std::string> extra_args,
                                             double& tone_offset_hz,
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
                        parse_vsg_cw_kv_token(tok, tone_offset_hz, gain_ov_db, err_msg_out);
                    if (rc != 0) return rc;
                }
                if (semi == std::string::npos) break;
                pos = semi + 1;
            }
            continue;
        }
        if (pos_idx == 1) {
            const auto off_hz = parse_double(arg);
            if (!off_hz) {
                err_msg_out = "Invalid tone_offset_hz for CAL:VSG:CW";
                return -104;
            }
            tone_offset_hz = *off_hz;
        } else if (pos_idx == 2) {
            const int rc = parse_optional_db_value(arg, "Invalid gain_db for CAL:VSG:CW",
                                                   gain_ov_db, err_msg_out);
            if (rc != 0) return rc;
        } else {
            err_msg_out = "Too many arguments for CAL:VSG:CW";
            return -108;
        }
        ++pos_idx;
    }
    return 0;
}

[[nodiscard]] int parse_vsg_meas_kv_token(std::string_view tok,
                                          std::optional<double>& ext_loss_ov_db,
                                          std::optional<double>& gain_ov_db,
                                          std::string& err_msg_out) {
    const std::size_t eq = tok.find('=');
    if (eq == std::string_view::npos) {
        err_msg_out = "Malformed key=value token in CAL:VSG:MEAS";
        return -108;
    }
    const std::string key = to_upper(trim(tok.substr(0, eq)));
    const std::string_view val = trim_view(tok.substr(eq + 1));
    if (key == "EXT_LOSS_DB" || key == "LOSS_DB" || key == "VSG_LOSS_DB" ||
        key == "EXT_LOSS" || key == "LOSS") {
        return parse_optional_db_value(val, "Invalid ext_loss_db for CAL:VSG:MEAS", ext_loss_ov_db,
                                       err_msg_out);
    }
    if (key == "GAIN_DB" || key == "GAIN" || key == "HW_GAIN_DB") {
        return parse_optional_db_value(val, "Invalid gain_db for CAL:VSG:MEAS", gain_ov_db,
                                       err_msg_out);
    }
    err_msg_out = "Unrecognized parameter key in CAL:VSG:MEAS: " + key;
    return -108;
}

[[nodiscard]] int parse_vsg_meas_optional_args(std::span<const std::string> extra_args,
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
                        parse_vsg_meas_kv_token(tok, ext_loss_ov_db, gain_ov_db, err_msg_out);
                    if (rc != 0) return rc;
                }
                if (semi == std::string::npos) break;
                pos = semi + 1;
            }
            continue;
        }
        if (pos_idx == 1) {
            const int rc = parse_optional_db_value(arg, "Invalid ext_loss_db for CAL:VSG:MEAS",
                                                   ext_loss_ov_db, err_msg_out);
            if (rc != 0) return rc;
        } else if (pos_idx == 2) {
            const int rc = parse_optional_db_value(arg, "Invalid gain_db for CAL:VSG:MEAS",
                                                   gain_ov_db, err_msg_out);
            if (rc != 0) return rc;
        } else {
            err_msg_out = "Too many arguments for CAL:VSG:MEAS";
            return -108;
        }
        ++pos_idx;
    }
    return 0;
}

[[nodiscard]] std::string format_vsg_cal_report(const VsgCalMeasureReport& rep) {
    std::string line = fmt_double(rep.offset_db, 4) + "," +
                       fmt_double(rep.port_actual_dbm, 4) + "," +
                       fmt_double(rep.target_power_dbm, 4) + "," +
                       fmt_double(rep.ext_loss_db, 4) + "," + fmt_double(rep.gain_db, 2);
    if (rep.gain_saturated) {
        line += ",SATURATED," + fmt_double(rep.max_linear_gain_db.value_or(rep.gain_db), 2);
    } else {
        line += ",LINEAR";
    }
    return line;
}

} // namespace

bool ScpiRouter::handle_cal_vsg_loss(InstContext& ctx,
                                     const ScpiCommand& cmd,
                                     std::optional<std::string>& out) {
    auto get_ov_db = [&]() -> std::optional<double> {
        if (ctx.is_global) return engine_.cal_vsg_loss_override();
        std::lock_guard<std::mutex> lock(ctx.state_mu);
        return ctx.cal_vsg_loss_override_db;
    };
    auto set_ov_db = [&](std::optional<double> loss_db) {
        if (ctx.is_global) {
            engine_.set_cal_vsg_loss_override(loss_db);
            return;
        }
        std::lock_guard<std::mutex> lock(ctx.state_mu);
        ctx.cal_vsg_loss_override_db = loss_db;
    };

    if (match_leaf(cmd, 3, "EFFective") && cmd.is_query) {
        out = fmt_double(engine_.effective_cal_vsg_loss_db_for(get_vsg_config(ctx), get_ov_db()),
                         4);
        return true;
    }
    if (!match_leaf(cmd, 2, "LOSS")) return false;
    if (cmd.is_query) {
        const auto ov_db = get_ov_db();
        out = ov_db ? fmt_double(*ov_db, 4) : "AUTO";
        return true;
    }
    if (cmd.args.empty()) {
        push_error(ctx, -109, "CAL:VSG:LOSS requires <loss_db> or AUTO|TABLE|OFF");
    } else if (is_auto_loss_mode(cmd.args[0])) {
        set_ov_db(std::nullopt);
    } else if (const auto loss_db = parse_double(cmd.args[0]); !loss_db) {
        push_error(ctx, -104, loss_db.error().message);
    } else {
        set_ov_db(*loss_db);
    }
    return true;
}

Result<void> ScpiRouter::set_inst_cal_cw(std::string_view inst_id,
                                         bool enable,
                                         double tone_offset_hz,
                                         std::optional<double> hw_gain_override_db) {
    auto ctx = resolve_context(inst_id);
    if (!ctx) {
        return make_error(ErrorCode::InvalidArgument,
                          "Unknown INST context: " + std::string(inst_id));
    }
    if (!enable) {
        auto r = stop_ctx_tx(*ctx);
        notify_change("calibration", ctx->inst_id);
        return r;
    }
    std::uint64_t gen_seq_before = 0;
    std::uint64_t stop_seq_before = 0;
    {
        std::lock_guard<std::mutex> lock(ctx->state_mu);
        gen_seq_before = ++ctx->tx_generation_seq;
        stop_seq_before = ctx->tx_stop_seq;
    }
    const auto cfg = get_vsg_config(*ctx);
    auto r = ctx->is_global
                 ? engine_.start_vsg_cal_cw(tone_offset_hz, hw_gain_override_db)
                 : engine_.start_vsg_cal_cw_with_config(cfg, tone_offset_hz, hw_gain_override_db);
    if (!r) return r;
    {
        std::lock_guard<std::mutex> lock(ctx->state_mu);
        if (ctx->tx_generation_seq == gen_seq_before) {
            ctx->cal_vsg_cw_active = true;
            ctx->cal_vsg_cw_tone_offset_hz = tone_offset_hz;
            ctx->cal_vsg_cw_gain_override_db = hw_gain_override_db;
            ctx->active_tx_standard = "CAL_CW";
            ctx->active_tx_params.clear();
        }
    }
    const std::vector<std::size_t> launched_chs =
        cfg.channels.empty() ? std::vector<std::size_t>{0} : cfg.channels;
    finalize_tx_launch(*ctx, gen_seq_before, stop_seq_before, cfg, launched_chs, nullptr);
    notify_change("calibration", ctx->inst_id);
    return {};
}

bool ScpiRouter::handle_cal_vsg_cw(InstContext& ctx,
                                   const ScpiCommand& cmd,
                                   std::optional<std::string>& out) {
    if (cmd.is_query) {
        bool flagged = false;
        {
            std::lock_guard<std::mutex> lock(ctx.state_mu);
            flagged = ctx.cal_vsg_cw_active;
        }
        out = (flagged && is_ctx_tx_active(ctx)) ? "1" : "0";
        return true;
    }
    if (cmd.args.empty()) {
        push_error(ctx, -109, "CAL:VSG:CW requires ON|OFF|1|0[,<tone_offset_hz>[,<gain_db>]]");
        return true;
    }
    const auto parsed_en = detail::parse_scpi_bool(cmd.args[0]);
    if (!parsed_en) {
        push_error(ctx, -224, "CAL:VSG:CW requires ON|OFF|1|0, got: " + cmd.args[0]);
        return true;
    }
    double tone_offset_hz = 0.0;
    std::optional<double> gain_ov_db;
    if (cmd.args.size() > 1) {
        std::string err_msg;
        const std::span<const std::string> tail(cmd.args.data() + 1, cmd.args.size() - 1);
        if (const int rc = parse_vsg_cw_optional_args(tail, tone_offset_hz, gain_ov_db, err_msg);
            rc != 0) {
            push_error(ctx, rc, err_msg);
            return true;
        }
    }
    if (auto r = set_inst_cal_cw(ctx.inst_id, *parsed_en, tone_offset_hz, gain_ov_db); !r) {
        push_error(ctx, map_cal_scpi_err(r.error().code), r.error().message);
    }
    return true;
}

bool ScpiRouter::handle_cal_vsg_measure(InstContext& ctx,
                                        const ScpiCommand& cmd,
                                        std::optional<std::string>& out) {
    if (cmd.args.empty()) {
        push_error(ctx, -109,
                   "CAL:VSG:MEAS requires <sa_measured_dbm>[,<ext_loss_db>[,<gain_db>]]");
        if (cmd.is_query) out = "ERROR";
        return true;
    }
    const auto sa_measured_dbm = parse_double(cmd.args[0]);
    if (!sa_measured_dbm) {
        push_error(ctx, -104, "Invalid sa_measured_dbm for CAL:VSG:MEAS");
        if (cmd.is_query) out = "ERROR";
        return true;
    }
    std::optional<double> ext_loss_ov_db = ctx.is_global ? engine_.cal_vsg_loss_override()
                                                         : std::nullopt;
    std::optional<double> gain_ov_db;
    {
        std::lock_guard<std::mutex> lock(ctx.state_mu);
        if (!ctx.is_global) ext_loss_ov_db = ctx.cal_vsg_loss_override_db;
        if (ctx.cal_vsg_cw_active && ctx.cal_vsg_cw_gain_override_db) {
            gain_ov_db = ctx.cal_vsg_cw_gain_override_db;
        }
    }
    std::string err_msg;
    const std::span<const std::string> tail(cmd.args.data() + 1, cmd.args.size() - 1);
    if (const int rc = parse_vsg_meas_optional_args(tail, ext_loss_ov_db, gain_ov_db, err_msg);
        rc != 0) {
        push_error(ctx, rc, err_msg);
        if (cmd.is_query) out = "ERROR";
        return true;
    }
    auto rep = engine_.calibrate_vsg_measure_with_config(get_vsg_config(ctx), *sa_measured_dbm,
                                                         ext_loss_ov_db, gain_ov_db);
    if (!rep) {
        push_error(ctx, map_cal_scpi_err(rep.error().code), rep.error().message);
        if (cmd.is_query) out = "ERROR";
        return true;
    }
    notify_change("calibration", ctx.inst_id);
    if (cmd.is_query) out = format_vsg_cal_report(*rep);
    return true;
}

bool ScpiRouter::handle_cal_vsg_point(InstContext& ctx, const ScpiCommand& cmd, bool is_offs) {
    const std::size_t min_args = is_offs ? 3u : 4u;
    const std::size_t max_args = is_offs ? 4u : 5u;
    if (cmd.args.size() < min_args) {
        push_error(
            ctx, -109,
            is_offs
                ? "CAL:VSG:OFFS requires <freq_hz>,<gain_db>,<offset_db>[,<ch>]"
                : "CAL:VSG:POIN requires <freq_hz>,<gain_db>,<target_dbm>,<port_meas_dbm>[,<ch>]");
        return true;
    }
    if (cmd.args.size() > max_args) {
        push_error(ctx, -108, is_offs ? "Too many arguments for CAL:VSG:OFFS"
                                      : "Too many arguments for CAL:VSG:POIN");
        return true;
    }
    const auto freq_hz = parse_double(cmd.args[0]);
    const auto gain_db = parse_double(cmd.args[1]);
    const auto ref_db = parse_double(cmd.args[2]);
    if (!freq_hz || !gain_db || !ref_db) {
        push_error(ctx, -104, "Invalid numeric argument for CAL:VSG");
        return true;
    }
    if (*freq_hz <= 0.0) {
        push_error(ctx, -222, "Frequency in CAL:VSG must be > 0");
        return true;
    }

    const auto vsg_cfg = get_vsg_config(ctx);
    std::size_t ch = vsg_cfg.channels.empty() ? 0 : vsg_cfg.channels[0];
    CalibrationPoint pt;
    pt.type = CalEntryType::TxPower;
    pt.freq_hz = *freq_hz;
    pt.gain_db = *gain_db;
    pt.reference_value = *ref_db;
    if (!is_offs) {
        const auto port_meas_dbm = parse_double(cmd.args[3]);
        if (!port_meas_dbm) {
            push_error(ctx, -104, "Invalid port_meas_dbm in CAL:VSG:POIN");
            return true;
        }
        pt.measured_value = *port_meas_dbm;
    }
    if (cmd.args.size() == max_args &&
        !resolve_cal_channel_arg(ctx, cmd.args[max_args - 1], true,
                                 is_offs ? "CAL:VSG:OFFS" : "CAL:VSG:POIN", ch)) {
        return true;
    }
    pt.channel = ch;
    if (auto r = engine_.record_calibration_point(pt); !r) push_error(ctx, -200, r.error().message);
    notify_change("calibration", ctx.inst_id);
    return true;
}

bool ScpiRouter::handle_cal_vsg(InstContext& ctx,
                                const ScpiCommand& cmd,
                                std::optional<std::string>& out) {
    if (match(cmd, 2, "LOSS")) return handle_cal_vsg_loss(ctx, cmd, out);
    if (match_leaf(cmd, 2, "CW")) return handle_cal_vsg_cw(ctx, cmd, out);
    if (match_leaf(cmd, 2, "MEASure")) return handle_cal_vsg_measure(ctx, cmd, out);
    if (match_leaf(cmd, 2, "POINt") && !cmd.is_query) return handle_cal_vsg_point(ctx, cmd, false);
    if (match_leaf(cmd, 2, "OFFSet") && !cmd.is_query) return handle_cal_vsg_point(ctx, cmd, true);
    return false;
}

} // namespace astrolabe::scpi
