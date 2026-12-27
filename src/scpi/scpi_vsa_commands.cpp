#include "scpi_internal.hpp"
#include "scpi_router_context.hpp"

#include <astrolabe/core/string_utils.hpp>
#include <astrolabe/scpi/scpi_router.hpp>

#include <algorithm>
#include <array>
#include <cstddef>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace astrolabe::scpi {

using detail::fmt_double;
using detail::is_auto_loss_mode;
using detail::match;
using detail::match_leaf;

namespace {

template <typename FieldPtr, typename Val>
[[nodiscard]] VsaConfigPatch make_vsa_patch(FieldPtr field, Val&& val) {
    VsaConfigPatch p;
    p.*field = std::forward<Val>(val);
    return p;
}

[[nodiscard]] std::string format_loss_override_query(
    const std::optional<double>& scalar_loss_db,
    const std::vector<std::optional<double>>& chan_loss_db) {
    if (chan_loss_db.empty()) return scalar_loss_db ? fmt_double(*scalar_loss_db, 4) : "AUTO";
    std::string out;
    for (std::size_t i = 0; i < chan_loss_db.size(); ++i) {
        if (i > 0) out.push_back(',');
        out.append(chan_loss_db[i] ? fmt_double(*chan_loss_db[i], 4) : "AUTO");
    }
    return out;
}

[[nodiscard]] int parse_vsa_loss_override_patch(const std::vector<std::string>& args,
                                                VsaConfigPatch& patch_out,
                                                std::string& err_msg_out) {
    if (args.size() == 1 && is_auto_loss_mode(args[0])) {
        patch_out.clear_path_loss_override = true;
        return 0;
    }
    std::vector<std::optional<double>> ch_ov_db;
    ch_ov_db.reserve(args.size());
    for (const auto& a : args) {
        if (is_auto_loss_mode(a)) {
            ch_ov_db.emplace_back(std::nullopt);
        } else if (const auto loss_db = detail::parse_scpi_db(a)) {
            ch_ov_db.emplace_back(*loss_db);
        } else {
            err_msg_out = loss_db.error_msg;
            return loss_db.scpi_error;
        }
    }
    if (args.size() == 1) patch_out.path_loss_override_db = *ch_ov_db[0];
    else patch_out.channel_loss_override_db = std::move(ch_ov_db);
    return 0;
}

[[nodiscard]] std::optional<TriggerSource> lookup_trigger_source(std::string_view raw) {
    const std::string s = to_upper(trim(raw));
    constexpr std::array<std::pair<std::string_view, TriggerSource>, 9> kTriggerMap{{
        {"IMM", TriggerSource::Immediate},
        {"IMMEDIATE", TriggerSource::Immediate},
        {"FREE", TriggerSource::Immediate},
        {"RFB", TriggerSource::RfBurst},
        {"RFBURST", TriggerSource::RfBurst},
        {"RF_BURST", TriggerSource::RfBurst},
        {"BURST", TriggerSource::RfBurst},
        {"EXT", TriggerSource::External},
        {"EXTERNAL", TriggerSource::External},
    }};
    for (const auto& [tok, src] : kTriggerMap) {
        if (s == tok) return src;
    }
    return std::nullopt;
}

[[nodiscard]] int parse_spec_stitch_kv_token(std::string_view tok,
                                             double& span_hz,
                                             double& rbw_hz,
                                             std::optional<double>& loss_ov_db,
                                             std::string& err_msg_out) {
    auto fail = [&](int code, std::string msg) {
        err_msg_out = std::move(msg);
        return code;
    };
    const std::size_t eq = tok.find('=');
    if (eq == std::string_view::npos) return fail(-108, "Malformed key=value token in VSA:SPEC:STIT");
    const std::string key = to_upper(trim(tok.substr(0, eq)));
    const std::string_view val = trim_view(tok.substr(eq + 1));
    if (key == "SPAN_HZ" || key == "SPAN" || key == "TOTAL_SPAN_HZ" || key == "RBW_HZ" ||
        key == "RBW") {
        const auto parsed_hz = detail::parse_scpi_freq_hz(val);
        if (!parsed_hz) return fail(parsed_hz.scpi_error, parsed_hz.error_msg);
        if (*parsed_hz <= 0.0) return fail(-222, "span_hz/rbw_hz in VSA:SPEC:STIT must be > 0");
        ((key == "RBW_HZ" || key == "RBW") ? rbw_hz : span_hz) = *parsed_hz;
        return 0;
    }
    if (key == "LOSS_DB" || key == "VSA_LOSS_DB" || key == "EXT_LOSS_DB" || key == "LOSS") {
        if (is_auto_loss_mode(val)) {
            loss_ov_db.reset();
            return 0;
        }
        const auto parsed_db = detail::parse_scpi_db(val);
        if (!parsed_db) return fail(parsed_db.scpi_error, parsed_db.error_msg);
        loss_ov_db = *parsed_db;
        return 0;
    }
    return fail(-108, "Unrecognized parameter key in VSA:SPEC:STIT: " + key);
}

[[nodiscard]] int parse_spec_stitch_args(const std::vector<std::string>& args,
                                         double& span_hz,
                                         double& rbw_hz,
                                         std::optional<double>& loss_ov_db,
                                         std::string& err_msg_out) {
    std::size_t pos_idx = 0;
    for (const auto& arg : args) {
        if (arg.find('=') != std::string::npos) {
            for (std::size_t pos = 0; pos <= arg.size();) {
                const std::size_t semi = arg.find(';', pos);
                const std::string_view tok = trim_view(
                    (semi == std::string::npos) ? std::string_view(arg).substr(pos)
                                                : std::string_view(arg).substr(pos, semi - pos));
                if (!tok.empty()) {
                    if (const int rc = parse_spec_stitch_kv_token(tok, span_hz, rbw_hz, loss_ov_db,
                                                                  err_msg_out);
                        rc != 0) {
                        return rc;
                    }
                }
                if (semi == std::string::npos) break;
                pos = semi + 1;
            }
            continue;
        }
        if (pos_idx == 2 && is_auto_loss_mode(arg)) {
            loss_ov_db.reset();
            ++pos_idx;
            continue;
        }
        if (pos_idx >= 3) {
            err_msg_out = "Too many positional arguments for VSA:SPEC:STIT";
            return -108;
        }
        const auto num =
            (pos_idx < 2) ? detail::parse_scpi_freq_hz(arg) : detail::parse_scpi_db(arg);
        if (!num) {
            err_msg_out = num.error_msg;
            return num.scpi_error;
        }
        if (pos_idx < 2 && *num <= 0.0) {
            err_msg_out = "VSA:SPEC:STIT span/rbw must be > 0";
            return -222;
        }
        if (pos_idx == 0) span_hz = *num;
        else if (pos_idx == 1) rbw_hz = *num;
        else loss_ov_db = *num;
        ++pos_idx;
    }
    return 0;
}

struct VsaPositiveScalarField {
    double cur_val;
    double min_val;
    double max_val;
    const char* missing_msg;
    const char* range_msg;
    std::optional<double> VsaConfigPatch::* patch_field;
};

[[nodiscard]] std::optional<VsaPositiveScalarField> match_vsa_positive_scalar(
    const ScpiCommand& cmd,
    const VsaConfig& cur_cfg,
    const HardwareCapabilities& caps) noexcept {
    if (match_leaf(cmd, 1, "FREQuency") ||
        (match(cmd, 1, "FREQuency") && match_leaf(cmd, 2, "CENTer"))) {
        return VsaPositiveScalarField{cur_cfg.center_freq_hz, caps.min_freq_hz, caps.max_freq_hz,
                                      "Missing frequency",
                                      "VSA:FREQ outside hardware frequency range",
                                      &VsaConfigPatch::center_freq_hz};
    }
    if (match_leaf(cmd, 1, "SRATe")) {
        return VsaPositiveScalarField{cur_cfg.sample_rate_hz, 1.0e3, caps.max_sample_rate_hz,
                                      "Missing sample rate",
                                      "VSA:SRAT outside hardware sample rate range",
                                      &VsaConfigPatch::sample_rate_hz};
    }
    if (match_leaf(cmd, 1, "BANDwidth") || match_leaf(cmd, 1, "BW")) {
        return VsaPositiveScalarField{cur_cfg.bandwidth_hz, 1.0, caps.max_instantaneous_bw_hz,
                                      "Missing bandwidth",
                                      "VSA:BW outside hardware instantaneous bandwidth range",
                                      &VsaConfigPatch::bandwidth_hz};
    }
    return std::nullopt;
}

} // namespace

bool ScpiRouter::handle_vsa_basic_rf(InstContext& ctx,
                                     const ScpiCommand& cmd,
                                     std::optional<std::string>& out) {
    const VsaConfig cur_cfg = get_vsa_config(ctx);
    if (const auto spec =
            match_vsa_positive_scalar(cmd, cur_cfg, engine_.device().capabilities())) {
        if (reject_extra_args(ctx, cmd, cmd.is_query ? 0u : 1u, &out)) return true;
        if (cmd.is_query) {
            out = fmt_double(spec->cur_val, 2);
            return true;
        }
        if (cmd.args.empty()) push_error(ctx, -109, spec->missing_msg);
        else if (const auto v = detail::parse_scpi_freq_hz(cmd.args[0]); !v) {
            push_error(ctx, v.scpi_error, v.error_msg);
        } else if (*v <= 0.0 || *v < spec->min_val || *v > spec->max_val) {
            push_error(ctx, -222, spec->range_msg);
        } else {
            patch_vsa_config(ctx, make_vsa_patch(spec->patch_field, *v));
        }
        return true;
    }

    if (!match_leaf(cmd, 1, "REFLevel")) return false;
    if (reject_extra_args(ctx, cmd, cmd.is_query ? 0u : 1u, &out)) return true;
    if (cmd.is_query) out = fmt_double(cur_cfg.ref_level_dbm, 3);
    else if (cmd.args.empty()) push_error(ctx, -109, "Missing ref level");
    else if (const auto ref_dbm = detail::parse_scpi_dbm(cmd.args[0]); !ref_dbm) {
        push_error(ctx, ref_dbm.scpi_error, ref_dbm.error_msg);
    } else {
        patch_vsa_config(ctx, make_vsa_patch(&VsaConfigPatch::ref_level_dbm, *ref_dbm));
    }
    return true;
}

bool ScpiRouter::handle_vsa_gain(InstContext& ctx,
                                 const ScpiCommand& cmd,
                                 std::optional<std::string>& out) {
    if (match_leaf(cmd, 2, "EFFective") && cmd.is_query) {
        if (reject_extra_args(ctx, cmd, 0u, &out)) return true;
        const auto cfg = get_vsa_config(ctx);
        const double eff_gain_db = cfg.hw_gain_override_db
                                       ? *cfg.hw_gain_override_db
                                       : engine_.device().nominal_rx_gain_db(cfg.ref_level_dbm);
        out = fmt_double(eff_gain_db, 2);
        return true;
    }
    if (!match_leaf(cmd, 1, "GAIN")) return false;
    if (reject_extra_args(ctx, cmd, cmd.is_query ? 0u : 1u, &out)) return true;
    if (cmd.is_query) {
        const auto cfg = get_vsa_config(ctx);
        out = cfg.hw_gain_override_db ? fmt_double(*cfg.hw_gain_override_db, 2) : "AUTO";
        return true;
    }
    if (cmd.args.empty()) {
        push_error(ctx, -109, "VSA:GAIN requires <gain_db> or AUTO|OFF");
        return true;
    }
    const std::string mode = to_upper(trim(cmd.args[0]));
    if (mode == "AUTO" || mode == "OFF") {
        patch_vsa_config(ctx, make_vsa_patch(&VsaConfigPatch::clear_hw_gain_override, true));
        return true;
    }
    const auto gain_db = detail::parse_scpi_db(cmd.args[0]);
    const auto& caps = engine_.device().capabilities();
    if (!gain_db) push_error(ctx, gain_db.scpi_error, gain_db.error_msg);
    else if (*gain_db < caps.rx_min_gain_db || *gain_db > caps.rx_max_gain_db) {
        push_error(ctx, -222, "VSA:GAIN outside hardware RX gain range");
    } else {
        patch_vsa_config(ctx, make_vsa_patch(&VsaConfigPatch::hw_gain_override_db, *gain_db));
    }
    return true;
}

bool ScpiRouter::handle_vsa_capture(InstContext& ctx,
                                    const ScpiCommand& cmd,
                                    std::optional<std::string>& out) {
    if (match_leaf(cmd, 1, "TIME") || (match(cmd, 1, "CAPTure") && match_leaf(cmd, 2, "TIME"))) {
        if (reject_extra_args(ctx, cmd, cmd.is_query ? 0u : 1u, &out)) return true;
        if (cmd.is_query) out = fmt_double(get_vsa_config(ctx).capture_time_s, 6);
        else if (cmd.args.empty()) push_error(ctx, -109, "Missing capture time");
        else if (const auto time_s = detail::parse_scpi_time_s(cmd.args[0]); !time_s) {
            push_error(ctx, time_s.scpi_error, time_s.error_msg);
        } else if (*time_s <= 0.0 || *time_s > 1.0) {
            push_error(ctx, -222, "VSA:TIME must be in (0, 1.0] s");
        } else {
            patch_vsa_config(ctx, make_vsa_patch(&VsaConfigPatch::capture_time_s, *time_s));
        }
        return true;
    }
    if (match_leaf(cmd, 1, "COUNt") || (match(cmd, 1, "CAPTure") && match_leaf(cmd, 2, "COUNt"))) {
        if (reject_extra_args(ctx, cmd, cmd.is_query ? 0u : 1u, &out)) return true;
        if (cmd.is_query) out = std::to_string(get_vsa_config(ctx).capture_count);
        else if (cmd.args.empty()) push_error(ctx, -109, "Missing capture count");
        else if (const auto count = detail::parse_scpi_int(cmd.args[0]); !count) {
            push_error(ctx, count.scpi_error, count.error_msg);
        } else if (*count < 1 || *count > 1024) {
            push_error(ctx, -222, "VSA:COUN must be in [1, 1024]");
        } else {
            patch_vsa_config(
                ctx, make_vsa_patch(&VsaConfigPatch::capture_count, static_cast<std::size_t>(*count)));
        }
        return true;
    }
    return false;
}

bool ScpiRouter::handle_vsa_channels(InstContext& ctx,
                                     const ScpiCommand& cmd,
                                     std::optional<std::string>& out) {
    if (cmd.is_query) {
        if (reject_extra_args(ctx, cmd, 0u, &out)) return true;
        const auto cfg = get_vsa_config(ctx);
        std::string joined;
        for (std::size_t i = 0; i < cfg.channels.size(); ++i) {
            if (i > 0) joined.push_back(',');
            joined.append(std::to_string(cfg.channels[i]));
        }
        out = std::move(joined);
        return true;
    }
    if (cmd.args.empty()) {
        push_error(ctx, -109, "Missing channel list");
        return true;
    }
    std::vector<std::size_t> chs;
    chs.reserve(cmd.args.size());
    for (const auto& a : cmd.args) {
        const auto ch = detail::parse_scpi_int(a);
        if (!ch || *ch < 0) {
            push_error(ctx, !ch ? ch.scpi_error : -222,
                       !ch ? ch.error_msg : "Channel index must be >= 0");
            return true;
        }
        chs.push_back(static_cast<std::size_t>(*ch));
    }
    if (auto mapped = resolve_inst_channels(ctx, chs, false); !mapped) {
        push_error(ctx, -222, mapped.error().message);
    } else {
        patch_vsa_config(ctx, make_vsa_patch(&VsaConfigPatch::channels, std::move(*mapped)));
    }
    return true;
}

bool ScpiRouter::handle_vsa_loss(InstContext& ctx,
                                 const ScpiCommand& cmd,
                                 std::optional<std::string>& out) {
    if (match_leaf(cmd, 2, "EFFective") && cmd.is_query) {
        if (reject_extra_args(ctx, cmd, 0u, &out)) return true;
        const auto cfg = get_vsa_config(ctx);
        const std::size_t n = std::max<std::size_t>(1, cfg.channels.size());
        std::string joined;
        for (std::size_t i = 0; i < n; ++i) {
            if (i > 0) joined.push_back(',');
            joined.append(fmt_double(engine_.effective_vsa_loss_db_for(cfg, i), 4));
        }
        out = std::move(joined);
        return true;
    }
    if (!match_leaf(cmd, 1, "LOSS")) return false;
    if (cmd.is_query) {
        if (reject_extra_args(ctx, cmd, 0u, &out)) return true;
        const auto cfg = get_vsa_config(ctx);
        out = format_loss_override_query(cfg.path_loss_override_db, cfg.channel_loss_override_db);
        return true;
    }
    if (cmd.args.empty()) {
        push_error(ctx, -109, "VSA:LOSS requires <loss_db>[,<ch1_db>,...] or AUTO|TABLE|OFF");
        return true;
    }
    VsaConfigPatch p;
    std::string err_msg;
    if (const int rc = parse_vsa_loss_override_patch(cmd.args, p, err_msg); rc != 0) {
        push_error(ctx, rc, err_msg);
    } else {
        patch_vsa_config(ctx, p);
    }
    return true;
}

bool ScpiRouter::handle_vsa_trigger(InstContext& ctx,
                                    const ScpiCommand& cmd,
                                    std::optional<std::string>& out) {
    if (match_leaf(cmd, 1, "TRIGger") || match_leaf(cmd, 2, "SOURce")) {
        if (reject_extra_args(ctx, cmd, cmd.is_query ? 0u : 1u, &out)) return true;
        if (cmd.is_query) {
            const auto ts = get_vsa_config(ctx).trigger_source;
            out = (ts == TriggerSource::RfBurst)
                      ? "RF_BURST"
                      : ((ts == TriggerSource::External) ? "EXTERNAL" : "IMMEDIATE");
            return true;
        }
        if (cmd.args.empty()) {
            push_error(ctx, -109, "VSA:TRIG:SOUR requires IMMEDIATE|RF_BURST|EXTERNAL");
            return true;
        }
        if (const auto ts = lookup_trigger_source(cmd.args[0])) {
            patch_vsa_config(ctx, make_vsa_patch(&VsaConfigPatch::trigger_source, *ts));
        } else {
            push_error(ctx, -224, "Unknown trigger source: " + cmd.args[0]);
        }
        return true;
    }
    if (!match_leaf(cmd, 2, "LEVel")) return false;
    if (reject_extra_args(ctx, cmd, cmd.is_query ? 0u : 1u, &out)) return true;
    if (cmd.is_query) out = fmt_double(get_vsa_config(ctx).trigger_level_dbm, 3);
    else if (cmd.args.empty()) push_error(ctx, -109, "VSA:TRIG:LEV requires <level_dbm>");
    else if (const auto level_dbm = detail::parse_scpi_dbm(cmd.args[0]); !level_dbm) {
        push_error(ctx, level_dbm.scpi_error, level_dbm.error_msg);
    } else {
        patch_vsa_config(ctx, make_vsa_patch(&VsaConfigPatch::trigger_level_dbm, *level_dbm));
    }
    return true;
}

bool ScpiRouter::handle_vsa_mask(InstContext& ctx,
                                 const ScpiCommand& cmd,
                                 std::optional<std::string>& out) {
    if (match_leaf(cmd, 2, "AGAIn")) {
        if (reject_extra_args(ctx, cmd, cmd.is_query ? 0u : 1u, &out)) return true;
        if (cmd.is_query) out = get_vsa_config(ctx).mask_auto_gain ? "1" : "0";
        else if (cmd.args.empty()) push_error(ctx, -109, "VSA:MASK:AGAI requires ON|OFF|1|0");
        else if (const auto en = detail::parse_scpi_bool(cmd.args[0]); !en) {
            push_error(ctx, -224, "Invalid boolean for VSA:MASK:AGAI: " + cmd.args[0]);
        } else {
            patch_vsa_config(ctx, make_vsa_patch(&VsaConfigPatch::mask_auto_gain, *en));
        }
        return true;
    }
    if (!match_leaf(cmd, 2, "STITch")) return false;
    if (reject_extra_args(ctx, cmd, cmd.is_query ? 0u : 1u, &out)) return true;
    if (cmd.is_query) {
        out = (get_vsa_config(ctx).stitch_mode == StitchMode::Auto) ? "AUTO" : "OFF";
    } else if (cmd.args.empty()) {
        push_error(ctx, -109, "Missing stitch mode");
    } else if (const std::string m = to_upper(trim(cmd.args[0]));
               m == "OFF" || m == "0" || m == "AUTO" || m == "ON" || m == "1") {
        const auto sm = (m == "OFF" || m == "0") ? StitchMode::Off : StitchMode::Auto;
        patch_vsa_config(ctx, make_vsa_patch(&VsaConfigPatch::stitch_mode, sm));
    } else {
        push_error(ctx, -224, "Invalid stitch mode: " + cmd.args[0]);
    }
    return true;
}

bool ScpiRouter::handle_vsa_spec_stitch(InstContext& ctx,
                                        const ScpiCommand& cmd,
                                        std::optional<std::string>& out) {
    double span_hz = get_vsa_config(ctx).bandwidth_hz;
    double rbw_hz = 100e3;
    std::optional<double> loss_ov_db;
    std::string err_msg;
    if (const int rc = parse_spec_stitch_args(cmd.args, span_hz, rbw_hz, loss_ov_db, err_msg);
        rc != 0) {
        push_error(ctx, rc, err_msg);
        if (cmd.is_query) out = "ERROR";
        return true;
    }
    auto spec_res = capture_inst_stitched_spectrum(ctx.inst_id, span_hz, rbw_hz, loss_ov_db);
    if (!spec_res) {
        if (cmd.is_query) out = "ERROR";
        return true;
    }
    if (cmd.is_query) {
        const auto peak_it =
            std::max_element(spec_res->power_dbm.begin(), spec_res->power_dbm.end());
        const float peak_dbm = (peak_it != spec_res->power_dbm.end()) ? *peak_it : -200.0f;
        out = std::to_string(spec_res->stitched_segments) + "," +
              std::to_string(spec_res->power_dbm.size()) + "," + fmt_double(peak_dbm, 3);
    }
    return true;
}

bool ScpiRouter::handle_vsa(InstContext& ctx,
                            const ScpiCommand& cmd,
                            std::optional<std::string>& out) {
    if (!match(cmd, 0, "VSA")) return false;
    if (handle_vsa_basic_rf(ctx, cmd, out) || handle_vsa_capture(ctx, cmd, out)) return true;
    if (match_leaf(cmd, 1, "CHANnels")) return handle_vsa_channels(ctx, cmd, out);
    if (match(cmd, 1, "GAIN")) return handle_vsa_gain(ctx, cmd, out);
    if (match(cmd, 1, "LOSS")) return handle_vsa_loss(ctx, cmd, out);
    if (match(cmd, 1, "TRIGger")) return handle_vsa_trigger(ctx, cmd, out);
    if (match(cmd, 1, "MASK")) return handle_vsa_mask(ctx, cmd, out);
    if (match(cmd, 1, "SPECtrum") && match_leaf(cmd, 2, "STITch")) {
        return handle_vsa_spec_stitch(ctx, cmd, out);
    }
    return false;
}

} // namespace astrolabe::scpi
