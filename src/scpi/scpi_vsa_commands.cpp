#include "scpi_internal.hpp"

#include <astrolabe/core/string_utils.hpp>
#include <astrolabe/scpi/scpi_router.hpp>

#include <algorithm>
#include <sstream>

namespace astrolabe::scpi {

using detail::fmt_double;
using detail::match;

bool ScpiRouter::handle_vsa(InstContext& ctx,
                            const ScpiCommand& cmd,
                            std::optional<std::string>& out) {
    if (!match(cmd, 0, "VSA")) {
        return false;
    }
    if (match(cmd, 1, "FREQuency")) {
        if (cmd.is_query) { out = fmt_double(get_vsa_config(ctx).center_freq_hz, 2); return true; }
        if (cmd.args.empty()) { push_error(ctx, -109, "Missing frequency"); return true; }
        auto v = parse_double(cmd.args[0]);
        if (!v) { push_error(ctx, -104, v.error().message); return true; }
        if (*v <= 0.0) { push_error(ctx, -222, "VSA:FREQ must be > 0"); return true; }
        VsaConfigPatch p;
        p.center_freq_hz = *v;
        patch_vsa_config(ctx, p);
        return true;
    }
    if (match(cmd, 1, "SRATe")) {
        if (cmd.is_query) { out = fmt_double(get_vsa_config(ctx).sample_rate_hz, 2); return true; }
        if (cmd.args.empty()) { push_error(ctx, -109, "Missing sample rate"); return true; }
        auto v = parse_double(cmd.args[0]);
        if (!v) { push_error(ctx, -104, v.error().message); return true; }
        if (*v <= 0.0) { push_error(ctx, -222, "VSA:SRAT must be > 0"); return true; }
        VsaConfigPatch p;
        p.sample_rate_hz = *v;
        patch_vsa_config(ctx, p);
        return true;
    }
    if (match(cmd, 1, "BANDwidth") || match(cmd, 1, "BW")) {
        if (cmd.is_query) { out = fmt_double(get_vsa_config(ctx).bandwidth_hz, 2); return true; }
        if (cmd.args.empty()) { push_error(ctx, -109, "Missing bandwidth"); return true; }
        auto v = parse_double(cmd.args[0]);
        if (!v) { push_error(ctx, -104, v.error().message); return true; }
        if (*v <= 0.0) { push_error(ctx, -222, "VSA:BW must be > 0"); return true; }
        VsaConfigPatch p;
        p.bandwidth_hz = *v;
        patch_vsa_config(ctx, p);
        return true;
    }
    if (match(cmd, 1, "REFLevel")) {
        if (cmd.is_query) { out = fmt_double(get_vsa_config(ctx).ref_level_dbm, 3); return true; }
        if (cmd.args.empty()) { push_error(ctx, -109, "Missing ref level"); return true; }
        auto v = parse_double(cmd.args[0]);
        if (!v) { push_error(ctx, -104, v.error().message); return true; }
        VsaConfigPatch p;
        p.ref_level_dbm = *v;
        patch_vsa_config(ctx, p);
        return true;
    }
    if (match(cmd, 1, "GAIN")) {
        if (match(cmd, 2, "EFFective") && cmd.is_query) {
            const auto cfg = get_vsa_config(ctx);
            const double eff_g = cfg.hw_gain_override_db
                                     ? *cfg.hw_gain_override_db
                                     : engine_.device().nominal_rx_gain_db(cfg.ref_level_dbm);
            out = fmt_double(eff_g, 2);
            return true;
        }
        if (cmd.header_nodes.size() == 2) {
            if (cmd.is_query) {
                const auto cfg = get_vsa_config(ctx);
                out = cfg.hw_gain_override_db ? fmt_double(*cfg.hw_gain_override_db, 2) : "AUTO";
                return true;
            }
            if (cmd.args.empty()) {
                push_error(ctx, -109, "VSA:GAIN requires <gain_db> or AUTO|OFF");
                return true;
            }
            const std::string m = to_upper(trim(cmd.args[0]));
            if (m == "AUTO" || m == "OFF") {
                VsaConfigPatch p;
                p.clear_hw_gain_override = true;
                patch_vsa_config(ctx, p);
                return true;
            }
            auto v = parse_double(cmd.args[0]);
            if (!v) {
                push_error(ctx, -104, v.error().message);
                return true;
            }
            const auto& caps = engine_.device().capabilities();
            if (*v < caps.rx_min_gain_db || *v > caps.rx_max_gain_db) {
                push_error(ctx, -222, "VSA:GAIN outside hardware RX gain range");
                return true;
            }
            VsaConfigPatch p;
            p.hw_gain_override_db = *v;
            patch_vsa_config(ctx, p);
            return true;
        }
    }
    if (match(cmd, 1, "TIME") || (match(cmd, 1, "CAPTure") && match(cmd, 2, "TIME"))) {
        if (cmd.is_query) { out = fmt_double(get_vsa_config(ctx).capture_time_s, 6); return true; }
        if (cmd.args.empty()) { push_error(ctx, -109, "Missing capture time"); return true; }
        auto v = parse_double(cmd.args[0]);
        if (!v) { push_error(ctx, -104, v.error().message); return true; }
        if (*v <= 0.0) { push_error(ctx, -222, "VSA:TIME must be > 0"); return true; }
        VsaConfigPatch p;
        p.capture_time_s = *v;
        patch_vsa_config(ctx, p);
        return true;
    }
    if (match(cmd, 1, "COUNt") || (match(cmd, 1, "CAPTure") && match(cmd, 2, "COUNt"))) {
        if (cmd.is_query) { out = std::to_string(get_vsa_config(ctx).capture_count); return true; }
        if (cmd.args.empty()) { push_error(ctx, -109, "Missing capture count"); return true; }
        auto v = parse_size(cmd.args[0]);
        if (!v) { push_error(ctx, -104, v.error().message); return true; }
        if (*v == 0 || *v > 1024) {
            push_error(ctx, -222, "VSA:COUN must be in [1, 1024]");
            return true;
        }
        VsaConfigPatch p;
        p.capture_count = *v;
        patch_vsa_config(ctx, p);
        return true;
    }
    if (match(cmd, 1, "CHANnels")) {
        if (cmd.is_query) {
            const auto cfg = get_vsa_config(ctx);
            std::ostringstream oss;
            for (std::size_t i = 0; i < cfg.channels.size(); ++i) {
                if (i > 0) oss << ',';
                oss << cfg.channels[i];
            }
            out = oss.str();
            return true;
        }
        if (cmd.args.empty()) { push_error(ctx, -109, "Missing channel list"); return true; }
        std::vector<std::size_t> chs;
        chs.reserve(cmd.args.size());
        for (const auto& a : cmd.args) {
            auto ch = parse_size(a);
            if (!ch) { push_error(ctx, -104, ch.error().message); return true; }
            chs.push_back(*ch);
        }
        auto mapped = resolve_inst_channels(ctx, chs, false);
        if (!mapped) {
            push_error(ctx, -222, mapped.error().message);
            return true;
        }
        VsaConfigPatch p;
        p.channels = std::move(*mapped);
        patch_vsa_config(ctx, p);
        return true;
    }
    if (match(cmd, 1, "LOSS")) {
        if (match(cmd, 2, "EFFective") && cmd.is_query) {
            const auto cfg = get_vsa_config(ctx);
            const std::size_t n = std::max<std::size_t>(1, cfg.channels.size());
            std::ostringstream oss;
            for (std::size_t i = 0; i < n; ++i) {
                if (i > 0) oss << ',';
                oss << fmt_double(engine_.effective_vsa_loss_db_for(cfg, i), 4);
            }
            out = oss.str();
            return true;
        }
        if (cmd.header_nodes.size() == 2) {
            if (cmd.is_query) {
                const auto cfg = get_vsa_config(ctx);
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
                           "VSA:LOSS requires <loss_db>[,<ch1_db>,...] or AUTO|TABLE|OFF");
                return true;
            }
            if (cmd.args.size() == 1) {
                const std::string mode = to_upper(trim(cmd.args[0]));
                if (mode == "AUTO" || mode == "TABLE" || mode == "TABL" || mode == "OFF") {
                    VsaConfigPatch p;
                    p.clear_path_loss_override = true;
                    patch_vsa_config(ctx, p);
                    return true;
                }
                auto v = parse_double(cmd.args[0]);
                if (!v) {
                    push_error(ctx, -104, v.error().message);
                    return true;
                }
                VsaConfigPatch p;
                p.path_loss_override_db = *v;
                patch_vsa_config(ctx, p);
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
            VsaConfigPatch p;
            p.channel_loss_override_db = std::move(ch_ov);
            patch_vsa_config(ctx, p);
            return true;
        }
    }
    if (match(cmd, 1, "TRIGger")) {
        if (cmd.header_nodes.size() == 2 || match(cmd, 2, "SOURce")) {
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
            const std::string s = to_upper(trim(cmd.args[0]));
            TriggerSource ts = TriggerSource::Immediate;
            if (s == "IMM" || s == "IMMEDIATE" || s == "FREE") {
                ts = TriggerSource::Immediate;
            } else if (s == "RFB" || s == "RFBURST" || s == "RF_BURST" || s == "BURST") {
                ts = TriggerSource::RfBurst;
            } else if (s == "EXT" || s == "EXTERNAL") {
                ts = TriggerSource::External;
            } else {
                push_error(ctx, -108, "Unknown trigger source: " + cmd.args[0]);
                return true;
            }
            VsaConfigPatch p;
            p.trigger_source = ts;
            patch_vsa_config(ctx, p);
            return true;
        }
        if (match(cmd, 2, "LEVel")) {
            if (cmd.is_query) {
                out = fmt_double(get_vsa_config(ctx).trigger_level_dbm, 3);
                return true;
            }
            if (cmd.args.empty()) {
                push_error(ctx, -109, "VSA:TRIG:LEV requires <level_dbm>");
                return true;
            }
            auto v = parse_double(cmd.args[0]);
            if (!v) {
                push_error(ctx, -104, v.error().message);
                return true;
            }
            VsaConfigPatch p;
            p.trigger_level_dbm = *v;
            patch_vsa_config(ctx, p);
            return true;
        }
    }
    if (match(cmd, 1, "MASK") && match(cmd, 2, "AGAIn")) {
        if (cmd.is_query) {
            out = get_vsa_config(ctx).mask_auto_gain ? "1" : "0";
            return true;
        }
        if (cmd.args.empty()) {
            push_error(ctx, -109, "VSA:MASK:AGAI requires ON|OFF|1|0");
            return true;
        }
        const auto en = detail::parse_scpi_bool(cmd.args[0]);
        if (!en) {
            push_error(ctx, -108, "Invalid boolean for VSA:MASK:AGAI: " + cmd.args[0]);
            return true;
        }
        VsaConfigPatch p;
        p.mask_auto_gain = *en;
        patch_vsa_config(ctx, p);
        return true;
    }
    if (match(cmd, 1, "MASK") && match(cmd, 2, "STITch")) {
        if (cmd.is_query) {
            out = (get_vsa_config(ctx).stitch_mode == StitchMode::Auto) ? "AUTO" : "OFF";
            return true;
        }
        if (cmd.args.empty()) { push_error(ctx, -109, "Missing stitch mode"); return true; }
        const std::string mode = to_upper(trim(cmd.args[0]));
        StitchMode sm = StitchMode::Auto;
        if (mode == "OFF" || mode == "0") {
            sm = StitchMode::Off;
        } else if (mode == "AUTO" || mode == "ON" || mode == "1") {
            sm = StitchMode::Auto;
        } else {
            push_error(ctx, -108, "Invalid stitch mode: " + cmd.args[0]);
            return true;
        }
        VsaConfigPatch p;
        p.stitch_mode = sm;
        patch_vsa_config(ctx, p);
        return true;
    }
    if (match(cmd, 1, "SPECtrum") && match(cmd, 2, "STITch")) {
        const auto cfg = get_vsa_config(ctx);
        double span_hz = cfg.bandwidth_hz;
        double rbw_hz = 100e3;
        std::optional<double> loss_ov;
        std::size_t pos_idx = 0;
        for (const auto& a : cmd.args) {
            const auto eq = a.find('=');
            if (eq != std::string::npos) {
                const std::string k = to_upper(trim(a.substr(0, eq)));
                if (k == "LOSS_DB" || k == "VSA_LOSS_DB" || k == "LOSS") {
                    auto l = parse_double(a.substr(eq + 1));
                    if (!l) {
                        push_error(ctx, -104, l.error().message);
                        if (cmd.is_query) out = "ERROR";
                        return true;
                    }
                    loss_ov = *l;
                }
                continue;
            }
            auto num = parse_double(a);
            if (!num) {
                push_error(ctx, -104, num.error().message);
                if (cmd.is_query) out = "ERROR";
                return true;
            }
            if (pos_idx == 0) {
                span_hz = *num;
            } else if (pos_idx == 1) {
                rbw_hz = *num;
            }
            ++pos_idx;
        }
        auto spec_res = engine_.capture_stitched_spectrum_with_config(
            cfg, cfg.center_freq_hz, span_hz, rbw_hz, loss_ov);
        if (!spec_res) {
            push_error(ctx, -200, spec_res.error().message);
            if (cmd.is_query) out = "ERROR";
            return true;
        }
        const auto peak_it =
            std::max_element(spec_res->power_dbm.begin(), spec_res->power_dbm.end());
        const float peak_dbm = (peak_it != spec_res->power_dbm.end()) ? *peak_it : -200.0f;
        const std::size_t n_bins = spec_res->power_dbm.size();
        const std::size_t n_segs = spec_res->stitched_segments;
        {
            std::lock_guard<std::mutex> lock(ctx.state_mu);
            ctx.last_spectrum = std::move(*spec_res);
        }
        notify_change("spectrum", ctx.inst_id);
        if (cmd.is_query) {
            out = std::to_string(n_segs) + "," + std::to_string(n_bins) + "," +
                  fmt_double(peak_dbm, 3);
        }
        return true;
    }
    return false;
}

} // namespace astrolabe::scpi
