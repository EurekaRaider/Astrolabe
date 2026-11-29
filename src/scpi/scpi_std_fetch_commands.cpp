#include "scpi_internal.hpp"

#include <astrolabe/core/string_utils.hpp>
#include <astrolabe/scpi/scpi_router.hpp>

#include <sstream>

namespace astrolabe::scpi {

using detail::fmt_double;
using detail::match;

bool ScpiRouter::handle_standard(InstContext& ctx,
                                 const ScpiCommand& cmd,
                                 std::optional<std::string>& out) {
    if (cmd.header_nodes.size() < 2 || !engine_.standards().find_by_prefix(cmd.header_nodes[0])) {
        return false;
    }
    const std::string std_key = to_upper(cmd.header_nodes[0]);
    if (match(cmd, 1, "STANdard") || match(cmd, 1, "MODE")) {
        if (cmd.is_query) {
            std::lock_guard<std::mutex> lock(ctx.state_mu);
            const auto sp_it = ctx.standard_params.find(std_key);
            if (sp_it != ctx.standard_params.end()) {
                const auto it = sp_it->second.find("mode");
                out = (it != sp_it->second.end()) ? it->second : "AUTO";
            } else {
                out = "AUTO";
            }
            return true;
        }
        if (cmd.args.empty()) {
            push_error(ctx, -109, std_key + ":MODE requires a mode name");
            return true;
        }
        std::lock_guard<std::mutex> lock(ctx.state_mu);
        ctx.standard_params[std_key]["mode"] = cmd.args[0];
        return true;
    }
    if (match(cmd, 1, "CONFig")) {
        if (cmd.is_query) {
            ParameterMap pm_copy;
            {
                std::lock_guard<std::mutex> lock(ctx.state_mu);
                if (const auto sp_it = ctx.standard_params.find(std_key);
                    sp_it != ctx.standard_params.end()) {
                    pm_copy = sp_it->second;
                }
            }
            std::ostringstream oss;
            bool first = true;
            for (const auto& [k, v] : pm_copy) {
                if (!first) oss << ';';
                first = false;
                oss << k << '=' << v;
            }
            out = oss.str();
            return true;
        }
        if (cmd.args.empty()) {
            push_error(ctx, -109, std_key + ":CONF requires parameters");
            return true;
        }
        std::lock_guard<std::mutex> lock(ctx.state_mu);
        auto& pm = ctx.standard_params[std_key];
        for (std::size_t i = 0; i < cmd.args.size(); ++i) {
            const auto eq = cmd.args[i].find('=');
            if (eq != std::string::npos) {
                pm[cmd.args[i].substr(0, eq)] = cmd.args[i].substr(eq + 1);
            } else if (i == 0) {
                pm["mode"] = cmd.args[i];
            } else if (i == 1) {
                pm["bw"] = cmd.args[i];
            } else if (i == 2) {
                pm["mcs"] = cmd.args[i];
            } else if (i == 3) {
                pm["nss"] = cmd.args[i];
            }
        }
        return true;
    }
    if (match(cmd, 1, "MASK") && match(cmd, 2, "STITch")) {
        ParameterMap params;
        {
            std::lock_guard<std::mutex> lock(ctx.state_mu);
            if (const auto sp_it = ctx.standard_params.find(std_key);
                sp_it != ctx.standard_params.end()) {
                params = sp_it->second;
            }
        }
        double bw_mhz = 80.0;
        double span_hz = bw_mhz * 1e6;
        bool span_explicit = false;
        double rbw_hz = 100e3;
        std::size_t pos_idx = 0;
        for (const auto& a : cmd.args) {
            const auto eq = a.find('=');
            if (eq != std::string::npos) {
                params[a.substr(0, eq)] = a.substr(eq + 1);
                continue;
            }
            auto num = parse_double(a);
            if (!num) {
                push_error(ctx, -104, num.error().message);
                if (cmd.is_query) out = "ERROR";
                return true;
            }
            if (pos_idx == 0) {
                bw_mhz = *num;
                if (!span_explicit) span_hz = bw_mhz * 1e6;
            } else if (pos_idx == 1) {
                span_hz = *num * 1e6;
                span_explicit = true;
            } else if (pos_idx == 2) {
                rbw_hz = *num;
            }
            ++pos_idx;
        }
        params["bw"] = std::to_string(static_cast<int>(bw_mhz));

        auto res = ctx.is_global
                       ? engine_.run_stitched_mask(std_key, span_hz, rbw_hz, params)
                       : engine_.run_stitched_mask_with_config(get_vsa_config(ctx), std_key,
                                                               span_hz, rbw_hz, params);
        if (!res) {
            push_error(ctx, -200, res.error().message);
            if (cmd.is_query) out = "ERROR";
            return true;
        }
        auto shared_res = ctx.is_global
                              ? engine_.last_result_ptr(std_key)
                              : std::make_shared<const MeasurementResult>(*res);
        {
            std::lock_guard<std::mutex> lock(ctx.state_mu);
            ctx.last_spectrum = res->spectrum;
            if (!ctx.is_global) {
                ctx.last_results[std_key] = shared_res;
            }
        }
        if (shared_res) {
            record_history(ctx.inst_id, std_key, shared_res);
        }
        notify_change("measurement", ctx.inst_id, std_key);
        if (cmd.is_query) {
            const auto* segs = res->find_metric("STITCHED_SEGMENTS");
            const auto* margin = res->find_metric("MASK_MARGIN");
            const auto* woff = res->find_metric("MASK_WORST_OFFSET");
            out = std::to_string(segs ? static_cast<int>(segs->value) : 1) + "," +
                  (res->pass ? "1" : "0") + "," +
                  fmt_double(margin ? margin->value : 0.0, 3) + "," +
                  fmt_double(woff ? woff->value : 0.0, 1);
        }
        return true;
    }
    if (match(cmd, 1, "INITiate") && !cmd.is_query) {
        ParameterMap params;
        {
            std::lock_guard<std::mutex> lock(ctx.state_mu);
            if (const auto sp_it = ctx.standard_params.find(std_key);
                sp_it != ctx.standard_params.end()) {
                params = sp_it->second;
            }
        }
        for (const auto& a : cmd.args) {
            const auto eq = a.find('=');
            if (eq != std::string::npos) {
                params[a.substr(0, eq)] = a.substr(eq + 1);
            }
        }
        auto res = ctx.is_global
                       ? engine_.initiate_measurement(std_key, params)
                       : engine_.initiate_measurement_with_config(get_vsa_config(ctx), std_key,
                                                                  params);
        if (!res) {
            int scpi_err = -200;
            if (res.error().code == ErrorCode::DynamicRangeOverload ||
                res.error().code == ErrorCode::DynamicRangeUnderload ||
                res.error().code == ErrorCode::HardwareCapabilityExceeded) {
                scpi_err = -222;
            }
            push_error(ctx, scpi_err, res.error().message);
            return true;
        }
        std::shared_ptr<const MeasurementResult> shared_res;
        if (!ctx.is_global) {
            shared_res = std::make_shared<const MeasurementResult>(std::move(*res));
            std::lock_guard<std::mutex> lock(ctx.state_mu);
            ctx.last_results[std_key] = shared_res;
        } else {
            shared_res = engine_.last_result_ptr(std_key);
        }
        if (shared_res) {
            record_history(ctx.inst_id, std_key, shared_res);
        }
        notify_change("measurement", ctx.inst_id, std_key);
        return true;
    }
    return false;
}

bool ScpiRouter::handle_fetch(InstContext& ctx,
                              const ScpiCommand& cmd,
                              std::optional<std::string>& out) {
    if (!match(cmd, 0, "FETCh") || !cmd.is_query) {
        return false;
    }
    if (match(cmd, 1, "SPECtrum") && match(cmd, 2, "BINary")) {
        std::optional<std::vector<float>> power_copy;
        {
            std::lock_guard<std::mutex> lock(ctx.state_mu);
            if (ctx.last_spectrum) {
                power_copy = ctx.last_spectrum->power_dbm;
            }
        }
        if (!power_copy) {
            push_error(ctx, -230, "No stitched spectrum available");
            out = "#10";
            return true;
        }
        const auto bytes = std::as_bytes(std::span<const float>(*power_copy));
        out = ScpiParser::format_binary_block(bytes);
        return true;
    }

    if (cmd.header_nodes.size() < 3) {
        return false;
    }

    const std::string std_prefix = cmd.header_nodes[1];
    auto last = get_last_result_ptr(ctx, std_prefix);
    if (!last) {
        push_error(ctx, -230, "No measurement data available for " + std_prefix);
        out = "NAN";
        return true;
    }

    if (match(cmd, 2, "PASS")) {
        out = last->pass ? "1" : "0";
        return true;
    }
    if (match(cmd, 2, "SUMMary")) {
        std::ostringstream oss;
        for (std::size_t i = 0; i < last->metrics.size(); ++i) {
            if (i > 0) oss << ',';
            oss << fmt_double(last->metrics[i].value, 6);
        }
        out = oss.str();
        return true;
    }
    if (match(cmd, 2, "ALL")) {
        std::ostringstream oss;
        for (std::size_t i = 0; i < last->metrics.size(); ++i) {
            if (i > 0) oss << ',';
            oss << last->metrics[i].name << "=" << fmt_double(last->metrics[i].value, 6)
                << " " << last->metrics[i].unit;
        }
        out = oss.str();
        return true;
    }
    if (match(cmd, 2, "TRACe") && match(cmd, 3, "CONStellation")) {
        const auto bytes = std::as_bytes(std::span<const ComplexF>(last->constellation));
        out = ScpiParser::format_binary_block(bytes);
        return true;
    }
    if (match(cmd, 2, "POWer")) {
        if (const auto* rms = last->find_metric("POWER_RMS")) {
            const auto* peak = last->find_metric("POWER_PEAK");
            const auto* papr = last->find_metric("PAPR");
            out = fmt_double(rms->value, 4) + "," +
                  fmt_double(peak ? peak->value : 0.0, 4) + "," +
                  fmt_double(papr ? papr->value : 0.0, 4);
            return true;
        }
        if (const auto* avg = last->find_metric("POWER_AVG")) {
            const auto* peak = last->find_metric("POWER_PEAK");
            out = fmt_double(avg->value, 4) + "," + fmt_double(peak ? peak->value : 0.0, 4);
            return true;
        }
    }
    if (match(cmd, 2, "FERRor")) {
        if (const auto* fe = last->find_metric("FREQ_ERROR")) {
            out = fmt_double(fe->value, 4);
            return true;
        }
        if (const auto* fo = last->find_metric("FREQ_OFFSET")) {
            out = fmt_double(fo->value, 4);
            return true;
        }
    }
    if (match(cmd, 2, "MODulation")) {
        const auto* f1 = last->find_metric("DELTA_F1_AVG");
        const auto* f2 = last->find_metric("DELTA_F2_AVG");
        const auto* ratio = last->find_metric("DELTA_F2_F1_RATIO");
        const auto* f2pct = last->find_metric("DELTA_F2_PASS_PCT");
        if (f1 && f2 && ratio && f2pct) {
            out = fmt_double(f1->value, 2) + "," + fmt_double(f2->value, 2) + "," +
                  fmt_double(ratio->value, 4) + "," + fmt_double(f2pct->value, 2);
            return true;
        }
    }
    if (match(cmd, 2, "DEVM")) {
        const auto* rms = last->find_metric("DEVM_RMS_PCT");
        const auto* peak = last->find_metric("DEVM_PEAK_PCT");
        const auto* p99 = last->find_metric("DEVM_99_PCT");
        if (rms && peak && p99) {
            out = fmt_double(rms->value, 4) + "," + fmt_double(peak->value, 4) + "," +
                  fmt_double(p99->value, 4);
            return true;
        }
    }
    if (match(cmd, 2, "EVM")) {
        const auto* edb = last->find_metric("EVM_RMS_DB");
        const auto* epct = last->find_metric("EVM_RMS_PCT");
        const auto* epk = last->find_metric("EVM_PEAK_DB");
        if (edb && epct && epk) {
            out = fmt_double(edb->value, 4) + "," + fmt_double(epct->value, 4) + "," +
                  fmt_double(epk->value, 4);
            return true;
        }
    }
    if (match(cmd, 2, "PHASe")) {
        const auto* prms = last->find_metric("PHASE_ERROR_RMS");
        const auto* ppk = last->find_metric("PHASE_ERROR_PEAK");
        if (prms && ppk) {
            out = fmt_double(prms->value, 4) + "," + fmt_double(ppk->value, 4);
            return true;
        }
    }
    if (match(cmd, 2, "MASK")) {
        const auto* mp = last->find_metric("MASK_PASS");
        const auto* mm = last->find_metric("MASK_MARGIN");
        if (mp && mm) {
            out = std::to_string(mp->value >= 0.5 ? 1 : 0) + "," + fmt_double(mm->value, 3);
            return true;
        }
    }
    if (match(cmd, 2, "ACP")) {
        const auto* a1 = last->find_metric("ACP_ADJ1");
        const auto* a2 = last->find_metric("ACP_ADJ2");
        if (a1 && a2) {
            out = fmt_double(a1->value, 3) + "," + fmt_double(a2->value, 3);
            return true;
        }
    }

    const std::string target = to_upper(cmd.header_nodes[2]);
    if (const auto* m = last->find_metric(target)) {
        out = fmt_double(m->value, 6);
        return true;
    }
    push_error(ctx, -113, "Undefined metric '" + target + "' for " + std_prefix);
    out = "NAN";
    return true;
}

} // namespace astrolabe::scpi
