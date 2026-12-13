#include "scpi_internal.hpp"

#include <astrolabe/core/string_utils.hpp>
#include <astrolabe/scpi/scpi_router.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <memory>
#include <optional>
#include <span>
#include <sstream>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace astrolabe::scpi {

using detail::fmt_double;
using detail::match;
using detail::match_leaf;

namespace {

constexpr std::array<std::string_view, 4> kPositionalConfKeys{{"mode", "bw", "mcs", "nss"}};

struct FetchTupleSpec {
    std::string_view mnemonic;
    std::size_t count;
    std::array<std::string_view, 4> metric_names;
    std::array<int, 4> precisions;
};

constexpr std::array<FetchTupleSpec, 5> kModFetchTuples{{
    {"MODulation",
     4,
     {{"DELTA_F1_AVG", "DELTA_F2_AVG", "DELTA_F2_F1_RATIO", "DELTA_F2_PASS_PCT"}},
     {{2, 2, 4, 2}}},
    {"DEVM", 3, {{"DEVM_RMS_PCT", "DEVM_PEAK_PCT", "DEVM_99_PCT", ""}}, {{4, 4, 4, 0}}},
    {"EVM", 3, {{"EVM_RMS_DB", "EVM_RMS_PCT", "EVM_PEAK_DB", ""}}, {{4, 4, 4, 0}}},
    {"PHASe", 2, {{"PHASE_ERROR_RMS", "PHASE_ERROR_PEAK", "", ""}}, {{4, 4, 0, 0}}},
    {"ACP", 2, {{"ACP_ADJ1", "ACP_ADJ2", "", ""}}, {{3, 3, 0, 0}}},
}};

[[nodiscard]] double estimate_default_mask_span_hz(const IStandardModule& mod,
                                                   const VsaConfig& vsa_cfg,
                                                   const ParameterMap& params) {
    double est_bw_hz = mod.signal_characteristics(vsa_cfg, params).occupied_bw_hz / 0.9;
    bool is_2cc = false;
    if (const auto ca_it = params.find("ca"); ca_it != params.end()) {
        const std::string cu = to_upper(trim(ca_it->second));
        is_2cc = (cu == "2CC" || cu == "ON" || cu == "2" || cu == "1" || cu == "TRUE");
    }
    if (!is_2cc) {
        if (const auto bw_it = params.find("bw"); bw_it != params.end()) {
            if (const auto p_bw_mhz = parse_double(bw_it->second);
                p_bw_mhz && *p_bw_mhz > 0.0 && *p_bw_mhz <= 10000.0) {
                est_bw_hz = *p_bw_mhz * 1e6;
            }
        }
    }
    return std::min(1.2e9, std::max(80.0e6, est_bw_hz * 3.6));
}

[[nodiscard]] Result<void> parse_mask_stitch_args(const ScpiCommand& cmd,
                                                  const IStandardModule& mod,
                                                  const VsaConfig& vsa_cfg,
                                                  ParameterMap& params,
                                                  double& span_hz_out,
                                                  double& rbw_hz_out) {
    double bw_mhz = 0.0;
    bool span_explicit = false;
    rbw_hz_out = 100e3;
    std::size_t pos_idx = 0;

    for (const auto& a : cmd.args) {
        if (a.find('=') != std::string::npos) {
            detail::merge_semicolon_kv_tokens(a, params, &mod);
            continue;
        }
        const auto num = parse_double(a);
        if (!num || !std::isfinite(*num) || *num <= 0.0 || *num > 10000.0e6) {
            return make_error(ErrorCode::InvalidArgument, "Invalid MASK:STITch numeric argument");
        }
        if (pos_idx == 0) {
            if (*num > 10000.0) {
                return make_error(ErrorCode::InvalidArgument, "bw_mhz out of range");
            }
            bw_mhz = *num;
            if (!span_explicit) span_hz_out = bw_mhz * 1e6;
        } else if (pos_idx == 1) {
            if (*num > 10000.0) {
                return make_error(ErrorCode::InvalidArgument, "span_mhz out of range");
            }
            span_hz_out = *num * 1e6;
            span_explicit = true;
        } else if (pos_idx == 2) {
            rbw_hz_out = *num;
        }
        ++pos_idx;
    }

    if (pos_idx > 0) {
        const std::string bw_str = (std::floor(bw_mhz) == bw_mhz)
                                       ? std::to_string(static_cast<int>(bw_mhz))
                                       : fmt_double(bw_mhz, 1);
        mod.merge_param_entry(params, "bw", bw_str);
    } else if (!span_explicit) {
        span_hz_out = estimate_default_mask_span_hz(mod, vsa_cfg, params);
    }
    return {};
}

[[nodiscard]] std::string serialize_param_map(const ParameterMap& pm) {
    std::ostringstream oss;
    bool first = true;
    for (const auto& [k, v] : pm) {
        if (!first) oss << ';';
        first = false;
        oss << k << '=' << v;
    }
    return oss.str();
}

[[nodiscard]] bool try_format_grouped_fetch_metric(const ScpiCommand& cmd,
                                                   const MeasurementResult& last,
                                                   std::optional<std::string>& out) {
    if (match_leaf(cmd, 2, "PASS")) {
        out = last.pass ? "1" : "0";
        return true;
    }
    if (match_leaf(cmd, 2, "SUMMary") || match_leaf(cmd, 2, "ALL")) {
        const bool with_names = match_leaf(cmd, 2, "ALL");
        std::ostringstream oss;
        for (std::size_t i = 0; i < last.metrics.size(); ++i) {
            if (i > 0) oss << ',';
            if (with_names) oss << last.metrics[i].name << '=';
            oss << fmt_double(last.metrics[i].value, 6);
            if (with_names) oss << ' ' << last.metrics[i].unit;
        }
        out = oss.str();
        return true;
    }
    if (match_leaf(cmd, 2, "POWer")) {
        const auto* peak = last.find_metric("POWER_PEAK");
        if (const auto* rms = last.find_metric("POWER_RMS")) {
            const auto* papr = last.find_metric("PAPR");
            out = fmt_double(rms->value, 4) + "," + fmt_double(peak ? peak->value : 0.0, 4) + "," +
                  fmt_double(papr ? papr->value : 0.0, 4);
            return true;
        }
        if (const auto* avg = last.find_metric("POWER_AVG")) {
            out = fmt_double(avg->value, 4) + "," + fmt_double(peak ? peak->value : 0.0, 4);
            return true;
        }
    }
    if (match_leaf(cmd, 2, "FERRor")) {
        const auto* m = last.find_metric("FREQ_ERROR");
        if (!m) m = last.find_metric("FREQ_OFFSET");
        if (m) {
            out = fmt_double(m->value, 4);
            return true;
        }
    }
    return false;
}

[[nodiscard]] bool try_format_mod_fetch_metric(const ScpiCommand& cmd,
                                               const MeasurementResult& last,
                                               std::optional<std::string>& out) {
    for (const auto& spec : kModFetchTuples) {
        if (!match_leaf(cmd, 2, spec.mnemonic)) continue;
        std::array<const MetricEntry*, 4> entries{};
        bool all_present = true;
        for (std::size_t i = 0; i < spec.count; ++i) {
            entries[i] = last.find_metric(spec.metric_names[i]);
            if (!entries[i]) all_present = false;
        }
        if (!all_present) continue;
        std::ostringstream oss;
        for (std::size_t i = 0; i < spec.count; ++i) {
            if (i > 0) oss << ',';
            oss << fmt_double(entries[i]->value, spec.precisions[i]);
        }
        out = oss.str();
        return true;
    }
    if (match_leaf(cmd, 2, "MASK")) {
        const auto* mp = last.find_metric("MASK_PASS");
        const auto* mm = last.find_metric("MASK_MARGIN");
        if (mp && mm) {
            out = std::to_string(mp->value >= 0.5 ? 1 : 0) + "," + fmt_double(mm->value, 3);
            return true;
        }
    }
    return false;
}

} // namespace

bool ScpiRouter::handle_standard_mode_or_conf(InstContext& ctx,
                                              const IStandardModule& mod,
                                              const std::string& std_key,
                                              const ScpiCommand& cmd,
                                              std::optional<std::string>& out) {
    if (match_leaf(cmd, 1, "STANdard") || match_leaf(cmd, 1, "MODE")) {
        if (cmd.is_query) {
            std::lock_guard<std::mutex> lock(ctx.state_mu);
            out = "AUTO";
            if (const auto sp_it = ctx.standard_params.find(std_key);
                sp_it != ctx.standard_params.end()) {
                if (const auto it = sp_it->second.find("mode"); it != sp_it->second.end()) {
                    out = it->second;
                }
            }
            return true;
        }
        if (cmd.args.empty()) {
            push_error(ctx, -109, std_key + ":MODE requires a mode name");
            return true;
        }
        std::lock_guard<std::mutex> lock(ctx.state_mu);
        mod.merge_param_entry(ctx.standard_params[std_key], "mode", cmd.args[0]);
        return true;
    }
    if (!match_leaf(cmd, 1, "CONFig")) return false;
    if (cmd.is_query) {
        ParameterMap pm_copy;
        {
            std::lock_guard<std::mutex> lock(ctx.state_mu);
            if (const auto sp_it = ctx.standard_params.find(std_key);
                sp_it != ctx.standard_params.end()) {
                pm_copy = sp_it->second;
            }
        }
        out = serialize_param_map(pm_copy);
        return true;
    }
    if (cmd.args.empty()) {
        push_error(ctx, -109, std_key + ":CONF requires parameters");
        return true;
    }
    std::lock_guard<std::mutex> lock(ctx.state_mu);
    auto& pm = ctx.standard_params[std_key];
    for (std::size_t i = 0; i < cmd.args.size(); ++i) {
        if (cmd.args[i].find('=') != std::string::npos) {
            detail::merge_semicolon_kv_tokens(cmd.args[i], pm, &mod);
        } else if (i < kPositionalConfKeys.size()) {
            mod.merge_param_entry(pm, kPositionalConfKeys[i], cmd.args[i]);
        }
    }
    return true;
}

bool ScpiRouter::handle_standard_mask_stitch(InstContext& ctx,
                                             const IStandardModule& mod,
                                             const std::string& std_key,
                                             const ScpiCommand& cmd,
                                             std::optional<std::string>& out) {
    ParameterMap params = seed_inst_standard_params(ctx, std_key, {});
    double span_hz = 80.0e6;
    double rbw_hz = 100e3;
    const VsaConfig cur_vsa = get_vsa_config(ctx);
    if (auto pr = parse_mask_stitch_args(cmd, mod, cur_vsa, params, span_hz, rbw_hz); !pr) {
        push_error(ctx, -222, pr.error().message);
        if (cmd.is_query) out = "ERROR";
        return true;
    }

    auto res = ctx.is_global
                   ? engine_.run_stitched_mask(std_key, span_hz, rbw_hz, params)
                   : engine_.run_stitched_mask_with_config(cur_vsa, std_key, span_hz, rbw_hz,
                                                           params);
    if (!res) {
        push_error(ctx, detail::map_cal_scpi_err(res.error().code), res.error().message);
        if (cmd.is_query) out = "ERROR";
        return true;
    }
    auto shared_res = ctx.is_global ? engine_.last_result_ptr(std_key)
                                    : std::make_shared<const MeasurementResult>(*res);
    {
        std::lock_guard<std::mutex> lock(ctx.state_mu);
        ctx.last_spectrum = res->spectrum;
        if (!ctx.is_global) ctx.last_results[std_key] = shared_res;
    }
    if (shared_res) record_history(ctx.inst_id, std_key, shared_res);
    notify_change("measurement", ctx.inst_id, std_key);
    if (cmd.is_query) {
        const auto* segs = res->find_metric("STITCHED_SEGMENTS");
        const auto* margin_db = res->find_metric("MASK_MARGIN");
        const auto* worst_off_hz = res->find_metric("MASK_WORST_OFFSET");
        out = std::to_string(segs ? static_cast<int>(segs->value) : 1) + "," +
              (res->pass ? "1" : "0") + "," +
              fmt_double(margin_db ? margin_db->value : 0.0, 3) + "," +
              fmt_double(worst_off_hz ? worst_off_hz->value : 0.0, 1);
    }
    return true;
}

bool ScpiRouter::handle_standard_initiate(InstContext& ctx,
                                          const IStandardModule& mod,
                                          const std::string& std_key,
                                          const ScpiCommand& cmd) {
    ParameterMap params = seed_inst_standard_params(ctx, std_key, {});
    for (const auto& a : cmd.args) {
        if (a.find('=') != std::string::npos) detail::merge_semicolon_kv_tokens(a, params, &mod);
    }
    auto res = ctx.is_global
                   ? engine_.initiate_measurement(std_key, params)
                   : engine_.initiate_measurement_with_config(get_vsa_config(ctx), std_key, params);
    if (!res) {
        push_error(ctx, detail::map_cal_scpi_err(res.error().code), res.error().message);
        return true;
    }
    auto shared_res = ctx.is_global ? engine_.last_result_ptr(std_key)
                                    : std::make_shared<const MeasurementResult>(std::move(*res));
    if (!ctx.is_global) {
        std::lock_guard<std::mutex> lock(ctx.state_mu);
        ctx.last_results[std_key] = shared_res;
    }
    if (shared_res) record_history(ctx.inst_id, std_key, shared_res);
    notify_change("measurement", ctx.inst_id, std_key);
    return true;
}

bool ScpiRouter::handle_standard(InstContext& ctx,
                                 const ScpiCommand& cmd,
                                 std::optional<std::string>& out) {
    if (cmd.header_nodes.size() < 2) return false;
    auto mod = engine_.standards().find_by_prefix(cmd.header_nodes[0]);
    if (!mod) return false;
    const std::string std_key = to_upper(cmd.header_nodes[0]);

    if (handle_standard_mode_or_conf(ctx, *mod, std_key, cmd, out)) return true;
    if (match(cmd, 1, "MASK") && match_leaf(cmd, 2, "STITch")) {
        return handle_standard_mask_stitch(ctx, *mod, std_key, cmd, out);
    }
    if (match_leaf(cmd, 1, "INITiate") && !cmd.is_query) {
        return handle_standard_initiate(ctx, *mod, std_key, cmd);
    }

    const auto rules = mod->scpi_param_rules();
    if (rules.empty()) return false;
    const std::span<const std::string> subnodes(cmd.header_nodes.data() + 1,
                                                cmd.header_nodes.size() - 1);
    ParameterMap working_params = seed_inst_standard_params(ctx, std_key, {});
    const auto merge_fn = [&](ParameterMap& p, std::string_view k, std::string_view v) {
        mod->merge_param_entry(p, k, v);
    };
    auto rule_res = apply_scpi_param_rules(rules, subnodes, cmd.args, cmd.is_query, working_params,
                                           out, merge_fn);
    if (!rule_res) {
        push_error(ctx, -109, rule_res.error().message);
        return true;
    }
    if (*rule_res) {
        if (!cmd.is_query) {
            std::lock_guard<std::mutex> lock(ctx.state_mu);
            ctx.standard_params[std_key] = std::move(working_params);
        }
        return true;
    }
    return false;
}

bool ScpiRouter::handle_fetch_spectrum_bin(InstContext& ctx, std::optional<std::string>& out) {
    std::optional<std::vector<float>> power_copy_dbm;
    {
        std::lock_guard<std::mutex> lock(ctx.state_mu);
        if (ctx.last_spectrum) power_copy_dbm = ctx.last_spectrum->power_dbm;
    }
    if (!power_copy_dbm) {
        push_error(ctx, -230, "No stitched spectrum available");
        out = "#10";
        return true;
    }
    out = ScpiParser::format_binary_block(std::as_bytes(std::span<const float>(*power_copy_dbm)));
    return true;
}

bool ScpiRouter::handle_fetch(InstContext& ctx,
                              const ScpiCommand& cmd,
                              std::optional<std::string>& out) {
    if (!match(cmd, 0, "FETCh") || !cmd.is_query) return false;
    if (match(cmd, 1, "SPECtrum") && match_leaf(cmd, 2, "BINary")) {
        return handle_fetch_spectrum_bin(ctx, out);
    }

    const bool is_constellation = match(cmd, 2, "TRACe") && match_leaf(cmd, 3, "CONStellation");
    if (cmd.header_nodes.size() != 3 && !is_constellation) return false;

    std::string std_prefix = cmd.header_nodes[1];
    bool is_indexed_inst = false;
    if (const auto idx = ScpiParser::match_indexed_mnemonic(std_prefix, "INSTance");
        idx && *idx >= 1 && *idx <= 64) {
        std_prefix = "INST" + std::to_string(*idx);
        is_indexed_inst = true;
    }
    const auto last = get_last_result_ptr(ctx, std_prefix);
    if (!last) {
        if (!is_indexed_inst && engine_.standards().find_by_prefix(std_prefix) == nullptr) {
            return false;
        }
        push_error(ctx, -230, "No measurement data available for " + std_prefix);
        out = "NAN";
        return true;
    }
    if (is_constellation) {
        out = ScpiParser::format_binary_block(
            std::as_bytes(std::span<const ComplexF>(last->constellation)));
        return true;
    }
    if (try_format_grouped_fetch_metric(cmd, *last, out) ||
        try_format_mod_fetch_metric(cmd, *last, out)) {
        return true;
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
