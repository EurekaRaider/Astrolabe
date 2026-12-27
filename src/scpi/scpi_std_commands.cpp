#include "scpi_internal.hpp"
#include "scpi_router_context.hpp"

#include <astrolabe/core/string_utils.hpp>
#include <astrolabe/scpi/scpi_router.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <utility>

namespace astrolabe::scpi {

using detail::fmt_double;
using detail::match;
using detail::match_leaf;

namespace {

constexpr std::array<std::string_view, 4> kPositionalConfKeys{{"mode", "bw", "mcs", "nss"}};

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

[[nodiscard]] int parse_mask_stitch_args(const ScpiCommand& cmd,
                                         const IStandardModule& mod,
                                         const VsaConfig& vsa_cfg,
                                         ParameterMap& params,
                                         double& span_hz_out,
                                         double& rbw_hz_out,
                                         std::string& err_msg_out) {
    double bw_mhz = 0.0;
    bool span_explicit = false;
    rbw_hz_out = 100e3;
    std::size_t pos_idx = 0;

    for (const auto& a : cmd.args) {
        if (a.find('=') != std::string::npos) {
            detail::merge_semicolon_kv_tokens(a, params, &mod);
            continue;
        }
        if (pos_idx >= 3) {
            err_msg_out = "Too many positional arguments for MASK:STITch";
            return -108;
        }
        detail::ScpiNumResult<double> num;
        if (pos_idx == 2) {
            num = detail::parse_scpi_freq_hz(a);
        } else if (const auto d = parse_double(a)) {
            num = {*d, 0, {}};
        } else {
            num = {std::nullopt, -104, "Invalid MASK:STITch numeric argument"};
        }
        if (!num) {
            err_msg_out = num.error_msg;
            return num.scpi_error;
        }
        if (!std::isfinite(*num) || *num <= 0.0 || *num > 10000.0e6) {
            err_msg_out = "MASK:STITch numeric argument out of range";
            return -222;
        }
        if (pos_idx == 0) {
            if (*num > 10000.0) {
                err_msg_out = "bw_mhz out of range";
                return -222;
            }
            bw_mhz = *num;
            if (!span_explicit) span_hz_out = bw_mhz * 1e6;
        } else if (pos_idx == 1) {
            if (*num > 10000.0) {
                err_msg_out = "span_mhz out of range";
                return -222;
            }
            span_hz_out = *num * 1e6;
            span_explicit = true;
        } else {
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
    return 0;
}

[[nodiscard]] std::string serialize_param_map(const ParameterMap& pm) {
    std::string out;
    bool first = true;
    for (const auto& [k, v] : pm) {
        if (!first) out.push_back(';');
        first = false;
        out.append(k).push_back('=');
        out.append(v);
    }
    return out;
}

} // namespace

bool ScpiRouter::handle_standard_mode_or_conf(InstContext& ctx,
                                              const IStandardModule& mod,
                                              const std::string& std_key,
                                              const ScpiCommand& cmd,
                                              std::optional<std::string>& out) {
    if (match_leaf(cmd, 1, "STANdard") || match_leaf(cmd, 1, "MODE")) {
        if (reject_extra_args(ctx, cmd, cmd.is_query ? 0u : 1u, &out)) return true;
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
        if (detail::contains_ascii_control(cmd.args[0])) {
            push_error(ctx, -104, std_key + ":MODE cannot contain control characters");
            return true;
        }
        std::lock_guard<std::mutex> lock(ctx.state_mu);
        mod.merge_param_entry(ctx.standard_params[std_key], "mode", cmd.args[0]);
        return true;
    }
    if (!match_leaf(cmd, 1, "CONFig")) return false;
    if (cmd.is_query) {
        if (reject_extra_args(ctx, cmd, 0u, &out)) return true;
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
    for (const auto& a : cmd.args) {
        if (detail::contains_ascii_control(a)) {
            push_error(ctx, -104, std_key + ":CONF cannot contain control characters");
            return true;
        }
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
    std::string err_msg;
    if (const int rc = parse_mask_stitch_args(cmd, mod, cur_vsa, params, span_hz, rbw_hz, err_msg);
        rc != 0) {
        push_error(ctx, rc, err_msg);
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
        if (!ctx.is_global) {
            ctx.last_results[std_key] = shared_res;
            ctx.last_results[ctx.inst_id] = shared_res;
        }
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
        ctx.last_results[ctx.inst_id] = shared_res;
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
    if (!cmd.is_query) {
        for (const auto& a : cmd.args) {
            if (detail::contains_ascii_control(a)) {
                push_error(ctx, -104, std_key + " parameter cannot contain control characters");
                return true;
            }
        }
    }
    const std::span<const std::string> subnodes(cmd.header_nodes.data() + 1,
                                                cmd.header_nodes.size() - 1);
    const auto merge_fn = [&](ParameterMap& p, std::string_view k, std::string_view v) {
        mod->merge_param_entry(p, k, v);
    };
    Result<bool> rule_res = false;
    if (cmd.is_query) {
        ParameterMap working_params = seed_inst_standard_params(ctx, std_key, {});
        rule_res = apply_scpi_param_rules(rules, subnodes, cmd.args, true, working_params, out,
                                          merge_fn);
    } else {
        // Hold state_mu across read-modify-write to prevent lost updates or *RST resurrection.
        std::lock_guard<std::mutex> lock(ctx.state_mu);
        ParameterMap working_params;
        if (const auto it = ctx.standard_params.find(std_key); it != ctx.standard_params.end()) {
            working_params = it->second;
        }
        rule_res = apply_scpi_param_rules(rules, subnodes, cmd.args, false, working_params, out,
                                          merge_fn);
        if (rule_res && *rule_res) {
            ctx.standard_params[std_key] = std::move(working_params);
        }
    }
    if (!rule_res) {
        const std::string& msg = rule_res.error().message;
        int code = -109;
        if (msg.find("does not accept") != std::string::npos ||
            msg.find("accepts at most") != std::string::npos) {
            code = -108;
        } else if (msg.find("Empty ") != std::string::npos) {
            code = -104;
        }
        push_error(ctx, code, msg);
        if (cmd.is_query) out = "ERROR";
        return true;
    }
    return *rule_res;
}

Result<MeasurementResult> ScpiRouter::initiate_inst_measurement(std::string_view inst_id,
                                                                std::string_view std_prefix,
                                                                const ParameterMap& extra_params) {
    auto ctx = resolve_context(inst_id);
    if (!ctx) {
        return make_error(ErrorCode::InvalidArgument,
                          "Unknown INST context: " + std::string(inst_id));
    }
    const std::string std_key = to_upper(trim(std_prefix));
    const ParameterMap merged = seed_inst_standard_params(*ctx, std_key, extra_params);
    auto res =
        ctx->is_global
            ? engine_.initiate_measurement(std_key, merged)
            : engine_.initiate_measurement_with_config(get_vsa_config(*ctx), std_key, merged);
    if (!res) {
        push_error(*ctx, detail::map_cal_scpi_err(res.error().code), res.error().message);
        notify_change("error", ctx->inst_id, std_key);
        return res;
    }

    auto shared_res = ctx->is_global ? engine_.last_result_ptr(std_key)
                                     : std::make_shared<const MeasurementResult>(*res);
    if (!ctx->is_global) {
        std::lock_guard<std::mutex> lock(ctx->state_mu);
        ctx->last_results[std_key] = shared_res;
        ctx->last_results[ctx->inst_id] = shared_res;
    }
    if (shared_res) record_history(ctx->inst_id, std_key, shared_res);
    notify_change("measurement", ctx->inst_id, std_key);
    return res;
}

Result<MeasurementResult> ScpiRouter::run_inst_stitched_mask(std::string_view inst_id,
                                                             std::string_view std_prefix,
                                                             double total_span_hz,
                                                             double rbw_hz,
                                                             const ParameterMap& extra_params) {
    auto ctx = resolve_context(inst_id);
    if (!ctx) {
        return make_error(ErrorCode::InvalidArgument,
                          "Unknown INST context: " + std::string(inst_id));
    }
    const std::string std_key = to_upper(trim(std_prefix));
    const ParameterMap merged = seed_inst_standard_params(*ctx, std_key, extra_params);
    auto res = ctx->is_global
                   ? engine_.run_stitched_mask(std_key, total_span_hz, rbw_hz, merged)
                   : engine_.run_stitched_mask_with_config(get_vsa_config(*ctx), std_key,
                                                           total_span_hz, rbw_hz, merged);
    if (!res) {
        push_error(*ctx, detail::map_cal_scpi_err(res.error().code), res.error().message);
        notify_change("error", ctx->inst_id, std_key);
        return res;
    }
    auto shared_res = ctx->is_global ? engine_.last_result_ptr(std_key)
                                     : std::make_shared<const MeasurementResult>(*res);
    {
        std::lock_guard<std::mutex> lock(ctx->state_mu);
        ctx->last_spectrum = res->spectrum;
        if (!ctx->is_global) {
            ctx->last_results[std_key] = shared_res;
            ctx->last_results[ctx->inst_id] = shared_res;
        }
    }
    if (shared_res) record_history(ctx->inst_id, std_key, shared_res);
    notify_change("measurement", ctx->inst_id, std_key);
    return res;
}

Result<SpectrumTrace> ScpiRouter::capture_inst_stitched_spectrum(
    std::string_view inst_id,
    double total_span_hz,
    double rbw_hz,
    const std::optional<double>& loss_override_db) {
    auto ctx = resolve_context(inst_id);
    if (!ctx) {
        return make_error(ErrorCode::InvalidArgument,
                          "Unknown INST context: " + std::string(inst_id));
    }
    const auto cfg = get_vsa_config(*ctx);
    auto spec = engine_.capture_stitched_spectrum_with_config(cfg, cfg.center_freq_hz,
                                                              total_span_hz, rbw_hz,
                                                              loss_override_db);
    if (!spec) {
        push_error(*ctx, detail::map_cal_scpi_err(spec.error().code), spec.error().message);
        notify_change("error", ctx->inst_id);
        return spec;
    }
    {
        std::lock_guard<std::mutex> lock(ctx->state_mu);
        ctx->last_spectrum = *spec;
    }
    notify_change("spectrum", ctx->inst_id, "STITCHED");
    return spec;
}

ParameterMap ScpiRouter::seed_inst_standard_params(const InstContext& ctx,
                                                   const std::string& std_key,
                                                   const ParameterMap& extra_params) const {
    ParameterMap merged;
    {
        std::lock_guard<std::mutex> lock(ctx.state_mu);
        if (const auto sp_it = ctx.standard_params.find(std_key);
            sp_it != ctx.standard_params.end()) {
            merged = sp_it->second;
        }
    }
    if (auto mod = engine_.standards().find_by_prefix(std_key)) {
        mod->merge_param_map(merged, extra_params);
    } else {
        merge_plain_param_map(merged, extra_params);
    }
    return merged;
}

} // namespace astrolabe::scpi
