#include "scpi_internal.hpp"
#include "scpi_router_context.hpp"

#include <astrolabe/core/string_utils.hpp>
#include <astrolabe/scpi/scpi_router.hpp>

#include <array>
#include <cstddef>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace astrolabe::scpi {

using detail::fmt_double;
using detail::match;
using detail::match_leaf;

namespace {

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

[[nodiscard]] bool try_format_grouped_fetch_metric(const ScpiCommand& cmd,
                                                   const MeasurementResult& last,
                                                   std::optional<std::string>& out) {
    if (match_leaf(cmd, 2, "PASS")) {
        out = last.pass ? "1" : "0";
        return true;
    }
    if (match_leaf(cmd, 2, "SUMMary") || match_leaf(cmd, 2, "ALL")) {
        const bool with_names = match_leaf(cmd, 2, "ALL");
        std::string joined;
        for (std::size_t i = 0; i < last.metrics.size(); ++i) {
            if (i > 0) joined.push_back(',');
            if (with_names) joined.append(last.metrics[i].name).push_back('=');
            joined.append(fmt_double(last.metrics[i].value, 6));
            if (with_names) joined.push_back(' '), joined.append(last.metrics[i].unit);
        }
        out = std::move(joined);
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
        std::string joined;
        for (std::size_t i = 0; i < spec.count; ++i) {
            if (i > 0) joined.push_back(',');
            joined.append(fmt_double(entries[i]->value, spec.precisions[i]));
        }
        out = std::move(joined);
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
        if (reject_extra_args(ctx, cmd, 0u, &out)) return true;
        return handle_fetch_spectrum_bin(ctx, out);
    }

    const bool is_constellation = match(cmd, 2, "TRACe") && match_leaf(cmd, 3, "CONStellation");
    if (cmd.header_nodes.size() != 3 && !is_constellation) return false;
    if (reject_extra_args(ctx, cmd, 0u, &out)) return true;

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
        out = is_constellation ? "#10" : "NAN";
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
