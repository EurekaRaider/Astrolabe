#include <astrolabe/core/string_utils.hpp>
#include <astrolabe/plugin/scpi_param_rule.hpp>

#include <vector>

namespace astrolabe {

namespace {

bool match_scpi_mnemonic_node(std::string_view token, std::string_view pattern) noexcept {
    if (pattern == "CC#") {
        return token.size() == 3 && ascii_to_upper(token[0]) == 'C' &&
               ascii_to_upper(token[1]) == 'C' && token[2] >= '0' && token[2] <= '7';
    }
    std::size_t ti_short = 0;
    bool short_ok = true;
    for (char pc : pattern) {
        const bool is_req = (pc >= 'A' && pc <= 'Z') || (pc >= '0' && pc <= '9') || pc == '*';
        if (!is_req) continue;
        if (ti_short >= token.size() || ascii_to_upper(token[ti_short]) != pc) {
            short_ok = false;
            break;
        }
        ++ti_short;
    }
    if (short_ok && ti_short == token.size()) return true;
    if (token.size() != pattern.size()) return false;
    for (std::size_t i = 0; i < pattern.size(); ++i) {
        if (ascii_to_upper(token[i]) != ascii_to_upper(pattern[i])) return false;
    }
    return true;
}

bool match_rule_pattern(std::string_view pattern,
                        std::span<const std::string> subnodes,
                        char& out_cc_digit) noexcept {
    out_cc_digit = '\0';
    std::size_t node_idx = 0;
    std::size_t pos = 0;
    while (pos <= pattern.size()) {
        const std::size_t colon = pattern.find(':', pos);
        const std::string_view seg = (colon == std::string_view::npos)
                                         ? pattern.substr(pos)
                                         : pattern.substr(pos, colon - pos);
        if (node_idx >= subnodes.size() || !match_scpi_mnemonic_node(subnodes[node_idx], seg)) {
            return false;
        }
        if (seg == "CC#") out_cc_digit = subnodes[node_idx][2];
        ++node_idx;
        if (colon == std::string_view::npos) break;
        pos = colon + 1;
    }
    return node_idx == subnodes.size();
}

std::string expand_key_template(std::string_view tmpl, char cc_digit) {
    std::string out;
    out.reserve(tmpl.size());
    for (char c : tmpl) {
        out.push_back((c == '#' && cc_digit != '\0') ? cc_digit : c);
    }
    return out;
}

std::string lookup_or_default(const ParameterMap& params,
                              const std::string& key,
                              char cc_digit,
                              std::string_view fallback) {
    const std::string norm = to_lower(trim(key));
    if (auto it = params.find(norm); it != params.end()) return it->second;
    if (cc_digit == '\0') {
        if (auto it0 = params.find("cc0." + norm); it0 != params.end()) return it0->second;
    }
    if (cc_digit == '0' && norm.rfind("cc0.", 0) == 0) {
        if (auto itb = params.find(norm.substr(4)); itb != params.end()) return itb->second;
    }
    return std::string(fallback);
}

Result<bool> assign_scpi_rule(const ScpiParamRule& rule,
                              const std::string& k1,
                              const std::string& k2,
                              char cc_digit,
                              std::span<const std::string> args,
                              ParameterMap& params,
                              const ScpiParamMergeFn& merge_fn) {
    const auto needed = static_cast<std::size_t>(rule.arity);
    if (args.size() < needed) {
        return make_error(ErrorCode::ScpiSyntaxError,
                          "SCPI command requires " + std::to_string(needed) + " argument(s)");
    }
    if (args.size() > needed) {
        return make_error(ErrorCode::ScpiSyntaxError,
                          "SCPI command accepts at most " + std::to_string(needed) +
                              " argument(s)");
    }
    const std::string a0 = trim(args[0]);
    if (a0.empty()) return make_error(ErrorCode::ScpiSyntaxError, "Empty SCPI parameter value");

    std::string a1;
    if (rule.arity == ScpiParamArity::PairCsv) {
        a1 = trim(args[1]);
        if (a1.empty()) {
            return make_error(ErrorCode::ScpiSyntaxError, "Empty second SCPI parameter value");
        }
    }

    auto do_merge = [&](std::string_view key, std::string_view val) {
        if (merge_fn) {
            merge_fn(params, key, val);
        } else {
            merge_plain_param_entry(params, key, val);
        }
    };

    if (!rule.implied_key.empty() && !rule.implied_value.empty()) {
        do_merge(expand_key_template(rule.implied_key, cc_digit), rule.implied_value);
    }
    do_merge(k1, a0);
    if (rule.arity == ScpiParamArity::PairCsv) {
        do_merge(k2, a1);
    }
    return true;
}

} // namespace

void merge_plain_param_entry(ParameterMap& params,
                             std::string_view key,
                             std::string_view value) {
    const std::string k = to_lower(trim(key));
    if (!k.empty()) {
        params[k] = trim(value);
    }
}

void merge_plain_param_map(ParameterMap& dst, const ParameterMap& incoming) {
    for (const auto& [k, v] : incoming) {
        merge_plain_param_entry(dst, k, v);
    }
}

bool matches_scpi_param_rule(std::span<const ScpiParamRule> rules,
                             std::span<const std::string> subnodes) noexcept {
    if (subnodes.empty()) return false;
    char cc_digit = '\0';
    for (const auto& rule : rules) {
        if (match_rule_pattern(rule.pattern, subnodes, cc_digit)) return true;
    }
    return false;
}

Result<bool> apply_scpi_param_rules(std::span<const ScpiParamRule> rules,
                                    std::span<const std::string> subnodes,
                                    std::span<const std::string> args,
                                    bool is_query,
                                    ParameterMap& params,
                                    std::optional<std::string>& query_out,
                                    const ScpiParamMergeFn& merge_fn) {
    if (subnodes.empty()) return false;
    char cc_digit = '\0';
    const ScpiParamRule* matched = nullptr;
    for (const auto& rule : rules) {
        if (match_rule_pattern(rule.pattern, subnodes, cc_digit)) {
            matched = &rule;
            break;
        }
    }
    if (!matched) return false;

    const std::string k1 = expand_key_template(matched->key_first, cc_digit);
    const std::string k2 = expand_key_template(matched->key_second, cc_digit);
    if (!is_query) {
        return assign_scpi_rule(*matched, k1, k2, cc_digit, args, params, merge_fn);
    }
    if (!args.empty()) {
        return make_error(ErrorCode::ScpiSyntaxError, "SCPI query does not accept arguments");
    }
    const std::string v1 = lookup_or_default(params, k1, cc_digit, matched->default_first);
    if (matched->arity == ScpiParamArity::PairCsv) {
        query_out = v1 + "," + lookup_or_default(params, k2, cc_digit, matched->default_second);
    } else {
        query_out = v1;
    }
    return true;
}

} // namespace astrolabe
