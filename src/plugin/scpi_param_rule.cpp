#include <astrolabe/core/string_utils.hpp>
#include <astrolabe/plugin/scpi_param_rule.hpp>

#include <vector>

namespace astrolabe {

namespace {

bool match_scpi_mnemonic_node(std::string_view token, std::string_view pattern) noexcept {
    // Check indexed CC# wildcard ("CC0".."CC7").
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
    if (cc_digit == '\0') {
        if (auto it0 = params.find("cc0." + key); it0 != params.end()) return it0->second;
    }
    if (auto it = params.find(key); it != params.end()) return it->second;
    if (cc_digit == '0' && key.rfind("cc0.", 0) == 0) {
        if (auto itb = params.find(key.substr(4)); itb != params.end()) return itb->second;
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
    const std::string a0 = trim(args[0]);
    if (a0.empty()) return make_error(ErrorCode::ScpiSyntaxError, "Empty SCPI parameter value");

    auto do_merge = [&](std::string_view key, std::string_view val) {
        if (merge_fn) {
            merge_fn(params, key, val);
        } else {
            merge_standard_param_entry(params, key, val);
        }
    };

    const std::string_view rel_pat =
        (rule.pattern.rfind("CC#:", 0) == 0) ? rule.pattern.substr(4) : rule.pattern;
    const std::string ch_key =
        (cc_digit != '\0') ? (std::string("cc") + cc_digit + ".ch") : std::string("ch");
    if (rel_pat.rfind("PUSCh:", 0) == 0) {
        do_merge(ch_key, "PUSCH");
    } else if (rel_pat.rfind("PUCCh:", 0) == 0) {
        do_merge(ch_key, "PUCCH");
    } else if (rel_pat.rfind("PRACh:", 0) == 0) {
        do_merge(ch_key, "PRACH");
    } else if (rel_pat.rfind("SRS:", 0) == 0) {
        do_merge(ch_key, "SRS");
    }

    do_merge(k1, a0);

    if (rule.arity == ScpiParamArity::PairCsv) {
        const std::string a1 = trim(args[1]);
        if (a1.empty()) {
            return make_error(ErrorCode::ScpiSyntaxError, "Empty second SCPI parameter value");
        }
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

void merge_standard_param_entry(ParameterMap& params,
                                std::string_view key,
                                std::string_view value) {
    const std::string k(trim(key));
    const std::string v(trim(value));
    if (k.empty()) return;

    auto erase_all_cc_prefixes = [&]() {
        for (auto it = params.begin(); it != params.end();) {
            if (it->first.size() > 4 && it->first[0] == 'c' && it->first[1] == 'c' &&
                it->first[2] >= '0' && it->first[2] <= '7' && it->first[3] == '.') {
                it = params.erase(it);
            } else {
                ++it;
            }
        }
    };

    params[k] = v;
    if (k == "ca") {
        const std::string u = to_upper(v);
        if (u == "1CC" || u == "OFF" || u == "0" || u == "FALSE") {
            erase_all_cc_prefixes();
        } else {
            for (std::string_view stale :
                 {"ch", "dir", "preset", "bw", "scs", "mod", "mcs", "tp", "waveform",
                  "rb_start", "rb_num", "rb_len", "uci_bits", "dmrs_type_map", "mux_uci",
                  "pucch_fmt", "prach_fmt", "prach_idx", "srs_comb"}) {
                params.erase(std::string(stale));
            }
        }
        return;
    }
    if (k == "preset") {
        const std::string u = to_upper(v);
        if (!u.empty() && u != "NONE" && u != "CUSTOM") {
            erase_all_cc_prefixes();
            for (std::string_view stale :
                 {"ca", "ch", "dir", "bw", "scs", "mod", "mcs", "tp", "waveform",
                  "rb_start", "rb_num", "rb_len", "uci_bits", "mux_uci", "pucch_fmt",
                  "prach_fmt", "prach_idx", "srs_comb", "dmrs_type_map"}) {
                params.erase(std::string(stale));
            }
        }
        return;
    }
    if (k == "ch" || (k.size() == 6 && k.rfind("cc", 0) == 0 && k.substr(3) == ".ch")) {
        const std::string u = to_upper(v);
        if (u == "PUSCH" || u == "ULSCH" || u == "PUCCH" || u == "PRACH" || u == "RACH" ||
            u == "SRS") {
            const std::string pfx = (k == "ch") ? "" : k.substr(0, 4);
            if (auto pr_it = params.find(pfx + "preset"); pr_it != params.end()) {
                const std::string pu = to_upper(trim(pr_it->second));
                const bool is_dl_pr = pu.rfind("ETM", 0) == 0 || pu.rfind("NR-FR1-TM", 0) == 0 ||
                                      pu.rfind("DL_", 0) == 0 || pu.rfind("R.", 0) == 0;
                const bool non_pusch = (u != "PUSCH" && u != "ULSCH");
                if (pu != "NONE" && (is_dl_pr || non_pusch)) params.erase(pr_it);
            }
            if (auto dir_it = params.find(pfx + "dir"); dir_it != params.end()) {
                const std::string du = to_upper(trim(dir_it->second));
                if (du == "DL" || du == "DOWNLINK") params.erase(dir_it);
            }
        }
    }
    if (k.rfind("cc0.", 0) == 0 && k.size() > 4) {
        params.erase(k.substr(4));
    } else if (k.rfind("cc", 0) != 0) {
        params.erase("cc0." + k);
    }
}

void merge_standard_param_map(ParameterMap& dst, const ParameterMap& incoming) {
    if (const auto ca_it = incoming.find("ca"); ca_it != incoming.end()) {
        merge_standard_param_entry(dst, ca_it->first, ca_it->second);
    }
    if (const auto pr_it = incoming.find("preset"); pr_it != incoming.end()) {
        merge_standard_param_entry(dst, pr_it->first, pr_it->second);
    }
    for (const auto& [k, v] : incoming) {
        if (k == "ca" || k == "preset") continue;
        merge_standard_param_entry(dst, k, v);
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
    const std::string v1 = lookup_or_default(params, k1, cc_digit, matched->default_first);
    if (matched->arity == ScpiParamArity::PairCsv) {
        query_out = v1 + "," + lookup_or_default(params, k2, cc_digit, matched->default_second);
    } else {
        query_out = v1;
    }
    return true;
}

} // namespace astrolabe
