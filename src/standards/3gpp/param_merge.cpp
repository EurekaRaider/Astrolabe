#include <astrolabe/standards/3gpp/param_merge.hpp>

#include <astrolabe/core/string_utils.hpp>

#include <array>
#include <string>
#include <string_view>

namespace astrolabe::standards::threegpp {

namespace {

constexpr std::array<std::string_view, 31> kStale1CcKeys{{
    "ch", "dir", "preset", "bw", "scs", "mod", "mcs", "tp", "waveform",
    "rb_start", "rb_num", "rb_len", "uci_bits", "dmrs_type_map", "dmrs_type",
    "dual_dmrs", "tbs", "mux_uci", "pucch_fmt", "pucch_occ_idx", "pucch_occ_len",
    "uci_payload", "expected_uci_payload", "prach_fmt", "prach_idx", "prach_root",
    "prach_ncs", "prach_rb_offset", "srs_comb", "srs_comb_off", "srs_symbols",
}};

void erase_all_cc_prefixes(ParameterMap& params) {
    for (auto it = params.begin(); it != params.end();) {
        if (it->first.size() > 4 && it->first[0] == 'c' && it->first[1] == 'c' &&
            it->first[2] >= '0' && it->first[2] <= '7' && it->first[3] == '.') {
            it = params.erase(it);
        } else {
            ++it;
        }
    }
}

void apply_ca_transition(ParameterMap& params, std::string_view val) {
    const std::string u = to_upper(val);
    if (u == "1CC" || u == "OFF" || u == "0" || u == "FALSE") {
        erase_all_cc_prefixes(params);
        return;
    }
    for (std::string_view stale : kStale1CcKeys) {
        params.erase(std::string(stale));
    }
}

void apply_preset_transition(ParameterMap& params, std::string_view val) {
    const std::string u = to_upper(val);
    if (u.empty() || u == "NONE" || u == "CUSTOM") return;
    erase_all_cc_prefixes(params);
    params.erase("ca");
    for (std::string_view stale : kStale1CcKeys) {
        if (stale != "preset") params.erase(std::string(stale));
    }
}

void apply_ul_channel_transition(ParameterMap& params,
                                 const std::string& key,
                                 std::string_view val) {
    const std::string u = to_upper(val);
    if (u != "PUSCH" && u != "ULSCH" && u != "PUCCH" && u != "PRACH" && u != "RACH" &&
        u != "SRS") {
        return;
    }
    const std::string pfx = (key == "ch") ? "" : key.substr(0, 4);
    if (auto pr_it = params.find(pfx + "preset"); pr_it != params.end()) {
        const std::string pu = to_upper(trim(pr_it->second));
        const bool is_dl_pr = pu.rfind("ETM", 0) == 0 || pu.rfind("NR-FR1-TM", 0) == 0 ||
                              pu.rfind("DL_", 0) == 0 || pu.rfind("R.", 0) == 0;
        if (pu != "NONE" && (is_dl_pr || (u != "PUSCH" && u != "ULSCH"))) {
            params.erase(pr_it);
        }
    }
    if (auto dir_it = params.find(pfx + "dir"); dir_it != params.end()) {
        const std::string du = to_upper(trim(dir_it->second));
        if (du == "DL" || du == "DOWNLINK") params.erase(dir_it);
    }
}

} // namespace

void merge_3gpp_param_entry(ParameterMap& params,
                            std::string_view key,
                            std::string_view value) {
    const std::string k = to_lower(trim(key));
    const std::string v(trim(value));
    if (k.empty()) return;

    params[k] = v;
    if (k == "ca") {
        apply_ca_transition(params, v);
        return;
    }
    if (k == "preset") {
        apply_preset_transition(params, v);
        return;
    }
    if (k == "ch" || (k.size() == 6 && k.rfind("cc", 0) == 0 && k.substr(3) == ".ch")) {
        apply_ul_channel_transition(params, k, v);
    }
    if (k.rfind("cc0.", 0) == 0 && k.size() > 4) {
        params.erase(k.substr(4));
    } else if (k.rfind("cc", 0) != 0) {
        params.erase("cc0." + k);
    }
}

void merge_3gpp_param_map(ParameterMap& dst, const ParameterMap& incoming) {
    for (const auto& [k, v] : incoming) {
        if (to_lower(trim(k)) == "ca") merge_3gpp_param_entry(dst, k, v);
    }
    for (const auto& [k, v] : incoming) {
        if (to_lower(trim(k)) == "preset") merge_3gpp_param_entry(dst, k, v);
    }
    for (const auto& [k, v] : incoming) {
        const std::string kl = to_lower(trim(k));
        if (kl == "ca" || kl == "preset") continue;
        merge_3gpp_param_entry(dst, k, v);
    }
}

} // namespace astrolabe::standards::threegpp
