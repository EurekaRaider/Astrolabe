#include "lte_internal.hpp"

#include <astrolabe/core/string_utils.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <string_view>

namespace astrolabe::standards::lte {

namespace {

struct LtePresetRow {
    std::string_view name;
    LteLinkDir dir;
    double bw_mhz;
    std::size_t rb_num;
    threegpp::ModScheme mod;
    int mcs;
    std::string_view dl_profile;
};

constexpr std::array<LtePresetRow, 20> kLtePresets{{
    {"RMC_A3-2", LteLinkDir::Uplink, 1.4, 6, threegpp::ModScheme::Qpsk, 4, "RMC"},
    {"RMC_A3-4", LteLinkDir::Uplink, 5.0, 25, threegpp::ModScheme::Qpsk, 4, "RMC"},
    {"RMC_A3-5", LteLinkDir::Uplink, 10.0, 50, threegpp::ModScheme::Qpsk, 4, "RMC"},
    {"RMC_A3-7", LteLinkDir::Uplink, 20.0, 100, threegpp::ModScheme::Qpsk, 4, "RMC"},
    {"RMC_A4-5", LteLinkDir::Uplink, 10.0, 50, threegpp::ModScheme::Qam16, 12, "RMC"},
    {"RMC_A4-7", LteLinkDir::Uplink, 20.0, 100, threegpp::ModScheme::Qam16, 12, "RMC"},
    {"RMC_A5-7", LteLinkDir::Uplink, 20.0, 100, threegpp::ModScheme::Qam64, 21, "RMC"},
    {"RMC_A7-7", LteLinkDir::Uplink, 20.0, 100, threegpp::ModScheme::Qam256, 26, "RMC"},
    {"R.4", LteLinkDir::Downlink, 10.0, 50, threegpp::ModScheme::Qpsk, 6, "RMC"},
    {"R.7", LteLinkDir::Downlink, 10.0, 50, threegpp::ModScheme::Qam64, 18, "RMC"},
    {"R.8", LteLinkDir::Downlink, 15.0, 75, threegpp::ModScheme::Qam64, 18, "RMC"},
    {"R.9", LteLinkDir::Downlink, 20.0, 100, threegpp::ModScheme::Qam64, 18, "RMC"},
    {"DL_RMC_10M", LteLinkDir::Downlink, 10.0, 50, threegpp::ModScheme::Qpsk, 6, "RMC"},
    {"DL_RMC_20M", LteLinkDir::Downlink, 20.0, 100, threegpp::ModScheme::Qam64, 18, "RMC"},
    {"ETM_1.1", LteLinkDir::Downlink, 20.0, 100, threegpp::ModScheme::Qpsk, 4, "ETM_1.1"},
    {"ETM_1.2", LteLinkDir::Downlink, 20.0, 100, threegpp::ModScheme::Qpsk, 4, "ETM_1.2"},
    {"ETM_2", LteLinkDir::Downlink, 20.0, 1, threegpp::ModScheme::Qam64, 20, "ETM_2"},
    {"ETM_3.1", LteLinkDir::Downlink, 20.0, 100, threegpp::ModScheme::Qam64, 20, "ETM_3.1"},
    {"ETM_3.2", LteLinkDir::Downlink, 20.0, 100, threegpp::ModScheme::Qam16, 12, "ETM_3.2"},
    {"ETM_3.3", LteLinkDir::Downlink, 20.0, 100, threegpp::ModScheme::Qpsk, 6, "ETM_3.3"},
}};

struct UlChRow {
    std::string_view alias;
    LteUlChannel ch;
};

constexpr std::array<UlChRow, 6> kUlChAliases{{
    {"PUSCH", LteUlChannel::Pusch},
    {"ULSCH", LteUlChannel::Pusch},
    {"PUCCH", LteUlChannel::Pucch},
    {"PRACH", LteUlChannel::Prach},
    {"RACH", LteUlChannel::Prach},
    {"SRS", LteUlChannel::Srs},
}};

[[nodiscard]] std::optional<std::string> find_prefixed(const ParameterMap& pm,
                                                       std::string_view pfx,
                                                       std::string_view key) {
    if (!pfx.empty()) {
        const std::string full = std::string(pfx) + std::string(key);
        if (auto it = pm.find(full); it != pm.end()) return it->second;
        return pm.contains(std::string(key)) ? std::optional<std::string>(pm.at(std::string(key)))
                                             : std::nullopt;
    }
    if (auto it = pm.find(std::string(key)); it != pm.end()) return it->second;
    if (auto ca_it = pm.find("ca"); ca_it != pm.end()) {
        const std::string cu = to_upper(trim(ca_it->second));
        if (cu == "1CC" || cu == "OFF" || cu == "0" || cu == "FALSE") return std::nullopt;
    }
    if (auto it0 = pm.find("cc0." + std::string(key)); it0 != pm.end()) return it0->second;
    return std::nullopt;
}

// 3GPP TS 36.213 Table 8.6.1-1 / Table 8.6.1-2 UL MCS modulation mapping (note I_MCS=10 is QPSK!).
constexpr std::array<threegpp::ModScheme, 29> kLteUlMcsModTable{{
    threegpp::ModScheme::Qpsk,   threegpp::ModScheme::Qpsk,   threegpp::ModScheme::Qpsk,
    threegpp::ModScheme::Qpsk,   threegpp::ModScheme::Qpsk,   threegpp::ModScheme::Qpsk,
    threegpp::ModScheme::Qpsk,   threegpp::ModScheme::Qpsk,   threegpp::ModScheme::Qpsk,
    threegpp::ModScheme::Qpsk,   threegpp::ModScheme::Qpsk,   threegpp::ModScheme::Qam16,
    threegpp::ModScheme::Qam16,  threegpp::ModScheme::Qam16,  threegpp::ModScheme::Qam16,
    threegpp::ModScheme::Qam16,  threegpp::ModScheme::Qam16,  threegpp::ModScheme::Qam16,
    threegpp::ModScheme::Qam16,  threegpp::ModScheme::Qam16,  threegpp::ModScheme::Qam16,
    threegpp::ModScheme::Qam64,  threegpp::ModScheme::Qam64,  threegpp::ModScheme::Qam64,
    threegpp::ModScheme::Qam64,  threegpp::ModScheme::Qam256, threegpp::ModScheme::Qam256,
    threegpp::ModScheme::Qam256, threegpp::ModScheme::Qam256,
}};

// 3GPP TS 36.213 Table 7.1.7.1-1 / 7.1.7.1-1A DL PDSCH MCS modulation mapping (QPSK 0..9, 16QAM 10..16, 64QAM 17..24, 256QAM 25..28).
[[nodiscard]] constexpr threegpp::ModScheme lte_mcs_mod_scheme(int mcs, LteLinkDir dir) noexcept {
    const auto idx = static_cast<std::size_t>(std::clamp(mcs, 0, 28));
    if (dir == LteLinkDir::Downlink) {
        if (idx <= 9) return threegpp::ModScheme::Qpsk;
        if (idx <= 16) return threegpp::ModScheme::Qam16;
        if (idx <= 24) return threegpp::ModScheme::Qam64;
        return threegpp::ModScheme::Qam256;
    }
    return kLteUlMcsModTable[idx];
}

[[nodiscard]] std::size_t compute_lte_tbs_bits(std::size_t rb_num,
                                               threegpp::ModScheme mod,
                                               int mcs) noexcept {
    const std::size_t qm = threegpp::bits_per_symbol(mod);
    const double code_rate = std::clamp(0.18 + 0.025 * static_cast<double>(std::clamp(mcs, 0, 28)),
                                        0.15, 0.85);
    const double raw_bits = static_cast<double>(rb_num * 12 * 10 * qm) * code_rate - 24.0;
    const auto clamped = static_cast<std::size_t>(std::clamp(raw_bits, 40.0, 97896.0));
    return (clamped / 8) * 8;
}

[[nodiscard]] Result<void> apply_preset_if_any(const ParameterMap& pm,
                                               std::string_view pfx,
                                               LteResolvedConfig& cfg) {
    const auto p_str = find_prefixed(pm, pfx, "preset");
    if (!p_str) return {};
    const std::string up = to_upper(trim(*p_str));
    if (up.empty() || up == "NONE" || up == "CUSTOM") return {};
    for (const auto& row : kLtePresets) {
        if (up == row.name) {
            auto bw = lookup_lte_bw(row.bw_mhz);
            if (!bw) return std::unexpected(bw.error());
            cfg.dir = row.dir;
            cfg.bw = *bw;
            cfg.rb_start = 0;
            cfg.rb_num = row.rb_num;
            cfg.mod = row.mod;
            cfg.mcs = row.mcs;
            cfg.dl_profile = std::string(row.dl_profile);
            return {};
        }
    }
    return make_error(ErrorCode::InvalidArgument, "Unknown LTE preset: '" + up + "'");
}

[[nodiscard]] Result<void> parse_common_fields(const ParameterMap& pm,
                                               std::string_view pfx,
                                               LteResolvedConfig& cfg) {
    if (auto dup = find_prefixed(pm, pfx, "duplex")) {
        const std::string u = to_upper(trim(*dup));
        if (u == "TDD") cfg.duplex = LteDuplex::Tdd;
        else if (u == "FDD") cfg.duplex = LteDuplex::Fdd;
        else return make_error(ErrorCode::InvalidArgument, "Invalid LTE duplex: " + u);
    }
    if (auto dir_s = find_prefixed(pm, pfx, "dir")) {
        const std::string u = to_upper(trim(*dir_s));
        if (u == "DL" || u == "DOWNLINK") cfg.dir = LteLinkDir::Downlink;
        else if (u == "UL" || u == "UPLINK") cfg.dir = LteLinkDir::Uplink;
        else return make_error(ErrorCode::InvalidArgument, "Invalid LTE link dir: " + u);
    }
    if (auto bw_s = find_prefixed(pm, pfx, "bw")) {
        auto v = parse_double(*bw_s);
        if (!v) return std::unexpected(v.error());
        auto b = lookup_lte_bw(*v);
        if (!b) return std::unexpected(b.error());
        cfg.bw = *b;
        cfg.rb_num = std::min(cfg.rb_num, cfg.bw.n_rb);
    }
    if (auto pc = find_prefixed(pm, pfx, "pc")) {
        const std::string u = to_upper(trim(*pc));
        if (u == "PC2" || u == "2") cfg.power_class = LtePowerClass::Pc2_26dBm;
        else if (u == "PC3" || u == "3") cfg.power_class = LtePowerClass::Pc3_23dBm;
        else return make_error(ErrorCode::InvalidArgument, "Invalid LTE power class: " + u);
    }
    return {};
}

[[nodiscard]] Result<void> apply_lte_channel_token(const ParameterMap& pm,
                                                   std::string_view pfx,
                                                   std::string_view raw_ch,
                                                   LteResolvedConfig& cfg,
                                                   bool& applied_etm_ch,
                                                   std::size_t& etm_rb_num) {
    const std::string u = to_upper(trim(raw_ch));
    if (u == "PDSCH" || u == "DL") {
        cfg.dir = LteLinkDir::Downlink;
        return {};
    }
    if (u.rfind("ETM", 0) == 0) {
        const auto it = std::find_if(kLtePresets.begin(), kLtePresets.end(),
                                     [&](const LtePresetRow& row) { return row.name == u; });
        if (it == kLtePresets.end()) {
            return make_error(ErrorCode::InvalidArgument, "Unknown LTE E-TM channel: " + u);
        }
        cfg.dir = LteLinkDir::Downlink;
        cfg.dl_profile = std::string(it->dl_profile);
        cfg.mod = it->mod;
        cfg.mcs = it->mcs;
        etm_rb_num = std::min(it->rb_num, cfg.bw.n_rb);
        applied_etm_ch = true;
        return {};
    }
    for (const auto& r : kUlChAliases) {
        if (u == r.alias) {
            cfg.ul_ch = r.ch;
            if (!find_prefixed(pm, pfx, "dir").has_value()) cfg.dir = LteLinkDir::Uplink;
            return {};
        }
    }
    return make_error(ErrorCode::InvalidArgument, "Unknown LTE channel: " + u);
}

[[nodiscard]] Result<void> parse_channel_and_alloc(const ParameterMap& pm,
                                                   std::string_view pfx,
                                                   LteResolvedConfig& cfg) {
    if (auto ca_s = pm.find("ca"); ca_s != pm.end()) {
        const std::string cu = to_upper(trim(ca_s->second));
        if (cu != "1CC" && cu != "OFF" && cu != "0" && cu != "FALSE" &&
            cu != "2CC" && cu != "ON" && cu != "2" && cu != "1" && cu != "TRUE") {
            return make_error(ErrorCode::InvalidArgument, "Unsupported LTE ca mode: " + cu);
        }
    }
    bool applied_etm_ch = false;
    std::size_t etm_rb_num = cfg.rb_num;
    if (auto ch_s = find_prefixed(pm, pfx, "ch")) {
        if (auto r = apply_lte_channel_token(pm, pfx, *ch_s, cfg, applied_etm_ch, etm_rb_num); !r) {
            return r;
        }
    }
    auto rb_len_opt = find_prefixed(pm, pfx, "rb_num");
    if (!rb_len_opt) rb_len_opt = find_prefixed(pm, pfx, "rb_len");
    if (!rb_len_opt) {
        if (applied_etm_ch) cfg.rb_num = etm_rb_num;
        else if (cfg.dir == LteLinkDir::Uplink && cfg.ul_ch == LteUlChannel::Pucch) cfg.rb_num = 1;
        else if (find_prefixed(pm, pfx, "bw").has_value() &&
                 !find_prefixed(pm, pfx, "preset").has_value()) {
            cfg.rb_num = cfg.bw.n_rb;
        }
    }
    if (auto rbs = find_prefixed(pm, pfx, "rb_start")) {
        auto v = parse_size(*rbs);
        if (!v) return std::unexpected(v.error());
        cfg.rb_start = *v;
    }
    if (rb_len_opt) {
        auto v = parse_size(*rb_len_opt);
        if (!v || *v == 0) return make_error(ErrorCode::InvalidArgument, "LTE rb_num must be >= 1");
        cfg.rb_num = *v;
    }
    if (cfg.rb_start >= cfg.bw.n_rb || cfg.rb_num > cfg.bw.n_rb - cfg.rb_start) {
        return make_error(ErrorCode::InvalidArgument,
                          "LTE RB allocation exceeds carrier N_RB (" +
                              std::to_string(cfg.bw.n_rb) + ")");
    }
    if (cfg.dir == LteLinkDir::Uplink && cfg.ul_ch == LteUlChannel::Pusch &&
        !threegpp::is_235_smooth(cfg.rb_num)) {
        return make_error(ErrorCode::InvalidArgument,
                          "LTE UL PUSCH rb_num must be {2,3,5}-smooth (TS 36.211 §5.3.3)");
    }
    return {};
}

[[nodiscard]] Result<void> parse_lte_mcs_and_ids(const ParameterMap& pm,
                                                 std::string_view pfx,
                                                 LteResolvedConfig& cfg) {
    if (auto ms = find_prefixed(pm, pfx, "mcs")) {
        auto v = threegpp::parse_3gpp_int_range(*ms, "mcs", 0, 28);
        if (!v) return std::unexpected(v.error());
        cfg.mcs = *v;
        cfg.mod = lte_mcs_mod_scheme(*v, cfg.dir);
    }
    if (auto mod_s = find_prefixed(pm, pfx, "mod")) {
        auto m = threegpp::parse_mod_scheme(*mod_s);
        if (!m) return std::unexpected(m.error());
        if (*m == threegpp::ModScheme::Bpsk || *m == threegpp::ModScheme::Pi2Bpsk) {
            return make_error(ErrorCode::InvalidArgument,
                              "LTE PUSCH/PDSCH only supports QPSK, 16QAM, 64QAM, or 256QAM");
        }
        cfg.mod = *m;
    }
    cfg.tbs_bits = compute_lte_tbs_bits(cfg.rb_num, cfg.mod, cfg.mcs);
    if (auto tbs_s = find_prefixed(pm, pfx, "tbs")) {
        auto v = threegpp::parse_3gpp_size_range(*tbs_s, "tbs", 16, 131072);
        if (!v) return std::unexpected(v.error());
        cfg.tbs_bits = *v;
    }
    if (auto cid = find_prefixed(pm, pfx, "cell_id")) {
        auto v = threegpp::parse_3gpp_size_range(*cid, "cell_id", 0, 503);
        if (!v) return std::unexpected(v.error());
        cfg.cell_id = static_cast<std::uint16_t>(*v);
    }
    if (auto rnti = find_prefixed(pm, pfx, "rnti")) {
        auto v = threegpp::parse_3gpp_size_range(*rnti, "rnti", 0, 65535);
        if (!v) return std::unexpected(v.error());
        cfg.rnti = static_cast<std::uint16_t>(*v);
    }
    if (auto sf_a = find_prefixed(pm, pfx, "subframe")) {
        auto v = threegpp::parse_3gpp_size_range(*sf_a, "subframe", 0, 9);
        if (!v) return std::unexpected(v.error());
        cfg.subframe_idx = *v;
    }
    if (auto sf_i = find_prefixed(pm, pfx, "subframe_idx")) {
        auto v = threegpp::parse_3gpp_size_range(*sf_i, "subframe_idx", 0, 9);
        if (!v) return std::unexpected(v.error());
        cfg.subframe_idx = *v;
    }
    return {};
}

[[nodiscard]] Result<void> parse_lte_pucch_uci_options(const ParameterMap& pm,
                                                       std::string_view pfx,
                                                       LteResolvedConfig& cfg) {
    if (auto pf = find_prefixed(pm, pfx, "pucch_fmt")) {
        auto parsed = parse_lte_pucch_format(*pf);
        if (!parsed) return std::unexpected(parsed.error());
        cfg.pucch_fmt = *parsed;
        cfg.pucch_format = std::string(lte_pucch_format_name(*parsed));
    }
    if (auto poi = find_prefixed(pm, pfx, "pucch_occ_idx")) {
        auto v = threegpp::parse_3gpp_size_range(*poi, "pucch_occ_idx", 0, 4);
        if (!v) return std::unexpected(v.error());
        cfg.pucch_occ_idx = *v;
    }
    if (auto ub = find_prefixed(pm, pfx, "uci_bits")) {
        auto v = threegpp::parse_3gpp_size_range(*ub, "uci_bits", 1, 64);
        if (!v) return std::unexpected(v.error());
        cfg.uci_bits = *v;
    }
    if (auto up = find_prefixed(pm, pfx, "uci_payload")) {
        auto v = threegpp::parse_3gpp_u32(*up, "uci_payload");
        if (!v) return std::unexpected(v.error());
        cfg.uci_payload = *v;
        cfg.expected_uci_payload = cfg.uci_payload;
    }
    if (auto exp_u = find_prefixed(pm, pfx, "expected_uci_payload")) {
        auto v = threegpp::parse_3gpp_u32(*exp_u, "expected_uci_payload");
        if (!v) return std::unexpected(v.error());
        cfg.expected_uci_payload = *v;
    }
    if (auto mux = find_prefixed(pm, pfx, "mux_uci")) {
        auto b = threegpp::parse_3gpp_bool(*mux, "mux_uci");
        if (!b) return std::unexpected(b.error());
        cfg.pusch_mux_uci = *b;
    }
    return {};
}

[[nodiscard]] Result<void> parse_lte_prach_srs_options(const ParameterMap& pm,
                                                       std::string_view pfx,
                                                       LteResolvedConfig& cfg) {
    if (auto prf = find_prefixed(pm, pfx, "prach_fmt")) {
        auto v = parse_int(*prf);
        if (!v || *v < 0 || *v > 4) {
            return make_error(ErrorCode::InvalidArgument, "LTE PRACH format must be in 0..4");
        }
        cfg.prach_format = *v;
    }
    if (auto pri = find_prefixed(pm, pfx, "prach_idx")) {
        auto v = parse_size(*pri);
        if (!v || *v > 63) return make_error(ErrorCode::InvalidArgument, "PRACH preamble 0..63");
        cfg.prach_preamble_idx = *v;
    }
    const std::size_t max_root = (cfg.prach_format == 4) ? 137u : 837u;
    const std::size_t max_ncs = (cfg.prach_format == 4) ? 138u : 838u;
    if (auto prr = find_prefixed(pm, pfx, "prach_root")) {
        auto v = parse_size(*prr);
        if (!v || *v > max_root) {
            return make_error(ErrorCode::InvalidArgument,
                              "PRACH root out of range [0, " + std::to_string(max_root) + "]");
        }
        cfg.prach_root_seq_idx = *v;
    }
    if (auto ncs = find_prefixed(pm, pfx, "prach_ncs")) {
        auto v = parse_size(*ncs);
        if (!v || *v > max_ncs) {
            return make_error(ErrorCode::InvalidArgument,
                              "LTE prach_ncs out of range [0, " + std::to_string(max_ncs) + "]");
        }
        cfg.prach_ncs = *v;
    }
    if (auto prbo = find_prefixed(pm, pfx, "prach_rb_offset")) {
        auto v = parse_size(*prbo);
        if (!v || cfg.bw.n_rb < 6 || *v > cfg.bw.n_rb - 6) {
            return make_error(ErrorCode::InvalidArgument, "LTE prach_rb_offset exceeds carrier");
        }
        cfg.prach_rb_offset = *v;
    }
    if (auto comb = find_prefixed(pm, pfx, "srs_comb")) {
        auto v = parse_size(*comb);
        if (!v || *v > 1) return make_error(ErrorCode::InvalidArgument, "LTE srs_comb must be 0 or 1");
        cfg.srs_comb = *v;
    }
    return {};
}

[[nodiscard]] Result<void> parse_lte_timing_and_limits(const ParameterMap& pm,
                                                       std::string_view pfx,
                                                       LteResolvedConfig& cfg) {
    cfg.half_sc_shift = (cfg.dir == LteLinkDir::Uplink);
    if (auto hs = find_prefixed(pm, pfx, "half_sc_shift")) {
        auto b = threegpp::parse_3gpp_bool(*hs, "half_sc_shift");
        if (!b) return std::unexpected(b.error());
        cfg.half_sc_shift = *b;
    }
    if (auto idl = find_prefixed(pm, pfx, "idle_us")) {
        auto v = parse_double(*idl);
        if (!v || !std::isfinite(*v) || *v < 0.0 || *v > 100000.0) {
            return make_error(ErrorCode::InvalidArgument, "LTE idle_us must be in [0, 100000]");
        }
        cfg.idle_us = *v;
    }
    if (auto sf = find_prefixed(pm, pfx, "subframes")) {
        auto v = parse_size(*sf);
        if (!v || *v < 1 || *v > 10) {
            return make_error(ErrorCode::InvalidArgument, "LTE subframes must be in 1..10");
        }
        cfg.num_subframes = *v;
    }
    if (auto evm_l = find_prefixed(pm, pfx, "evm_limit_pct")) {
        auto v = parse_double(*evm_l);
        if (!v || !std::isfinite(*v) || *v <= 0.0) {
            return make_error(ErrorCode::InvalidArgument, "Invalid evm_limit_pct");
        }
        cfg.evm_limit_pct = *v;
    }
    if (auto aclr_l = find_prefixed(pm, pfx, "aclr_limit_dbc")) {
        auto v = parse_double(*aclr_l);
        if (!v || !std::isfinite(*v)) {
            return make_error(ErrorCode::InvalidArgument, "Invalid aclr_limit_dbc");
        }
        cfg.aclr_limit_dbc = *v;
    }
    if (auto fe_l = find_prefixed(pm, pfx, "freq_err_limit_ppm")) {
        auto v = parse_double(*fe_l);
        if (!v || !std::isfinite(*v) || *v <= 0.0) {
            return make_error(ErrorCode::InvalidArgument, "Invalid freq_err_limit_ppm");
        }
        cfg.freq_err_limit_ppm = *v;
    }
    return {};
}

} // namespace

Result<LteResolvedConfig> resolve_lte_config(const ParameterMap& params,
                                             std::string_view cc_prefix) {
    LteResolvedConfig cfg;
    if (auto r = apply_preset_if_any(params, cc_prefix, cfg); !r) return std::unexpected(r.error());
    if (auto r = parse_common_fields(params, cc_prefix, cfg); !r) return std::unexpected(r.error());
    if (auto r = parse_channel_and_alloc(params, cc_prefix, cfg); !r) {
        return std::unexpected(r.error());
    }
    if (auto r = parse_lte_mcs_and_ids(params, cc_prefix, cfg); !r) {
        return std::unexpected(r.error());
    }
    if (auto r = parse_lte_pucch_uci_options(params, cc_prefix, cfg); !r) {
        return std::unexpected(r.error());
    }
    if (auto r = parse_lte_prach_srs_options(params, cc_prefix, cfg); !r) {
        return std::unexpected(r.error());
    }
    if (auto r = parse_lte_timing_and_limits(params, cc_prefix, cfg); !r) {
        return std::unexpected(r.error());
    }
    cfg.prach_rb_offset = std::min(cfg.prach_rb_offset,
                                   (cfg.bw.n_rb >= 6) ? (cfg.bw.n_rb - 6) : 0);
    return cfg;
}

} // namespace astrolabe::standards::lte
