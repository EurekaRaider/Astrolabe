#include "nr_internal.hpp"

#include <astrolabe/core/string_utils.hpp>

#include <algorithm>
#include <array>
#include <charconv>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <string_view>
#include <system_error>

namespace astrolabe::standards::nr {

namespace {

struct NrPresetRow {
    std::string_view name;
    NrLinkDir dir;
    int bw_mhz;
    int scs_khz;
    bool transform_precoding;
    threegpp::ModScheme mod;
    int mcs;
    std::string_view dl_profile;
};

constexpr std::array<NrPresetRow, 15> kNrPresets{{
    {"G-FR1-A1-1", NrLinkDir::Uplink, 20, 15, false, threegpp::ModScheme::Qpsk, 4, "RMC"},
    {"G-FR1-A1-2", NrLinkDir::Uplink, 20, 30, false, threegpp::ModScheme::Qpsk, 4, "RMC"},
    {"G-FR1-A1-5", NrLinkDir::Uplink, 100, 30, false, threegpp::ModScheme::Qpsk, 4, "RMC"},
    {"UL_DFT_PI2BPSK", NrLinkDir::Uplink, 20, 30, true, threegpp::ModScheme::Pi2Bpsk, 2, "RMC"},
    {"UL_DFT_64QAM", NrLinkDir::Uplink, 50, 30, true, threegpp::ModScheme::Qam64, 18, "RMC"},
    {"UL_CP_256QAM", NrLinkDir::Uplink, 100, 30, false, threegpp::ModScheme::Qam256, 25, "RMC"},
    {"REDCAP_20M", NrLinkDir::Uplink, 20, 30, false, threegpp::ModScheme::Qam64, 17, "RMC"},
    {"DL_RMC_20M", NrLinkDir::Downlink, 20, 30, false, threegpp::ModScheme::Qam64, 17, "RMC"},
    {"DL_RMC_100M", NrLinkDir::Downlink, 100, 30, false, threegpp::ModScheme::Qam256, 24, "RMC"},
    {"NR-FR1-TM1.1", NrLinkDir::Downlink, 100, 30, false, threegpp::ModScheme::Qpsk, 4, "NR-FR1-TM1.1"},
    {"NR-FR1-TM1.2", NrLinkDir::Downlink, 100, 30, false, threegpp::ModScheme::Qpsk, 4, "NR-FR1-TM1.2"},
    {"NR-FR1-TM2", NrLinkDir::Downlink, 100, 30, false, threegpp::ModScheme::Qam64, 18, "NR-FR1-TM2"},
    {"NR-FR1-TM2A", NrLinkDir::Downlink, 100, 30, false, threegpp::ModScheme::Qam256, 25, "NR-FR1-TM2A"},
    {"NR-FR1-TM3.1", NrLinkDir::Downlink, 100, 30, false, threegpp::ModScheme::Qam64, 18, "NR-FR1-TM3.1"},
    {"NR-FR1-TM3.1A", NrLinkDir::Downlink, 100, 30, false, threegpp::ModScheme::Qam256, 25, "NR-FR1-TM3.1A"},
}};

struct NrUlChAlias {
    std::string_view alias;
    NrUlChannel ch;
};

constexpr std::array<NrUlChAlias, 6> kNrUlChAliases{{
    {"PUSCH", NrUlChannel::Pusch}, {"ULSCH", NrUlChannel::Pusch}, {"PUCCH", NrUlChannel::Pucch},
    {"PRACH", NrUlChannel::Prach}, {"RACH", NrUlChannel::Prach},  {"SRS", NrUlChannel::Srs},
}};

[[nodiscard]] std::optional<std::string> find_nr_key(const ParameterMap& pm,
                                                     std::string_view pfx,
                                                     std::string_view key) {
    if (!pfx.empty()) {
        if (auto it = pm.find(std::string(pfx) + std::string(key)); it != pm.end()) {
            return it->second;
        }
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

struct NrMcsEntry {
    threegpp::ModScheme mod;
    std::uint16_t rate_x1024;
};

// 3GPP TS 38.214 Table 5.1.3.1-2 (256-QAM MCS index table 2) target code rate R * 1024.
constexpr std::array<NrMcsEntry, 28> kNrMcsTable2{{
    {threegpp::ModScheme::Qpsk, 120},   {threegpp::ModScheme::Qpsk, 193},
    {threegpp::ModScheme::Qpsk, 308},   {threegpp::ModScheme::Qpsk, 449},
    {threegpp::ModScheme::Qpsk, 602},   {threegpp::ModScheme::Qam16, 378},
    {threegpp::ModScheme::Qam16, 434},  {threegpp::ModScheme::Qam16, 490},
    {threegpp::ModScheme::Qam16, 553},  {threegpp::ModScheme::Qam16, 616},
    {threegpp::ModScheme::Qam16, 658},  {threegpp::ModScheme::Qam64, 466},
    {threegpp::ModScheme::Qam64, 517},  {threegpp::ModScheme::Qam64, 567},
    {threegpp::ModScheme::Qam64, 616},  {threegpp::ModScheme::Qam64, 666},
    {threegpp::ModScheme::Qam64, 719},  {threegpp::ModScheme::Qam64, 772},
    {threegpp::ModScheme::Qam64, 822},  {threegpp::ModScheme::Qam64, 873},
    {threegpp::ModScheme::Qam256, 683}, {threegpp::ModScheme::Qam256, 711},
    {threegpp::ModScheme::Qam256, 754}, {threegpp::ModScheme::Qam256, 797},
    {threegpp::ModScheme::Qam256, 841}, {threegpp::ModScheme::Qam256, 885},
    {threegpp::ModScheme::Qam256, 917}, {threegpp::ModScheme::Qam256, 948},
}};

[[nodiscard]] Result<bool> parse_size_range(const ParameterMap& pm,
                                            std::string_view pfx,
                                            std::string_view key,
                                            std::size_t min_v,
                                            std::size_t max_v,
                                            std::string_view err_msg,
                                            std::size_t& dst) {
    const auto raw = find_nr_key(pm, pfx, key);
    if (!raw) return false;
    auto v = threegpp::parse_3gpp_size_range(*raw, err_msg, min_v, max_v);
    if (!v) return std::unexpected(v.error());
    dst = *v;
    return true;
}

[[nodiscard]] Result<void> parse_opt_double(const ParameterMap& pm,
                                            std::string_view pfx,
                                            std::string_view key,
                                            bool require_positive,
                                            std::string_view err_msg,
                                            std::optional<double>& dst) {
    const auto raw = find_nr_key(pm, pfx, key);
    if (!raw) return {};
    auto v = parse_double(*raw);
    if (!v || !std::isfinite(*v) || (require_positive && *v <= 0.0)) {
        return make_error(ErrorCode::InvalidArgument, std::string(err_msg));
    }
    dst = *v;
    return {};
}

[[nodiscard]] std::size_t compute_nr_tbs_bits(std::size_t rb_num,
                                              threegpp::ModScheme mod,
                                              int mcs) noexcept {
    const std::size_t qm = threegpp::bits_per_symbol(mod);
    const auto idx = static_cast<std::size_t>(std::clamp(mcs, 0, 27));
    const double rate = std::clamp(static_cast<double>(kNrMcsTable2[idx].rate_x1024) / 1024.0,
                                   0.10, 0.85);
    const double est = static_cast<double>(rb_num * 12 * 10 * qm) * rate;
    // Default auto-TBS stays within single BG1 CB ceiling (8400 + 24 <= 8448); explicit `tbs`
    // overrides up to 65536 bits exercise multi-CB CRC-24B segmentation.
    const auto clamped = static_cast<std::size_t>(std::clamp(est, 48.0, 8400.0));
    return (clamped / 8) * 8;
}

[[nodiscard]] Result<void> apply_nr_preset(const ParameterMap& pm,
                                           std::string_view pfx,
                                           NrResolvedConfig& cfg) {
    const auto p_str = find_nr_key(pm, pfx, "preset");
    if (!p_str) return {};
    const std::string up = to_upper(trim(*p_str));
    if (up.empty() || up == "NONE" || up == "CUSTOM") return {};
    for (const auto& row : kNrPresets) {
        if (up != row.name) continue;
        auto g = lookup_nr_fr1_grid(row.bw_mhz, row.scs_khz);
        if (!g) return std::unexpected(g.error());
        cfg.dir = row.dir;
        cfg.grid = *g;
        cfg.rb_start = 0;
        cfg.rb_num = g->max_rb;
        cfg.transform_precoding = row.transform_precoding;
        cfg.mod = row.mod;
        cfg.mcs = row.mcs;
        cfg.dl_profile = std::string(row.dl_profile);
        return {};
    }
    return make_error(ErrorCode::InvalidArgument, "Unknown NR5G preset: '" + up + "'");
}

[[nodiscard]] Result<void> parse_nr_numerology_and_alloc(const ParameterMap& pm,
                                                         std::string_view pfx,
                                                         NrResolvedConfig& cfg) {
    int bw_mhz = cfg.grid.bw_mhz;
    int scs_khz = cfg.grid.scs_khz;
    bool grid_changed = false;
    if (auto b = find_nr_key(pm, pfx, "bw")) {
        auto v = parse_int(*b);
        if (!v) return std::unexpected(v.error());
        bw_mhz = *v;
        grid_changed = true;
    }
    if (auto s = find_nr_key(pm, pfx, "scs")) {
        auto v = parse_int(*s);
        if (!v) return std::unexpected(v.error());
        scs_khz = *v;
        grid_changed = true;
    }
    auto rb_len_opt = find_nr_key(pm, pfx, "rb_num");
    if (!rb_len_opt) rb_len_opt = find_nr_key(pm, pfx, "rb_len");
    if (grid_changed) {
        auto g = lookup_nr_fr1_grid(bw_mhz, scs_khz);
        if (!g) return std::unexpected(g.error());
        cfg.grid = *g;
        cfg.rb_num = rb_len_opt.has_value() ? std::min(cfg.rb_num, g->max_rb) : g->max_rb;
    }
    if (auto rbs = find_nr_key(pm, pfx, "rb_start")) {
        auto v = parse_size(*rbs);
        if (!v) return std::unexpected(v.error());
        cfg.rb_start = *v;
    }
    if (rb_len_opt) {
        auto v = parse_size(*rb_len_opt);
        if (!v || *v == 0) return make_error(ErrorCode::InvalidArgument, "NR rb_num must be >= 1");
        cfg.rb_num = *v;
    } else if (cfg.ul_ch == NrUlChannel::Pucch) {
        cfg.rb_num = 1;
    }
    if (cfg.ul_ch == NrUlChannel::Pucch &&
        (cfg.pucch_format == 0 || cfg.pucch_format == 1 || cfg.pucch_format == 4)) {
        cfg.rb_num = 1;
    }
    if (cfg.rb_start + cfg.rb_num > cfg.grid.max_rb) {
        return make_error(ErrorCode::InvalidArgument,
                          "NR5G RB allocation exceeds FR1 BWP max_rb (" +
                              std::to_string(cfg.grid.max_rb) + ")");
    }
    return {};
}

[[nodiscard]] Result<void> parse_nr_channel_and_dir(const ParameterMap& pm,
                                                    std::string_view pfx,
                                                    NrResolvedConfig& cfg) {
    if (auto dup = find_nr_key(pm, pfx, "duplex")) {
        const std::string u = to_upper(trim(*dup));
        if (u == "FDD") cfg.duplex = NrDuplex::Fdd;
        else if (u == "TDD") cfg.duplex = NrDuplex::Tdd;
        else return make_error(ErrorCode::InvalidArgument, "Invalid NR duplex: " + u);
    }
    if (auto dir_s = find_nr_key(pm, pfx, "dir")) {
        const std::string u = to_upper(trim(*dir_s));
        if (u == "DL" || u == "DOWNLINK") cfg.dir = NrLinkDir::Downlink;
        else if (u == "UL" || u == "UPLINK") cfg.dir = NrLinkDir::Uplink;
        else return make_error(ErrorCode::InvalidArgument, "Invalid NR link dir: " + u);
    }
    const auto ch_s = find_nr_key(pm, pfx, "ch");
    if (!ch_s) return {};
    const std::string u = to_upper(trim(*ch_s));
    if (u == "PDSCH" || u == "DL" || u.rfind("NR-FR1-TM", 0) == 0) {
        cfg.dir = NrLinkDir::Downlink;
        if (u.rfind("NR-FR1-TM", 0) == 0) cfg.dl_profile = u;
        return {};
    }
    for (const auto& r : kNrUlChAliases) {
        if (u != r.alias) continue;
        cfg.ul_ch = r.ch;
        if (!find_nr_key(pm, pfx, "dir").has_value()) cfg.dir = NrLinkDir::Uplink;
        return {};
    }
    return make_error(ErrorCode::InvalidArgument, "Unknown NR5G channel: " + u);
}

[[nodiscard]] Result<void> parse_nr_waveform_and_mcs(const ParameterMap& pm,
                                                     std::string_view pfx,
                                                     NrResolvedConfig& cfg) {
    if (auto tp = find_nr_key(pm, pfx, "tp")) {
        const std::string u = to_upper(trim(*tp));
        if (u == "1" || u == "ON" || u == "TRUE" || u == "DFTSOFDM") cfg.transform_precoding = true;
        else if (u == "0" || u == "OFF" || u == "FALSE" || u == "CPOFDM") cfg.transform_precoding = false;
        else return make_error(ErrorCode::InvalidArgument, "Invalid NR tp flag: " + u);
    }
    if (auto wf = find_nr_key(pm, pfx, "waveform")) {
        const std::string u = to_upper(trim(*wf));
        if (u == "DFTS" || u == "DFT-S-OFDM" || u == "DFTSOFDM") cfg.transform_precoding = true;
        else if (u == "CP" || u == "CPOFDM" || u == "CP-OFDM") cfg.transform_precoding = false;
        else return make_error(ErrorCode::InvalidArgument, "Invalid NR waveform type: " + u);
    }
    if (auto mt = find_nr_key(pm, pfx, "dmrs_type_map")) {
        const std::string u = to_upper(trim(*mt));
        if (u != "A" && u != "B") return make_error(ErrorCode::InvalidArgument, "dmrs_type_map A/B");
        cfg.dmrs_mapping_type = u[0];
    }
    if (auto dt = find_nr_key(pm, pfx, "dmrs_type")) {
        auto v = threegpp::parse_3gpp_int_range(*dt, "dmrs_type", 1, 2);
        if (!v) return std::unexpected(v.error());
        cfg.dmrs_config_type = *v;
    }
    if (auto dd = find_nr_key(pm, pfx, "dual_dmrs")) {
        auto v = threegpp::parse_3gpp_bool(*dd, "dual_dmrs");
        if (!v) return std::unexpected(v.error());
        cfg.dual_dmrs = *v;
    }
    if (auto ms = find_nr_key(pm, pfx, "mcs")) {
        auto v = threegpp::parse_3gpp_int_range(*ms, "mcs", 0, 27);
        if (!v) return std::unexpected(v.error());
        cfg.mcs = *v;
        cfg.mod = kNrMcsTable2[static_cast<std::size_t>(*v)].mod;
    }
    if (auto mod_s = find_nr_key(pm, pfx, "mod")) {
        auto m = threegpp::parse_mod_scheme(*mod_s);
        if (!m) return std::unexpected(m.error());
        cfg.mod = *m;
    }
    if (cfg.mod == threegpp::ModScheme::Pi2Bpsk) cfg.transform_precoding = true;
    cfg.tbs_bits = compute_nr_tbs_bits(cfg.rb_num, cfg.mod, cfg.mcs);
    if (auto r = parse_size_range(pm, pfx, "tbs", 24, 65536, "Invalid tbs", cfg.tbs_bits); !r) {
        return std::unexpected(r.error());
    }
    return {};
}

[[nodiscard]] Result<void> parse_nr_pucch_and_uci(const ParameterMap& pm,
                                                  std::string_view pfx,
                                                  NrResolvedConfig& cfg) {
    if (auto pf = find_nr_key(pm, pfx, "pucch_fmt")) {
        auto v = parse_int(*pf);
        if (!v || *v < 0 || *v > 4) return make_error(ErrorCode::InvalidArgument, "NR PUCCH 0..4");
        cfg.pucch_format = *v;
    }
    if (auto r = parse_size_range(pm, pfx, "uci_bits", 1, 128, "NR uci_bits", cfg.uci_bits); !r) {
        return std::unexpected(r.error());
    }
    if (auto up = find_nr_key(pm, pfx, "uci_payload")) {
        auto v = threegpp::parse_3gpp_u32(*up, "uci_payload");
        if (!v) return std::unexpected(v.error());
        cfg.expected_uci_payload = *v;
    }
    if (auto ol = find_nr_key(pm, pfx, "pucch_occ_len")) {
        auto v = parse_size(*ol);
        if (!v || (*v != 2 && *v != 4)) {
            return make_error(ErrorCode::InvalidArgument, "NR pucch_occ_len must be 2 or 4");
        }
        cfg.pucch_occ_len = *v;
    }
    if (auto r = parse_size_range(pm, pfx, "pucch_occ_idx", 0, cfg.pucch_occ_len - 1,
                                  "NR pucch_occ_idx out of range", cfg.pucch_occ_idx);
        !r) {
        return std::unexpected(r.error());
    }
    if (auto mux = find_nr_key(pm, pfx, "mux_uci")) {
        auto v = threegpp::parse_3gpp_bool(*mux, "mux_uci");
        if (!v) return std::unexpected(v.error());
        cfg.pusch_mux_uci = *v;
    }
    return {};
}

// 3GPP TS 38.211 Table 6.3.3.2-1 PRACH occupied resource blocks N_RB^RA (0 if unknown format).
[[nodiscard]] std::size_t nr_prach_occupied_rbs(std::string_view fmt, int scs_khz) noexcept {
    const std::size_t rb_bw_khz = static_cast<std::size_t>(std::max(15, scs_khz)) * 12u;
    if (fmt == "0" || fmt == "1" || fmt == "2") return (1080u + rb_bw_khz - 1u) / rb_bw_khz;
    if (fmt == "3") return (4320u + rb_bw_khz - 1u) / rb_bw_khz;
    for (std::string_view s : {"A1", "A2", "A3", "B1", "B4", "C0", "C2"}) {
        if (fmt == s) return 12u;
    }
    return 0u;
}

[[nodiscard]] Result<void> parse_nr_prach_and_srs(const ParameterMap& pm,
                                                  std::string_view pfx,
                                                  NrResolvedConfig& cfg,
                                                  bool& explicit_prach_rb_off) {
    if (auto prf = find_nr_key(pm, pfx, "prach_fmt")) cfg.prach_format = to_upper(trim(*prf));
    if (auto r = parse_size_range(pm, pfx, "prach_idx", 0, 63, "PRACH index 0..63",
                                  cfg.prach_preamble_idx); !r) return std::unexpected(r.error());
    if (auto r = parse_size_range(pm, pfx, "prach_root", 0, 837, "PRACH root 0..837",
                                  cfg.prach_root_seq_idx); !r) return std::unexpected(r.error());
    if (auto r = parse_size_range(pm, pfx, "prach_ncs", 1, 838, "PRACH ncs 1..838",
                                  cfg.prach_ncs); !r) return std::unexpected(r.error());
    auto pro = parse_size_range(pm, pfx, "prach_rb_offset", 0, cfg.grid.max_rb - 1,
                                "PRACH rb_offset exceeds BWP max_rb", cfg.prach_rb_offset);
    if (!pro) return std::unexpected(pro.error());
    explicit_prach_rb_off = *pro;

    if (auto ktc = find_nr_key(pm, pfx, "srs_comb")) {
        auto v = parse_size(*ktc);
        if (!v || (*v != 2 && *v != 4)) return make_error(ErrorCode::InvalidArgument, "SRS comb 2/4");
        cfg.srs_ktc = *v;
    }
    if (auto r = parse_size_range(pm, pfx, "srs_comb_off", 0, cfg.srs_ktc - 1,
                                  "NR srs_comb_off must be < srs_comb", cfg.srs_comb_off); !r) {
        return std::unexpected(r.error());
    }
    if (auto sym = find_nr_key(pm, pfx, "srs_symbols")) {
        auto v = parse_size(*sym);
        if (!v || (*v != 1 && *v != 2 && *v != 4)) {
            return make_error(ErrorCode::InvalidArgument, "NR srs_symbols must be 1, 2, or 4");
        }
        cfg.srs_symbols = *v;
    }
    if (cfg.dir == NrLinkDir::Uplink && cfg.ul_ch == NrUlChannel::Srs && cfg.rb_num < 4) {
        return make_error(ErrorCode::InvalidArgument, "NR5G SRS rb_num must be >= 4");
    }
    return {};
}

[[nodiscard]] Result<void> parse_nr_ids_timing_and_limits(const ParameterMap& pm,
                                                          std::string_view pfx,
                                                          NrResolvedConfig& cfg) {
    std::size_t cell_id_sz = cfg.cell_id;
    if (auto r = parse_size_range(pm, pfx, "cell_id", 0, 1007, "NR cell_id 0..1007", cell_id_sz);
        !r) return std::unexpected(r.error());
    cfg.cell_id = static_cast<std::uint16_t>(cell_id_sz);
    std::size_t rnti_sz = cfg.rnti;
    if (auto r = parse_size_range(pm, pfx, "rnti", 0, 65535, "Invalid NR RNTI", rnti_sz);
        !r) return std::unexpected(r.error());
    cfg.rnti = static_cast<std::uint16_t>(rnti_sz);
    if (auto r = parse_size_range(pm, pfx, "slot", 0, 79, "NR slot 0..79", cfg.slot_idx);
        !r) return std::unexpected(r.error());
    if (auto r = parse_size_range(pm, pfx, "slot_idx", 0, 79, "NR slot_idx 0..79", cfg.slot_idx);
        !r) return std::unexpected(r.error());
    if (auto pc_s = find_nr_key(pm, pfx, "pc")) {
        const std::string u = to_upper(trim(*pc_s));
        if (u == "PC2" || u == "2") cfg.power_class = NrPowerClass::Pc2_26dBm;
        else if (u == "PC3" || u == "3") cfg.power_class = NrPowerClass::Pc3_23dBm;
        else return make_error(ErrorCode::InvalidArgument, "Invalid NR power class: " + u);
    }
    if (auto idl = find_nr_key(pm, pfx, "idle_us")) {
        auto v = parse_double(*idl);
        if (!v || !std::isfinite(*v) || *v < 0.0) {
            return make_error(ErrorCode::InvalidArgument, "Invalid idle_us");
        }
        cfg.idle_us = *v;
    }
    if (auto r = parse_size_range(pm, pfx, "slots", 1, 20, "NR slots 1..20", cfg.num_slots);
        !r) return std::unexpected(r.error());
    if (auto r = parse_opt_double(pm, pfx, "evm_limit_pct", true, "Invalid evm_limit_pct",
                                  cfg.evm_limit_pct); !r) return std::unexpected(r.error());
    if (auto r = parse_opt_double(pm, pfx, "aclr_limit_dbc", false, "Invalid aclr_limit_dbc",
                                  cfg.aclr_limit_dbc); !r) return std::unexpected(r.error());
    return parse_opt_double(pm, pfx, "freq_err_limit_ppm", true, "Invalid freq_err_limit_ppm",
                            cfg.freq_err_limit_ppm);
}

} // namespace

Result<NrResolvedConfig> resolve_nr_config(const ParameterMap& params,
                                           std::string_view cc_prefix) {
    NrResolvedConfig cfg;
    if (auto def_g = lookup_nr_fr1_grid(20, 30)) cfg.grid = *def_g;
    if (auto r = apply_nr_preset(params, cc_prefix, cfg); !r) return std::unexpected(r.error());
    if (auto r = parse_nr_channel_and_dir(params, cc_prefix, cfg); !r) {
        return std::unexpected(r.error());
    }
    if (auto r = parse_nr_pucch_and_uci(params, cc_prefix, cfg); !r) {
        return std::unexpected(r.error());
    }
    if (auto r = parse_nr_numerology_and_alloc(params, cc_prefix, cfg); !r) {
        return std::unexpected(r.error());
    }
    if (auto r = parse_nr_waveform_and_mcs(params, cc_prefix, cfg); !r) {
        return std::unexpected(r.error());
    }
    bool explicit_prach_rb_off = false;
    if (auto r = parse_nr_prach_and_srs(params, cc_prefix, cfg, explicit_prach_rb_off); !r) {
        return std::unexpected(r.error());
    }
    if (auto r = parse_nr_ids_timing_and_limits(params, cc_prefix, cfg); !r) {
        return std::unexpected(r.error());
    }
    const std::size_t n_rb_ra = nr_prach_occupied_rbs(cfg.prach_format, cfg.grid.scs_khz);
    if (cfg.dir == NrLinkDir::Uplink && cfg.ul_ch == NrUlChannel::Prach && n_rb_ra == 0u) {
        return make_error(ErrorCode::InvalidArgument,
                          "Unsupported NR PRACH format: " + cfg.prach_format);
    }
    const std::size_t eff_ra = std::max<std::size_t>(1u, n_rb_ra);
    const std::size_t max_safe_off = (cfg.grid.max_rb >= eff_ra) ? (cfg.grid.max_rb - eff_ra) : 0;
    if (!explicit_prach_rb_off) cfg.prach_rb_offset = std::min(cfg.prach_rb_offset, max_safe_off);
    if (cfg.dir == NrLinkDir::Uplink && cfg.ul_ch == NrUlChannel::Prach &&
        cfg.prach_rb_offset + n_rb_ra > cfg.grid.max_rb) {
        return make_error(ErrorCode::InvalidArgument,
                          "NR5G PRACH allocation (rb_offset + N_RB_RA) exceeds BWP max_rb");
    }
    return cfg;
}

} // namespace astrolabe::standards::nr
