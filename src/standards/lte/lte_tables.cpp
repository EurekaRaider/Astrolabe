#include "lte_internal.hpp"

#include <astrolabe/core/string_utils.hpp>

#include <algorithm>
#include <array>
#include <cmath>

namespace astrolabe::standards::lte {

namespace {

constexpr std::array<LteBwSpec, 6> kLteBws{{
    {1.4, 6, 128},
    {3.0, 15, 256},
    {5.0, 25, 512},
    {10.0, 50, 1024},
    {15.0, 75, 1536},
    {20.0, 100, 2048},
}};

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
    {"ETM_2", LteLinkDir::Downlink, 20.0, 100, threegpp::ModScheme::Qam64, 20, "ETM_2"},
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

std::optional<std::string> find_prefixed(const ParameterMap& pm,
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

std::size_t compute_lte_tbs_bits(std::size_t rb_num,
                                 threegpp::ModScheme mod,
                                 int mcs) noexcept {
    // 3GPP-proportional TBS quantized to 8-bit byte boundary within valid QPP block range.
    const std::size_t qm = threegpp::bits_per_symbol(mod);
    const double code_rate = std::clamp(0.18 + 0.025 * static_cast<double>(std::clamp(mcs, 0, 28)),
                                        0.15, 0.85);
    const double raw_bits = static_cast<double>(rb_num * 12 * 10 * qm) * code_rate - 24.0;
    const auto clamped = static_cast<std::size_t>(std::clamp(raw_bits, 40.0, 6120.0));
    return (clamped / 8) * 8;
}

Result<void> apply_preset_if_any(const ParameterMap& pm,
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

Result<void> parse_common_fields(const ParameterMap& pm,
                                 std::string_view pfx,
                                 LteResolvedConfig& cfg) {
    if (auto dup = find_prefixed(pm, pfx, "duplex")) {
        const std::string u = to_upper(trim(*dup));
        if (u == "TDD") {
            cfg.duplex = LteDuplex::Tdd;
            if (cfg.idle_us <= 0.0) cfg.idle_us = 1000.0;
        } else if (u == "FDD") {
            cfg.duplex = LteDuplex::Fdd;
        } else {
            return make_error(ErrorCode::InvalidArgument, "Invalid LTE duplex: " + u);
        }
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

Result<void> parse_channel_and_alloc(const ParameterMap& pm,
                                     std::string_view pfx,
                                     LteResolvedConfig& cfg) {
    if (auto ch_s = find_prefixed(pm, pfx, "ch")) {
        const std::string u = to_upper(trim(*ch_s));
        if (u == "PDSCH" || u == "DL" || u.rfind("ETM", 0) == 0) {
            cfg.dir = LteLinkDir::Downlink;
            if (u.rfind("ETM", 0) == 0) cfg.dl_profile = u;
        } else {
            bool matched = false;
            for (const auto& r : kUlChAliases) {
                if (u == r.alias) {
                    cfg.ul_ch = r.ch;
                    if (!find_prefixed(pm, pfx, "dir").has_value()) cfg.dir = LteLinkDir::Uplink;
                    matched = true;
                    break;
                }
            }
            if (!matched) {
                return make_error(ErrorCode::InvalidArgument, "Unknown LTE channel: " + u);
            }
        }
    }
    auto rb_len_opt = find_prefixed(pm, pfx, "rb_num");
    if (!rb_len_opt) rb_len_opt = find_prefixed(pm, pfx, "rb_len");
    if (!rb_len_opt && find_prefixed(pm, pfx, "bw").has_value() &&
        !find_prefixed(pm, pfx, "preset").has_value()) {
        cfg.rb_num = cfg.bw.n_rb;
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
    if (cfg.rb_start + cfg.rb_num > cfg.bw.n_rb) {
        return make_error(ErrorCode::InvalidArgument,
                          "LTE RB allocation exceeds carrier N_RB (" +
                              std::to_string(cfg.bw.n_rb) + ")");
    }
    return {};
}

Result<void> parse_lte_mcs_and_ids(const ParameterMap& pm,
                                   std::string_view pfx,
                                   LteResolvedConfig& cfg) {
    if (auto ms = find_prefixed(pm, pfx, "mcs")) {
        auto v = parse_int(*ms);
        if (!v || *v < 0 || *v > 28) {
            return make_error(ErrorCode::InvalidArgument, "LTE MCS must be in [0, 28]");
        }
        cfg.mcs = *v;
        cfg.mod = (*v <= 9) ? threegpp::ModScheme::Qpsk
                            : (*v <= 16 ? threegpp::ModScheme::Qam16
                                        : (*v <= 24 ? threegpp::ModScheme::Qam64
                                                    : threegpp::ModScheme::Qam256));
    }
    if (auto mod_s = find_prefixed(pm, pfx, "mod")) {
        auto m = threegpp::parse_mod_scheme(*mod_s);
        if (!m) return std::unexpected(m.error());
        cfg.mod = *m;
    }
    cfg.tbs_bits = compute_lte_tbs_bits(cfg.rb_num, cfg.mod, cfg.mcs);
    if (auto tbs_s = find_prefixed(pm, pfx, "tbs")) {
        auto v = parse_size(*tbs_s);
        if (!v || *v < 16 || *v > 6120) {
            return make_error(ErrorCode::InvalidArgument, "LTE tbs override must be in [16, 6120]");
        }
        cfg.tbs_bits = *v;
    }
    if (auto cid = find_prefixed(pm, pfx, "cell_id")) {
        auto v = parse_u64(*cid);
        if (!v || *v > 503) return make_error(ErrorCode::InvalidArgument, "LTE cell_id in [0,503]");
        cfg.cell_id = static_cast<std::uint16_t>(*v);
    }
    if (auto rnti = find_prefixed(pm, pfx, "rnti")) {
        auto v = parse_u64(*rnti);
        if (!v || *v > 65535) return make_error(ErrorCode::InvalidArgument, "Invalid RNTI");
        cfg.rnti = static_cast<std::uint16_t>(*v);
    }
    return {};
}

Result<void> parse_lte_subchannel_options(const ParameterMap& pm,
                                          std::string_view pfx,
                                          LteResolvedConfig& cfg) {
    if (auto pf = find_prefixed(pm, pfx, "pucch_fmt")) {
        const std::string u = to_upper(trim(*pf));
        constexpr std::array<std::string_view, 9> kValidPucch{{
            "1", "1A", "1B", "2", "2A", "2B", "3", "4", "5"}};
        if (std::find(kValidPucch.begin(), kValidPucch.end(), u) == kValidPucch.end()) {
            return make_error(ErrorCode::InvalidArgument, "Invalid LTE PUCCH format: " + u);
        }
        cfg.pucch_format = u;
    }
    if (auto ub = find_prefixed(pm, pfx, "uci_bits")) {
        auto v = parse_size(*ub);
        if (!v || *v < 1 || *v > 64) {
            return make_error(ErrorCode::InvalidArgument, "LTE uci_bits must be in [1, 64]");
        }
        cfg.uci_bits = *v;
    }
    if (auto mux = find_prefixed(pm, pfx, "mux_uci")) {
        const std::string u = to_upper(trim(*mux));
        if (u == "1" || u == "ON" || u == "TRUE") cfg.pusch_mux_uci = true;
        else if (u == "0" || u == "OFF" || u == "FALSE") cfg.pusch_mux_uci = false;
        else return make_error(ErrorCode::InvalidArgument, "Invalid LTE mux_uci flag: " + u);
    }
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
    return {};
}

Result<void> parse_lte_timing_and_limits(const ParameterMap& pm,
                                         std::string_view pfx,
                                         LteResolvedConfig& cfg) {
    if (auto idl = find_prefixed(pm, pfx, "idle_us")) {
        auto v = parse_double(*idl);
        if (!v || !std::isfinite(*v) || *v < 0.0) {
            return make_error(ErrorCode::InvalidArgument, "Invalid idle_us");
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

Result<LteBwSpec> lookup_lte_bw(double bw_mhz) {
    for (const auto& s : kLteBws) {
        if (std::abs(bw_mhz - s.bw_mhz) <= 0.15) return s;
    }
    return make_error(ErrorCode::InvalidArgument,
                      "Unsupported LTE bandwidth (expected 1.4, 3, 5, 10, 15, or 20 MHz)");
}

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
    if (auto r = parse_lte_subchannel_options(params, cc_prefix, cfg); !r) {
        return std::unexpected(r.error());
    }
    if (auto r = parse_lte_timing_and_limits(params, cc_prefix, cfg); !r) {
        return std::unexpected(r.error());
    }
    cfg.prach_rb_offset = std::min(cfg.prach_rb_offset,
                                   (cfg.bw.n_rb >= 6) ? (cfg.bw.n_rb - 6) : 0);
    return cfg;
}

threegpp::SlotGridSpec make_lte_slot_grid(const LteBwSpec& bw,
                                          bool is_downlink,
                                          bool half_sc_shift,
                                          double capture_fs_hz) noexcept {
    threegpp::SlotGridSpec g;
    g.scs_hz = 15000.0;
    g.total_rb = bw.n_rb;
    g.symbols_per_slot = 14;
    g.mu = 0;
    g.null_dc_subcarrier = is_downlink;
    g.half_subcarrier_shift = half_sc_shift;
    g.n_fft = bw.default_n_fft;

    // Allow zero-copy oversampled 30.72M-family captures (e.g. 15 MHz @ 30.72 MSps => 2048 FFT,
    // or 20 MHz @ 61.44 MSps => 4096 FFT for single-shot ACLR!).
    for (std::size_t cand : {128u, 256u, 512u, 1024u, 1536u, 2048u, 4096u, 8192u}) {
        if (cand >= bw.default_n_fft &&
            std::abs(capture_fs_hz - static_cast<double>(cand) * 15000.0) <= 2.0) {
            g.n_fft = cand;
            break;
        }
    }
    return g;
}

double lte_normative_evm_limit_pct(threegpp::ModScheme mod) noexcept {
    // 3GPP TS 36.521-1 Table 6.5.2.1.1-1 normative PUSCH/PUCCH EVM limits.
    switch (mod) {
    case threegpp::ModScheme::Pi2Bpsk:
    case threegpp::ModScheme::Bpsk:
        return 30.0;
    case threegpp::ModScheme::Qpsk:
        return 17.5;
    case threegpp::ModScheme::Qam16:
        return 12.5;
    case threegpp::ModScheme::Qam64:
        return 8.0;
    case threegpp::ModScheme::Qam256:
        return 3.5;
    }
    return 17.5;
}

std::vector<threegpp::SemLimitSegment> build_lte_sem_segments(double bw_mhz) {
    // 3GPP TS 36.521-1 Table 6.6.2.1.5-1 General E-UTRA Spectrum Emission Mask.
    if (bw_mhz <= 1.5) {
        return {
            {0.0, 1.0e6, -10.0, -10.0, 30e3},
            {1.0e6, 2.5e6, -10.0, -10.0, 1.0e6},
            {2.5e6, 2.8e6, -25.0, -25.0, 1.0e6},
        };
    }
    if (bw_mhz <= 3.1) {
        return {
            {0.0, 1.0e6, -13.0, -13.0, 30e3},
            {1.0e6, 5.0e6, -10.0, -10.0, 1.0e6},
            {5.0e6, 6.0e6, -25.0, -25.0, 1.0e6},
        };
    }
    const double outer_end = (bw_mhz <= 5.1) ? 10.0e6 : (bw_mhz <= 10.1 ? 15.0e6 : 25.0e6);
    const double mid_end = (bw_mhz <= 5.1) ? 6.0e6 : (bw_mhz <= 10.1 ? 10.0e6 : 20.0e6);
    const double close_lim = (bw_mhz <= 5.1) ? -15.0 : (bw_mhz <= 10.1 ? -18.0 : -20.0);
    return {
        {0.0, 1.0e6, close_lim, close_lim, 30e3},
        {1.0e6, 5.0e6, -10.0, -10.0, 1.0e6},
        {5.0e6, mid_end, -13.0, -13.0, 1.0e6},
        {mid_end, outer_end, -25.0, -25.0, 1.0e6},
    };
}

threegpp::AclrSpec build_lte_aclr_spec(const LteBwSpec& bw) noexcept {
    threegpp::AclrSpec s;
    s.carrier_bw_hz = bw.bw_hz();
    s.main_integ_bw_hz = bw.occupied_bw_hz();
    s.adj_offset_hz = bw.bw_hz();
    s.adj_integ_bw_hz = bw.occupied_bw_hz();
    s.utra1_offset_hz = 0.5 * bw.bw_hz() + 2.5e6;
    s.utra2_offset_hz = 0.5 * bw.bw_hz() + 7.5e6;
    s.utra_integ_bw_hz = 3.84e6;
    return s;
}

} // namespace astrolabe::standards::lte
