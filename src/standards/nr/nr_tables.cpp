#include "nr_internal.hpp"

#include <astrolabe/core/string_utils.hpp>

#include <algorithm>
#include <array>
#include <cmath>

namespace astrolabe::standards::nr {

namespace {

// Exact 3GPP TS 38.101-1 Table 5.3.2-1 FR1 Maximum Transmission Bandwidth Configuration N_RB.
constexpr std::array<NrFr1GridEntry, 34> kNrFr1GridTable{{
    // SCS = 15 kHz (mu = 0): 5..50 MHz
    {5, 15, 0, 25, 512},     {10, 15, 0, 52, 1024},   {15, 15, 0, 79, 1536},
    {20, 15, 0, 106, 2048},  {25, 15, 0, 133, 2048},  {30, 15, 0, 160, 2048},
    {40, 15, 0, 216, 4096},  {50, 15, 0, 270, 4096},
    // SCS = 30 kHz (mu = 1): 5..100 MHz
    {5, 30, 1, 11, 256},     {10, 30, 1, 24, 512},    {15, 30, 1, 38, 1024},
    {20, 30, 1, 51, 1024},   {25, 30, 1, 65, 1024},   {30, 30, 1, 78, 1024},
    {40, 30, 1, 106, 2048},  {50, 30, 1, 133, 2048},  {60, 30, 1, 162, 2048},
    {70, 30, 1, 189, 4096},  {80, 30, 1, 217, 4096},  {90, 30, 1, 245, 4096},
    {100, 30, 1, 273, 4096},
    // SCS = 60 kHz (mu = 2): 10..100 MHz
    {10, 60, 2, 11, 256},    {15, 60, 2, 18, 512},    {20, 60, 2, 24, 512},
    {25, 60, 2, 31, 512},    {30, 60, 2, 38, 1024},   {40, 60, 2, 51, 1024},
    {50, 60, 2, 65, 1024},   {60, 60, 2, 79, 1024},   {70, 60, 2, 93, 2048},
    {80, 60, 2, 107, 2048},  {90, 60, 2, 121, 2048},  {100, 60, 2, 135, 2048},
    {35, 30, 1, 92, 2048},
}};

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
    {"PUSCH", NrUlChannel::Pusch},
    {"ULSCH", NrUlChannel::Pusch},
    {"PUCCH", NrUlChannel::Pucch},
    {"PRACH", NrUlChannel::Prach},
    {"RACH", NrUlChannel::Prach},
    {"SRS", NrUlChannel::Srs},
}};

std::optional<std::string> find_nr_key(const ParameterMap& pm,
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

std::size_t compute_nr_tbs_bits(std::size_t rb_num,
                                threegpp::ModScheme mod,
                                int mcs) noexcept {
    const std::size_t qm = threegpp::bits_per_symbol(mod);
    const double rate = std::clamp(0.18 + 0.024 * static_cast<double>(std::clamp(mcs, 0, 27)),
                                   0.15, 0.82);
    const double est = static_cast<double>(rb_num * 12 * 10 * qm) * rate;
    // Keep within single QC-LDPC codeblock ceiling (8424 payload + 24 CRC = 8448 = 22 * 384).
    const auto clamped = static_cast<std::size_t>(std::clamp(est, 48.0, 7936.0));
    return (clamped / 8) * 8;
}

Result<void> apply_nr_preset(const ParameterMap& pm,
                             std::string_view pfx,
                             NrResolvedConfig& cfg) {
    const auto p_str = find_nr_key(pm, pfx, "preset");
    if (!p_str) return {};
    const std::string up = to_upper(trim(*p_str));
    if (up.empty() || up == "NONE" || up == "CUSTOM") return {};
    for (const auto& row : kNrPresets) {
        if (up == row.name) {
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
    }
    return make_error(ErrorCode::InvalidArgument, "Unknown NR5G preset: '" + up + "'");
}

Result<void> parse_nr_numerology_and_alloc(const ParameterMap& pm,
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
        if (!rb_len_opt.has_value()) {
            cfg.rb_num = g->max_rb;
        } else {
            cfg.rb_num = std::min(cfg.rb_num, g->max_rb);
        }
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
    }
    if (cfg.rb_start + cfg.rb_num > cfg.grid.max_rb) {
        return make_error(ErrorCode::InvalidArgument,
                          "NR5G RB allocation exceeds FR1 BWP max_rb (" +
                              std::to_string(cfg.grid.max_rb) + ")");
    }
    return {};
}

Result<void> parse_nr_channel_and_dir(const ParameterMap& pm,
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
        if (u == r.alias) {
            cfg.ul_ch = r.ch;
            if (!find_nr_key(pm, pfx, "dir").has_value()) cfg.dir = NrLinkDir::Uplink;
            return {};
        }
    }
    return make_error(ErrorCode::InvalidArgument, "Unknown NR5G channel: " + u);
}

Result<void> parse_nr_mcs_and_waveform(const ParameterMap& pm,
                                       std::string_view pfx,
                                       NrResolvedConfig& cfg) {
    if (auto tp = find_nr_key(pm, pfx, "tp")) {
        const std::string u = to_upper(trim(*tp));
        if (u == "1" || u == "ON" || u == "TRUE" || u == "DFTSOFDM") {
            cfg.transform_precoding = true;
        } else if (u == "0" || u == "OFF" || u == "FALSE" || u == "CPOFDM") {
            cfg.transform_precoding = false;
        } else {
            return make_error(ErrorCode::InvalidArgument, "Invalid NR transform precoding flag: " + u);
        }
    }
    if (auto wf = find_nr_key(pm, pfx, "waveform")) {
        const std::string u = to_upper(trim(*wf));
        if (u == "DFTS" || u == "DFT-S-OFDM" || u == "DFTSOFDM") {
            cfg.transform_precoding = true;
        } else if (u == "CP" || u == "CPOFDM" || u == "CP-OFDM") {
            cfg.transform_precoding = false;
        } else {
            return make_error(ErrorCode::InvalidArgument, "Invalid NR waveform type: " + u);
        }
    }
    if (auto ms = find_nr_key(pm, pfx, "mcs")) {
        auto v = parse_int(*ms);
        if (!v || *v < 0 || *v > 27) return make_error(ErrorCode::InvalidArgument, "NR MCS 0..27");
        cfg.mcs = *v;
        cfg.mod = (*v <= 4) ? threegpp::ModScheme::Qpsk
                            : (*v <= 10 ? threegpp::ModScheme::Qam16
                                        : (*v <= 19 ? threegpp::ModScheme::Qam64
                                                    : threegpp::ModScheme::Qam256));
    }
    if (auto mod_s = find_nr_key(pm, pfx, "mod")) {
        auto m = threegpp::parse_mod_scheme(*mod_s);
        if (!m) return std::unexpected(m.error());
        cfg.mod = *m;
    }
    if (cfg.mod == threegpp::ModScheme::Pi2Bpsk) cfg.transform_precoding = true;
    cfg.tbs_bits = compute_nr_tbs_bits(cfg.rb_num, cfg.mod, cfg.mcs);
    if (auto tbs_s = find_nr_key(pm, pfx, "tbs")) {
        auto v = parse_size(*tbs_s);
        if (!v || *v < 24 || *v > 7936) return make_error(ErrorCode::InvalidArgument, "Invalid tbs");
        cfg.tbs_bits = *v;
    }
    if (auto mt = find_nr_key(pm, pfx, "dmrs_type_map")) {
        const std::string u = to_upper(trim(*mt));
        if (u != "A" && u != "B") {
            return make_error(ErrorCode::InvalidArgument, "NR dmrs_type_map must be A or B");
        }
        cfg.dmrs_mapping_type = u[0];
    }
    return {};
}

Result<void> parse_nr_subchannels_and_timing(const ParameterMap& pm,
                                             std::string_view pfx,
                                             NrResolvedConfig& cfg) {
    if (auto pf = find_nr_key(pm, pfx, "pucch_fmt")) {
        auto v = parse_int(*pf);
        if (!v || *v < 0 || *v > 4) return make_error(ErrorCode::InvalidArgument, "NR PUCCH 0..4");
        cfg.pucch_format = *v;
    }
    if (auto ub = find_nr_key(pm, pfx, "uci_bits")) {
        auto v = parse_size(*ub);
        if (!v || *v < 1 || *v > 128) return make_error(ErrorCode::InvalidArgument, "NR uci_bits");
        cfg.uci_bits = *v;
    }
    if (auto mux = find_nr_key(pm, pfx, "mux_uci")) {
        const std::string u = to_upper(trim(*mux));
        cfg.pusch_mux_uci = (u == "1" || u == "ON" || u == "TRUE");
    }
    if (auto prf = find_nr_key(pm, pfx, "prach_fmt")) cfg.prach_format = to_upper(trim(*prf));
    if (auto pri = find_nr_key(pm, pfx, "prach_idx")) {
        auto v = parse_size(*pri);
        if (!v || *v > 63) return make_error(ErrorCode::InvalidArgument, "PRACH index 0..63");
        cfg.prach_preamble_idx = *v;
    }
    if (auto ktc = find_nr_key(pm, pfx, "srs_comb")) {
        auto v = parse_size(*ktc);
        if (!v || (*v != 2 && *v != 4)) {
            return make_error(ErrorCode::InvalidArgument, "NR SRS comb K_TC must be 2 or 4");
        }
        cfg.srs_ktc = *v;
    }
    if (auto cid = find_nr_key(pm, pfx, "cell_id")) {
        auto v = parse_u64(*cid);
        if (!v || *v > 1007) return make_error(ErrorCode::InvalidArgument, "NR cell_id 0..1007");
        cfg.cell_id = static_cast<std::uint16_t>(*v);
    }
    if (auto rnti_s = find_nr_key(pm, pfx, "rnti")) {
        auto v = parse_u64(*rnti_s);
        if (!v || *v > 65535) return make_error(ErrorCode::InvalidArgument, "Invalid NR RNTI");
        cfg.rnti = static_cast<std::uint16_t>(*v);
    }
    if (auto pc_s = find_nr_key(pm, pfx, "pc")) {
        const std::string u = to_upper(trim(*pc_s));
        if (u == "PC2" || u == "2") cfg.power_class = NrPowerClass::Pc2_26dBm;
        else if (u == "PC3" || u == "3") cfg.power_class = NrPowerClass::Pc3_23dBm;
        else return make_error(ErrorCode::InvalidArgument, "Invalid NR power class: " + u);
    }
    if (cfg.dir == NrLinkDir::Uplink && cfg.ul_ch == NrUlChannel::Srs && cfg.rb_num < 4) {
        return make_error(ErrorCode::InvalidArgument, "NR5G SRS rb_num must be >= 4");
    }
    if (auto idl = find_nr_key(pm, pfx, "idle_us")) {
        auto v = parse_double(*idl);
        if (!v || !std::isfinite(*v) || *v < 0.0) {
            return make_error(ErrorCode::InvalidArgument, "Invalid idle_us");
        }
        cfg.idle_us = *v;
    }
    if (auto sl = find_nr_key(pm, pfx, "slots")) {
        auto v = parse_size(*sl);
        if (!v || *v < 1 || *v > 20) return make_error(ErrorCode::InvalidArgument, "NR slots 1..20");
        cfg.num_slots = *v;
    }
    if (auto evm_l = find_nr_key(pm, pfx, "evm_limit_pct")) {
        auto v = parse_double(*evm_l);
        if (!v || !std::isfinite(*v) || *v <= 0.0) {
            return make_error(ErrorCode::InvalidArgument, "Invalid evm_limit_pct");
        }
        cfg.evm_limit_pct = *v;
    }
    if (auto aclr_l = find_nr_key(pm, pfx, "aclr_limit_dbc")) {
        auto v = parse_double(*aclr_l);
        if (!v || !std::isfinite(*v)) {
            return make_error(ErrorCode::InvalidArgument, "Invalid aclr_limit_dbc");
        }
        cfg.aclr_limit_dbc = *v;
    }
    if (auto fe_l = find_nr_key(pm, pfx, "freq_err_limit_ppm")) {
        auto v = parse_double(*fe_l);
        if (!v || !std::isfinite(*v) || *v <= 0.0) {
            return make_error(ErrorCode::InvalidArgument, "Invalid freq_err_limit_ppm");
        }
        cfg.freq_err_limit_ppm = *v;
    }
    return {};
}

} // namespace

Result<NrFr1GridEntry> lookup_nr_fr1_grid(int bw_mhz, int scs_khz) {
    for (const auto& e : kNrFr1GridTable) {
        if (e.bw_mhz == bw_mhz && e.scs_khz == scs_khz) return e;
    }
    return make_error(ErrorCode::InvalidArgument,
                      "Invalid 3GPP NR FR1 (bw=" + std::to_string(bw_mhz) +
                          " MHz, scs=" + std::to_string(scs_khz) + " kHz) combination");
}

Result<NrResolvedConfig> resolve_nr_config(const ParameterMap& params,
                                           std::string_view cc_prefix) {
    NrResolvedConfig cfg;
    auto def_g = lookup_nr_fr1_grid(20, 30);
    if (def_g) cfg.grid = *def_g;
    if (auto r = apply_nr_preset(params, cc_prefix, cfg); !r) return std::unexpected(r.error());
    if (auto r = parse_nr_numerology_and_alloc(params, cc_prefix, cfg); !r) {
        return std::unexpected(r.error());
    }
    if (auto r = parse_nr_channel_and_dir(params, cc_prefix, cfg); !r) {
        return std::unexpected(r.error());
    }
    if (auto r = parse_nr_mcs_and_waveform(params, cc_prefix, cfg); !r) {
        return std::unexpected(r.error());
    }
    if (auto r = parse_nr_subchannels_and_timing(params, cc_prefix, cfg); !r) {
        return std::unexpected(r.error());
    }
    cfg.prach_rb_offset = std::min(cfg.prach_rb_offset,
                                   (cfg.grid.max_rb >= 12) ? (cfg.grid.max_rb - 12) : 0);
    return cfg;
}

threegpp::SlotGridSpec make_nr_slot_grid(const NrFr1GridEntry& g,
                                         double capture_fs_hz) noexcept {
    threegpp::SlotGridSpec s;
    s.scs_hz = g.scs_hz();
    s.total_rb = g.max_rb;
    s.symbols_per_slot = 14;
    s.mu = g.mu;
    s.null_dc_subcarrier = false;
    s.half_subcarrier_shift = false;
    s.n_fft = g.default_n_fft;

    for (std::size_t cand : {256u, 512u, 1024u, 1536u, 2048u, 4096u, 8192u}) {
        if (cand >= g.default_n_fft &&
            std::abs(capture_fs_hz - static_cast<double>(cand) * g.scs_hz()) <= 4.0) {
            s.n_fft = cand;
            break;
        }
    }
    return s;
}

double nr_normative_evm_limit_pct(threegpp::ModScheme mod) noexcept {
    // 3GPP TS 38.521-1 Table 6.4.2.1-1 normative FR1 EVM requirements.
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

std::vector<threegpp::SemLimitSegment> build_nr_fr1_sem_segments(double bw_mhz) {
    // 3GPP TS 38.521-1 Table 6.5.2.2-1 General NR FR1 Spectrum Emission Mask.
    const double close_lim = -13.0 - 10.0 * std::log10(std::max(1.0, bw_mhz / 5.0));
    const double outer_stop = std::max(10.0e6, (bw_mhz + 5.0) * 1e6);
    return {
        {0.0, 1.0e6, close_lim, close_lim, 30e3},
        {1.0e6, 5.0e6, -10.0, -10.0, 1.0e6},
        {5.0e6, std::min(outer_stop, std::max(6.0e6, bw_mhz * 1e6)), -13.0, -13.0, 1.0e6},
        {std::min(outer_stop, std::max(6.0e6, bw_mhz * 1e6)), outer_stop + 5.0e6, -25.0, -25.0, 1.0e6},
    };
}

threegpp::AclrSpec build_nr_aclr_spec(const NrFr1GridEntry& g) noexcept {
    threegpp::AclrSpec s;
    s.carrier_bw_hz = g.bw_hz();
    s.main_integ_bw_hz = g.occupied_bw_hz();
    s.adj_offset_hz = g.bw_hz();
    s.adj_integ_bw_hz = g.occupied_bw_hz();
    s.utra1_offset_hz = 0.5 * g.bw_hz() + 2.5e6;
    s.utra2_offset_hz = 0.5 * g.bw_hz() + 7.5e6;
    s.utra_integ_bw_hz = 3.84e6;
    return s;
}

} // namespace astrolabe::standards::nr
