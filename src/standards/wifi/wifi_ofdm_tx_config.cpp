#include "wifi_ofdm_tx_preamble.hpp"

#include <astrolabe/core/string_utils.hpp>

#include <algorithm>
#include <bit>
#include <cmath>
#include <optional>
#include <string>
#include <string_view>

namespace astrolabe::standards::wifi::detail {

namespace {

[[nodiscard]] std::optional<std::string_view> find_param_alias(const ParameterMap& params,
                                                               std::string_view primary,
                                                               std::string_view alias) {
    if (auto it = params.find(std::string(primary)); it != params.end()) return it->second;
    if (!alias.empty()) {
        if (auto it2 = params.find(std::string(alias)); it2 != params.end()) return it2->second;
    }
    return std::nullopt;
}

[[nodiscard]] Result<WifiStandard> resolve_tx_standard(const ParameterMap& params) {
    WifiStandard mode_std = WifiStandard::Auto;
    if (auto it = params.find("mode"); it != params.end()) {
        auto r = parse_wifi_standard(it->second);
        if (!r) return std::unexpected(r.error());
        mode_std = *r;
    }
    WifiStandard explicit_std = WifiStandard::Auto;
    if (auto it = params.find("std"); it != params.end()) {
        auto r = parse_wifi_standard(it->second);
        if (!r) return std::unexpected(r.error());
        explicit_std = *r;
    }
    WifiStandard chosen = (explicit_std != WifiStandard::Auto)
                              ? explicit_std
                              : ((mode_std != WifiStandard::Auto) ? mode_std
                                                                  : WifiStandard::Dot11ac);
    if (chosen == WifiStandard::Dot11b) {
        return make_error(ErrorCode::InvalidArgument, "Use 11b generator for Dot11b");
    }
    return chosen;
}

[[nodiscard]] Result<void> parse_tx_mcs_and_streams(const ParameterMap& params, OfdmTxConfig& cfg) {
    if (auto v = find_param_alias(params, "mcs", "")) {
        auto r = parse_int(*v);
        if (!r) return std::unexpected(r.error());
        cfg.mcs = *r;
    }
    auto mcs_res = lookup_ofdm_mcs(cfg.std, cfg.mcs);
    if (!mcs_res) return std::unexpected(mcs_res.error());
    cfg.mcs_spec = *mcs_res;

    bool nss_specified = false;
    if (auto v = find_param_alias(params, "nss", "")) {
        auto r = parse_size(*v);
        if (!r) return std::unexpected(r.error());
        cfg.n_sts = *r;
        nss_specified = true;
    } else if (cfg.std == WifiStandard::Dot11n) {
        cfg.n_sts = static_cast<std::size_t>(std::clamp(cfg.mcs / 8 + 1, 1, 4));
    }
    if (cfg.std == WifiStandard::Dot11ag) {
        if (nss_specified && cfg.n_sts != 1) {
            return make_error(ErrorCode::InvalidArgument, "802.11a/g only supports nss=1");
        }
        cfg.n_sts = 1;
    }
    if (cfg.n_sts < 1 || cfg.n_sts > 4) {
        return make_error(ErrorCode::InvalidArgument, "Wi-Fi spatial streams (nss) must be 1..4");
    }
    if (cfg.std == WifiStandard::Dot11n && nss_specified && cfg.mcs >= 8 &&
        static_cast<std::size_t>(cfg.mcs / 8 + 1) != cfg.n_sts) {
        return make_error(ErrorCode::InvalidArgument,
                          "802.11n HT MCS implies nss=" + std::to_string(cfg.mcs / 8 + 1) +
                              ", conflicting with requested nss=" + std::to_string(cfg.n_sts));
    }
    if (cfg.std == WifiStandard::Dot11ac &&
        ((cfg.bw == WifiBandwidth::Bw20 && cfg.mcs == 9 && cfg.n_sts != 3) ||
         (cfg.bw == WifiBandwidth::Bw80 && cfg.mcs == 6 && cfg.n_sts == 3) ||
         (cfg.bw == WifiBandwidth::Bw160 && cfg.mcs == 9 && cfg.n_sts == 3))) {
        return make_error(ErrorCode::InvalidArgument,
                          "Invalid IEEE 802.11ac (bw, mcs, nss) combination per Tables 21-29..21-48");
    }
    const std::size_t r_den = (cfg.mcs_spec.rate == WifiCodeRate::R1_2)
                                  ? 2u
                                  : ((cfg.mcs_spec.rate == WifiCodeRate::R2_3)
                                         ? 3u
                                         : ((cfg.mcs_spec.rate == WifiCodeRate::R3_4) ? 4u : 6u));
    const std::size_t n_cbps =
        cfg.layout.data_indices.size() * cfg.mcs_spec.bits_per_sc * cfg.n_sts;
    if (cfg.std == WifiStandard::Dot11ac && (n_cbps % r_den) != 0) {
        return make_error(ErrorCode::InvalidArgument,
                          "Invalid IEEE 802.11ac (bw, mcs, nss) combination: non-integer N_DBPS");
    }
    cfg.n_ltf = (cfg.n_sts == 1) ? 1 : (cfg.n_sts == 2 ? 2 : 4);
    return {};
}

[[nodiscard]] Result<void> parse_tx_ppdu_mode(const ParameterMap& params, OfdmTxConfig& cfg) {
    std::string ppdu_mode;
    if (auto v = find_param_alias(params, "ppdu", "")) {
        ppdu_mode = to_upper(trim(*v));
        const bool is_su = (ppdu_mode == "SU" || ppdu_mode == "HE_SU" || ppdu_mode == "EHT_SU" ||
                            ppdu_mode == "NONHT" || ppdu_mode == "HT" || ppdu_mode == "VHT");
        const bool is_mu = (ppdu_mode == "MU" || ppdu_mode == "HE_MU" || ppdu_mode == "EHT_MU" ||
                            ppdu_mode == "OFDMA");
        const bool is_tb = (ppdu_mode == "TB" || ppdu_mode == "HE_TB");
        if (!is_su && !is_mu && !is_tb) {
            return make_error(ErrorCode::InvalidArgument, "Unknown Wi-Fi PPDU format: " + ppdu_mode);
        }
        if (is_tb && cfg.std != WifiStandard::Dot11ax) {
            return make_error(ErrorCode::InvalidArgument, "HE-TB PPDU is only supported in 802.11ax");
        }
        if (is_mu && !cfg.is_he_eht) {
            return make_error(ErrorCode::InvalidArgument,
                              "OFDMA/MU PPDU mode is only supported in 802.11ax/be");
        }
    }
    cfg.is_he_tb =
        (cfg.std == WifiStandard::Dot11ax) && (ppdu_mode == "TB" || ppdu_mode == "HE_TB");
    cfg.is_he_mu =
        (cfg.std == WifiStandard::Dot11ax) && !cfg.is_he_tb &&
        (cfg.has_partial_ru || ppdu_mode == "MU" || ppdu_mode == "HE_MU" || ppdu_mode == "OFDMA");
    if (cfg.is_he_mu && cfg.bw == WifiBandwidth::Bw160 && !cfg.has_partial_ru) {
        return make_error(
            ErrorCode::InvalidArgument,
            "HE-MU 160 MHz requires an explicit partial RU (e.g. ru=996/484/242); use HE-SU for full 160 MHz");
    }
    return {};
}

[[nodiscard]] Result<void> parse_legacy_tx_gi_and_ltf(const ParameterMap& params,
                                                      OfdmTxConfig& cfg) {
    cfg.gi_code = 0;
    cfg.short_gi = false;
    cfg.ltf_mult = 4;
    if (auto v = find_param_alias(params, "gi", "")) {
        const std::string g = to_upper(trim(*v));
        if (g == "0.4" || g == "SHORT") {
            if (cfg.std == WifiStandard::Dot11ag) {
                return make_error(ErrorCode::InvalidArgument,
                                  "802.11a/g only supports 0.8 us guard interval");
            }
            cfg.short_gi = true;
        } else if (g != "0.8" && g != "LONG") {
            return make_error(ErrorCode::InvalidArgument,
                              "802.11n/ac guard interval must be 0.8 or 0.4 us");
        }
    }
    if (auto v = find_param_alias(params, "ltf", "")) {
        const std::string ltf = to_upper(trim(*v));
        if (ltf != "1" && ltf != "1X") {
            return make_error(ErrorCode::InvalidArgument,
                              "802.11a/g/n/ac only supports 1x legacy LTF duration");
        }
    }
    return {};
}

[[nodiscard]] Result<void> parse_tx_gi_and_ltf(const ParameterMap& params, OfdmTxConfig& cfg) {
    if (!cfg.is_he_eht) return parse_legacy_tx_gi_and_ltf(params, cfg);

    cfg.gi_code = 1;
    if (auto v = find_param_alias(params, "gi", "")) {
        const std::string g = to_upper(trim(*v));
        if (g == "0.8") cfg.gi_code = 0;
        else if (g == "1.6") cfg.gi_code = 1;
        else if (g == "3.2") cfg.gi_code = 2;
        else {
            return make_error(ErrorCode::InvalidArgument,
                              "802.11ax/be guard interval must be 0.8, 1.6, or 3.2 us");
        }
    }
    cfg.ltf_mult = (cfg.gi_code == 1)
                       ? 2
                       : ((cfg.gi_code == 0 && cfg.std == WifiStandard::Dot11ax) ? 2 : 4);
    if (auto v = find_param_alias(params, "ltf", "")) {
        const std::string ltf = to_upper(trim(*v));
        if (ltf == "1" || ltf == "1X") cfg.ltf_mult = 1;
        else if (ltf == "2" || ltf == "2X") cfg.ltf_mult = 2;
        else if (ltf == "4" || ltf == "4X") cfg.ltf_mult = 4;
        else {
            return make_error(ErrorCode::InvalidArgument, "HE/EHT LTF size must be 1, 2, or 4");
        }
        if (cfg.ltf_mult == 1 &&
            (cfg.std == WifiStandard::Dot11be || cfg.is_he_mu || cfg.gi_code != 0)) {
            return make_error(ErrorCode::InvalidArgument,
                              "1x LTF is only permitted in 802.11ax HE-SU/TB with 0.8 us GI");
        }
        if (cfg.ltf_mult == 2 && cfg.gi_code == 2) {
            return make_error(ErrorCode::InvalidArgument,
                              "2x HE/EHT-LTF cannot be combined with 3.2 us GI");
        }
        if (cfg.ltf_mult == 4 && cfg.gi_code == 1) {
            return make_error(ErrorCode::InvalidArgument,
                              "4x HE/EHT-LTF cannot be combined with 1.6 us GI");
        }
        if (cfg.std == WifiStandard::Dot11ax && !cfg.is_he_mu && !cfg.is_he_tb &&
            cfg.ltf_mult == 4 && cfg.gi_code == 0) {
            return make_error(
                ErrorCode::InvalidArgument,
                "IEEE 802.11ax HE-SU cannot combine 4x HE-LTF with 0.8 us GI without DCM+STBC (use ppdu=mu or gi=3.2)");
        }
    }
    return {};
}

[[nodiscard]] Result<void> parse_tx_coding_and_payload(const ParameterMap& params,
                                                       OfdmTxConfig& cfg) {
    cfg.use_ldpc = cfg.is_he_eht;
    if (auto v = find_param_alias(params, "coding", "fec")) {
        const std::string fec = to_upper(trim(*v));
        if (fec == "LDPC") cfg.use_ldpc = true;
        else if (fec == "BCC") cfg.use_ldpc = false;
        else {
            return make_error(ErrorCode::InvalidArgument, "Wi-Fi coding/fec must be BCC or LDPC");
        }
    }
    if (cfg.std == WifiStandard::Dot11ag && cfg.use_ldpc) {
        return make_error(ErrorCode::InvalidArgument, "802.11a/g only supports BCC coding");
    }
    if (cfg.is_he_eht && !cfg.use_ldpc) {
        if (cfg.layout.data_indices.size() > 234 || cfg.mcs >= 10 ||
            (cfg.std == WifiStandard::Dot11be && cfg.n_sts > 1)) {
            return make_error(
                ErrorCode::InvalidArgument,
                "IEEE 802.11ax/be mandates LDPC for RU > 242 tones, MCS >= 10, or EHT N_STS > 1");
        }
    }

    if (auto v = find_param_alias(params, "len", "payload_bytes")) {
        auto r = parse_size(*v);
        if (!r) return std::unexpected(r.error());
        cfg.psdu_bytes = *r;
    }
    const std::size_t max_len_bytes =
        (cfg.std == WifiStandard::Dot11ag) ? 4091
                                           : ((cfg.std == WifiStandard::Dot11n) ? 65531 : 65535);
    if (cfg.psdu_bytes == 0 || cfg.psdu_bytes > max_len_bytes) {
        return make_error(ErrorCode::InvalidArgument,
                          "OFDM PSDU length out of range for selected Wi-Fi standard");
    }

    if (auto v = find_param_alias(params, "scrambler", "")) {
        auto sc = parse_int(*v);
        if (!sc || *sc < 1 || *sc > 127) {
            return make_error(ErrorCode::InvalidArgument,
                              "OFDM scrambler seed must be in 1..127");
        }
        cfg.scrambler_seed = static_cast<std::uint8_t>(*sc);
    }
    if (auto v = find_param_alias(params, "paid", "")) {
        auto r = parse_int(*v);
        if (!r || *r < 0 || *r > 511) {
            return make_error(ErrorCode::InvalidArgument, "VHT Partial AID (paid) must be 0..511");
        }
        cfg.partial_aid = static_cast<std::uint16_t>(*r);
    }
    return {};
}

[[nodiscard]] Result<void> parse_tx_timing_and_srate(const ParameterMap& params,
                                                     OfdmTxConfig& cfg) {
    if (auto v = find_param_alias(params, "idle_us", "idle")) {
        auto r = parse_double(*v);
        if (!r) return std::unexpected(r.error());
        cfg.idle_us = *r;
    }
    if (!std::isfinite(cfg.idle_us) || cfg.idle_us < 0.0 || cfg.idle_us > 100000.0) {
        return make_error(ErrorCode::InvalidArgument, "OFDM idle_us must be in [0, 100000]");
    }

    cfg.sample_rate_hz = cfg.layout.nominal_fs_hz;
    if (auto v = find_param_alias(params, "srate", "")) {
        auto r = parse_double(*v);
        if (!r) return std::unexpected(r.error());
        cfg.sample_rate_hz = *r;
    }
    if (!std::isfinite(cfg.sample_rate_hz) || cfg.sample_rate_hz <= 0.0 ||
        cfg.sample_rate_hz > 1.28e9) {
        return make_error(ErrorCode::InvalidArgument, "OFDM sample rate out of valid range");
    }
    const double osr_f = cfg.sample_rate_hz / cfg.layout.nominal_fs_hz;
    cfg.osr = static_cast<std::size_t>(std::round(osr_f));
    if (cfg.osr < 1 || !std::has_single_bit(cfg.osr) ||
        std::abs(osr_f - static_cast<double>(cfg.osr)) > 1.0e-3) {
        return make_error(ErrorCode::InvalidArgument,
                          "OFDM sample rate must be power-of-2 multiple (1x, 2x, 4x) of nominal BW");
    }

    cfg.n_fft_data = cfg.layout.n_fft * cfg.osr;
    cfg.n_fft = cfg.is_he_eht ? (cfg.n_fft_data / 4) : cfg.n_fft_data;
    cfg.n_cp_long = cfg.n_fft / 4;
    cfg.n_cp_data =
        cfg.is_he_eht
            ? ((cfg.gi_code == 0 ? cfg.layout.n_cp_short
                                 : (cfg.gi_code == 2 ? cfg.layout.n_cp_long
                                                     : cfg.layout.n_cp_medium)) *
               cfg.osr)
            : ((cfg.short_gi ? cfg.layout.n_cp_short : cfg.layout.n_cp_long) * cfg.osr);
    cfg.n_cp_he_ltf = cfg.n_cp_data;
    cfg.n_subbands = cfg.bw_mhz / 20;
    return {};
}

} // namespace

Result<OfdmTxConfig> parse_and_validate_ofdm_tx_config(const ParameterMap& params) {
    OfdmTxConfig cfg;
    auto std_res = resolve_tx_standard(params);
    if (!std_res) return std::unexpected(std_res.error());
    cfg.std = *std_res;
    cfg.is_he_eht = (cfg.std == WifiStandard::Dot11ax || cfg.std == WifiStandard::Dot11be);

    if (auto v = find_param_alias(params, "bw", "bandwidth")) {
        auto r = parse_int(*v);
        if (!r) return std::unexpected(r.error());
        cfg.bw_mhz = *r;
    }
    auto bw_res = parse_wifi_bandwidth(cfg.bw_mhz);
    if (!bw_res) return std::unexpected(bw_res.error());
    cfg.bw = *bw_res;

    if (auto v = find_param_alias(params, "ru", "ru_size")) {
        auto r = parse_int(*v);
        if (!r) return std::unexpected(r.error());
        cfg.ru_tones = *r;
    }
    if (auto v = find_param_alias(params, "ru_idx", "ru_index")) {
        auto r = parse_int(*v);
        if (!r) return std::unexpected(r.error());
        cfg.ru_index = *r;
    }
    auto layout_res = get_ofdm_layout(cfg.std, cfg.bw, cfg.ru_tones, cfg.ru_index);
    if (!layout_res) return std::unexpected(layout_res.error());
    cfg.layout = std::move(*layout_res);

    const bool is_full_bw_ru_alias =
        (cfg.bw == WifiBandwidth::Bw20 && cfg.ru_tones == 242) ||
        (cfg.bw == WifiBandwidth::Bw40 && cfg.ru_tones == 484) ||
        (cfg.bw == WifiBandwidth::Bw80 && cfg.ru_tones == 996) ||
        (cfg.bw == WifiBandwidth::Bw160 && cfg.ru_tones == 1992) ||
        (cfg.bw == WifiBandwidth::Bw320 && cfg.ru_tones == 3984);
    cfg.has_partial_ru = (cfg.ru_tones > 0) && !is_full_bw_ru_alias;

    if (auto r = parse_tx_mcs_and_streams(params, cfg); !r) return std::unexpected(r.error());
    if (auto r = parse_tx_ppdu_mode(params, cfg); !r) return std::unexpected(r.error());
    if (auto r = parse_tx_gi_and_ltf(params, cfg); !r) return std::unexpected(r.error());
    if (auto r = parse_tx_coding_and_payload(params, cfg); !r) return std::unexpected(r.error());
    if (auto r = parse_tx_timing_and_srate(params, cfg); !r) return std::unexpected(r.error());
    return cfg;
}

} // namespace astrolabe::standards::wifi::detail
