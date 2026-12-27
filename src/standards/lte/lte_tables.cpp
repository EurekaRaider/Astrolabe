#include "lte_internal.hpp"

#include <astrolabe/core/string_utils.hpp>
#include <astrolabe/dsp/simd_ops.hpp>
#include <astrolabe/standards/3gpp/crc_and_rm.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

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

struct LtePucchFmtEntry {
    LtePucchFormat fmt;
    std::string_view name;
};

constexpr std::array<LtePucchFmtEntry, 9> kLtePucchFormats{{
    {LtePucchFormat::F1, "1"},   {LtePucchFormat::F1A, "1A"}, {LtePucchFormat::F1B, "1B"},
    {LtePucchFormat::F2, "2"},   {LtePucchFormat::F2A, "2A"}, {LtePucchFormat::F2B, "2B"},
    {LtePucchFormat::F3, "3"},   {LtePucchFormat::F4, "4"},   {LtePucchFormat::F5, "5"},
}};

struct LteSemTableRow {
    double max_bw_mhz;
    std::size_t count;
    std::array<threegpp::SemLimitSegment, 4> segs;
};

// 3GPP TS 36.101 Table 6.6.2.1.1-1 (1CC) & Table 6.6.2.1A-1 (CA Class C > 20 MHz) General E-UTRA SEM.
constexpr std::array<LteSemTableRow, 10> kLteSemTable{{
    {1.5, 3, {{{0.0, 1.0e6, -10.0, -10.0, 30e3}, {1.0e6, 2.5e6, -10.0, -10.0, 1.0e6},
               {2.5e6, 2.8e6, -25.0, -25.0, 1.0e6}, {}}}},
    {3.1, 3, {{{0.0, 1.0e6, -13.0, -13.0, 30e3}, {1.0e6, 5.0e6, -10.0, -10.0, 1.0e6},
               {5.0e6, 6.0e6, -25.0, -25.0, 1.0e6}, {}}}},
    {5.1, 4, {{{0.0, 1.0e6, -15.0, -15.0, 30e3}, {1.0e6, 5.0e6, -10.0, -10.0, 1.0e6},
               {5.0e6, 6.0e6, -13.0, -13.0, 1.0e6}, {6.0e6, 10.0e6, -25.0, -25.0, 1.0e6}}}},
    {10.1, 4, {{{0.0, 1.0e6, -18.0, -18.0, 30e3}, {1.0e6, 5.0e6, -10.0, -10.0, 1.0e6},
                {5.0e6, 10.0e6, -13.0, -13.0, 1.0e6}, {10.0e6, 15.0e6, -25.0, -25.0, 1.0e6}}}},
    {15.1, 4, {{{0.0, 1.0e6, -20.0, -20.0, 30e3}, {1.0e6, 5.0e6, -10.0, -10.0, 1.0e6},
                {5.0e6, 15.0e6, -13.0, -13.0, 1.0e6}, {15.0e6, 20.0e6, -25.0, -25.0, 1.0e6}}}},
    {20.1, 4, {{{0.0, 1.0e6, -21.0, -21.0, 30e3}, {1.0e6, 5.0e6, -10.0, -10.0, 1.0e6},
                {5.0e6, 20.0e6, -13.0, -13.0, 1.0e6}, {20.0e6, 25.0e6, -25.0, -25.0, 1.0e6}}}},
    {25.1, 4, {{{0.0, 1.0e6, -22.5, -22.5, 30e3}, {1.0e6, 5.0e6, -10.0, -10.0, 1.0e6},
                {5.0e6, 25.0e6, -13.0, -13.0, 1.0e6}, {25.0e6, 30.0e6, -25.0, -25.0, 1.0e6}}}},
    {30.1, 4, {{{0.0, 1.0e6, -22.8, -22.8, 30e3}, {1.0e6, 5.0e6, -10.0, -10.0, 1.0e6},
                {5.0e6, 30.0e6, -13.0, -13.0, 1.0e6}, {30.0e6, 35.0e6, -25.0, -25.0, 1.0e6}}}},
    {35.1, 4, {{{0.0, 1.0e6, -23.5, -23.5, 30e3}, {1.0e6, 5.0e6, -10.0, -10.0, 1.0e6},
                {5.0e6, 35.0e6, -13.0, -13.0, 1.0e6}, {35.0e6, 40.0e6, -25.0, -25.0, 1.0e6}}}},
    {1.0e9, 4, {{{0.0, 1.0e6, -24.0, -24.0, 30e3}, {1.0e6, 5.0e6, -10.0, -10.0, 1.0e6},
                 {5.0e6, 40.0e6, -13.0, -13.0, 1.0e6}, {40.0e6, 45.0e6, -25.0, -25.0, 1.0e6}}}},
}};

} // namespace

std::string_view lte_pucch_format_name(LtePucchFormat fmt) noexcept {
    for (const auto& e : kLtePucchFormats) {
        if (e.fmt == fmt) return e.name;
    }
    return "1A";
}

Result<LtePucchFormat> parse_lte_pucch_format(std::string_view raw) {
    const std::string u = to_upper(trim_view(raw));
    for (const auto& e : kLtePucchFormats) {
        if (u == e.name) return e.fmt;
    }
    return make_error(ErrorCode::InvalidArgument, "Invalid LTE PUCCH format: " + u);
}

Result<LteBwSpec> lookup_lte_bw(double bw_mhz) {
    for (const auto& s : kLteBws) {
        if (std::abs(bw_mhz - s.bw_mhz) <= 0.15) return s;
    }
    return make_error(ErrorCode::InvalidArgument,
                      "Unsupported LTE bandwidth (expected 1.4, 3, 5, 10, 15, or 20 MHz)");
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
    // or 20 MHz @ 61.44 MSps => 4096 FFT for single-shot ACLR).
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

double lte_normative_aclr_limit_dbc(LtePowerClass power_class) noexcept {
    // 3GPP TS 36.101 §6.6.2.3: PC3 E-UTRA ACLR1 = 30 dB; PC2 (HPUE) = 31 dB.
    return (power_class == LtePowerClass::Pc2_26dBm) ? -31.0 : -30.0;
}

bool check_lte_aclr_pass(const threegpp::AclrResult& aclr,
                         double bw_mhz,
                         double eutra_limit_dbc) noexcept {
    // 3GPP TS 36.101 Table 6.6.2.3.1-1: UTRA ACLR1 = -33 dBc; UTRA ACLR2 = -36 dBc (BW >= 5 MHz).
    const double utra2_lim = (bw_mhz >= 4.9) ? -36.0 : 999.0;
    return threegpp::check_3gpp_aclr_pass(aclr, eutra_limit_dbc, -33.0, utra2_lim);
}

bool check_lte_freq_error_pass(const LteResolvedConfig& cfg,
                               double center_freq_hz,
                               double freq_error_hz) noexcept {
    return threegpp::check_3gpp_freq_error_pass(cfg.freq_err_limit_ppm, center_freq_hz,
                                                freq_error_hz);
}

double compute_small_uci_rm_corr_ratio(std::span<const float> coded_llrs,
                                       std::span<const std::uint8_t> decoded_bits) {
    if (coded_llrs.empty() || decoded_bits.empty() || decoded_bits.size() > 11) return 0.0;
    auto re_enc = threegpp::encode_small_uci_bits(decoded_bits, coded_llrs.size());
    if (!re_enc || re_enc->size() != coded_llrs.size()) return 0.0;
    double corr = 0.0;
    double abs_sum = 0.0;
    for (std::size_t i = 0; i < coded_llrs.size(); ++i) {
        const double l = static_cast<double>(coded_llrs[i]);
        if (!std::isfinite(l)) return 0.0;
        corr += ((*re_enc)[i] != 0u) ? -l : l;
        abs_sum += std::abs(l);
    }
    return (abs_sum > 1e-9) ? (corr / abs_sum) : 0.0;
}

std::vector<std::uint8_t> build_lte_uci_info_bits(std::size_t n_bits, std::uint32_t payload) {
    return threegpp::build_3gpp_uci_info_bits(n_bits, payload);
}

MeasurementResult make_lte_base_result(std::string standard,
                                       bool pass,
                                       const CalibratedBurstMeta& meta,
                                       SpectrumTrace&& spec_tr) {
    MeasurementResult res;
    res.standard = std::move(standard);
    res.pass = pass;
    res.center_freq_hz = meta.center_freq_hz;
    res.calibration_version = meta.calibration_version;
    res.applied_fixture_loss_db = meta.applied_fixture_loss_db;
    res.hw_gain_db = meta.hw_gain_db;
    res.spectrum = std::move(spec_tr);
    return res;
}

void finalize_lte_unit_rms_waveform(IdealBasebandWaveform& wf,
                                    std::size_t active_offset_samples,
                                    double idle_us) {
    threegpp::finalize_3gpp_unit_rms_waveform(wf, active_offset_samples, idle_us);
}

std::vector<threegpp::SemLimitSegment> build_lte_sem_segments(double bw_mhz) {
    for (const auto& row : kLteSemTable) {
        if (bw_mhz <= row.max_bw_mhz) {
            return std::vector<threegpp::SemLimitSegment>(
                row.segs.begin(), row.segs.begin() + static_cast<std::ptrdiff_t>(row.count));
        }
    }
    const auto& last = kLteSemTable.back();
    return std::vector<threegpp::SemLimitSegment>(
        last.segs.begin(), last.segs.begin() + static_cast<std::ptrdiff_t>(last.count));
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
