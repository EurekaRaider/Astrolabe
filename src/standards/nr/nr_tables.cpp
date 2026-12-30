#include "nr_internal.hpp"

#include <astrolabe/dsp/simd_ops.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <string>
#include <vector>

namespace astrolabe::standards::nr {

namespace {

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

constexpr std::array<NrPresetSpec, 17> kNrPresets{{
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
    {"NR-FR1-TM3.2", NrLinkDir::Downlink, 100, 30, false, threegpp::ModScheme::Qam16, 10, "NR-FR1-TM3.2"},
    {"NR-FR1-TM3.3", NrLinkDir::Downlink, 100, 30, false, threegpp::ModScheme::Qpsk, 4, "NR-FR1-TM3.3"},
}};

} // namespace

std::optional<NrPresetSpec> lookup_nr_preset(std::string_view name) noexcept {
    for (const auto& row : kNrPresets) {
        if (name == row.name) return row;
    }
    return std::nullopt;
}

threegpp::ModScheme nr_mcs_mod_scheme(int mcs) noexcept {
    return kNrMcsTable2[static_cast<std::size_t>(std::clamp(mcs, 0, 27))].mod;
}

double nr_mcs_target_code_rate(const NrResolvedConfig& cfg) noexcept {
    const auto idx = static_cast<std::size_t>(std::clamp(cfg.mcs, 0, 27));
    return static_cast<double>(kNrMcsTable2[idx].rate_x1024) / 1024.0;
}

std::size_t compute_nr_tbs_bits(std::size_t rb_num,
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

Result<NrFr1GridEntry> lookup_nr_fr1_grid(int bw_mhz, int scs_khz) {
    for (const auto& r : threegpp::kNrFr1CanonicalRbTable) {
        if (r.bw_mhz == bw_mhz && r.scs_khz == scs_khz) {
            return NrFr1GridEntry{r.bw_mhz, r.scs_khz, r.mu, r.max_rb, r.default_n_fft};
        }
    }
    return make_error(ErrorCode::InvalidArgument,
                      "Invalid 3GPP NR FR1 (bw=" + std::to_string(bw_mhz) +
                          " MHz, scs=" + std::to_string(scs_khz) + " kHz) combination");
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
    // 3GPP TS 38.101-1 Table 6.5.2.2-1 General NR FR1 Spectrum Emission Mask:
    //   - BW <= 45 MHz: 0..1 MHz offset uses -13.0 dBm in 1% of channel BW.
    //   - BW >= 50 MHz: 0..1 MHz offset uses -24.0 dBm in 30 kHz measurement BW.
    const bool wide_bw = (bw_mhz > 45.5);
    const double seg0_lim_dbm = wide_bw ? -24.0 : -13.0;
    const double seg0_mbw_hz = wide_bw ? 30e3 : std::max(50e3, 0.01 * bw_mhz * 1e6);
    const double outer_stop_hz = std::max(10.0e6, (bw_mhz + 5.0) * 1e6);
    const double mid_stop_hz = std::min(outer_stop_hz, std::max(6.0e6, bw_mhz * 1e6));
    return {
        {0.0, 1.0e6, seg0_lim_dbm, seg0_lim_dbm, seg0_mbw_hz},
        {1.0e6, 5.0e6, -10.0, -10.0, 1.0e6},
        {5.0e6, mid_stop_hz, -13.0, -13.0, 1.0e6},
        {mid_stop_hz, outer_stop_hz, -25.0, -25.0, 1.0e6},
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

std::vector<std::uint8_t> build_nr_uci_bits(const NrResolvedConfig& cfg, std::size_t bit_count) {
    return threegpp::build_3gpp_uci_info_bits(
        bit_count, cfg.expected_uci_payload.value_or(NrResolvedConfig::kDefaultUciPayload));
}

Result<std::vector<std::uint8_t>> encode_nr_uci_block(std::span<const std::uint8_t> uci_bits,
                                                      std::size_t out_coded_bits) {
    if (uci_bits.size() <= 11) return threegpp::encode_small_uci_bits(uci_bits, out_coded_bits);
    const auto ct = (uci_bits.size() >= 20) ? threegpp::CrcType::Crc11 : threegpp::CrcType::Crc6;
    return nr_polar_encode_with_crc(uci_bits, ct, out_coded_bits, 0, false);
}

bool decode_nr_uci_block(std::span<const float> coded_llrs,
                         const NrResolvedConfig& cfg,
                         std::span<const std::uint8_t> expected_uci,
                         double evm_pct) {
    if (expected_uci.size() <= 11) {
        auto d = threegpp::decode_small_uci_llrs(coded_llrs, expected_uci.size());
        if (!d || !(evm_pct < 50.0)) return false;
        return cfg.expected_uci_payload.has_value()
                   ? std::equal(d->begin(), d->end(), expected_uci.begin(), expected_uci.end())
                   : threegpp::verify_reencoded_uci_llrs(coded_llrs, *d, false, 1.5, 0.65);
    }
    const auto ct =
        (expected_uci.size() >= 20) ? threegpp::CrcType::Crc11 : threegpp::CrcType::Crc6;
    auto d = nr_polar_decode_with_crc(coded_llrs, expected_uci.size(), ct, 0, false);
    if (!d || !d->crc_pass) return false;
    return !cfg.expected_uci_payload.has_value() ||
           std::equal(d->payload_bits.begin(), d->payload_bits.end(), expected_uci.begin(),
                      expected_uci.end());
}

void finalize_nr_waveform_unit_rms(IdealBasebandWaveform& wf,
                                   std::size_t active_off,
                                   double idle_us) {
    threegpp::finalize_3gpp_unit_rms_waveform(wf, active_off, idle_us);
}

std::span<const ComplexF> pad_nr_short_burst_if_needed(std::span<const ComplexF> iq,
                                                       std::size_t active_off,
                                                       std::size_t slot_len,
                                                       std::vector<ComplexF>& padded_buf) {
    if (active_off == 0) return iq;
    bool needs_pad = (iq.size() < slot_len);
    if (!needs_pad) {
        constexpr std::size_t kBlk = 32;
        const std::size_t n_blk = iq.size() / kBlk;
        double peak_mw = 0.0;
        for (std::size_t b = 0; b < n_blk; ++b) {
            peak_mw = std::max(peak_mw, dsp::compute_power_stats_mw(iq.subspan(b * kBlk, kBlk)).mean_mw);
        }
        if (peak_mw > 1e-20) {
            const double thresh = 0.10 * peak_mw;
            for (std::size_t b = 0; b < n_blk; ++b) {
                if (dsp::compute_power_stats_mw(iq.subspan(b * kBlk, kBlk)).mean_mw >= thresh) {
                    needs_pad = (b * kBlk) < active_off;
                    break;
                }
            }
        }
    }
    if (!needs_pad) return iq;
    padded_buf.assign(active_off, ComplexF{0.0f, 0.0f});
    padded_buf.insert(padded_buf.end(), iq.begin(), iq.end());
    return padded_buf;
}

} // namespace astrolabe::standards::nr
