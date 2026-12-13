#include "nr_internal.hpp"

#include <astrolabe/dsp/simd_ops.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string>
#include <vector>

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

// 3GPP TS 38.521-1 Table 6.5.2.2-1 Segment 0 (0..1 MHz offset, 30 kHz measurement BW) limits.
[[nodiscard]] double nr_fr1_sem_close_limit_dbm(double bw_mhz) noexcept {
    if (bw_mhz <= 5.5) return -15.0;
    if (bw_mhz <= 10.5) return -18.0;
    if (bw_mhz <= 15.5) return -20.0;
    if (bw_mhz <= 20.5) return -21.0;
    if (bw_mhz <= 25.5) return -22.0;
    if (bw_mhz <= 30.5) return -23.0;
    return -24.0;
}

[[nodiscard]] bool verify_rm_uci_confidence(std::span<const float> coded_llrs,
                                            std::span<const std::uint8_t> decoded_bits) {
    if (coded_llrs.empty() || decoded_bits.empty() || decoded_bits.size() > 11) return false;
    auto re_enc = threegpp::encode_small_uci_bits(decoded_bits, coded_llrs.size());
    if (!re_enc || re_enc->size() != coded_llrs.size()) return false;
    double agreed_sum = 0.0;
    double abs_sum = 0.0;
    for (std::size_t i = 0; i < coded_llrs.size(); ++i) {
        const float llr = coded_llrs[i];
        if (!std::isfinite(llr)) return false;
        const double sign = (((*re_enc)[i] & 1u) != 0u) ? -1.0 : 1.0;
        agreed_sum += sign * static_cast<double>(llr);
        abs_sum += std::abs(static_cast<double>(llr));
    }
    const double mean_abs_llr = abs_sum / static_cast<double>(coded_llrs.size());
    const double norm_corr = (abs_sum > 1e-12) ? (agreed_sum / abs_sum) : 0.0;
    return (mean_abs_llr >= 1.5) && (norm_corr >= 0.65);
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
    const double close_lim_dbm = nr_fr1_sem_close_limit_dbm(bw_mhz);
    const double outer_stop_hz = std::max(10.0e6, (bw_mhz + 5.0) * 1e6);
    const double mid_stop_hz = std::min(outer_stop_hz, std::max(6.0e6, bw_mhz * 1e6));
    return {
        {0.0, 1.0e6, close_lim_dbm, close_lim_dbm, 30e3},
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
    const std::uint32_t payload =
        cfg.expected_uci_payload.value_or(NrResolvedConfig::kDefaultUciPayload);
    std::vector<std::uint8_t> out(bit_count, 0u);
    for (std::size_t i = 0; i < bit_count; ++i) {
        out[i] = (i < 32) ? static_cast<std::uint8_t>((payload >> i) & 1u)
                          : static_cast<std::uint8_t>((i + 1) & 1u);
    }
    return out;
}

Result<std::vector<std::uint8_t>> encode_nr_uci_block(std::span<const std::uint8_t> uci_bits,
                                                      std::size_t out_coded_bits) {
    if (uci_bits.size() <= 11) return threegpp::encode_small_uci_bits(uci_bits, out_coded_bits);
    const auto ct = (uci_bits.size() >= 20) ? threegpp::CrcType::Crc11 : threegpp::CrcType::Crc6;
    return nr_polar_encode_with_crc(uci_bits, ct, out_coded_bits);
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
                   : verify_rm_uci_confidence(coded_llrs, *d);
    }
    const auto ct =
        (expected_uci.size() >= 20) ? threegpp::CrcType::Crc11 : threegpp::CrcType::Crc6;
    auto d = nr_polar_decode_with_crc(coded_llrs, expected_uci.size(), ct);
    if (!d || !d->crc_pass) return false;
    return !cfg.expected_uci_payload.has_value() ||
           std::equal(d->payload_bits.begin(), d->payload_bits.end(), expected_uci.begin(),
                      expected_uci.end());
}

void finalize_nr_waveform_unit_rms(IdealBasebandWaveform& wf,
                                   std::size_t active_off,
                                   double idle_us) {
    wf.packet_samples = wf.samples.size();
    const std::size_t clamped_off = std::min(active_off, wf.samples.size());
    const auto st = dsp::compute_power_stats_mw(std::span<const ComplexF>(wf.samples).subspan(clamped_off));
    const float inv_rms =
        (st.mean_mw > 1e-20) ? static_cast<float>(1.0 / std::sqrt(st.mean_mw)) : 1.0f;
    for (auto& x : wf.samples) x *= inv_rms;
    const auto nst =
        dsp::compute_power_stats_mw(std::span<const ComplexF>(wf.samples).subspan(clamped_off));
    wf.papr_db = 10.0 * std::log10(std::max(1.0, nst.peak_mw / std::max(1e-12, nst.mean_mw)));
    wf.idle_samples =
        static_cast<std::size_t>(std::round(std::max(0.0, idle_us) * 1e-6 * wf.sample_rate_hz));
    if (wf.idle_samples > 0) wf.samples.insert(wf.samples.end(), wf.idle_samples, ComplexF{0.0f, 0.0f});
}

} // namespace astrolabe::standards::nr
