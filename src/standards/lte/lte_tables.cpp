#include "lte_internal.hpp"

#include <astrolabe/dsp/simd_ops.hpp>
#include <astrolabe/standards/3gpp/crc_and_rm.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string>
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

} // namespace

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
    if (aclr.available && (!std::isfinite(aclr.worst_adj_dbc) ||
                           aclr.worst_adj_dbc > eutra_limit_dbc)) {
        return false;
    }
    // 3GPP TS 36.101 Table 6.6.2.3.1-1: UTRA ACLR1 = -33 dBc; UTRA ACLR2 = -36 dBc (BW >= 5 MHz).
    if (!std::isfinite(aclr.utra1_lower_dbc) || !std::isfinite(aclr.utra1_upper_dbc) ||
        std::max(aclr.utra1_lower_dbc, aclr.utra1_upper_dbc) > -33.0) {
        return false;
    }
    if (bw_mhz >= 4.9) {
        if (!std::isfinite(aclr.utra2_lower_dbc) || !std::isfinite(aclr.utra2_upper_dbc) ||
            std::max(aclr.utra2_lower_dbc, aclr.utra2_upper_dbc) > -36.0) {
            return false;
        }
    }
    return true;
}

bool check_lte_freq_error_pass(const LteResolvedConfig& cfg,
                               double center_freq_hz,
                               double freq_error_hz) noexcept {
    if (!std::isfinite(freq_error_hz)) return false;
    if (!cfg.freq_err_limit_ppm.has_value() || !(center_freq_hz > 0.0)) return true;
    const double limit_hz = center_freq_hz * (*cfg.freq_err_limit_ppm) * 1e-6 + 15.0;
    return std::abs(freq_error_hz) <= limit_hz;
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
        corr += ((*re_enc)[i] != 0u) ? -l : l;
        abs_sum += std::abs(l);
    }
    return (abs_sum > 1e-9) ? (corr / abs_sum) : 0.0;
}

std::vector<std::uint8_t> build_lte_uci_info_bits(std::size_t n_bits, std::uint32_t payload) {
    std::vector<std::uint8_t> out(n_bits, 0u);
    for (std::size_t i = 0; i < n_bits; ++i) {
        out[i] = (i < 32) ? static_cast<std::uint8_t>((payload >> i) & 1u)
                          : static_cast<std::uint8_t>((i + 1) & 1u);
    }
    return out;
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
    wf.packet_samples = wf.samples.size();
    const std::size_t safe_off = std::min(active_offset_samples, wf.samples.size());
    const auto active_span = std::span<const ComplexF>(wf.samples).subspan(safe_off);
    const auto st = dsp::compute_power_stats_mw(active_span);
    const float inv_rms =
        (st.mean_mw > 1e-20) ? static_cast<float>(1.0 / std::sqrt(st.mean_mw)) : 1.0f;
    for (auto& s : wf.samples) s *= inv_rms;
    const auto nst =
        dsp::compute_power_stats_mw(std::span<const ComplexF>(wf.samples).subspan(safe_off));
    wf.papr_db = 10.0 * std::log10(std::max(1.0, nst.peak_mw / std::max(1e-12, nst.mean_mw)));
    wf.idle_samples =
        static_cast<std::size_t>(std::round(std::max(0.0, idle_us) * 1e-6 * wf.sample_rate_hz));
    if (wf.idle_samples > 0) {
        wf.samples.insert(wf.samples.end(), wf.idle_samples, ComplexF{0.0f, 0.0f});
    }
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
    if (bw_mhz <= 5.1) {
        return {
            {0.0, 1.0e6, -15.0, -15.0, 30e3},
            {1.0e6, 5.0e6, -10.0, -10.0, 1.0e6},
            {5.0e6, 6.0e6, -13.0, -13.0, 1.0e6},
            {6.0e6, 10.0e6, -25.0, -25.0, 1.0e6},
        };
    }
    if (bw_mhz <= 10.1) {
        return {
            {0.0, 1.0e6, -18.0, -18.0, 30e3},
            {1.0e6, 5.0e6, -10.0, -10.0, 1.0e6},
            {5.0e6, 10.0e6, -13.0, -13.0, 1.0e6},
            {10.0e6, 15.0e6, -25.0, -25.0, 1.0e6},
        };
    }
    if (bw_mhz <= 15.1) {
        return {
            {0.0, 1.0e6, -20.0, -20.0, 30e3},
            {1.0e6, 5.0e6, -10.0, -10.0, 1.0e6},
            {5.0e6, 15.0e6, -13.0, -13.0, 1.0e6},
            {15.0e6, 20.0e6, -25.0, -25.0, 1.0e6},
        };
    }
    return {
        {0.0, 1.0e6, -21.0, -21.0, 30e3},
        {1.0e6, 5.0e6, -10.0, -10.0, 1.0e6},
        {5.0e6, 20.0e6, -13.0, -13.0, 1.0e6},
        {20.0e6, 25.0e6, -25.0, -25.0, 1.0e6},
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
