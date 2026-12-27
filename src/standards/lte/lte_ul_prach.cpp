#include "lte_internal.hpp"

#include <astrolabe/dsp/simd_ops.hpp>
#include <astrolabe/standards/3gpp/sequences.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <complex>
#include <cstddef>
#include <numbers>
#include <span>
#include <string>
#include <utility>
#include <vector>

namespace astrolabe::standards::lte {

namespace {

struct LtePrachSpec {
    std::size_t l_ra{839};
    double scs_ra_hz{1250.0};
    std::size_t n_cp_ts{3168}; // Exact 3GPP TS 36.211 Table 5.7.1-1 CP length in T_s (1/30.72M s)
    std::size_t seq_repeats{1};
};

// 3GPP TS 36.211 Table 5.7.1-1 Random Access Preamble Parameters (Formats 0..4).
constexpr std::array<LtePrachSpec, 5> kLtePrachSpecs{{
    {839, 1250.0, 3168, 1},
    {839, 1250.0, 21024, 1},
    {839, 1250.0, 6240, 2},
    {839, 1250.0, 21024, 2},
    {139, 7500.0, 448, 1},
}};

[[nodiscard]] LtePrachSpec lookup_lte_prach_spec(int fmt) noexcept {
    return kLtePrachSpecs[static_cast<std::size_t>(std::clamp(fmt, 0, 4))];
}

[[nodiscard]] std::size_t compute_lte_prach_cp_samples(const LtePrachSpec& ps,
                                                       double fs_hz) noexcept {
    return static_cast<std::size_t>(
        std::llround(static_cast<double>(ps.n_cp_ts) * (fs_hz / 30.72e6)));
}

// 3GPP TS 36.211 §5.7.1 subband start bin: K * k_0 + phi + K / 2.
[[nodiscard]] int prach_subband_start_bin(const LteResolvedConfig& cfg,
                                          const LtePrachSpec& ps) noexcept {
    const int k_ratio = static_cast<int>(std::llround(15000.0 / ps.scs_ra_hz));
    const int phi = (ps.l_ra == 139) ? 2 : 7;
    const int k_0 = 12 * static_cast<int>(cfg.prach_rb_offset) - 6 * static_cast<int>(cfg.bw.n_rb);
    return k_ratio * k_0 + phi + k_ratio / 2;
}

// O(N) prefix-sum CP + repeat autocorrelation for sample-accurate PRACH burst onset detection.
[[nodiscard]] std::size_t detect_lte_prach_onset(std::span<const ComplexF> iq,
                                                 std::size_t n_cp,
                                                 std::size_t n_fft_ra,
                                                 std::size_t seq_repeats) {
    if (iq.size() <= n_cp + n_fft_ra) return 0;
    const std::size_t full_len = n_cp + seq_repeats * n_fft_ra;
    const std::size_t corr_len =
        (iq.size() >= full_len) ? (n_cp + (seq_repeats - 1) * n_fft_ra) : n_cp;
    const std::size_t max_pos = iq.size() - (corr_len + n_fft_ra);
    const std::size_t n_pairs = iq.size() - n_fft_ra;

    std::vector<std::complex<double>> prod_ps(n_pairs + 1, {0.0, 0.0});
    std::vector<double> pwr_ps(n_pairs + 1, 0.0);
    for (std::size_t i = 0; i < n_pairs; ++i) {
        const std::complex<double> a(iq[i].real(), iq[i].imag());
        const std::complex<double> b(iq[i + n_fft_ra].real(), iq[i + n_fft_ra].imag());
        prod_ps[i + 1] = prod_ps[i] + std::conj(a) * b;
        pwr_ps[i + 1] = pwr_ps[i] + 0.5 * (std::norm(a) + std::norm(b));
    }
    double max_win_pwr = 0.0;
    for (std::size_t pos = 0; pos <= max_pos; ++pos) {
        max_win_pwr = std::max(max_win_pwr, pwr_ps[pos + corr_len] - pwr_ps[pos]);
    }
    if (max_win_pwr <= 1e-20) return 0;

    std::size_t best_pos = 0;
    double best_score = -1.0;
    const double pwr_gate = 0.05 * max_win_pwr;
    for (std::size_t pos = 0; pos <= max_pos; ++pos) {
        const double p = pwr_ps[pos + corr_len] - pwr_ps[pos];
        if (p < pwr_gate) continue;
        const double sc = std::abs(prod_ps[pos + corr_len] - prod_ps[pos]) / p;
        if (sc > best_score) {
            best_score = sc;
            best_pos = pos;
        }
    }
    return best_pos;
}

[[nodiscard]] Result<std::vector<ComplexF>> extract_lte_prach_subband(
    std::span<const ComplexF> burst_iq,
    const LteResolvedConfig& cfg,
    const LtePrachSpec& ps,
    double fs_hz,
    std::size_t n_fft_ra,
    std::size_t n_cp,
    double& ferr_hz_out,
    dsp::IFftBackend& fft) {
    std::complex<double> cp_corr{0.0, 0.0};
    for (std::size_t k = 0; k < n_cp; ++k) {
        const std::complex<double> a(burst_iq[k].real(), burst_iq[k].imag());
        const std::complex<double> b(burst_iq[n_fft_ra + k].real(), burst_iq[n_fft_ra + k].imag());
        cp_corr += std::conj(a) * b;
    }
    ferr_hz_out = (std::norm(cp_corr) > 1e-24)
                      ? (std::atan2(cp_corr.imag(), cp_corr.real()) / (2.0 * std::numbers::pi)) *
                            ps.scs_ra_hz
                      : 0.0;

    std::vector<ComplexF> work(
        burst_iq.begin(), burst_iq.begin() + static_cast<std::ptrdiff_t>(n_cp + n_fft_ra));
    dsp::frequency_shift_inplace(work, -2.0 * std::numbers::pi * ferr_hz_out / fs_hz, 0.0);

    std::vector<ComplexF> rx_bins(n_fft_ra);
    if (auto r = fft.forward(std::span<const ComplexF>(work).subspan(n_cp, n_fft_ra), rx_bins);
        !r) {
        return std::unexpected(r.error());
    }
    const int start_bin = prach_subband_start_bin(cfg, ps);
    const int n_i = static_cast<int>(n_fft_ra);
    std::vector<ComplexF> rx_sub(ps.l_ra);
    for (std::size_t k = 0; k < ps.l_ra; ++k) {
        const auto bidx =
            static_cast<std::size_t>((((start_bin + static_cast<int>(k)) % n_i) + n_i) % n_i);
        rx_sub[k] = rx_bins[bidx];
    }
    return rx_sub;
}

} // namespace

Result<IdealBasebandWaveform> generate_lte_prach(const LteResolvedConfig& cfg,
                                                 dsp::IFftBackend& fft) {
    const double fs_hz = make_lte_slot_grid(cfg.bw, false, false).sample_rate_hz();
    const auto ps = lookup_lte_prach_spec(cfg.prach_format);
    const auto n_fft_ra = static_cast<std::size_t>(std::llround(fs_hz / ps.scs_ra_hz));
    if (n_fft_ra <= ps.l_ra) {
        return make_error(ErrorCode::InvalidArgument, "Sample rate too low for LTE PRACH FFT");
    }
    const std::size_t n_roots = (ps.l_ra == 139) ? 138u : 838u;
    const std::size_t n_pre =
        (cfg.prach_ncs == 0) ? 1u : std::max<std::size_t>(1u, ps.l_ra / cfg.prach_ncs);
    const std::size_t logical_root =
        (cfg.prach_root_seq_idx + cfg.prach_preamble_idx / n_pre) % n_roots;
    const std::size_t c_v =
        (cfg.prach_ncs == 0) ? 0u : ((cfg.prach_preamble_idx % n_pre) * cfg.prach_ncs);
    const std::size_t u = threegpp::lookup_3gpp_prach_physical_root(logical_root, ps.l_ra);
    auto x_uv = threegpp::generate_zadoff_chu(ps.l_ra, u, static_cast<int>(c_v));
    if (!x_uv) return std::unexpected(x_uv.error());

    std::vector<ComplexF> x_f(ps.l_ra), bins(n_fft_ra, ComplexF{0.0f, 0.0f}), seq_td(n_fft_ra);
    if (auto r = fft.forward(*x_uv, x_f); !r) return std::unexpected(r.error());
    const int start_bin = prach_subband_start_bin(cfg, ps), n_i = static_cast<int>(n_fft_ra);
    for (std::size_t k = 0; k < ps.l_ra; ++k) {
        bins[static_cast<std::size_t>((((start_bin + static_cast<int>(k)) % n_i) + n_i) % n_i)] =
            x_f[k];
    }
    if (auto r = fft.inverse(bins, seq_td); !r) return std::unexpected(r.error());

    const std::size_t n_cp = compute_lte_prach_cp_samples(ps, fs_hz);
    IdealBasebandWaveform wf;
    wf.standard_name = "LTE";
    wf.description = "LTE UL PRACH Format " + std::to_string(cfg.prach_format);
    wf.sample_rate_hz = fs_hz;
    wf.occupied_bw_hz = 6.0 * 180e3;
    wf.num_channels = 1;
    wf.samples.reserve(n_cp + ps.seq_repeats * n_fft_ra);
    for (std::size_t n = 0; n < n_cp; ++n) {
        wf.samples.push_back(seq_td[(n_fft_ra - (n_cp % n_fft_ra) + n) % n_fft_ra]);
    }
    for (std::size_t rep = 0; rep < ps.seq_repeats; ++rep) {
        wf.samples.insert(wf.samples.end(), seq_td.begin(), seq_td.end());
    }
    finalize_lte_unit_rms_waveform(wf, 0, cfg.idle_us);
    return wf;
}

[[nodiscard]] MeasurementResult build_lte_prach_result(std::span<const ComplexF> active_iq,
                                                       const CalibratedBurstMeta& meta,
                                                       const LteResolvedConfig& cfg,
                                                       const threegpp::PrachPdpResult& corr,
                                                       double ferr_hz,
                                                       SpectrumTrace&& spec_tr) {
    const auto pwr = dsp::compute_power_stats_mw(active_iq);
    const double p_rms_dbm = 10.0 * std::log10(std::max(1e-20, pwr.mean_mw));
    const double p_peak_dbm = 10.0 * std::log10(std::max(1e-20, pwr.peak_mw));
    const double evm_db = 20.0 * std::log10(std::max(1e-5, corr.evm_pct / 100.0));
    const double evm_lim_pct =
        cfg.evm_limit_pct.value_or(lte_normative_evm_limit_pct(threegpp::ModScheme::Qpsk));
    const bool preamble_ok = corr.detected && (corr.detected_idx == cfg.prach_preamble_idx);
    const bool pass = preamble_ok && std::isfinite(corr.evm_pct) &&
                      (corr.evm_pct <= evm_lim_pct) &&
                      check_lte_freq_error_pass(cfg, meta.center_freq_hz, ferr_hz);
    auto res = make_lte_base_result(
        "LTE_PRACH_F" + std::to_string(cfg.prach_format), pass, meta, std::move(spec_tr));
    res.metrics = {
        {"POWER_RMS", p_rms_dbm, "dBm"},
        {"EVM_RMS_PCT", corr.evm_pct, "%"},
        {"EVM_RMS_DB", evm_db, "dB"},
        {"EVM_PEAK_DB", corr.evm_peak_db, "dB"},
        {"POWER_PEAK", p_peak_dbm, "dBm"},
        {"PAPR", p_peak_dbm - p_rms_dbm, "dB"},
        {"FREQ_ERROR", ferr_hz, "Hz"},
        {"DETECTED_PREAMBLE_IDX", static_cast<double>(corr.detected_idx), ""},
        {"PRACH_TA_US", corr.ta_us, "us"},
        {"CRC_PASS", preamble_ok ? 1.0 : 0.0, ""},
        {"BLER_PCT", preamble_ok ? 0.0 : 100.0, "%"},
    };
    return res;
}

Result<MeasurementResult> analyze_lte_prach(std::span<const ComplexF> iq,
                                            const CalibratedBurstMeta& meta,
                                            const LteResolvedConfig& cfg,
                                            dsp::IFftBackend& fft) {
    if (!dsp::all_finite_iq(iq)) {
        return make_error(ErrorCode::InvalidArgument, "Non-finite IQ samples in LTE PRACH burst");
    }
    const double fs_hz =
        make_lte_slot_grid(cfg.bw, false, false, meta.sample_rate_hz).sample_rate_hz();
    const auto ps = lookup_lte_prach_spec(cfg.prach_format);
    const auto n_fft_ra = static_cast<std::size_t>(std::llround(fs_hz / ps.scs_ra_hz));
    const std::size_t n_cp = compute_lte_prach_cp_samples(ps, fs_hz);
    const std::size_t full_len = n_cp + ps.seq_repeats * n_fft_ra;
    if (iq.size() < full_len) {
        return make_error(ErrorCode::InvalidArgument,
                          "Capture too short for LTE PRACH Format " +
                              std::to_string(cfg.prach_format));
    }

    const std::size_t onset = detect_lte_prach_onset(iq, n_cp, n_fft_ra, ps.seq_repeats);
    const auto active_iq =
        iq.subspan(onset, std::min(iq.size() - onset, n_cp + ps.seq_repeats * n_fft_ra));
    double ferr_hz = 0.0;
    auto rx_sub = extract_lte_prach_subband(
        iq.subspan(onset, n_cp + n_fft_ra), cfg, ps, fs_hz, n_fft_ra, n_cp, ferr_hz, fft);
    if (!rx_sub) return std::unexpected(rx_sub.error());
    auto corr = threegpp::correlate_3gpp_prach_pdp(
        *rx_sub, cfg.prach_root_seq_idx, cfg.prach_ncs, ps.scs_ra_hz, fft);
    if (!corr) return std::unexpected(corr.error());
    auto spec_tr =
        threegpp::build_burst_spectrum_trace(active_iq, meta.center_freq_hz, fs_hz, fft, 2048);
    if (!spec_tr) return std::unexpected(spec_tr.error());
    return build_lte_prach_result(active_iq, meta, cfg, *corr, ferr_hz, std::move(*spec_tr));
}

} // namespace astrolabe::standards::lte
