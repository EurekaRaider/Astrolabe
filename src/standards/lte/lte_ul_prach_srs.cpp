#include "lte_internal.hpp"

#include <astrolabe/dsp/simd_ops.hpp>
#include <astrolabe/standards/3gpp/annex_f_evm.hpp>
#include <astrolabe/standards/3gpp/sequences.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <complex>
#include <cstddef>
#include <numbers>
#include <numeric>
#include <span>
#include <string>
#include <utility>
#include <vector>

namespace astrolabe::standards::lte {

namespace {

struct LtePrachSpec {
    std::size_t l_ra{839};
    double scs_ra_hz{1250.0};
    double cp_us{103.13};
    std::size_t seq_repeats{1};
};

constexpr std::array<LtePrachSpec, 5> kLtePrachSpecs{{
    {839, 1250.0, 103.13, 1},
    {839, 1250.0, 684.38, 1},
    {839, 1250.0, 203.13, 2},
    {839, 1250.0, 684.38, 2},
    {139, 7500.0, 14.58, 1},
}};

[[nodiscard]] LtePrachSpec lookup_lte_prach_spec(int fmt) noexcept {
    return kLtePrachSpecs[static_cast<std::size_t>(std::clamp(fmt, 0, 4))];
}

[[nodiscard]] std::size_t resolve_coprime_root(std::size_t logical_idx, std::size_t l_ra) noexcept {
    std::size_t u = 1 + (logical_idx % (l_ra - 1));
    while (std::gcd(u, l_ra) != 1) u = 1 + (u % (l_ra - 1));
    return u;
}

// 3GPP TS 36.211 §5.7.1 subband start bin: K * k_0 + phi + K / 2.
[[nodiscard]] int prach_subband_start_bin(const LteResolvedConfig& cfg,
                                          const LtePrachSpec& ps) noexcept {
    const int k_ratio = static_cast<int>(std::llround(15000.0 / ps.scs_ra_hz));
    const int phi = (ps.l_ra == 139) ? 2 : 7;
    const int k_0 = 12 * static_cast<int>(cfg.prach_rb_offset) - 6 * static_cast<int>(cfg.bw.n_rb);
    return k_ratio * k_0 + phi + k_ratio / 2;
}

[[nodiscard]] std::size_t compute_sym13_offset(const threegpp::SlotGridSpec& grid_spec) noexcept {
    const auto cps = threegpp::compute_normal_cp_lengths(grid_spec, 0);
    std::size_t off = 0;
    for (std::size_t l = 0; l < 13; ++l) off += cps[l] + grid_spec.n_fft;
    return off;
}

// O(N) prefix-sum CP + repeat autocorrelation for sample-accurate PRACH burst onset detection.
[[nodiscard]] std::size_t detect_lte_prach_onset(std::span<const ComplexF> iq, std::size_t n_cp,
                                                 std::size_t n_fft_ra, std::size_t seq_repeats) {
    if (iq.size() <= n_cp + n_fft_ra) return 0;
    const std::size_t full_len = n_cp + seq_repeats * n_fft_ra;
    const std::size_t corr_len =
        (iq.size() >= full_len) ? (n_cp + (seq_repeats - 1) * n_fft_ra) : n_cp;
    const std::size_t max_pos = iq.size() - (corr_len + n_fft_ra);
    const std::size_t n_pairs = iq.size() - n_fft_ra;

    std::vector<std::complex<double>> prod_ps(n_pairs + 1, {0.0, 0.0});
    std::vector<double> pwr_ps(n_pairs + 1, 0.0);
    for (std::size_t i = 0; i < n_pairs; ++i) {
        const ComplexF a = iq[i], b = iq[i + n_fft_ra];
        const ComplexF p = std::conj(a) * b;
        prod_ps[i + 1] = prod_ps[i] + std::complex<double>(p.real(), p.imag());
        pwr_ps[i + 1] = pwr_ps[i] + 0.5 * static_cast<double>(std::norm(a) + std::norm(b));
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
    std::span<const ComplexF> burst_iq, const LteResolvedConfig& cfg, const LtePrachSpec& ps,
    double fs_hz, std::size_t n_fft_ra, std::size_t n_cp, double& ferr_hz_out,
    dsp::IFftBackend& fft) {
    ComplexF cp_corr{0.0f, 0.0f};
    for (std::size_t k = 0; k < n_cp; ++k) cp_corr += std::conj(burst_iq[k]) * burst_iq[n_fft_ra + k];
    ferr_hz_out = (std::norm(cp_corr) > 1e-24f)
                      ? (std::atan2(static_cast<double>(cp_corr.imag()),
                                    static_cast<double>(cp_corr.real())) /
                         (2.0 * std::numbers::pi)) *
                            ps.scs_ra_hz
                      : 0.0;

    std::vector<ComplexF> work(burst_iq.begin(),
                               burst_iq.begin() + static_cast<std::ptrdiff_t>(n_cp + n_fft_ra));
    dsp::frequency_shift_inplace(work, -2.0 * std::numbers::pi * ferr_hz_out / fs_hz, 0.0);

    std::vector<ComplexF> rx_bins(n_fft_ra);
    if (auto r = fft.forward(std::span<const ComplexF>(work).subspan(n_cp, n_fft_ra), rx_bins); !r) {
        return std::unexpected(r.error());
    }
    const int start_bin = prach_subband_start_bin(cfg, ps);
    const int n_i = static_cast<int>(n_fft_ra);
    std::vector<ComplexF> rx_sub(ps.l_ra);
    for (std::size_t k = 0; k < ps.l_ra; ++k) {
        const auto bidx = static_cast<std::size_t>((((start_bin + static_cast<int>(k)) % n_i) + n_i) % n_i);
        rx_sub[k] = rx_bins[bidx];
    }
    return rx_sub;
}

struct PrachCorrMetrics {
    std::size_t detected_idx{0};
    double ta_us{0.0};
    double evm_pct{100.0};
    double evm_peak_db{0.0};
};

[[nodiscard]] double estimate_prach_frac_lag(std::span<const ComplexF> prod,
                                             std::size_t best_lag) noexcept {
    const std::size_t l_ra = prod.size();
    const double step_rad = 2.0 * std::numbers::pi * static_cast<double>(best_lag) /
                            static_cast<double>(l_ra);
    std::complex<double> slope_acc{0.0, 0.0}, prev{0.0, 0.0};
    for (std::size_t k = 0; k < l_ra; ++k) {
        const double ang = step_rad * static_cast<double>(k);
        const std::complex<double> cur =
            std::complex<double>(prod[k].real(), prod[k].imag()) *
            std::complex<double>(std::cos(ang), std::sin(ang));
        if (k > 0) slope_acc += cur * std::conj(prev);
        prev = cur;
    }
    if (std::norm(slope_acc) <= 1e-24) return 0.0;
    const double raw = -std::atan2(slope_acc.imag(), slope_acc.real()) *
                       static_cast<double>(l_ra) / (2.0 * std::numbers::pi);
    return std::clamp(raw, -0.5, 0.5);
}

void compute_prach_freq_evm(std::span<const ComplexF> rx_sub, std::span<const ComplexF> root_f,
                            double total_lag, double& evm_pct_out, double& evm_peak_db_out) noexcept {
    const std::size_t l_ra = rx_sub.size();
    const double step_rad = -2.0 * std::numbers::pi * total_lag / static_cast<double>(l_ra);
    std::complex<double> num{0.0, 0.0};
    double den = 0.0;
    for (std::size_t k = 0; k < l_ra; ++k) {
        const double ang = step_rad * static_cast<double>(k);
        const std::complex<double> rf =
            std::complex<double>(root_f[k].real(), root_f[k].imag()) *
            std::complex<double>(std::cos(ang), std::sin(ang));
        num += std::complex<double>(rx_sub[k].real(), rx_sub[k].imag()) * std::conj(rf);
        den += std::norm(rf);
    }
    const std::complex<double> h_hat = (den > 1e-20) ? (num / den) : std::complex<double>{0.0, 0.0};
    double err2 = 0.0, ref2 = 0.0, max_err2 = 0.0;
    for (std::size_t k = 0; k < l_ra; ++k) {
        const double ang = step_rad * static_cast<double>(k);
        const std::complex<double> est =
            h_hat * std::complex<double>(root_f[k].real(), root_f[k].imag()) *
            std::complex<double>(std::cos(ang), std::sin(ang));
        const double e2 = std::norm(std::complex<double>(rx_sub[k].real(), rx_sub[k].imag()) - est);
        err2 += e2;
        ref2 += std::norm(est);
        max_err2 = std::max(max_err2, e2);
    }
    evm_pct_out = (ref2 > 1e-20) ? (100.0 * std::sqrt(err2 / ref2)) : 100.0;
    const double mean_r2 = ref2 / static_cast<double>(std::max<std::size_t>(1, l_ra));
    evm_peak_db_out = (mean_r2 > 1e-20) ? (10.0 * std::log10(std::max(max_err2 / mean_r2, 1e-10))) : 0.0;
}

[[nodiscard]] Result<PrachCorrMetrics> correlate_lte_prach_pdp(std::span<const ComplexF> rx_sub,
                                                               const LteResolvedConfig& cfg,
                                                               const LtePrachSpec& ps,
                                                               dsp::IFftBackend& fft) {
    auto root_zc =
        threegpp::generate_zadoff_chu(ps.l_ra, resolve_coprime_root(cfg.prach_root_seq_idx, ps.l_ra), 0);
    if (!root_zc) return std::unexpected(root_zc.error());
    std::vector<ComplexF> root_f(ps.l_ra), prod(ps.l_ra), pdp(ps.l_ra);
    if (auto r = fft.forward(*root_zc, root_f); !r) return std::unexpected(r.error());
    for (std::size_t k = 0; k < ps.l_ra; ++k) prod[k] = rx_sub[k] * std::conj(root_f[k]);
    if (auto r = fft.inverse(prod, pdp); !r) return std::unexpected(r.error());

    std::size_t best_lag = 0;
    double best_p = -1.0;
    for (std::size_t n = 0; n < ps.l_ra; ++n) {
        const double p = static_cast<double>(std::norm(pdp[n]));
        if (p > best_p) {
            best_p = p;
            best_lag = n;
        }
    }
    const double frac_lag = estimate_prach_frac_lag(prod, best_lag);
    const std::size_t est_cv = (ps.l_ra - best_lag) % ps.l_ra;
    const std::size_t ncs =
        (ps.l_ra == 139 && cfg.prach_ncs * 64 > ps.l_ra) ? 2 : std::max<std::size_t>(1, cfg.prach_ncs);

    PrachCorrMetrics out;
    out.detected_idx = ((est_cv + ncs / 2) / ncs) % 64;
    double residual = static_cast<double>(est_cv) -
                      static_cast<double>((out.detected_idx * ncs) % ps.l_ra) - frac_lag;
    const double half_l = 0.5 * static_cast<double>(ps.l_ra);
    if (residual > half_l) residual -= static_cast<double>(ps.l_ra);
    if (residual < -half_l) residual += static_cast<double>(ps.l_ra);
    out.ta_us = (residual / (static_cast<double>(ps.l_ra) * ps.scs_ra_hz)) * 1e6;
    compute_prach_freq_evm(rx_sub, root_f, static_cast<double>(best_lag) + frac_lag,
                           out.evm_pct, out.evm_peak_db);
    return out;
}

[[nodiscard]] double compute_srs_pilot_coherence(const threegpp::ResourceGrid& raw_grid,
                                                 std::size_t sc_base,
                                                 std::span<const ComplexF> srs_seq) noexcept {
    const auto row13 = raw_grid.symbol_row(13);
    std::complex<double> slope_acc{0.0, 0.0}, prev{0.0, 0.0};
    double e_sig = 0.0;
    std::size_t cnt = 0;
    for (std::size_t k = 0; k < srs_seq.size() && (sc_base + 2 * k) < row13.size(); ++k) {
        const ComplexF hk = row13[sc_base + 2 * k] * std::conj(srs_seq[k]);
        const std::complex<double> cur(hk.real(), hk.imag());
        e_sig += std::norm(cur);
        if (cnt > 0) slope_acc += cur * std::conj(prev);
        prev = cur;
        ++cnt;
    }
    if (cnt < 2 || e_sig <= 1e-20) return 0.0;
    const double norm_den = (static_cast<double>(cnt - 1) / static_cast<double>(cnt)) * e_sig;
    return std::abs(slope_acc) / std::max(norm_den, 1e-20);
}

[[nodiscard]] MeasurementResult assemble_prach_result(const CalibratedBurstMeta& meta,
                                                      const LteResolvedConfig& cfg,
                                                      std::span<const ComplexF> active_iq,
                                                      const PrachCorrMetrics& corr, double ferr_hz,
                                                      SpectrumTrace&& spec_tr) {
    const auto pwr = dsp::compute_power_stats_mw(active_iq);
    const double p_rms_dbm = 10.0 * std::log10(std::max(1e-20, pwr.mean_mw));
    const double p_peak_dbm = 10.0 * std::log10(std::max(1e-20, pwr.peak_mw));
    const double evm_db = 20.0 * std::log10(std::max(1e-5, corr.evm_pct / 100.0));
    const double evm_lim_pct =
        cfg.evm_limit_pct.value_or(lte_normative_evm_limit_pct(threegpp::ModScheme::Qpsk));
    const bool preamble_ok = (corr.detected_idx == cfg.prach_preamble_idx);
    const bool pass = preamble_ok && std::isfinite(corr.evm_pct) && (corr.evm_pct <= evm_lim_pct) &&
                      check_lte_freq_error_pass(cfg, meta.center_freq_hz, ferr_hz);
    auto res = make_lte_base_result(
        "LTE_PRACH_F" + std::to_string(cfg.prach_format), pass, meta, std::move(spec_tr));
    res.metrics = {
        {"POWER_RMS", p_rms_dbm, "dBm"}, {"EVM_RMS_PCT", corr.evm_pct, "%"},
        {"EVM_RMS_DB", evm_db, "dB"}, {"EVM_PEAK_DB", corr.evm_peak_db, "dB"},
        {"POWER_PEAK", p_peak_dbm, "dBm"}, {"PAPR", p_peak_dbm - p_rms_dbm, "dB"},
        {"FREQ_ERROR", ferr_hz, "Hz"},
        {"DETECTED_PREAMBLE_IDX", static_cast<double>(corr.detected_idx), ""},
        {"PRACH_TA_US", corr.ta_us, "us"}, {"CRC_PASS", preamble_ok ? 1.0 : 0.0, ""},
        {"BLER_PCT", preamble_ok ? 0.0 : 100.0, "%"},
    };
    return res;
}

[[nodiscard]] MeasurementResult assemble_srs_result(const CalibratedBurstMeta& meta,
                                                    const LteResolvedConfig& cfg,
                                                    std::span<const ComplexF> srs_td,
                                                    const threegpp::SlotSyncResult& sync,
                                                    const threegpp::AnnexFEvmResult& evm,
                                                    std::span<const ComplexF> srs_seq,
                                                    SpectrumTrace&& spec_tr) {
    const auto pwr = dsp::compute_power_stats_mw(srs_td);
    const double p_rms_dbm = 10.0 * std::log10(std::max(1e-20, pwr.mean_mw));
    const double p_peak_dbm = 10.0 * std::log10(std::max(1e-20, pwr.peak_mw));
    const double evm_pct = evm.dmrs_evm_rms_pct;
    const double evm_db = 20.0 * std::log10(std::max(1e-5, evm_pct / 100.0));
    const double evm_lim_pct =
        cfg.evm_limit_pct.value_or(lte_normative_evm_limit_pct(threegpp::ModScheme::Qpsk));
    const double pilot_coh =
        compute_srs_pilot_coherence(evm.center_raw_grid, 12 * cfg.rb_start + (cfg.srs_comb & 1u), srs_seq);
    const bool srs_detected = std::isfinite(evm_pct) && (pilot_coh >= 0.50) &&
                              (sync.correlation_metric >= 0.35) && (evm_pct <= evm_lim_pct);
    const bool pass =
        srs_detected && check_lte_freq_error_pass(cfg, meta.center_freq_hz, sync.freq_error_hz);
    auto res = make_lte_base_result("LTE_SRS", pass, meta, std::move(spec_tr));
    constexpr std::array<std::size_t, 1> kSrsSym{{13}};
    res.rb_profile =
        threegpp::build_rb_power_profile(evm.center_raw_grid, cfg.rb_start, cfg.rb_num, 15.0, kSrsSym);
    res.metrics = {
        {"POWER_RMS", p_rms_dbm, "dBm"}, {"EVM_RMS_PCT", evm_pct, "%"},
        {"EVM_RMS_DB", evm_db, "dB"}, {"EVM_PEAK_DB", evm.dmrs_evm_peak_db, "dB"},
        {"POWER_PEAK", p_peak_dbm, "dBm"}, {"PAPR", p_peak_dbm - p_rms_dbm, "dB"},
        {"FREQ_ERROR", sync.freq_error_hz, "Hz"}, {"SRS_FLATNESS_DB", evm.spectral_flatness_db, "dB"},
        {"CRC_PASS", srs_detected ? 1.0 : 0.0, ""}, {"BLER_PCT", srs_detected ? 0.0 : 100.0, "%"},
    };
    return res;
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
    const std::size_t u = resolve_coprime_root(cfg.prach_root_seq_idx, ps.l_ra);
    const std::size_t eff_ncs =
        (ps.l_ra == 139 && cfg.prach_ncs * 64 > ps.l_ra) ? 2 : std::max<std::size_t>(1, cfg.prach_ncs);
    auto x_uv = threegpp::generate_zadoff_chu(
        ps.l_ra, u, static_cast<int>((cfg.prach_preamble_idx * eff_ncs) % ps.l_ra));
    if (!x_uv) return std::unexpected(x_uv.error());

    std::vector<ComplexF> x_f(ps.l_ra), bins(n_fft_ra, ComplexF{0.0f, 0.0f}), seq_td(n_fft_ra);
    if (auto r = fft.forward(*x_uv, x_f); !r) return std::unexpected(r.error());
    const int start_bin = prach_subband_start_bin(cfg, ps), n_i = static_cast<int>(n_fft_ra);
    for (std::size_t k = 0; k < ps.l_ra; ++k) {
        bins[static_cast<std::size_t>((((start_bin + static_cast<int>(k)) % n_i) + n_i) % n_i)] = x_f[k];
    }
    if (auto r = fft.inverse(bins, seq_td); !r) return std::unexpected(r.error());

    const auto n_cp = static_cast<std::size_t>(std::llround(ps.cp_us * 1e-6 * fs_hz));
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

Result<MeasurementResult> analyze_lte_prach(std::span<const ComplexF> iq,
                                            const CalibratedBurstMeta& meta,
                                            const LteResolvedConfig& cfg,
                                            dsp::IFftBackend& fft) {
    for (const auto& s : iq) {
        if (!std::isfinite(s.real()) || !std::isfinite(s.imag())) {
            return make_error(ErrorCode::InvalidArgument, "Non-finite IQ samples in LTE PRACH burst");
        }
    }
    const double fs_hz = make_lte_slot_grid(cfg.bw, false, false, meta.sample_rate_hz).sample_rate_hz();
    const auto ps = lookup_lte_prach_spec(cfg.prach_format);
    const auto n_fft_ra = static_cast<std::size_t>(std::llround(fs_hz / ps.scs_ra_hz));
    const auto n_cp = static_cast<std::size_t>(std::llround(ps.cp_us * 1e-6 * fs_hz));
    if (iq.size() < n_cp + n_fft_ra) {
        return make_error(ErrorCode::InvalidArgument,
                          "Capture too short for LTE PRACH Format " + std::to_string(cfg.prach_format));
    }

    const std::size_t onset = detect_lte_prach_onset(iq, n_cp, n_fft_ra, ps.seq_repeats);
    const auto active_iq = iq.subspan(onset, n_cp + n_fft_ra);
    double ferr_hz = 0.0;
    auto rx_sub = extract_lte_prach_subband(active_iq, cfg, ps, fs_hz, n_fft_ra, n_cp, ferr_hz, fft);
    if (!rx_sub) return std::unexpected(rx_sub.error());
    auto corr = correlate_lte_prach_pdp(*rx_sub, cfg, ps, fft);
    if (!corr) return std::unexpected(corr.error());
    auto spec_tr = threegpp::build_burst_spectrum_trace(active_iq, meta.center_freq_hz, fs_hz, fft, 2048);
    if (!spec_tr) return std::unexpected(spec_tr.error());
    return assemble_prach_result(meta, cfg, active_iq, *corr, ferr_hz, std::move(*spec_tr));
}

Result<IdealBasebandWaveform> generate_lte_srs(const LteResolvedConfig& cfg,
                                               dsp::IFftBackend& fft) {
    const auto grid_spec = make_lte_slot_grid(cfg.bw, false, cfg.half_sc_shift);
    const std::size_t m_srs = std::max<std::size_t>(6, 6 * cfg.rb_num);
    auto srs_seq = threegpp::generate_low_papr_sequence(m_srs, cfg.cell_id % 30, 0, 0.0);
    if (!srs_seq) return std::unexpected(srs_seq.error());

    threegpp::ResourceGrid grid(14, grid_spec.total_sc());
    auto row13 = grid.symbol_row(13);
    const std::size_t sc_base = 12 * cfg.rb_start + (cfg.srs_comb & 1u);
    for (std::size_t k = 0; k < m_srs && (sc_base + 2 * k) < grid_spec.total_sc(); ++k) {
        row13[sc_base + 2 * k] = (*srs_seq)[k];
    }
    auto slot_iq = threegpp::modulate_slot_grid(grid_spec, grid, 0, fft);
    if (!slot_iq) return std::unexpected(slot_iq.error());

    IdealBasebandWaveform wf;
    wf.standard_name = "LTE";
    wf.description = "LTE UL SRS Comb-2";
    wf.sample_rate_hz = grid_spec.sample_rate_hz();
    wf.occupied_bw_hz = static_cast<double>(cfg.rb_num) * 180e3;
    wf.num_channels = 1;
    wf.samples = std::move(*slot_iq);
    finalize_lte_unit_rms_waveform(wf, compute_sym13_offset(grid_spec), cfg.idle_us);
    return wf;
}

Result<MeasurementResult> analyze_lte_srs(std::span<const ComplexF> iq,
                                          const CalibratedBurstMeta& meta,
                                          const LteResolvedConfig& cfg,
                                          dsp::IFftBackend& fft) {
    const auto grid_spec =
        make_lte_slot_grid(cfg.bw, false, cfg.half_sc_shift, meta.sample_rate_hz);
    const std::size_t m_srs = std::max<std::size_t>(6, 6 * cfg.rb_num);
    auto srs_seq = threegpp::generate_low_papr_sequence(m_srs, cfg.cell_id % 30, 0, 0.0);
    if (!srs_seq) return std::unexpected(srs_seq.error());

    const std::vector<threegpp::DmrsSymbolPilot> pilots{{13, cfg.srs_comb & 1u, 2, *srs_seq}};
    const std::size_t sc_start = 12 * cfg.rb_start, sc_count = 12 * cfg.rb_num;
    auto sync = threegpp::acquire_slot_sync(iq, grid_spec, 0, sc_start, sc_count, pilots, fft);
    if (!sync) return std::unexpected(sync.error());

    threegpp::AnnexFEvmConfig evm_cfg;
    evm_cfg.alloc_sc_start = sc_start;
    evm_cfg.alloc_sc_count = sc_count;
    evm_cfg.dmrs_pilots = pilots;
    auto evm = threegpp::evaluate_slot_annex_f(grid_spec, sync->cfo_corrected_slot, evm_cfg, fft);
    if (!evm) return std::unexpected(evm.error());

    const auto cps = threegpp::compute_normal_cp_lengths(grid_spec, 0);
    const auto srs_td = std::span<const ComplexF>(sync->cfo_corrected_slot)
                            .subspan(compute_sym13_offset(grid_spec), cps[13] + grid_spec.n_fft);
    auto spec_tr = threegpp::build_burst_spectrum_trace(
        srs_td, meta.center_freq_hz, grid_spec.sample_rate_hz(), fft, 2048);
    if (!spec_tr) return std::unexpected(spec_tr.error());
    return assemble_srs_result(meta, cfg, srs_td, *sync, *evm, *srs_seq, std::move(*spec_tr));
}

} // namespace astrolabe::standards::lte
