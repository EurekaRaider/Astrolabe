#include "nr_internal.hpp"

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
#include <string_view>
#include <utility>
#include <vector>

namespace astrolabe::standards::nr {

namespace {

struct NrPrachFormatTableRow {
    std::string_view name;
    std::size_t l_ra;
    double fixed_scs_ra_hz; // 0.0 => carrier SCS, CP scaled by (15 kHz / carrier_scs_hz)
    double cp_ref_15k_us;
    std::size_t repeats;
};

// 3GPP TS 38.211 Table 6.3.3.1-1 (Long) & Table 6.3.3.1-2 (Short @ 15 kHz reference).
constexpr std::array<NrPrachFormatTableRow, 11> kNrPrachFormats{{
    {"0", 839, 1250.0, 103.125, 1},    {"1", 839, 1250.0, 684.375, 2},    {"2", 839, 1250.0, 152.604167, 4},
    {"3", 839, 5000.0, 103.125, 4},    {"A1", 139, 0.0, 9.375, 2},        {"A2", 139, 0.0, 18.75, 4},
    {"A3", 139, 0.0, 28.125, 6},       {"B1", 139, 0.0, 7.03125, 2},      {"B4", 139, 0.0, 30.46875, 12},
    {"C0", 139, 0.0, 40.364583, 1},    {"C2", 139, 0.0, 66.666667, 4},
}};

struct NrPrachParams {
    std::size_t l_ra{139};
    double scs_ra_hz{30000.0};
    double cp_us{9.375};
    std::size_t repeats{2};
    double fs_hz{30.72e6};
    std::size_t n_fft_ra{1024};
    std::size_t n_cp{144};
};

[[nodiscard]] Result<NrPrachParams> resolve_nr_prach_params(const NrResolvedConfig& cfg,
                                                            double capture_fs_hz) {
    const double fs_hz = make_nr_slot_grid(cfg.grid, capture_fs_hz).sample_rate_hz();
    for (const auto& row : kNrPrachFormats) {
        if (cfg.prach_format != row.name) continue;
        const bool fixed = (row.fixed_scs_ra_hz > 0.0);
        const double scs_ra_hz = fixed ? row.fixed_scs_ra_hz : cfg.grid.scs_hz();
        const double cp_us =
            fixed ? row.cp_ref_15k_us : row.cp_ref_15k_us * (15000.0 / cfg.grid.scs_hz());
        return NrPrachParams{row.l_ra, scs_ra_hz, cp_us, row.repeats, fs_hz,
                             static_cast<std::size_t>(std::llround(fs_hz / scs_ra_hz)),
                             static_cast<std::size_t>(std::llround(cp_us * 1e-6 * fs_hz))};
    }
    return make_error(ErrorCode::InvalidArgument, "Unsupported NR PRACH format: " + cfg.prach_format);
}

[[nodiscard]] std::size_t coprime_zc_root(std::size_t idx, std::size_t l_ra) noexcept {
    std::size_t u = 1 + (idx % (l_ra - 1));
    while (std::gcd(u, l_ra) != 1) u = 1 + (u % (l_ra - 1));
    return u;
}

[[nodiscard]] std::size_t effective_prach_ncs(const NrResolvedConfig& cfg, std::size_t l_ra) noexcept {
    return (l_ra == 139 && cfg.prach_ncs * 64 > 139) ? 2u : std::max<std::size_t>(1, cfg.prach_ncs);
}

[[nodiscard]] int prach_start_bin(const NrResolvedConfig& cfg, const NrPrachParams& pr) noexcept {
    const double center_hz = -0.5 * cfg.grid.occupied_bw_hz() +
                             static_cast<double>(cfg.prach_rb_offset * 12) * cfg.grid.scs_hz() +
                             0.5 * static_cast<double>(pr.l_ra) * pr.scs_ra_hz;
    return static_cast<int>(std::llround(center_hz / pr.scs_ra_hz)) - static_cast<int>(pr.l_ra / 2);
}

[[nodiscard]] std::size_t wrap_fft_bin(int bin, std::size_t n_fft) noexcept {
    const int n_i = static_cast<int>(n_fft);
    return static_cast<std::size_t>(((bin % n_i) + n_i) % n_i);
}

[[nodiscard]] std::size_t refine_prach_rising_edge(std::span<const ComplexF> iq,
    std::size_t chosen_blk, std::size_t blk, double peak_mw) noexcept {
    const std::size_t scan_lo = (chosen_blk - 1) * blk;
    const std::size_t scan_hi = std::min(iq.size(), (chosen_blk + 1) * blk);
    constexpr std::size_t kFineWin = 4;
    for (std::size_t s = scan_lo; s + kFineWin <= scan_hi; ++s) {
        double acc_mw = 0.0;
        for (std::size_t j = 0; j < kFineWin; ++j) acc_mw += static_cast<double>(std::norm(iq[s + j]));
        if (acc_mw < 0.25 * peak_mw * static_cast<double>(kFineWin)) continue;
        std::size_t edge = s;
        for (std::size_t step = 0; step + 1 < kFineWin && edge < scan_hi; ++step, ++edge) {
            if (static_cast<double>(std::norm(iq[edge])) >= 0.08 * peak_mw) break;
        }
        return edge;
    }
    return chosen_blk * blk;
}

[[nodiscard]] std::size_t find_prach_burst_onset(std::span<const ComplexF> iq, std::size_t n_cp,
                                                 std::size_t min_burst_samples) {
    if (iq.size() <= min_burst_samples) return 0;
    const std::size_t blk = std::clamp<std::size_t>(n_cp / 8, 16, 128);
    const std::size_t n_blk = iq.size() / blk;
    if (n_blk < 3) return 0;

    std::vector<double> pwr_mw(n_blk, 0.0);
    double peak_mw = 0.0;
    for (std::size_t b = 0; b < n_blk; ++b) {
        pwr_mw[b] = dsp::compute_power_stats_mw(iq.subspan(b * blk, blk)).mean_mw;
        peak_mw = std::max(peak_mw, pwr_mw[b]);
    }
    if (!(peak_mw > 1e-20)) return 0;

    const double on_mw = 0.15 * peak_mw, off_mw = 0.05 * peak_mw;
    std::size_t edge_blk = n_blk, first_on_blk = n_blk;
    for (std::size_t b = 0; b < n_blk;) {
        if (pwr_mw[b] < on_mw) { ++b; continue; }
        const std::size_t run_start = b;
        while (b < n_blk && pwr_mw[b] >= off_mw) ++b;
        const std::size_t approx_start = (run_start > 0) ? ((run_start - 1) * blk) : 0;
        const std::size_t run_end = (b == n_blk) ? iq.size() : (b * blk);
        if (approx_start + min_burst_samples > iq.size()) continue;
        if (first_on_blk == n_blk) first_on_blk = run_start;
        if (run_start > 0 && pwr_mw[run_start - 1] < off_mw &&
            (run_end - approx_start) >= min_burst_samples && edge_blk == n_blk) {
            edge_blk = run_start;
        }
    }
    const std::size_t chosen_blk = (edge_blk < n_blk) ? edge_blk : first_on_blk;
    if (chosen_blk == n_blk || chosen_blk == 0) return 0;
    const std::size_t fine_edge = refine_prach_rising_edge(iq, chosen_blk, blk, peak_mw);
    // Keep onset=0 for small propagation delays inside CP so PRACH_TA_US measures true delay.
    return (fine_edge <= n_cp / 2) ? 0 : std::min(fine_edge, iq.size() - min_burst_samples);
}

[[nodiscard]] Result<std::vector<ComplexF>> extract_nr_prach_subband(
    std::span<const ComplexF> burst_iq, const NrResolvedConfig& cfg, const NrPrachParams& pr,
    double& ferr_hz_out, dsp::IFftBackend& fft) {
    const std::size_t corr_len =
        (pr.repeats >= 2 && burst_iq.size() >= pr.n_cp + 2 * pr.n_fft_ra) ? pr.n_fft_ra : pr.n_cp;
    const std::size_t corr_base = (corr_len == pr.n_fft_ra) ? pr.n_cp : 0;
    ComplexF cp_corr{0.0f, 0.0f};
    for (std::size_t k = 0; k < corr_len; ++k) {
        cp_corr += std::conj(burst_iq[corr_base + k]) * burst_iq[corr_base + pr.n_fft_ra + k];
    }
    ferr_hz_out = (std::norm(cp_corr) > 1e-24f)
                      ? (std::atan2(static_cast<double>(cp_corr.imag()),
                                    static_cast<double>(cp_corr.real())) /
                         (2.0 * std::numbers::pi)) * pr.scs_ra_hz
                      : 0.0;
    std::vector<ComplexF> work(
        burst_iq.begin(), burst_iq.begin() + static_cast<std::ptrdiff_t>(pr.n_cp + pr.n_fft_ra));
    dsp::frequency_shift_inplace(work, -2.0 * std::numbers::pi * ferr_hz_out / pr.fs_hz, 0.0);

    std::vector<ComplexF> rx_bins(pr.n_fft_ra), rx_sub(pr.l_ra);
    if (auto r = fft.forward(std::span<const ComplexF>(work).subspan(pr.n_cp, pr.n_fft_ra), rx_bins);
        !r) return std::unexpected(r.error());
    const int sbin = prach_start_bin(cfg, pr);
    for (std::size_t k = 0; k < pr.l_ra; ++k) {
        rx_sub[k] = rx_bins[wrap_fft_bin(sbin + static_cast<int>(k), pr.n_fft_ra)];
    }
    return rx_sub;
}

[[nodiscard]] double estimate_prach_fractional_eps_chips(std::span<const ComplexF> prod,
                                                         std::size_t est_cv) noexcept {
    const std::size_t l_ra = prod.size();
    if (l_ra < 4) return 0.0;
    const std::size_t lag_d = l_ra / 2;
    std::complex<double> r_raw{0.0, 0.0};
    for (std::size_t k = 0; k + lag_d < l_ra; ++k) {
        r_raw += std::complex<double>(prod[k + lag_d].real(), prod[k + lag_d].imag()) *
                 std::conj(std::complex<double>(prod[k].real(), prod[k].imag()));
    }
    const double despin_rad = -2.0 * std::numbers::pi *
                              static_cast<double>((est_cv * lag_d) % l_ra) /
                              static_cast<double>(l_ra);
    const auto r_d = r_raw * std::complex<double>(std::cos(despin_rad), std::sin(despin_rad));
    if (std::norm(r_d) <= 1e-30) return 0.0;
    const double eps = (-std::atan2(r_d.imag(), r_d.real()) / (2.0 * std::numbers::pi)) *
                       (static_cast<double>(l_ra) / static_cast<double>(lag_d));
    return std::clamp(eps, -0.75, 0.75);
}

void classify_prach_preamble_causal(std::size_t est_cv, double eps_chips, std::size_t l_ra,
    std::size_t ncs, std::size_t& detected_idx_out, double& delta_chips_out) noexcept {
    const double l_d = static_cast<double>(l_ra), ncs_d = static_cast<double>(ncs);
    const double neg_tol = std::min(0.25, 0.25 * ncs_d);
    const double c_hat = static_cast<double>(est_cv) - eps_chips;
    // Causal 3GPP ZC zone: delta = (v * ncs - c_hat) mod L_ra in [-neg_tol, ncs - neg_tol).
    for (std::size_t v = 0; v < 64; ++v) {
        const std::size_t c_v = (v * ncs) % l_ra;
        double d = std::fmod(static_cast<double>(c_v) - c_hat + 2.0 * l_d, l_d);
        if (d >= l_d - neg_tol) d -= l_d;
        if (d >= -neg_tol && d < ncs_d - neg_tol) {
            detected_idx_out = v;
            delta_chips_out = d;
            return;
        }
    }
    detected_idx_out = ((est_cv + ncs / 2) / ncs) % 64;
    double d = std::fmod(static_cast<double>((detected_idx_out * ncs) % l_ra) - c_hat + 2.0 * l_d,
                         l_d);
    delta_chips_out = (d > 0.5 * l_d) ? (d - l_d) : d;
}

void compute_prach_delay_comp_evm(std::span<const ComplexF> rx_sub,
    std::span<const ComplexF> root_f, std::size_t c_v, double delta_chips,
    double& evm_pct_out, double& evm_peak_db_out) noexcept {
    const std::size_t l_ra = rx_sub.size();
    const double w_step_rad =
        2.0 * std::numbers::pi * (static_cast<double>(c_v) - delta_chips) / static_cast<double>(l_ra);
    const std::complex<double> rot_step(std::cos(w_step_rad), std::sin(w_step_rad));
    std::complex<double> rot{1.0, 0.0}, num{0.0, 0.0};
    double den = 0.0;
    for (std::size_t k = 0; k < l_ra; ++k, rot *= rot_step) {
        const auto x_ref = std::complex<double>(root_f[k].real(), root_f[k].imag()) * rot;
        num += std::complex<double>(rx_sub[k].real(), rx_sub[k].imag()) * std::conj(x_ref);
        den += std::norm(x_ref);
    }
    if (!(den > 1e-20) || !(std::norm(num) > 1e-30)) {
        evm_pct_out = 100.0;
        evm_peak_db_out = 0.0;
        return;
    }
    const std::complex<double> h_hat = num / den;
    rot = {1.0, 0.0};
    double err2_sum = 0.0, ref2_sum = 0.0, max_err2 = 0.0;
    for (std::size_t k = 0; k < l_ra; ++k, rot *= rot_step) {
        const std::complex<double> y(rx_sub[k].real(), rx_sub[k].imag());
        const auto ref_k = h_hat * std::complex<double>(root_f[k].real(), root_f[k].imag()) * rot;
        const double e2 = std::norm(y - ref_k);
        err2_sum += e2;
        ref2_sum += std::norm(ref_k);
        max_err2 = std::max(max_err2, e2);
    }
    evm_pct_out = (ref2_sum > 1e-20) ? (100.0 * std::sqrt(err2_sum / ref2_sum)) : 100.0;
    const double mean_ref2 = std::max(ref2_sum / static_cast<double>(l_ra), 1e-20);
    evm_peak_db_out = 10.0 * std::log10(std::max(max_err2 / mean_ref2, 1e-10));
}

struct NrPrachPdpResult {
    std::size_t detected_idx{0};
    double ta_us{0.0};
    double evm_pct{100.0};
    double evm_peak_db{0.0};
};

[[nodiscard]] Result<NrPrachPdpResult> correlate_nr_prach_pdp(
    std::span<const ComplexF> rx_sub, const NrResolvedConfig& cfg,
    const NrPrachParams& pr, dsp::IFftBackend& fft) {
    auto root_zc =
        threegpp::generate_zadoff_chu(pr.l_ra, coprime_zc_root(cfg.prach_root_seq_idx, pr.l_ra), 0);
    if (!root_zc) return std::unexpected(root_zc.error());
    std::vector<ComplexF> root_f(pr.l_ra), prod(pr.l_ra), pdp(pr.l_ra);
    if (auto r = fft.forward(*root_zc, root_f); !r) return std::unexpected(r.error());
    for (std::size_t k = 0; k < pr.l_ra; ++k) prod[k] = rx_sub[k] * std::conj(root_f[k]);
    if (auto r = fft.inverse(prod, pdp); !r) return std::unexpected(r.error());

    std::size_t best_lag = 0;
    double best_p = -1.0;
    for (std::size_t n = 0; n < pr.l_ra; ++n) {
        if (const double p = static_cast<double>(std::norm(pdp[n])); p > best_p) {
            best_p = p;
            best_lag = n;
        }
    }
    const std::size_t ncs = effective_prach_ncs(cfg, pr.l_ra);
    const std::size_t est_cv = (pr.l_ra - best_lag) % pr.l_ra;
    NrPrachPdpResult out;
    double delta_chips = 0.0;
    classify_prach_preamble_causal(est_cv, estimate_prach_fractional_eps_chips(prod, est_cv),
                                   pr.l_ra, ncs, out.detected_idx, delta_chips);
    out.ta_us = (delta_chips / (static_cast<double>(pr.l_ra) * pr.scs_ra_hz)) * 1e6;
    compute_prach_delay_comp_evm(rx_sub, root_f, (out.detected_idx * ncs) % pr.l_ra, delta_chips,
                                 out.evm_pct, out.evm_peak_db);
    return out;
}

[[nodiscard]] std::size_t srs_active_offset_samples(const threegpp::SlotGridSpec& grid_spec,
                                                    std::size_t slot_idx,
                                                    std::size_t n_sym) noexcept {
    const auto cps = threegpp::compute_normal_cp_lengths(grid_spec, slot_idx);
    std::size_t off = 0;
    for (std::size_t l = 0; l < 14 - n_sym; ++l) off += cps[l] + grid_spec.n_fft;
    return off;
}

[[nodiscard]] Result<std::vector<ComplexF>> build_nr_srs_seq(const NrResolvedConfig& cfg,
                                                             std::size_t& ktc_out) {
    ktc_out = (cfg.srs_ktc == 4) ? 4 : 2;
    const std::size_t m_srs = std::max<std::size_t>(6, ((12 * cfg.rb_num / ktc_out) / 6) * 6);
    return threegpp::generate_low_papr_sequence(m_srs, cfg.cell_id % 30, 0, 0.0);
}

[[nodiscard]] Result<MeasurementResult> build_ul_ref_result(
    std::string standard, bool pass, const CalibratedBurstMeta& meta,
    std::span<const ComplexF> active_td, double fs_hz, double evm_pct, double evm_peak_db,
    double ferr_hz, bool crc_ok, dsp::IFftBackend& fft) {
    const auto pwr = dsp::compute_power_stats_mw(active_td);
    const double p_rms_dbm = 10.0 * std::log10(std::max(1e-20, pwr.mean_mw));
    const double p_peak_dbm = 10.0 * std::log10(std::max(1e-20, pwr.peak_mw));
    auto spec_tr =
        threegpp::build_burst_spectrum_trace(active_td, meta.center_freq_hz, fs_hz, fft, 2048);
    if (!spec_tr) return std::unexpected(spec_tr.error());

    const double evm_db = 20.0 * std::log10(std::max(1e-5, evm_pct / 100.0));
    MeasurementResult res;
    res.standard = std::move(standard);
    res.pass = pass;
    res.center_freq_hz = meta.center_freq_hz;
    res.calibration_version = meta.calibration_version;
    res.applied_fixture_loss_db = meta.applied_fixture_loss_db;
    res.hw_gain_db = meta.hw_gain_db;
    res.spectrum = std::move(*spec_tr);
    res.metrics = {
        {"POWER_RMS", p_rms_dbm, "dBm"},       {"EVM_RMS_PCT", evm_pct, "%"},
        {"EVM_RMS_DB", evm_db, "dB"},          {"EVM_PEAK_DB", evm_peak_db, "dB"},
        {"POWER_PEAK", p_peak_dbm, "dBm"},     {"PAPR", p_peak_dbm - p_rms_dbm, "dB"},
        {"FREQ_ERROR", ferr_hz, "Hz"},         {"CRC_PASS", crc_ok ? 1.0 : 0.0, ""},
        {"BLER_PCT", crc_ok ? 0.0 : 100.0, "%"},
    };
    return res;
}

} // namespace

Result<IdealBasebandWaveform> generate_nr_prach(const NrResolvedConfig& cfg, dsp::IFftBackend& fft) {
    auto pr = resolve_nr_prach_params(cfg, 0.0);
    if (!pr) return std::unexpected(pr.error());
    if (pr->n_fft_ra <= pr->l_ra) {
        return make_error(ErrorCode::InvalidArgument, "Sample rate too low for NR PRACH format");
    }
    const std::size_t ncs = effective_prach_ncs(cfg, pr->l_ra);
    auto zc = threegpp::generate_zadoff_chu(
        pr->l_ra, coprime_zc_root(cfg.prach_root_seq_idx, pr->l_ra),
        static_cast<int>((cfg.prach_preamble_idx * ncs) % pr->l_ra));
    if (!zc) return std::unexpected(zc.error());

    std::vector<ComplexF> zc_f(pr->l_ra), bins(pr->n_fft_ra, ComplexF{0.0f, 0.0f}),
        seq_td(pr->n_fft_ra);
    if (auto r = fft.forward(*zc, zc_f); !r) return std::unexpected(r.error());
    const int sbin = prach_start_bin(cfg, *pr);
    for (std::size_t k = 0; k < pr->l_ra; ++k) {
        bins[wrap_fft_bin(sbin + static_cast<int>(k), pr->n_fft_ra)] = zc_f[k];
    }
    if (auto r = fft.inverse(bins, seq_td); !r) return std::unexpected(r.error());

    IdealBasebandWaveform wf{"NR5G", "NR5G FR1 UL PRACH Format " + cfg.prach_format, pr->fs_hz,
                             static_cast<double>(pr->l_ra) * pr->scs_ra_hz, 0.0, 1, 0, 0, {}};
    wf.samples.reserve(pr->n_cp + pr->repeats * pr->n_fft_ra);
    for (std::size_t n = 0; n < pr->n_cp; ++n) {
        wf.samples.push_back(seq_td[(pr->n_fft_ra - (pr->n_cp % pr->n_fft_ra) + n) % pr->n_fft_ra]);
    }
    for (std::size_t rep = 0; rep < pr->repeats; ++rep) {
        wf.samples.insert(wf.samples.end(), seq_td.begin(), seq_td.end());
    }
    finalize_nr_waveform_unit_rms(wf, 0, cfg.idle_us);
    return wf;
}

Result<MeasurementResult> analyze_nr_prach(std::span<const ComplexF> iq,
    const CalibratedBurstMeta& meta, const NrResolvedConfig& cfg, dsp::IFftBackend& fft) {
    for (const auto& s : iq) {
        if (!std::isfinite(s.real()) || !std::isfinite(s.imag())) {
            return make_error(ErrorCode::InvalidArgument, "Non-finite IQ samples in NR PRACH burst");
        }
    }
    auto pr = resolve_nr_prach_params(cfg, meta.sample_rate_hz);
    if (!pr) return std::unexpected(pr.error());
    if (iq.size() < pr->n_cp + pr->n_fft_ra) {
        return make_error(ErrorCode::InvalidArgument, "Capture too short for NR PRACH " + cfg.prach_format);
    }
    const auto burst_view = iq.subspan(find_prach_burst_onset(iq, pr->n_cp, pr->n_cp + pr->n_fft_ra));
    double ferr_hz = 0.0;
    auto rx_sub = extract_nr_prach_subband(burst_view, cfg, *pr, ferr_hz, fft);
    if (!rx_sub) return std::unexpected(rx_sub.error());
    auto pdp = correlate_nr_prach_pdp(*rx_sub, cfg, *pr, fft);
    if (!pdp) return std::unexpected(pdp.error());

    const auto active_burst = burst_view.subspan(
        0, std::min(burst_view.size(), pr->n_cp + pr->repeats * pr->n_fft_ra));
    const bool preamble_ok = (pdp->detected_idx == cfg.prach_preamble_idx);
    const bool pass = preamble_ok && std::isfinite(pdp->evm_pct) &&
                      (pdp->evm_pct <= cfg.evm_limit_pct.value_or(17.5));
    auto res = build_ul_ref_result("NR5G_PRACH_" + cfg.prach_format, pass, meta, active_burst,
                                   pr->fs_hz, pdp->evm_pct, pdp->evm_peak_db, ferr_hz, preamble_ok,
                                   fft);
    if (!res) return std::unexpected(res.error());
    res->metrics.push_back({"DETECTED_PREAMBLE_IDX", static_cast<double>(pdp->detected_idx), ""});
    res->metrics.push_back({"PRACH_TA_US", pdp->ta_us, "us"});
    return res;
}

Result<IdealBasebandWaveform> generate_nr_srs(const NrResolvedConfig& cfg, dsp::IFftBackend& fft) {
    const auto grid_spec = make_nr_slot_grid(cfg.grid);
    std::size_t ktc = 2;
    auto srs_seq = build_nr_srs_seq(cfg, ktc);
    if (!srs_seq) return std::unexpected(srs_seq.error());

    threegpp::ResourceGrid grid(14, grid_spec.total_sc());
    const std::size_t n_sym = std::clamp<std::size_t>(cfg.srs_symbols, 1, 4);
    const std::size_t sc_base = 12 * cfg.rb_start + (cfg.srs_comb_off % ktc);
    for (std::size_t s = 0; s < n_sym; ++s) {
        auto row = grid.symbol_row(14 - n_sym + s);
        for (std::size_t k = 0; k < srs_seq->size() && (sc_base + k * ktc) < grid_spec.total_sc();
             ++k) row[sc_base + k * ktc] = (*srs_seq)[k];
    }
    auto slot_iq = threegpp::modulate_slot_grid(grid_spec, grid, cfg.slot_idx, fft);
    if (!slot_iq) return std::unexpected(slot_iq.error());

    IdealBasebandWaveform wf{"NR5G", "NR5G FR1 UL SRS Comb-" + std::to_string(ktc),
                             grid_spec.sample_rate_hz(),
                             static_cast<double>(cfg.rb_num * 12) * cfg.grid.scs_hz(),
                             0.0, 1, 0, 0, std::move(*slot_iq)};
    finalize_nr_waveform_unit_rms(wf, srs_active_offset_samples(grid_spec, cfg.slot_idx, n_sym),
                                  cfg.idle_us);
    return wf;
}

Result<MeasurementResult> analyze_nr_srs(std::span<const ComplexF> iq,
    const CalibratedBurstMeta& meta, const NrResolvedConfig& cfg, dsp::IFftBackend& fft) {
    const auto grid_spec = make_nr_slot_grid(cfg.grid, meta.sample_rate_hz);
    std::size_t ktc = 2;
    auto srs_seq = build_nr_srs_seq(cfg, ktc);
    if (!srs_seq) return std::unexpected(srs_seq.error());

    const std::size_t n_sym = std::clamp<std::size_t>(cfg.srs_symbols, 1, 4);
    std::vector<threegpp::DmrsSymbolPilot> pilots;
    std::vector<std::size_t> srs_syms;
    pilots.reserve(n_sym);
    srs_syms.reserve(n_sym);
    for (std::size_t s = 0; s < n_sym; ++s) {
        const std::size_t sym_l = 14 - n_sym + s;
        pilots.push_back(threegpp::DmrsSymbolPilot{sym_l, cfg.srs_comb_off % ktc, ktc, *srs_seq});
        srs_syms.push_back(sym_l);
    }
    const std::size_t sc_start = 12 * cfg.rb_start, sc_count = 12 * cfg.rb_num;
    auto sync =
        threegpp::acquire_slot_sync(iq, grid_spec, cfg.slot_idx, sc_start, sc_count, pilots, fft);
    if (!sync) return std::unexpected(sync.error());

    threegpp::AnnexFEvmConfig evm_cfg{cfg.slot_idx, sc_start, sc_count, threegpp::ModScheme::Qpsk,
                                      false, false, std::move(pilots), {}, {}};
    auto evm = threegpp::evaluate_slot_annex_f(grid_spec, sync->cfo_corrected_slot, evm_cfg, fft);
    if (!evm) return std::unexpected(evm.error());

    const auto srs_td = std::span<const ComplexF>(sync->cfo_corrected_slot)
                            .subspan(srs_active_offset_samples(grid_spec, cfg.slot_idx, n_sym));
    const bool sync_ok = std::isfinite(sync->correlation_metric) && (sync->correlation_metric >= 0.45);
    const double evm_pct = evm->dmrs_evm_rms_pct;
    const bool pass =
        sync_ok && std::isfinite(evm_pct) && (evm_pct <= cfg.evm_limit_pct.value_or(17.5));
    auto res = build_ul_ref_result("NR5G_SRS_COMB" + std::to_string(ktc), pass, meta, srs_td,
                                   grid_spec.sample_rate_hz(), evm_pct, evm->dmrs_evm_peak_db,
                                   sync->freq_error_hz, sync_ok, fft);
    if (!res) return std::unexpected(res.error());
    res->rb_profile = threegpp::build_rb_power_profile(
        evm->center_raw_grid, cfg.rb_start, cfg.rb_num, static_cast<double>(cfg.grid.scs_khz),
        srs_syms);
    res->metrics.push_back({"SRS_FLATNESS_DB", evm->spectral_flatness_db, "dB"});
    return res;
}

} // namespace astrolabe::standards::nr
