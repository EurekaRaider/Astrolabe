#include "nr_internal.hpp"

#include <astrolabe/dsp/simd_ops.hpp>
#include <astrolabe/standards/3gpp/sequences.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <numbers>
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
    {"0", 839, 1250.0, 103.125, 1},   {"1", 839, 1250.0, 684.375, 2},
    {"2", 839, 1250.0, 152.604167, 4}, {"3", 839, 5000.0, 103.125, 4},
    {"A1", 139, 0.0, 9.375, 2},       {"A2", 139, 0.0, 18.75, 4},
    {"A3", 139, 0.0, 28.125, 6},      {"B1", 139, 0.0, 7.03125, 2},
    {"B4", 139, 0.0, 30.46875, 12},   {"C0", 139, 0.0, 40.364583, 1},
    {"C2", 139, 0.0, 66.666667, 4},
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
    const auto slot_grid = make_nr_slot_grid(cfg.grid, capture_fs_hz);
    const double fs_hz = slot_grid.sample_rate_hz();
    for (const auto& row : kNrPrachFormats) {
        if (cfg.prach_format != row.name) continue;
        const bool fixed = (row.fixed_scs_ra_hz > 0.0);
        const double scs_ra_hz = fixed ? row.fixed_scs_ra_hz : cfg.grid.scs_hz();
        // 3GPP TS 38.211 §5.3.2: Short PRACH (L_RA=139) starting at t=0 (0.5 ms boundary) adds
        // 16 * kappa = 16 * 64 * T_c = 16 / (2048 * 15 kHz) = 0.520833 us to N_CP,0^RA.
        constexpr double kBoundary16KappaUs = 16.0 / (2048.0 * 0.015);
        const double cp_us =
            fixed ? row.cp_ref_15k_us
                  : (row.cp_ref_15k_us * (15000.0 / cfg.grid.scs_hz()) + kBoundary16KappaUs);
        return NrPrachParams{row.l_ra,
                             scs_ra_hz,
                             cp_us,
                             row.repeats,
                             fs_hz,
                             static_cast<std::size_t>(std::llround(fs_hz / scs_ra_hz)),
                             static_cast<std::size_t>(std::llround(cp_us * 1e-6 * fs_hz))};
    }
    return make_error(ErrorCode::InvalidArgument, "Unsupported NR PRACH format: " + cfg.prach_format);
}

[[nodiscard]] std::size_t effective_prach_ncs(const NrResolvedConfig& cfg,
                                              std::size_t l_ra) noexcept {
    return (l_ra == 139 && cfg.prach_ncs * 64 > 139) ? 2u : std::max<std::size_t>(1, cfg.prach_ncs);
}

// 3GPP TS 38.211 §5.3.2 & Table 6.3.3.2-1 PRACH frequency-domain start bin: K * k_1 + k_bar.
[[nodiscard]] int prach_start_bin(const NrResolvedConfig& cfg, const NrPrachParams& pr) noexcept {
    const int k_ratio = std::max(1, static_cast<int>(std::llround(cfg.grid.scs_hz() / pr.scs_ra_hz)));
    const int k_1 =
        12 * static_cast<int>(cfg.prach_rb_offset) - 6 * static_cast<int>(cfg.grid.max_rb);
    int k_bar = 2;
    if (pr.l_ra == 839) {
        if (std::abs(pr.scs_ra_hz - 1250.0) < 1.0) {
            k_bar = (cfg.grid.scs_khz == 15) ? 7 : ((cfg.grid.scs_khz == 30) ? 1 : 133);
        } else {
            k_bar = (cfg.grid.scs_khz == 15) ? 12 : ((cfg.grid.scs_khz == 30) ? 10 : 7);
        }
    }
    return k_ratio * k_1 + k_bar;
}

[[nodiscard]] std::size_t wrap_fft_bin(int bin, std::size_t n_fft) noexcept {
    const int n_i = static_cast<int>(n_fft);
    return static_cast<std::size_t>(((bin % n_i) + n_i) % n_i);
}

[[nodiscard]] std::size_t refine_prach_rising_edge(std::span<const ComplexF> iq,
                                                   std::size_t chosen_blk,
                                                   std::size_t blk,
                                                   double peak_mw) noexcept {
    const std::size_t scan_lo = (chosen_blk - 1) * blk;
    const std::size_t scan_hi = std::min(iq.size(), (chosen_blk + 1) * blk);
    constexpr std::size_t kFineWin = 4;
    for (std::size_t s = scan_lo; s + kFineWin <= scan_hi; ++s) {
        double acc_mw = 0.0;
        for (std::size_t j = 0; j < kFineWin; ++j) {
            acc_mw += static_cast<double>(std::norm(iq[s + j]));
        }
        if (acc_mw < 0.25 * peak_mw * static_cast<double>(kFineWin)) continue;
        std::size_t edge = s;
        for (std::size_t step = 0; step + 1 < kFineWin && edge < scan_hi; ++step, ++edge) {
            if (static_cast<double>(std::norm(iq[edge])) >= 0.08 * peak_mw) break;
        }
        return edge;
    }
    return chosen_blk * blk;
}

[[nodiscard]] std::size_t find_prach_burst_onset(std::span<const ComplexF> iq,
                                                 std::size_t n_cp,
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

    const double on_mw = 0.15 * peak_mw;
    const double off_mw = 0.05 * peak_mw;
    std::size_t edge_blk = n_blk;
    std::size_t first_on_blk = n_blk;
    for (std::size_t b = 0; b < n_blk;) {
        if (pwr_mw[b] < on_mw) {
            ++b;
            continue;
        }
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
    return (fine_edge <= n_cp / 2) ? 0 : std::min(fine_edge, iq.size() - min_burst_samples);
}

[[nodiscard]] Result<std::vector<ComplexF>> extract_nr_prach_subband(
    std::span<const ComplexF> burst_iq,
    const NrResolvedConfig& cfg,
    const NrPrachParams& pr,
    double& ferr_hz_out,
    dsp::IFftBackend& fft) {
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
                         (2.0 * std::numbers::pi)) *
                            pr.scs_ra_hz
                      : 0.0;
    std::vector<ComplexF> work(
        burst_iq.begin(), burst_iq.begin() + static_cast<std::ptrdiff_t>(pr.n_cp + pr.n_fft_ra));
    dsp::frequency_shift_inplace(work, -2.0 * std::numbers::pi * ferr_hz_out / pr.fs_hz, 0.0);

    std::vector<ComplexF> rx_bins(pr.n_fft_ra);
    std::vector<ComplexF> rx_sub(pr.l_ra);
    if (auto r =
            fft.forward(std::span<const ComplexF>(work).subspan(pr.n_cp, pr.n_fft_ra), rx_bins);
        !r) {
        return std::unexpected(r.error());
    }
    const int sbin = prach_start_bin(cfg, pr);
    for (std::size_t k = 0; k < pr.l_ra; ++k) {
        rx_sub[k] = rx_bins[wrap_fft_bin(sbin + static_cast<int>(k), pr.n_fft_ra)];
    }
    return rx_sub;
}

} // namespace

Result<IdealBasebandWaveform> generate_nr_prach(const NrResolvedConfig& cfg,
                                                dsp::IFftBackend& fft) {
    auto pr = resolve_nr_prach_params(cfg, 0.0);
    if (!pr) return std::unexpected(pr.error());
    if (pr->n_fft_ra <= pr->l_ra) {
        return make_error(ErrorCode::InvalidArgument, "Sample rate too low for NR PRACH format");
    }
    const std::size_t ncs = effective_prach_ncs(cfg, pr->l_ra);
    const std::size_t u =
        threegpp::lookup_3gpp_prach_physical_root(cfg.prach_root_seq_idx, pr->l_ra);
    auto zc = threegpp::generate_zadoff_chu(
        pr->l_ra, u, static_cast<int>((cfg.prach_preamble_idx * ncs) % pr->l_ra));
    if (!zc) return std::unexpected(zc.error());

    std::vector<ComplexF> zc_f(pr->l_ra);
    std::vector<ComplexF> bins(pr->n_fft_ra, ComplexF{0.0f, 0.0f});
    std::vector<ComplexF> seq_td(pr->n_fft_ra);
    if (auto r = fft.forward(*zc, zc_f); !r) return std::unexpected(r.error());
    const int sbin = prach_start_bin(cfg, *pr);
    for (std::size_t k = 0; k < pr->l_ra; ++k) {
        bins[wrap_fft_bin(sbin + static_cast<int>(k), pr->n_fft_ra)] = zc_f[k];
    }
    if (auto r = fft.inverse(bins, seq_td); !r) return std::unexpected(r.error());

    IdealBasebandWaveform wf{"NR5G",
                             "NR5G FR1 UL PRACH Format " + cfg.prach_format,
                             pr->fs_hz,
                             static_cast<double>(pr->l_ra) * pr->scs_ra_hz,
                             0.0,
                             1,
                             0,
                             0,
                             {}};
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

[[nodiscard]] MeasurementResult build_nr_prach_result(std::span<const ComplexF> active_burst,
                                                      const CalibratedBurstMeta& meta,
                                                      const NrResolvedConfig& cfg,
                                                      const threegpp::PrachPdpResult& pdp,
                                                      double ferr_hz,
                                                      SpectrumTrace&& spec_tr) {
    const auto pwr = dsp::compute_power_stats_mw(active_burst);
    const double p_rms_dbm = 10.0 * std::log10(std::max(1e-20, pwr.mean_mw));
    const double p_peak_dbm = 10.0 * std::log10(std::max(1e-20, pwr.peak_mw));
    const bool preamble_ok = pdp.detected && (pdp.detected_idx == cfg.prach_preamble_idx);
    const bool ferr_ok =
        threegpp::check_3gpp_freq_error_pass(cfg.freq_err_limit_ppm, meta.center_freq_hz, ferr_hz);
    const double evm_db = 20.0 * std::log10(std::max(1e-5, pdp.evm_pct / 100.0));
    MeasurementResult res;
    res.standard = "NR5G_PRACH_" + cfg.prach_format;
    res.pass = preamble_ok && std::isfinite(pdp.evm_pct) &&
               (pdp.evm_pct <= cfg.evm_limit_pct.value_or(17.5)) && ferr_ok;
    res.center_freq_hz = meta.center_freq_hz;
    res.calibration_version = meta.calibration_version;
    res.applied_fixture_loss_db = meta.applied_fixture_loss_db;
    res.hw_gain_db = meta.hw_gain_db;
    res.spectrum = std::move(spec_tr);
    res.metrics = {
        {"POWER_RMS", p_rms_dbm, "dBm"},
        {"EVM_RMS_PCT", pdp.evm_pct, "%"},
        {"EVM_RMS_DB", evm_db, "dB"},
        {"EVM_PEAK_DB", pdp.evm_peak_db, "dB"},
        {"POWER_PEAK", p_peak_dbm, "dBm"},
        {"PAPR", p_peak_dbm - p_rms_dbm, "dB"},
        {"FREQ_ERROR", ferr_hz, "Hz"},
        {"CRC_PASS", preamble_ok ? 1.0 : 0.0, ""},
        {"BLER_PCT", preamble_ok ? 0.0 : 100.0, "%"},
        {"DETECTED_PREAMBLE_IDX", static_cast<double>(pdp.detected_idx), ""},
        {"PRACH_TA_US", pdp.ta_us, "us"},
    };
    return res;
}

Result<MeasurementResult> analyze_nr_prach(std::span<const ComplexF> iq,
                                           const CalibratedBurstMeta& meta,
                                           const NrResolvedConfig& cfg,
                                           dsp::IFftBackend& fft) {
    if (!dsp::all_finite_iq(iq)) {
        return make_error(ErrorCode::InvalidArgument, "Non-finite IQ samples in NR PRACH burst");
    }
    auto pr = resolve_nr_prach_params(cfg, meta.sample_rate_hz);
    if (!pr) return std::unexpected(pr.error());
    if (iq.size() < pr->n_cp + pr->n_fft_ra) {
        return make_error(ErrorCode::InvalidArgument,
                          "Capture too short for NR PRACH " + cfg.prach_format);
    }
    const auto burst_view =
        iq.subspan(find_prach_burst_onset(iq, pr->n_cp, pr->n_cp + pr->n_fft_ra));
    double ferr_hz = 0.0;
    auto rx_sub = extract_nr_prach_subband(burst_view, cfg, *pr, ferr_hz, fft);
    if (!rx_sub) return std::unexpected(rx_sub.error());
    auto pdp = threegpp::correlate_3gpp_prach_pdp(
        *rx_sub, cfg.prach_root_seq_idx, cfg.prach_ncs, pr->scs_ra_hz, fft);
    if (!pdp) return std::unexpected(pdp.error());

    const auto active_burst =
        burst_view.subspan(0, std::min(burst_view.size(), pr->n_cp + pr->repeats * pr->n_fft_ra));
    auto spec_tr =
        threegpp::build_burst_spectrum_trace(active_burst, meta.center_freq_hz, pr->fs_hz, fft, 2048);
    if (!spec_tr) return std::unexpected(spec_tr.error());
    return build_nr_prach_result(active_burst, meta, cfg, *pdp, ferr_hz, std::move(*spec_tr));
}

} // namespace astrolabe::standards::nr
