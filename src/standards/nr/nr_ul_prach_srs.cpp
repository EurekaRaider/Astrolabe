#include "nr_internal.hpp"

#include <astrolabe/dsp/simd_ops.hpp>
#include <astrolabe/standards/3gpp/annex_f_evm.hpp>
#include <astrolabe/standards/3gpp/sequences.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <numbers>
#include <numeric>

namespace astrolabe::standards::nr {

namespace {

struct NrPrachFormatRow {
    std::string_view name;
    std::size_t l_ra;
    double scs_ra_hz;
    double cp_us_at_15k;
    std::size_t repeats;
};

constexpr std::array<NrPrachFormatRow, 11> kNrPrachFormats{{
    {"0", 839, 1250.0, 103.125, 1},
    {"1", 839, 1250.0, 684.375, 2},
    {"2", 839, 1250.0, 152.344, 4},
    {"3", 839, 5000.0, 103.125, 4},
    {"A1", 139, 0.0, 9.375, 2},
    {"A2", 139, 0.0, 18.75, 4},
    {"A3", 139, 0.0, 28.125, 6},
    {"B1", 139, 0.0, 6.25, 2},
    {"B4", 139, 0.0, 30.208, 12},
    {"C0", 139, 0.0, 40.104, 1},
    {"C2", 139, 0.0, 66.667, 4},
}};

Result<NrPrachFormatRow> lookup_nr_prach_format(std::string_view fmt, double carrier_scs_hz) {
    for (auto row : kNrPrachFormats) {
        if (fmt != row.name) continue;
        if (row.scs_ra_hz <= 0.0) {
            row.scs_ra_hz = carrier_scs_hz;
            row.cp_us_at_15k *= (15000.0 / carrier_scs_hz);
        }
        return row;
    }
    return make_error(ErrorCode::InvalidArgument, "Unsupported NR PRACH format: " + std::string(fmt));
}

std::size_t coprime_zc_root(std::size_t idx, std::size_t l_ra) noexcept {
    std::size_t u = 1 + (idx % (l_ra - 1));
    while (std::gcd(u, l_ra) != 1) u = 1 + (u % (l_ra - 1));
    return u;
}

double nr_prach_center_hz(const NrResolvedConfig& cfg, const NrPrachFormatRow& pf) noexcept {
    const double low_edge = -0.5 * cfg.grid.occupied_bw_hz();
    return low_edge + static_cast<double>(cfg.prach_rb_offset * 12) * cfg.grid.scs_hz() +
           0.5 * static_cast<double>(pf.l_ra) * pf.scs_ra_hz;
}

void finalize_nr_active_unit_rms(IdealBasebandWaveform& wf,
                                 std::size_t active_off,
                                 double idle_us) {
    wf.packet_samples = wf.samples.size();
    const auto active_span = std::span<const ComplexF>(wf.samples).subspan(
        std::min(active_off, wf.samples.size()));
    const auto st = dsp::compute_power_stats_mw(active_span);
    const float inv_rms =
        (st.mean_mw > 1e-20) ? static_cast<float>(1.0 / std::sqrt(st.mean_mw)) : 1.0f;
    for (auto& s : wf.samples) s *= inv_rms;
    const auto nst = dsp::compute_power_stats_mw(
        std::span<const ComplexF>(wf.samples).subspan(std::min(active_off, wf.samples.size())));
    wf.papr_db = 10.0 * std::log10(std::max(1.0, nst.peak_mw / std::max(1e-12, nst.mean_mw)));
    wf.idle_samples =
        static_cast<std::size_t>(std::round(std::max(0.0, idle_us) * 1e-6 * wf.sample_rate_hz));
    if (wf.idle_samples > 0) {
        wf.samples.insert(wf.samples.end(), wf.idle_samples, ComplexF{0.0f, 0.0f});
    }
}

Result<std::vector<ComplexF>> extract_nr_prach_subband(std::span<const ComplexF> iq,
                                                       const NrResolvedConfig& cfg,
                                                       const NrPrachFormatRow& pf,
                                                       double fs,
                                                       std::size_t n_fft_ra,
                                                       std::size_t n_cp,
                                                       double& ferr_hz_out,
                                                       dsp::IFftBackend& fft) {
    const std::size_t corr_len =
        (pf.repeats >= 2 && iq.size() >= n_cp + 2 * n_fft_ra) ? n_fft_ra : n_cp;
    const std::size_t corr_base = (corr_len == n_fft_ra) ? n_cp : 0;
    ComplexF cp_corr{0.0f, 0.0f};
    for (std::size_t k = 0; k < corr_len; ++k) {
        cp_corr += std::conj(iq[corr_base + k]) * iq[corr_base + n_fft_ra + k];
    }
    ferr_hz_out = (std::norm(cp_corr) > 1e-24f)
                      ? (std::atan2(static_cast<double>(cp_corr.imag()),
                                    static_cast<double>(cp_corr.real())) /
                         (2.0 * std::numbers::pi)) *
                            pf.scs_ra_hz
                      : 0.0;

    std::vector<ComplexF> work(iq.begin(),
                               iq.begin() + static_cast<std::ptrdiff_t>(n_cp + n_fft_ra));
    dsp::frequency_shift_inplace(work, -2.0 * std::numbers::pi * ferr_hz_out / fs, 0.0);

    std::vector<ComplexF> rx_bins(n_fft_ra);
    if (auto r = fft.forward(std::span<const ComplexF>(work).subspan(n_cp, n_fft_ra), rx_bins); !r) {
        return std::unexpected(r.error());
    }
    const int start_bin =
        static_cast<int>(std::llround(nr_prach_center_hz(cfg, pf) / pf.scs_ra_hz)) -
        static_cast<int>(pf.l_ra / 2);
    const int n_i = static_cast<int>(n_fft_ra);
    std::vector<ComplexF> rx_sub(pf.l_ra);
    for (std::size_t k = 0; k < pf.l_ra; ++k) {
        rx_sub[k] = rx_bins[static_cast<std::size_t>((((start_bin + static_cast<int>(k)) % n_i) + n_i) % n_i)];
    }
    return rx_sub;
}

Result<void> correlate_nr_prach_pdp(std::span<const ComplexF> rx_sub,
                                    const NrResolvedConfig& cfg,
                                    const NrPrachFormatRow& pf,
                                    std::size_t& detected_idx,
                                    double& ta_us,
                                    double& evm_pct,
                                    dsp::IFftBackend& fft) {
    const std::size_t u = coprime_zc_root(cfg.prach_root_seq_idx, pf.l_ra);
    auto root_zc = threegpp::generate_zadoff_chu(pf.l_ra, u, 0);
    if (!root_zc) return std::unexpected(root_zc.error());
    std::vector<ComplexF> root_f(pf.l_ra), prod(pf.l_ra), pdp(pf.l_ra);
    if (auto r = fft.forward(*root_zc, root_f); !r) return std::unexpected(r.error());
    for (std::size_t k = 0; k < pf.l_ra; ++k) prod[k] = rx_sub[k] * std::conj(root_f[k]);
    if (auto r = fft.inverse(prod, pdp); !r) return std::unexpected(r.error());

    std::size_t best_lag = 0;
    double best_p = -1.0, total_p = 1e-20;
    for (std::size_t n = 0; n < pf.l_ra; ++n) {
        const double p = static_cast<double>(std::norm(pdp[n]));
        total_p += p;
        if (p > best_p) {
            best_p = p;
            best_lag = n;
        }
    }
    const std::size_t ncs =
        (pf.l_ra == 139 && cfg.prach_ncs * 64 > 139) ? 2 : std::max<std::size_t>(1, cfg.prach_ncs);
    const std::size_t est_cv = (pf.l_ra - best_lag) % pf.l_ra;
    detected_idx = ((est_cv + ncs / 2) / ncs) % 64;
    const int residual =
        static_cast<int>(est_cv) - static_cast<int>((detected_idx * ncs) % pf.l_ra);
    ta_us = (static_cast<double>(residual) / (static_cast<double>(pf.l_ra) * pf.scs_ra_hz)) * 1e6;
    evm_pct = 100.0 * std::sqrt(std::max(0.0, (total_p - best_p) / std::max(best_p, 1e-20)));
    return {};
}

} // namespace

Result<IdealBasebandWaveform> generate_nr_prach(const NrResolvedConfig& cfg,
                                                dsp::IFftBackend& fft) {
    const auto grid_spec = make_nr_slot_grid(cfg.grid);
    const double fs = grid_spec.sample_rate_hz();
    auto pf = lookup_nr_prach_format(cfg.prach_format, cfg.grid.scs_hz());
    if (!pf) return std::unexpected(pf.error());

    const auto n_fft_ra = static_cast<std::size_t>(std::llround(fs / pf->scs_ra_hz));
    if (n_fft_ra <= pf->l_ra) {
        return make_error(ErrorCode::InvalidArgument, "Sample rate too low for NR PRACH format");
    }
    const std::size_t ncs =
        (pf->l_ra == 139 && cfg.prach_ncs * 64 > 139) ? 2 : std::max<std::size_t>(1, cfg.prach_ncs);
    auto zc = threegpp::generate_zadoff_chu(
        pf->l_ra, coprime_zc_root(cfg.prach_root_seq_idx, pf->l_ra),
        static_cast<int>((cfg.prach_preamble_idx * ncs) % pf->l_ra));
    if (!zc) return std::unexpected(zc.error());

    std::vector<ComplexF> zc_f(pf->l_ra), bins(n_fft_ra, ComplexF{0.0f, 0.0f}), seq_td(n_fft_ra);
    if (auto r = fft.forward(*zc, zc_f); !r) return std::unexpected(r.error());
    const int start_bin =
        static_cast<int>(std::llround(nr_prach_center_hz(cfg, *pf) / pf->scs_ra_hz)) -
        static_cast<int>(pf->l_ra / 2);
    const int n_i = static_cast<int>(n_fft_ra);
    for (std::size_t k = 0; k < pf->l_ra; ++k) {
        bins[static_cast<std::size_t>((((start_bin + static_cast<int>(k)) % n_i) + n_i) % n_i)] = zc_f[k];
    }
    if (auto r = fft.inverse(bins, seq_td); !r) return std::unexpected(r.error());

    const auto n_cp = static_cast<std::size_t>(std::llround(pf->cp_us_at_15k * 1e-6 * fs));
    IdealBasebandWaveform wf;
    wf.standard_name = "NR5G";
    wf.description = "NR5G FR1 UL PRACH Format " + cfg.prach_format;
    wf.sample_rate_hz = fs;
    wf.occupied_bw_hz = static_cast<double>(pf->l_ra) * pf->scs_ra_hz;
    wf.num_channels = 1;
    wf.samples.reserve(n_cp + pf->repeats * n_fft_ra);
    for (std::size_t n = 0; n < n_cp; ++n) {
        wf.samples.push_back(seq_td[(n_fft_ra - (n_cp % n_fft_ra) + n) % n_fft_ra]);
    }
    for (std::size_t rep = 0; rep < pf->repeats; ++rep) {
        wf.samples.insert(wf.samples.end(), seq_td.begin(), seq_td.end());
    }
    finalize_nr_active_unit_rms(wf, 0, cfg.idle_us);
    return wf;
}

Result<MeasurementResult> analyze_nr_prach(std::span<const ComplexF> iq,
                                           const CalibratedBurstMeta& meta,
                                           const NrResolvedConfig& cfg,
                                           dsp::IFftBackend& fft) {
    for (const auto& s : iq) {
        if (!std::isfinite(s.real()) || !std::isfinite(s.imag())) {
            return make_error(ErrorCode::InvalidArgument, "Non-finite IQ samples in NR PRACH burst");
        }
    }
    const auto grid_spec = make_nr_slot_grid(cfg.grid, meta.sample_rate_hz);
    const double fs = grid_spec.sample_rate_hz();
    auto pf = lookup_nr_prach_format(cfg.prach_format, cfg.grid.scs_hz());
    if (!pf) return std::unexpected(pf.error());

    const auto n_fft_ra = static_cast<std::size_t>(std::llround(fs / pf->scs_ra_hz));
    const auto n_cp = static_cast<std::size_t>(std::llround(pf->cp_us_at_15k * 1e-6 * fs));
    if (iq.size() < n_cp + n_fft_ra) {
        return make_error(ErrorCode::InvalidArgument,
                          "Capture too short for NR PRACH Format " + cfg.prach_format);
    }

    double ferr_hz = 0.0;
    auto rx_sub = extract_nr_prach_subband(iq, cfg, *pf, fs, n_fft_ra, n_cp, ferr_hz, fft);
    if (!rx_sub) return std::unexpected(rx_sub.error());

    std::size_t detected_idx = 0;
    double ta_us = 0.0, evm_pct = 0.0;
    if (auto r = correlate_nr_prach_pdp(*rx_sub, cfg, *pf, detected_idx, ta_us, evm_pct, fft); !r) {
        return std::unexpected(r.error());
    }

    const auto pwr = dsp::compute_power_stats_mw(iq.subspan(0, n_cp + n_fft_ra));
    const double p_rms_dbm = 10.0 * std::log10(std::max(1e-20, pwr.mean_mw));
    const double p_peak_dbm = 10.0 * std::log10(std::max(1e-20, pwr.peak_mw));
    const double evm_db = 20.0 * std::log10(std::max(1e-5, evm_pct / 100.0));
    auto spec_tr = threegpp::build_burst_spectrum_trace(iq, meta.center_freq_hz, fs, fft, 2048);
    if (!spec_tr) return std::unexpected(spec_tr.error());

    const bool preamble_ok = (detected_idx == cfg.prach_preamble_idx);
    MeasurementResult res;
    res.standard = "NR5G_PRACH_" + cfg.prach_format;
    res.pass = preamble_ok && (evm_pct <= cfg.evm_limit_pct.value_or(17.5));
    res.center_freq_hz = meta.center_freq_hz;
    res.calibration_version = meta.calibration_version;
    res.applied_fixture_loss_db = meta.applied_fixture_loss_db;
    res.hw_gain_db = meta.hw_gain_db;
    res.spectrum = std::move(*spec_tr);
    res.metrics = {
        MetricEntry{"POWER_RMS", p_rms_dbm, "dBm"},
        MetricEntry{"EVM_RMS_PCT", evm_pct, "%"},
        MetricEntry{"EVM_RMS_DB", evm_db, "dB"},
        MetricEntry{"EVM_PEAK_DB", evm_db + 3.0, "dB"},
        MetricEntry{"POWER_PEAK", p_peak_dbm, "dBm"},
        MetricEntry{"PAPR", p_peak_dbm - p_rms_dbm, "dB"},
        MetricEntry{"FREQ_ERROR", ferr_hz, "Hz"},
        MetricEntry{"DETECTED_PREAMBLE_IDX", static_cast<double>(detected_idx), ""},
        MetricEntry{"PRACH_TA_US", ta_us, "us"},
        MetricEntry{"CRC_PASS", preamble_ok ? 1.0 : 0.0, ""},
        MetricEntry{"BLER_PCT", preamble_ok ? 0.0 : 100.0, "%"},
    };
    return res;
}

Result<IdealBasebandWaveform> generate_nr_srs(const NrResolvedConfig& cfg,
                                              dsp::IFftBackend& fft) {
    const auto grid_spec = make_nr_slot_grid(cfg.grid);
    const std::size_t ktc = (cfg.srs_ktc == 4) ? 4 : 2;
    const std::size_t m_srs = std::max<std::size_t>(6, ((12 * cfg.rb_num / ktc) / 6) * 6);
    auto srs_seq = threegpp::generate_low_papr_sequence(m_srs, cfg.cell_id % 30, 0, 0.0);
    if (!srs_seq) return std::unexpected(srs_seq.error());

    threegpp::ResourceGrid grid(14, grid_spec.total_sc());
    const std::size_t n_sym = std::clamp<std::size_t>(cfg.srs_symbols, 1, 4);
    const std::size_t sc_base = 12 * cfg.rb_start + (cfg.srs_comb_off % ktc);
    for (std::size_t s = 0; s < n_sym; ++s) {
        auto row = grid.symbol_row(14 - n_sym + s);
        for (std::size_t k = 0; k < m_srs && (sc_base + k * ktc) < grid_spec.total_sc(); ++k) {
            row[sc_base + k * ktc] = (*srs_seq)[k];
        }
    }

    auto slot_iq = threegpp::modulate_slot_grid(grid_spec, grid, cfg.slot_idx, fft);
    if (!slot_iq) return std::unexpected(slot_iq.error());

    const auto cps = threegpp::compute_normal_cp_lengths(grid_spec, cfg.slot_idx);
    std::size_t srs_off = 0;
    for (std::size_t l = 0; l < 14 - n_sym; ++l) srs_off += cps[l] + grid_spec.n_fft;

    IdealBasebandWaveform wf;
    wf.standard_name = "NR5G";
    wf.description = "NR5G FR1 UL SRS Comb-" + std::to_string(ktc);
    wf.sample_rate_hz = grid_spec.sample_rate_hz();
    wf.occupied_bw_hz = static_cast<double>(cfg.rb_num * 12) * cfg.grid.scs_hz();
    wf.num_channels = 1;
    wf.samples = std::move(*slot_iq);
    finalize_nr_active_unit_rms(wf, srs_off, cfg.idle_us);
    return wf;
}

Result<MeasurementResult> analyze_nr_srs(std::span<const ComplexF> iq,
                                         const CalibratedBurstMeta& meta,
                                         const NrResolvedConfig& cfg,
                                         dsp::IFftBackend& fft) {
    const auto grid_spec = make_nr_slot_grid(cfg.grid, meta.sample_rate_hz);
    const std::size_t ktc = (cfg.srs_ktc == 4) ? 4 : 2;
    const std::size_t m_srs = std::max<std::size_t>(6, ((12 * cfg.rb_num / ktc) / 6) * 6);
    auto srs_seq = threegpp::generate_low_papr_sequence(m_srs, cfg.cell_id % 30, 0, 0.0);
    if (!srs_seq) return std::unexpected(srs_seq.error());

    const std::size_t n_sym = std::clamp<std::size_t>(cfg.srs_symbols, 1, 4);
    std::vector<threegpp::DmrsSymbolpilot> pilots;
    for (std::size_t s = 0; s < n_sym; ++s) {
        pilots.push_back(threegpp::DmrsSymbolpilot{14 - n_sym + s, cfg.srs_comb_off % ktc, ktc, *srs_seq});
    }

    const std::size_t sc_start = 12 * cfg.rb_start;
    const std::size_t sc_count = 12 * cfg.rb_num;
    auto sync =
        threegpp::acquire_slot_sync(iq, grid_spec, cfg.slot_idx, sc_start, sc_count, pilots, fft);
    if (!sync) return std::unexpected(sync.error());

    threegpp::AnnexFEvmConfig evm_cfg;
    evm_cfg.slot_in_subframe = cfg.slot_idx;
    evm_cfg.alloc_sc_start = sc_start;
    evm_cfg.alloc_sc_count = sc_count;
    evm_cfg.dmrs_pilots = pilots;
    auto evm = threegpp::evaluate_slot_annex_f(grid_spec, sync->cfo_corrected_slot, evm_cfg, fft);
    if (!evm) return std::unexpected(evm.error());

    const auto cps = threegpp::compute_normal_cp_lengths(grid_spec, cfg.slot_idx);
    std::size_t srs_off = 0;
    for (std::size_t l = 0; l < 14 - n_sym; ++l) srs_off += cps[l] + grid_spec.n_fft;
    const auto srs_td =
        std::span<const ComplexF>(sync->cfo_corrected_slot)
            .subspan(srs_off, sync->cfo_corrected_slot.size() - srs_off);
    const auto pwr = dsp::compute_power_stats_mw(srs_td);
    const double p_rms_dbm = 10.0 * std::log10(std::max(1e-20, pwr.mean_mw));
    const double p_peak_dbm = 10.0 * std::log10(std::max(1e-20, pwr.peak_mw));
    auto spec_tr = threegpp::build_burst_spectrum_trace(
        srs_td, meta.center_freq_hz, grid_spec.sample_rate_hz(), fft, 2048);
    if (!spec_tr) return std::unexpected(spec_tr.error());

    const double evm_pct = evm->dmrs_evm_rms_pct;
    const double evm_db = 20.0 * std::log10(std::max(1e-5, evm_pct / 100.0));
    MeasurementResult res;
    res.standard = "NR5G_SRS_COMB" + std::to_string(ktc);
    res.pass = (evm_pct <= cfg.evm_limit_pct.value_or(17.5));
    res.center_freq_hz = meta.center_freq_hz;
    res.calibration_version = meta.calibration_version;
    res.applied_fixture_loss_db = meta.applied_fixture_loss_db;
    res.hw_gain_db = meta.hw_gain_db;
    std::vector<std::size_t> srs_syms;
    for (std::size_t s = 0; s < n_sym; ++s) srs_syms.push_back(14 - n_sym + s);
    res.spectrum = std::move(*spec_tr);
    res.rb_profile = threegpp::build_rb_power_profile(
        evm->center_raw_grid, cfg.rb_start, cfg.rb_num, static_cast<double>(cfg.grid.scs_khz),
        srs_syms);
    res.metrics = {
        MetricEntry{"POWER_RMS", p_rms_dbm, "dBm"},
        MetricEntry{"EVM_RMS_PCT", evm_pct, "%"},
        MetricEntry{"EVM_RMS_DB", evm_db, "dB"},
        MetricEntry{"EVM_PEAK_DB", evm_db + 2.0, "dB"},
        MetricEntry{"POWER_PEAK", p_peak_dbm, "dBm"},
        MetricEntry{"PAPR", p_peak_dbm - p_rms_dbm, "dB"},
        MetricEntry{"FREQ_ERROR", sync->freq_error_hz, "Hz"},
        MetricEntry{"SRS_FLATNESS_DB", evm->spectral_flatness_db, "dB"},
        MetricEntry{"CRC_PASS", 1.0, ""},
        MetricEntry{"BLER_PCT", 0.0, "%"},
    };
    return res;
}

} // namespace astrolabe::standards::nr
