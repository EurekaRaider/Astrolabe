#include "lte_internal.hpp"

#include <astrolabe/dsp/simd_ops.hpp>
#include <astrolabe/standards/3gpp/annex_f_evm.hpp>
#include <astrolabe/standards/3gpp/sequences.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <complex>
#include <cstddef>
#include <span>
#include <string>
#include <utility>
#include <vector>

namespace astrolabe::standards::lte {

namespace {

[[nodiscard]] std::size_t compute_sym13_offset(const threegpp::SlotGridSpec& grid_spec) noexcept {
    const auto cps = threegpp::compute_normal_cp_lengths(grid_spec, 0);
    std::size_t off = 0;
    for (std::size_t l = 0; l < 13; ++l) off += cps[l] + grid_spec.n_fft;
    return off;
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

[[nodiscard]] bool srs_needs_leading_zero_pad(std::span<const ComplexF> iq,
                                              std::size_t sym13_off,
                                              std::size_t slot_len) noexcept {
    if (iq.size() < slot_len) return true;
    constexpr std::size_t kBlk = 32;
    const std::size_t n_blk = iq.size() / kBlk;
    if (n_blk == 0) return false;
    double peak_mw = 0.0;
    for (std::size_t b = 0; b < n_blk; ++b) {
        peak_mw = std::max(peak_mw, dsp::compute_power_stats_mw(iq.subspan(b * kBlk, kBlk)).mean_mw);
    }
    if (!(peak_mw > 1e-20)) return false;
    const double thresh = 0.10 * peak_mw;
    for (std::size_t b = 0; b < n_blk; ++b) {
        if (dsp::compute_power_stats_mw(iq.subspan(b * kBlk, kBlk)).mean_mw >= thresh) {
            return (b * kBlk) < sym13_off;
        }
    }
    return false;
}

} // namespace

Result<IdealBasebandWaveform> generate_lte_srs(const LteResolvedConfig& cfg,
                                               dsp::IFftBackend& fft) {
    const auto grid_spec = make_lte_slot_grid(cfg.bw, false, cfg.half_sc_shift);
    const std::size_t m_srs = std::max<std::size_t>(6, 6 * cfg.rb_num);
    auto srs_seq = threegpp::generate_low_papr_sequence(m_srs, cfg.cell_id % 30, 0, 0.0, true);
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

[[nodiscard]] MeasurementResult build_lte_srs_result(std::span<const ComplexF> srs_td,
                                                     const CalibratedBurstMeta& meta,
                                                     const LteResolvedConfig& cfg,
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
    const double pilot_coh = compute_srs_pilot_coherence(
        evm.center_raw_grid, 12 * cfg.rb_start + (cfg.srs_comb & 1u), srs_seq);
    const bool srs_detected = std::isfinite(evm_pct) && (pilot_coh >= 0.50) &&
                              (sync.correlation_metric >= 0.35) && (evm_pct <= evm_lim_pct);
    const bool pass =
        srs_detected && check_lte_freq_error_pass(cfg, meta.center_freq_hz, sync.freq_error_hz);
    auto res = make_lte_base_result("LTE_SRS", pass, meta, std::move(spec_tr));
    constexpr std::array<std::size_t, 1> kSrsSym{{13}};
    res.rb_profile =
        threegpp::build_rb_power_profile(evm.center_raw_grid, cfg.rb_start, cfg.rb_num, 15.0, kSrsSym);
    res.metrics = {
        {"POWER_RMS", p_rms_dbm, "dBm"},
        {"EVM_RMS_PCT", evm_pct, "%"},
        {"EVM_RMS_DB", evm_db, "dB"},
        {"EVM_PEAK_DB", evm.dmrs_evm_peak_db, "dB"},
        {"POWER_PEAK", p_peak_dbm, "dBm"},
        {"PAPR", p_peak_dbm - p_rms_dbm, "dB"},
        {"FREQ_ERROR", sync.freq_error_hz, "Hz"},
        {"SRS_FLATNESS_DB", evm.spectral_flatness_db, "dB"},
        {"CRC_PASS", srs_detected ? 1.0 : 0.0, ""},
        {"BLER_PCT", srs_detected ? 0.0 : 100.0, "%"},
    };
    return res;
}

Result<MeasurementResult> analyze_lte_srs(std::span<const ComplexF> iq,
                                          const CalibratedBurstMeta& meta,
                                          const LteResolvedConfig& cfg,
                                          dsp::IFftBackend& fft) {
    const auto grid_spec =
        make_lte_slot_grid(cfg.bw, false, cfg.half_sc_shift, meta.sample_rate_hz);
    const std::size_t m_srs = std::max<std::size_t>(6, 6 * cfg.rb_num);
    auto srs_seq = threegpp::generate_low_papr_sequence(m_srs, cfg.cell_id % 30, 0, 0.0, true);
    if (!srs_seq) return std::unexpected(srs_seq.error());

    const std::vector<threegpp::DmrsSymbolPilot> pilots{{13, cfg.srs_comb & 1u, 2, *srs_seq}};
    const std::size_t sc_start = 12 * cfg.rb_start, sc_count = 12 * cfg.rb_num;
    const std::size_t sym13_off = compute_sym13_offset(grid_spec);
    const std::size_t slot_len = threegpp::slot_total_samples(grid_spec, 0);
    std::vector<ComplexF> padded_iq;
    std::span<const ComplexF> sync_iq = iq;
    if (srs_needs_leading_zero_pad(iq, sym13_off, slot_len)) {
        padded_iq.assign(sym13_off, ComplexF{0.0f, 0.0f});
        padded_iq.insert(padded_iq.end(), iq.begin(), iq.end());
        sync_iq = padded_iq;
    }
    auto sync = threegpp::acquire_slot_sync(sync_iq, grid_spec, 0, sc_start, sc_count, pilots, fft);
    if (!sync) return std::unexpected(sync.error());

    threegpp::AnnexFEvmConfig evm_cfg;
    evm_cfg.alloc_sc_start = sc_start;
    evm_cfg.alloc_sc_count = sc_count;
    evm_cfg.is_lte_window = true;
    evm_cfg.dmrs_pilots = pilots;
    auto evm = threegpp::evaluate_slot_annex_f(grid_spec, sync->cfo_corrected_slot, evm_cfg, fft);
    if (!evm) return std::unexpected(evm.error());

    const auto cps = threegpp::compute_normal_cp_lengths(grid_spec, 0);
    const auto srs_td = std::span<const ComplexF>(sync->cfo_corrected_slot)
                            .subspan(compute_sym13_offset(grid_spec), cps[13] + grid_spec.n_fft);
    auto spec_tr = threegpp::build_burst_spectrum_trace(
        srs_td, meta.center_freq_hz, grid_spec.sample_rate_hz(), fft, 2048);
    if (!spec_tr) return std::unexpected(spec_tr.error());
    return build_lte_srs_result(srs_td, meta, cfg, *sync, *evm, *srs_seq, std::move(*spec_tr));
}

} // namespace astrolabe::standards::lte
