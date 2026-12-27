#include "nr_internal.hpp"

#include <astrolabe/dsp/simd_ops.hpp>
#include <astrolabe/standards/3gpp/annex_f_evm.hpp>
#include <astrolabe/standards/3gpp/sequences.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <span>
#include <string>
#include <utility>
#include <vector>

namespace astrolabe::standards::nr {

namespace {

[[nodiscard]] std::size_t srs_active_offset_samples(const threegpp::SlotGridSpec& grid_spec,
                                                    std::size_t slot_in_sf,
                                                    std::size_t n_sym) noexcept {
    const auto cps = threegpp::compute_normal_cp_lengths(grid_spec, slot_in_sf);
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

} // namespace

Result<IdealBasebandWaveform> generate_nr_srs(const NrResolvedConfig& cfg, dsp::IFftBackend& fft) {
    const auto grid_spec = make_nr_slot_grid(cfg.grid);
    std::size_t ktc = 2;
    auto srs_seq = build_nr_srs_seq(cfg, ktc);
    if (!srs_seq) return std::unexpected(srs_seq.error());

    threegpp::ResourceGrid grid(14, grid_spec.total_sc());
    const std::size_t n_sym = std::clamp<std::size_t>(cfg.srs_symbols, 1, 4);
    const std::size_t sc_base = 12 * cfg.rb_start + (cfg.srs_comb_off % ktc);
    const std::size_t slot_in_sf = nr_slot_in_subframe(cfg.slot_idx, cfg.grid.mu);
    for (std::size_t s = 0; s < n_sym; ++s) {
        auto row = grid.symbol_row(14 - n_sym + s);
        for (std::size_t k = 0; k < srs_seq->size() && (sc_base + k * ktc) < grid_spec.total_sc();
             ++k) {
            row[sc_base + k * ktc] = (*srs_seq)[k];
        }
    }
    auto slot_iq = threegpp::modulate_slot_grid(grid_spec, grid, slot_in_sf, fft);
    if (!slot_iq) return std::unexpected(slot_iq.error());

    const std::size_t eff_rb_num = std::max<std::size_t>(1u, (srs_seq->size() * ktc) / 12u);
    IdealBasebandWaveform wf{"NR5G",
                             "NR5G FR1 UL SRS Comb-" + std::to_string(ktc),
                             grid_spec.sample_rate_hz(),
                             static_cast<double>(eff_rb_num * 12u) * cfg.grid.scs_hz(),
                             0.0,
                             1,
                             0,
                             0,
                             std::move(*slot_iq)};
    finalize_nr_waveform_unit_rms(wf, srs_active_offset_samples(grid_spec, slot_in_sf, n_sym),
                                  cfg.idle_us);
    return wf;
}

[[nodiscard]] MeasurementResult build_nr_srs_result(std::span<const ComplexF> srs_td,
                                                    const CalibratedBurstMeta& meta,
                                                    const NrResolvedConfig& cfg,
                                                    std::size_t ktc,
                                                    std::size_t eff_rb_num,
                                                    std::span<const std::size_t> srs_syms,
                                                    const threegpp::SlotSyncResult& sync,
                                                    const threegpp::AnnexFEvmResult& evm,
                                                    SpectrumTrace&& spec_tr) {
    const auto pwr = dsp::compute_power_stats_mw(srs_td);
    const double p_rms_dbm = 10.0 * std::log10(std::max(1e-20, pwr.mean_mw));
    const double p_peak_dbm = 10.0 * std::log10(std::max(1e-20, pwr.peak_mw));
    const bool sync_ok = std::isfinite(sync.correlation_metric) && (sync.correlation_metric >= 0.45);
    const bool ferr_ok = threegpp::check_3gpp_freq_error_pass(
        cfg.freq_err_limit_ppm, meta.center_freq_hz, sync.freq_error_hz);
    const double evm_pct = evm.dmrs_evm_rms_pct;
    const double evm_db = 20.0 * std::log10(std::max(1e-5, evm_pct / 100.0));
    MeasurementResult res;
    res.standard = "NR5G_SRS_COMB" + std::to_string(ktc);
    res.pass = sync_ok && std::isfinite(evm_pct) &&
               (evm_pct <= cfg.evm_limit_pct.value_or(17.5)) && ferr_ok;
    res.center_freq_hz = meta.center_freq_hz;
    res.calibration_version = meta.calibration_version;
    res.applied_fixture_loss_db = meta.applied_fixture_loss_db;
    res.hw_gain_db = meta.hw_gain_db;
    res.spectrum = std::move(spec_tr);
    res.rb_profile = threegpp::build_rb_power_profile(
        evm.center_raw_grid, cfg.rb_start, eff_rb_num, static_cast<double>(cfg.grid.scs_khz),
        srs_syms);
    res.metrics = {
        {"POWER_RMS", p_rms_dbm, "dBm"},
        {"EVM_RMS_PCT", evm_pct, "%"},
        {"EVM_RMS_DB", evm_db, "dB"},
        {"EVM_PEAK_DB", evm.dmrs_evm_peak_db, "dB"},
        {"POWER_PEAK", p_peak_dbm, "dBm"},
        {"PAPR", p_peak_dbm - p_rms_dbm, "dB"},
        {"FREQ_ERROR", sync.freq_error_hz, "Hz"},
        {"CRC_PASS", sync_ok ? 1.0 : 0.0, ""},
        {"BLER_PCT", sync_ok ? 0.0 : 100.0, "%"},
        {"SRS_FLATNESS_DB", evm.spectral_flatness_db, "dB"},
    };
    return res;
}

[[nodiscard]] bool nr_srs_needs_leading_zero_pad(std::span<const ComplexF> iq,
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
            return (b * kBlk) < slot_len;
        }
    }
    return false;
}

Result<MeasurementResult> analyze_nr_srs(std::span<const ComplexF> iq,
                                         const CalibratedBurstMeta& meta,
                                         const NrResolvedConfig& cfg,
                                         dsp::IFftBackend& fft) {
    const auto grid_spec = make_nr_slot_grid(cfg.grid, meta.sample_rate_hz);
    std::size_t ktc = 2;
    auto srs_seq = build_nr_srs_seq(cfg, ktc);
    if (!srs_seq) return std::unexpected(srs_seq.error());

    const std::size_t n_sym = std::clamp<std::size_t>(cfg.srs_symbols, 1, 4);
    const std::size_t slot_in_sf = nr_slot_in_subframe(cfg.slot_idx, cfg.grid.mu);
    std::vector<threegpp::DmrsSymbolPilot> pilots;
    std::vector<std::size_t> srs_syms;
    pilots.reserve(n_sym);
    srs_syms.reserve(n_sym);
    for (std::size_t s = 0; s < n_sym; ++s) {
        const std::size_t sym_l = 14 - n_sym + s;
        pilots.push_back(threegpp::DmrsSymbolPilot{sym_l, cfg.srs_comb_off % ktc, ktc, *srs_seq});
        srs_syms.push_back(sym_l);
    }
    const std::size_t eff_rb_num = std::max<std::size_t>(1u, (srs_seq->size() * ktc) / 12u);
    const std::size_t sc_start = 12 * cfg.rb_start, sc_count = 12 * eff_rb_num;
    const std::size_t active_off = srs_active_offset_samples(grid_spec, slot_in_sf, n_sym);
    const std::size_t slot_len = threegpp::slot_total_samples(grid_spec, slot_in_sf);
    std::vector<ComplexF> padded_iq;
    std::span<const ComplexF> sync_iq = iq;
    if (nr_srs_needs_leading_zero_pad(iq, slot_len)) {
        padded_iq.assign(active_off, ComplexF{0.0f, 0.0f});
        padded_iq.insert(padded_iq.end(), iq.begin(), iq.end());
        sync_iq = padded_iq;
    }
    auto sync =
        threegpp::acquire_slot_sync(sync_iq, grid_spec, slot_in_sf, sc_start, sc_count, pilots, fft);
    if (!sync) return std::unexpected(sync.error());

    threegpp::AnnexFEvmConfig evm_cfg{
        slot_in_sf, sc_start, sc_count, threegpp::ModScheme::Qpsk, false, false, std::move(pilots),
        {}, {}};
    auto evm = threegpp::evaluate_slot_annex_f(grid_spec, sync->cfo_corrected_slot, evm_cfg, fft);
    if (!evm) return std::unexpected(evm.error());

    const auto srs_td = std::span<const ComplexF>(sync->cfo_corrected_slot)
                            .subspan(srs_active_offset_samples(grid_spec, slot_in_sf, n_sym));
    auto spec_tr = threegpp::build_burst_spectrum_trace(
        srs_td, meta.center_freq_hz, grid_spec.sample_rate_hz(), fft, 2048);
    if (!spec_tr) return std::unexpected(spec_tr.error());
    return build_nr_srs_result(
        srs_td, meta, cfg, ktc, eff_rb_num, srs_syms, *sync, *evm, std::move(*spec_tr));
}

} // namespace astrolabe::standards::nr
