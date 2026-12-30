#include "nr_pucch_internal.hpp"

#include <astrolabe/dsp/simd_ops.hpp>
#include <astrolabe/standards/3gpp/annex_f_evm.hpp>
#include <astrolabe/standards/3gpp/sequences.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <numbers>
#include <span>
#include <string>
#include <utility>
#include <vector>

namespace astrolabe::standards::nr {

namespace {

constexpr std::array<std::size_t, 4> kPucchF34DmrsDual{{1, 5, 8, 12}};
constexpr std::array<std::size_t, 10> kPucchF34DataDual{{0, 2, 3, 4, 6, 7, 9, 10, 11, 13}};
constexpr std::array<std::size_t, 2> kPucchF34DmrsSingle{{3, 10}};
constexpr std::array<std::size_t, 12> kPucchF34DataSingle{{0, 1, 2, 4, 5, 6, 7, 8, 9, 11, 12, 13}};

[[nodiscard]] constexpr std::span<const std::size_t> pucch_f34_dmrs_syms(bool dual_dmrs) noexcept {
    return dual_dmrs ? std::span<const std::size_t>(kPucchF34DmrsDual)
                     : std::span<const std::size_t>(kPucchF34DmrsSingle);
}

[[nodiscard]] constexpr std::span<const std::size_t> pucch_f34_data_syms(bool dual_dmrs) noexcept {
    return dual_dmrs ? std::span<const std::size_t>(kPucchF34DataDual)
                     : std::span<const std::size_t>(kPucchF34DataSingle);
}

[[nodiscard]] constexpr threegpp::ModScheme pucch_f34_mod(const NrResolvedConfig& cfg) noexcept {
    return (cfg.mod == threegpp::ModScheme::Pi2Bpsk) ? threegpp::ModScheme::Pi2Bpsk
                                                     : threegpp::ModScheme::Qpsk;
}

// 3GPP TS 38.211 Table 6.4.1.3.3.1-1 Format 4 DMRS cyclic shift offset m_0 from OCC index n.
[[nodiscard]] constexpr std::size_t pucch_f4_dmrs_m0(const NrResolvedConfig& cfg) noexcept {
    if (cfg.pucch_format != 4) return 0;
    if (cfg.pucch_occ_len == 4) {
        constexpr std::array<std::size_t, 4> kM0Sf4{{0, 6, 3, 9}};
        return kM0Sf4[cfg.pucch_occ_idx % 4u];
    }
    return ((cfg.pucch_occ_idx % 2u) == 0u) ? 0u : 6u;
}

[[nodiscard]] Result<std::vector<threegpp::DmrsSymbolPilot>> build_pucch_f34_dmrs(
    const NrResolvedConfig& cfg, std::size_t m_sc) {
    const auto alphas_rad =
        compute_nr_pucch_hop_alphas_rad(cfg.cell_id, cfg.slot_idx, cfg.grid.mu);
    const double m0_rad =
        (2.0 * std::numbers::pi * static_cast<double>(pucch_f4_dmrs_m0(cfg))) / 12.0;
    const auto dmrs_l = pucch_f34_dmrs_syms(cfg.dual_dmrs);
    std::vector<threegpp::DmrsSymbolPilot> pilots;
    pilots.reserve(dmrs_l.size());
    for (std::size_t l : dmrs_l) {
        auto seq = threegpp::generate_low_papr_sequence(
            m_sc, cfg.cell_id % 30, 0, alphas_rad[l] + m0_rad);
        if (!seq) return std::unexpected(seq.error());
        pilots.push_back(threegpp::DmrsSymbolPilot{l, 0, 1, std::move(*seq)});
    }
    return pilots;
}

[[nodiscard]] NrPucchRxEval make_pucch_rx_eval(
    const NrResolvedConfig& cfg, std::span<const std::uint8_t> expected_uci,
    threegpp::ModScheme mod, threegpp::SlotSyncResult& sync, threegpp::AnnexFEvmResult& evm,
    std::vector<ComplexF>&& demod_syms, float eff_noise_var) {
    const auto llrs = threegpp::descramble_llrs_gold(
        threegpp::demodulate_3gpp_llrs(demod_syms, mod, eff_noise_var),
        nr_pucch_scrambling_c_init(cfg));
    return NrPucchRxEval{
        decode_nr_uci_block(llrs, cfg, expected_uci, evm.evm_annex_f_rms_pct),
        evm.evm_annex_f_rms_pct, evm.evm_peak_db, evm.phase_error_rms_deg,
        evm.phase_error_peak_deg, sync.freq_error_hz, std::move(demod_syms),
        std::move(sync.cfo_corrected_slot), std::move(evm.center_raw_grid),
    };
}

[[nodiscard]] Result<void> tx_nr_pucch_f2(const NrResolvedConfig& cfg,
    std::span<const std::uint8_t> uci_info, std::size_t sc_start, std::size_t m_sc,
    threegpp::ResourceGrid& grid, dsp::IFftBackend& /*fft*/) {
    const std::size_t n_rb = m_sc / 12;
    auto coded = encode_nr_uci_block(uci_info, 2 * 8 * n_rb * 2);
    if (!coded) return std::unexpected(coded.error());
    auto qpsk = threegpp::modulate_3gpp_bits(
        threegpp::scramble_bits_gold(*coded, nr_pucch_scrambling_c_init(cfg)),
        threegpp::ModScheme::Qpsk);
    if (!qpsk) return std::unexpected(qpsk.error());

    const std::size_t slot_in_frame = cfg.slot_idx % nr_slots_per_frame(cfg.grid.mu);
    const std::size_t rb0 = sc_start / 12;
    std::size_t d_idx = 0;
    for (std::size_t l : {12u, 13u}) {
        // 3GPP TS 38.211 §6.4.1.3.2.1 PUCCH Format 2 DMRS Gold c_init indexed from CRB0.
        const auto dmrs_q = threegpp::generate_gold_qpsk_slice(
            nr_dmrs_gold_c_init(slot_in_frame, l, cfg.cell_id, 0), 4 * rb0, 4 * n_rb);
        auto row = grid.symbol_row(l);
        std::size_t p_idx = 0;
        for (std::size_t k = 0; k < m_sc; ++k) {
            row[sc_start + k] = ((k % 3) == 1) ? dmrs_q[p_idx++] : (*qpsk)[d_idx++];
        }
    }
    return {};
}

[[nodiscard]] Result<void> tx_nr_pucch_f34(const NrResolvedConfig& cfg,
    std::span<const std::uint8_t> uci_info, std::size_t sc_start, std::size_t m_sc,
    threegpp::ResourceGrid& grid, dsp::IFftBackend& fft) {
    auto pilots = build_pucch_f34_dmrs(cfg, m_sc);
    if (!pilots) return std::unexpected(pilots.error());
    for (const auto& p : *pilots) {
        auto row = grid.symbol_row(p.symbol_idx);
        std::copy(p.ref_symbols.begin(), p.ref_symbols.end(),
                  row.begin() + static_cast<std::ptrdiff_t>(sc_start));
    }

    const bool is_f4 = (cfg.pucch_format == 4);
    const std::size_t sf = is_f4 ? ((cfg.pucch_occ_len == 4) ? 4u : 2u) : 1u;
    const std::size_t syms_per_ofdm = m_sc / sf;
    const auto mod = pucch_f34_mod(cfg);
    const std::size_t qm = threegpp::bits_per_symbol(mod);
    const auto data_l = pucch_f34_data_syms(cfg.dual_dmrs);
    auto coded = encode_nr_uci_block(uci_info, data_l.size() * syms_per_ofdm * qm);
    if (!coded) return std::unexpected(coded.error());
    auto mod_syms = threegpp::modulate_3gpp_bits(
        threegpp::scramble_bits_gold(*coded, nr_pucch_scrambling_c_init(cfg)), mod);
    if (!mod_syms) return std::unexpected(mod_syms.error());

    const auto occ_w = pucch_f4_occ_weights(sf, cfg.pucch_occ_idx);
    std::vector<ComplexF> spread_buf(m_sc);
    for (std::size_t idx = 0; idx < data_l.size(); ++idx) {
        std::span<const ComplexF> pre_dft;
        if (is_f4) {
            const ComplexF* src = mod_syms->data() + idx * syms_per_ofdm;
            for (std::size_t m = 0; m < sf; ++m) {
                for (std::size_t r = 0; r < syms_per_ofdm; ++r) {
                    spread_buf[m * syms_per_ofdm + r] = occ_w[m] * src[r];
                }
            }
            pre_dft = spread_buf;
        } else {
            pre_dft = std::span<const ComplexF>(mod_syms->data() + idx * m_sc, m_sc);
        }
        auto prec = threegpp::transform_precode(pre_dft, fft);
        if (!prec) return std::unexpected(prec.error());
        auto row = grid.symbol_row(data_l[idx]);
        std::copy(prec->begin(), prec->end(), row.begin() + static_cast<std::ptrdiff_t>(sc_start));
    }
    return {};
}

[[nodiscard]] Result<NrPucchRxEval> rx_nr_pucch_f2(std::span<const ComplexF> iq,
    const threegpp::SlotGridSpec& grid_spec, const NrResolvedConfig& cfg,
    std::span<const std::uint8_t> expected_uci, std::size_t sc_start, std::size_t m_sc,
    dsp::IFftBackend& fft) {
    const std::size_t n_rb = m_sc / 12;
    const std::size_t rb0 = sc_start / 12;
    const std::size_t slot_in_frame = cfg.slot_idx % nr_slots_per_frame(cfg.grid.mu);
    const std::size_t slot_in_sf = nr_slot_in_subframe(cfg.slot_idx, cfg.grid.mu);
    std::vector<threegpp::DmrsSymbolPilot> pilots;
    for (std::size_t l : {12u, 13u}) {
        pilots.push_back(threegpp::DmrsSymbolPilot{
            l, 1, 3,
            threegpp::generate_gold_qpsk_slice(
                nr_dmrs_gold_c_init(slot_in_frame, l, cfg.cell_id, 0), 4 * rb0, 4 * n_rb)});
    }
    std::vector<ComplexF> padded_iq;
    const auto sync_iq = pad_nr_short_burst_if_needed(
        iq, nr_pucch_active_offset_samples(grid_spec, cfg.slot_idx, 2),
        threegpp::slot_total_samples(grid_spec, slot_in_sf), padded_iq);
    auto sync =
        threegpp::acquire_slot_sync(sync_iq, grid_spec, slot_in_sf, sc_start, m_sc, pilots, fft);
    if (!sync) return std::unexpected(sync.error());

    std::vector<bool> mask(m_sc, true);
    for (std::size_t k = 1; k < m_sc; k += 3) mask[k] = false;
    threegpp::AnnexFEvmConfig evm_cfg{slot_in_sf, sc_start, m_sc, threegpp::ModScheme::Qpsk,
                                      false, false, std::move(pilots), {12, 13}, {mask, mask}};
    auto evm = threegpp::evaluate_slot_annex_f(grid_spec, sync->cfo_corrected_slot, evm_cfg, fft);
    if (!evm) return std::unexpected(evm.error());
    auto syms = std::move(evm->equalized_data_symbols);
    return make_pucch_rx_eval(cfg, expected_uci, threegpp::ModScheme::Qpsk, *sync, *evm,
                              std::move(syms), evm->post_eq_noise_var);
}

[[nodiscard]] Result<NrPucchRxEval> rx_nr_pucch_f34(std::span<const ComplexF> iq,
    const threegpp::SlotGridSpec& grid_spec, const NrResolvedConfig& cfg,
    std::span<const std::uint8_t> expected_uci, std::size_t sc_start, std::size_t m_sc,
    dsp::IFftBackend& fft) {
    auto pilots = build_pucch_f34_dmrs(cfg, m_sc);
    if (!pilots) return std::unexpected(pilots.error());
    const std::size_t slot_in_sf = nr_slot_in_subframe(cfg.slot_idx, cfg.grid.mu);
    auto sync =
        threegpp::acquire_slot_sync(iq, grid_spec, slot_in_sf, sc_start, m_sc, *pilots, fft);
    if (!sync) return std::unexpected(sync.error());

    const bool is_f4 = (cfg.pucch_format == 4);
    const std::size_t sf = is_f4 ? ((cfg.pucch_occ_len == 4) ? 4u : 2u) : 1u;
    const auto mod = pucch_f34_mod(cfg);
    const auto data_l = pucch_f34_data_syms(cfg.dual_dmrs);
    threegpp::AnnexFEvmConfig evm_cfg{
        slot_in_sf, sc_start, m_sc, mod, true, false, std::move(*pilots),
        {data_l.begin(), data_l.end()}, {}, false, sf,
        is_f4 ? pucch_f4_occ_weights(sf, cfg.pucch_occ_idx) : std::array<ComplexF, 4>{}};
    auto evm = threegpp::evaluate_slot_annex_f(grid_spec, sync->cfo_corrected_slot, evm_cfg, fft);
    if (!evm) return std::unexpected(evm.error());
    auto demod_syms = std::move(evm->equalized_data_symbols);
    return make_pucch_rx_eval(cfg, expected_uci, mod, *sync, *evm, std::move(demod_syms),
                              evm->post_eq_noise_var);
}

struct NrPucchFormatOps {
    Result<void> (*tx)(const NrResolvedConfig&, std::span<const std::uint8_t>, std::size_t,
                       std::size_t, threegpp::ResourceGrid&, dsp::IFftBackend&);
    Result<NrPucchRxEval> (*rx)(std::span<const ComplexF>, const threegpp::SlotGridSpec&,
                                const NrResolvedConfig&, std::span<const std::uint8_t>,
                                std::size_t, std::size_t, dsp::IFftBackend&);
};

constexpr std::array<NrPucchFormatOps, 5> kNrPucchOps{{
    {&tx_nr_pucch_f0, &rx_nr_pucch_f0}, {&tx_nr_pucch_f1, &rx_nr_pucch_f1},
    {&tx_nr_pucch_f2, &rx_nr_pucch_f2}, {&tx_nr_pucch_f34, &rx_nr_pucch_f34},
    {&tx_nr_pucch_f34, &rx_nr_pucch_f34},
}};

[[nodiscard]] Result<MeasurementResult> build_nr_pucch_result(
    const CalibratedBurstMeta& meta, const threegpp::SlotGridSpec& grid_spec,
    const NrResolvedConfig& cfg, std::size_t sc_start, std::size_t n_rb, NrPucchRxEval&& rx_ev,
    dsp::IFftBackend& fft) {
    const std::size_t active_off = std::min(
        nr_pucch_active_offset_samples(grid_spec, cfg.slot_idx, cfg.pucch_format),
        rx_ev.synced_slot.size());
    const auto active_td = std::span<const ComplexF>(rx_ev.synced_slot).subspan(active_off);
    const auto pwr = dsp::compute_power_stats_mw(active_td);
    const double p_rms_dbm = 10.0 * std::log10(std::max(1e-20, pwr.mean_mw));
    const double p_peak_dbm = 10.0 * std::log10(std::max(1e-20, pwr.peak_mw));
    auto spec_tr = threegpp::build_burst_spectrum_trace(
        active_td, meta.center_freq_hz, grid_spec.sample_rate_hz(), fft, 2048);
    if (!spec_tr) return std::unexpected(spec_tr.error());

    const double evm_db = 20.0 * std::log10(std::max(1e-5, rx_ev.evm_pct / 100.0));
    const bool ferr_ok = threegpp::check_3gpp_freq_error_pass(
        cfg.freq_err_limit_ppm, meta.center_freq_hz, rx_ev.ferr_hz);
    const double default_evm_lim =
        (cfg.pucch_format >= 3) ? nr_normative_evm_limit_pct(pucch_f34_mod(cfg)) : 17.5;
    MeasurementResult res;
    res.standard = "NR5G_PUCCH_F" + std::to_string(cfg.pucch_format);
    res.pass = rx_ev.uci_ok && std::isfinite(rx_ev.evm_pct) &&
               (rx_ev.evm_pct <= cfg.evm_limit_pct.value_or(default_evm_lim)) && ferr_ok;
    res.center_freq_hz = meta.center_freq_hz;
    res.calibration_version = meta.calibration_version;
    res.applied_fixture_loss_db = meta.applied_fixture_loss_db;
    res.hw_gain_db = meta.hw_gain_db;
    constexpr std::array<std::size_t, 2> kShortSyms{{12, 13}};
    const auto syms = (cfg.pucch_format == 0 || cfg.pucch_format == 2)
                          ? std::span<const std::size_t>(kShortSyms)
                          : std::span<const std::size_t>{};
    res.rb_profile = threegpp::build_rb_power_profile(
        rx_ev.raw_grid, sc_start / 12, n_rb, static_cast<double>(cfg.grid.scs_khz), syms);
    res.spectrum = std::move(*spec_tr);
    res.constellation = std::move(rx_ev.const_pts);
    res.metrics = {
        {"POWER_RMS", p_rms_dbm, "dBm"},       {"EVM_RMS_PCT", rx_ev.evm_pct, "%"},
        {"EVM_RMS_DB", evm_db, "dB"},          {"EVM_PEAK_DB", rx_ev.evm_peak_db, "dB"},
        {"PHASE_ERROR_RMS", rx_ev.phase_err_rms_deg, "deg"},
        {"PHASE_ERROR_PEAK", rx_ev.phase_err_peak_deg, "deg"},
        {"POWER_PEAK", p_peak_dbm, "dBm"},     {"PAPR", p_peak_dbm - p_rms_dbm, "dB"},
        {"FREQ_ERROR", rx_ev.ferr_hz, "Hz"},   {"CRC_PASS", rx_ev.uci_ok ? 1.0 : 0.0, ""},
        {"UCI_PASS", rx_ev.uci_ok ? 1.0 : 0.0, ""},
        {"BLER_PCT", rx_ev.uci_ok ? 0.0 : 100.0, "%"},
    };
    return res;
}

} // namespace

Result<IdealBasebandWaveform> generate_nr_pucch(const NrResolvedConfig& cfg, dsp::IFftBackend& fft) {
    const auto grid_spec = make_nr_slot_grid(cfg.grid);
    const auto uci_info = build_pucch_info_bits(cfg);
    threegpp::ResourceGrid grid(14, grid_spec.total_sc());
    const std::size_t n_rb = resolve_nr_pucch_n_rb(cfg), m_sc = 12 * n_rb;
    const std::size_t sc_start = 12 * std::min(cfg.rb_start, cfg.grid.max_rb - n_rb);
    const auto fmt_idx = static_cast<std::size_t>(std::clamp(cfg.pucch_format, 0, 4));
    if (auto r = kNrPucchOps[fmt_idx].tx(cfg, uci_info, sc_start, m_sc, grid, fft); !r) {
        return std::unexpected(r.error());
    }
    auto slot_iq = threegpp::modulate_slot_grid(
        grid_spec, grid, nr_slot_in_subframe(cfg.slot_idx, cfg.grid.mu), fft);
    if (!slot_iq) return std::unexpected(slot_iq.error());

    IdealBasebandWaveform wf;
    wf.standard_name = "NR5G";
    wf.description = "NR5G FR1 UL PUCCH Format " + std::to_string(cfg.pucch_format);
    wf.sample_rate_hz = grid_spec.sample_rate_hz();
    wf.occupied_bw_hz = static_cast<double>(m_sc) * cfg.grid.scs_hz();
    wf.num_channels = 1;
    wf.samples = std::move(*slot_iq);
    finalize_nr_waveform_unit_rms(
        wf, nr_pucch_active_offset_samples(grid_spec, cfg.slot_idx, cfg.pucch_format), cfg.idle_us);
    return wf;
}

Result<MeasurementResult> analyze_nr_pucch(std::span<const ComplexF> iq,
    const CalibratedBurstMeta& meta, const NrResolvedConfig& cfg, dsp::IFftBackend& fft) {
    const auto grid_spec = make_nr_slot_grid(cfg.grid, meta.sample_rate_hz);
    const auto expected_uci = build_pucch_info_bits(cfg);
    const std::size_t n_rb = resolve_nr_pucch_n_rb(cfg), m_sc = 12 * n_rb;
    const std::size_t sc_start = 12 * std::min(cfg.rb_start, cfg.grid.max_rb - n_rb);
    const auto fmt_idx = static_cast<std::size_t>(std::clamp(cfg.pucch_format, 0, 4));
    auto rx_ev = kNrPucchOps[fmt_idx].rx(iq, grid_spec, cfg, expected_uci, sc_start, m_sc, fft);
    if (!rx_ev) return std::unexpected(rx_ev.error());
    return build_nr_pucch_result(meta, grid_spec, cfg, sc_start, n_rb, std::move(*rx_ev), fft);
}

} // namespace astrolabe::standards::nr
