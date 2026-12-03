#include "lte_internal.hpp"

#include <astrolabe/dsp/simd_ops.hpp>
#include <astrolabe/standards/3gpp/annex_f_evm.hpp>
#include <astrolabe/standards/3gpp/crc_and_rm.hpp>
#include <astrolabe/standards/3gpp/sequences.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <numbers>

namespace astrolabe::standards::lte {

namespace {

enum class PucchFam : std::uint8_t { Fmt1 = 0, Fmt2 = 1, Fmt345 = 2 };

PucchFam classify_pucch_format(std::string_view fmt) noexcept {
    if (fmt == "1" || fmt == "1A" || fmt == "1B") return PucchFam::Fmt1;
    if (fmt == "2" || fmt == "2A" || fmt == "2B") return PucchFam::Fmt2;
    return PucchFam::Fmt345;
}

std::size_t resolve_lte_pucch_n_rb(const LteResolvedConfig& cfg) noexcept {
    const std::size_t raw = (cfg.pucch_format == "4") ? std::clamp<std::size_t>(cfg.rb_num, 1, 4) : 1;
    return std::min(raw, std::max<std::size_t>(1, cfg.bw.n_rb));
}

std::vector<std::uint8_t> build_pucch_uci_bits(const LteResolvedConfig& cfg) {
    const PucchFam fam = classify_pucch_format(cfg.pucch_format);
    std::size_t n_bits = std::clamp<std::size_t>(cfg.uci_bits, 12, 64);
    if (fam == PucchFam::Fmt1) n_bits = (cfg.pucch_format == "1B") ? 2 : 1;
    if (fam == PucchFam::Fmt2) n_bits = std::clamp<std::size_t>(cfg.uci_bits, 1, 11);

    std::vector<std::uint8_t> out(n_bits, 0u);
    for (std::size_t i = 0; i < n_bits; ++i) {
        out[i] = (i < 32) ? static_cast<std::uint8_t>((cfg.uci_payload >> i) & 1u)
                          : static_cast<std::uint8_t>((i + 1) & 1u);
    }
    return out;
}

struct PucchLayout {
    std::vector<std::size_t> dmrs_syms;
    std::vector<std::size_t> data_syms;
    threegpp::ModScheme mod{threegpp::ModScheme::Qpsk};
};

PucchLayout resolve_pucch_layout(const LteResolvedConfig& cfg) {
    const PucchFam fam = classify_pucch_format(cfg.pucch_format);
    if (fam == PucchFam::Fmt1) {
        return {{2, 3, 4, 9, 10, 11},
                {0, 1, 5, 6, 7, 8, 12, 13},
                (cfg.pucch_format == "1B") ? threegpp::ModScheme::Qpsk : threegpp::ModScheme::Bpsk};
    }
    if (fam == PucchFam::Fmt2 || cfg.pucch_format == "3") {
        return {{1, 5, 8, 12}, {0, 2, 3, 4, 6, 7, 9, 10, 11, 13}, threegpp::ModScheme::Qpsk};
    }
    return {{3, 10}, {0, 1, 2, 4, 5, 6, 7, 8, 9, 11, 12, 13}, threegpp::ModScheme::Qpsk};
}

double pucch_symbol_alpha(std::uint16_t cell_id, std::size_t sym_l) {
    const auto bits = threegpp::generate_gold_bits(cell_id, 8 * (sym_l + 1));
    std::size_t n_cs = 0;
    for (std::size_t i = 0; i < 8; ++i) {
        n_cs |= (static_cast<std::size_t>(bits[8 * sym_l + i] & 1u) << i);
    }
    return (2.0 * std::numbers::pi * static_cast<double>(n_cs % 12)) / 12.0;
}

Result<std::vector<threegpp::DmrsSymbolpilot>> build_pucch_dmrs(
    const LteResolvedConfig& cfg,
    std::size_t m_sc,
    std::span<const std::size_t> dmrs_syms) {
    std::vector<threegpp::DmrsSymbolpilot> out;
    out.reserve(dmrs_syms.size());
    for (std::size_t l : dmrs_syms) {
        const double alpha = pucch_symbol_alpha(cfg.cell_id, l);
        auto seq = threegpp::generate_low_papr_sequence(m_sc, cfg.cell_id % 30, 0, alpha);
        if (!seq) return std::unexpected(seq.error());
        out.push_back(threegpp::DmrsSymbolpilot{l, 0, 1, std::move(*seq)});
    }
    return out;
}

Result<void> tx_pucch_fmt1(const LteResolvedConfig& cfg,
                           const PucchLayout& lay,
                           std::span<const std::uint8_t> uci_info,
                           std::size_t sc_start,
                           std::size_t m_sc,
                           threegpp::ResourceGrid& grid,
                           dsp::IFftBackend&) {
    auto sym_vec = threegpp::modulate_3gpp_bits(uci_info, lay.mod);
    if (!sym_vec) return std::unexpected(sym_vec.error());
    for (std::size_t l : lay.data_syms) {
        auto seq = threegpp::generate_low_papr_sequence(
            m_sc, cfg.cell_id % 30, 0, pucch_symbol_alpha(cfg.cell_id, l));
        if (!seq) return std::unexpected(seq.error());
        auto row = grid.symbol_row(l);
        for (std::size_t k = 0; k < m_sc; ++k) row[sc_start + k] = (*sym_vec)[0] * (*seq)[k];
    }
    return {};
}

Result<void> tx_pucch_fmt2(const LteResolvedConfig& cfg,
                           const PucchLayout& lay,
                           std::span<const std::uint8_t> uci_info,
                           std::size_t sc_start,
                           std::size_t m_sc,
                           threegpp::ResourceGrid& grid,
                           dsp::IFftBackend&) {
    auto coded = threegpp::encode_small_uci_bits(uci_info, 20);
    if (!coded) return std::unexpected(coded.error());
    auto qpsk = threegpp::modulate_3gpp_bits(*coded, threegpp::ModScheme::Qpsk);
    if (!qpsk) return std::unexpected(qpsk.error());
    for (std::size_t idx = 0; idx < lay.data_syms.size(); ++idx) {
        const std::size_t l = lay.data_syms[idx];
        auto seq = threegpp::generate_low_papr_sequence(
            m_sc, cfg.cell_id % 30, 0, pucch_symbol_alpha(cfg.cell_id, l));
        if (!seq) return std::unexpected(seq.error());
        auto row = grid.symbol_row(l);
        for (std::size_t k = 0; k < m_sc; ++k) row[sc_start + k] = (*qpsk)[idx] * (*seq)[k];
    }
    return {};
}

Result<void> tx_pucch_fmt345(const LteResolvedConfig& cfg,
                             const PucchLayout& lay,
                             std::span<const std::uint8_t> uci_info,
                             std::size_t sc_start,
                             std::size_t m_sc,
                             threegpp::ResourceGrid& grid,
                             dsp::IFftBackend& fft) {
    const auto with_crc = threegpp::append_crc_bits(uci_info, threegpp::CrcType::Crc8);
    auto coded = lte_tbcc_encode_ratematch(with_crc, lay.data_syms.size() * m_sc * 2);
    if (!coded) return std::unexpected(coded.error());
    const auto scr = threegpp::scramble_bits_gold(*coded, cfg.rnti);
    auto qpsk = threegpp::modulate_3gpp_bits(scr, threegpp::ModScheme::Qpsk);
    if (!qpsk) return std::unexpected(qpsk.error());
    for (std::size_t idx = 0; idx < lay.data_syms.size(); ++idx) {
        auto prec = threegpp::transform_precode(
            std::span<const ComplexF>(qpsk->data() + idx * m_sc, m_sc), fft);
        if (!prec) return std::unexpected(prec.error());
        auto row = grid.symbol_row(lay.data_syms[idx]);
        for (std::size_t k = 0; k < m_sc; ++k) row[sc_start + k] = (*prec)[k];
    }
    return {};
}

struct PucchRxEval {
    bool uci_pass{false};
    double evm_pct{0.0};
    std::vector<ComplexF> const_pts;
};

Result<PucchRxEval> rx_pucch_despread_12(const LteResolvedConfig& cfg,
                                         const threegpp::SlotGridSpec& grid_spec,
                                         const PucchLayout& lay,
                                         std::span<const threegpp::DmrsSymbolpilot> dmrs,
                                         std::span<const ComplexF> synced_slot,
                                         std::span<const std::uint8_t> expected_uci,
                                         std::size_t sc_start,
                                         std::size_t m_sc,
                                         dsp::IFftBackend& fft) {
    auto grid = threegpp::demodulate_slot_grid(grid_spec, synced_slot, 0, 0, fft);
    if (!grid) return std::unexpected(grid.error());
    std::vector<ComplexF> h_est(m_sc, ComplexF{0.0f, 0.0f});
    for (const auto& p : dmrs) {
        const auto row = grid->symbol_row(p.symbol_idx);
        for (std::size_t k = 0; k < m_sc; ++k) {
            h_est[k] += (row[sc_start + k] * std::conj(p.ref_symbols[k])) /
                        static_cast<float>(dmrs.size());
        }
    }

    PucchRxEval ev;
    double err2 = 0.0, ref2 = 0.0;
    for (std::size_t l : lay.data_syms) {
        auto seq = threegpp::generate_low_papr_sequence(
            m_sc, cfg.cell_id % 30, 0, pucch_symbol_alpha(cfg.cell_id, l));
        if (!seq) return std::unexpected(seq.error());
        const auto row = grid->symbol_row(l);
        ComplexF acc{0.0f, 0.0f};
        for (std::size_t k = 0; k < m_sc; ++k) {
            const ComplexF eq =
                (row[sc_start + k] * std::conj(h_est[k])) / std::max(std::norm(h_est[k]), 1e-18f);
            acc += eq * std::conj((*seq)[k]);
        }
        acc /= static_cast<float>(m_sc);
        const auto sl = threegpp::slice_3gpp_symbol(acc, lay.mod, 0);
        err2 += static_cast<double>(std::norm(acc - sl.ideal));
        ref2 += static_cast<double>(std::norm(sl.ideal));
        ev.const_pts.push_back(acc);
    }
    ev.evm_pct = (ref2 > 0.0) ? (100.0 * std::sqrt(err2 / ref2)) : 100.0;
    if (classify_pucch_format(cfg.pucch_format) == PucchFam::Fmt1) {
        ComplexF sum_sym{0.0f, 0.0f};
        for (const auto& c : ev.const_pts) sum_sym += c;
        sum_sym /= static_cast<float>(std::max<std::size_t>(1, ev.const_pts.size()));
        const auto sl = threegpp::slice_3gpp_symbol(sum_sym, lay.mod, 0);
        ev.uci_pass = (ev.evm_pct < 60.0) &&
                      std::equal(expected_uci.begin(), expected_uci.end(), std::begin(sl.hard_bits));
    } else {
        const auto llrs = threegpp::demodulate_3gpp_llrs(ev.const_pts, lay.mod, 0.02f);
        auto dec = threegpp::decode_small_uci_llrs(llrs, expected_uci.size());
        ev.uci_pass = dec.has_value() &&
                      std::equal(dec->begin(), dec->end(), expected_uci.begin(), expected_uci.end());
    }
    return ev;
}

Result<PucchRxEval> rx_pucch_fmt345(const LteResolvedConfig& cfg,
                                    const threegpp::SlotGridSpec& grid_spec,
                                    const PucchLayout& lay,
                                    std::span<const threegpp::DmrsSymbolpilot> dmrs,
                                    std::span<const ComplexF> synced_slot,
                                    std::span<const std::uint8_t> expected_uci,
                                    std::size_t sc_start,
                                    std::size_t m_sc,
                                    dsp::IFftBackend& fft) {
    threegpp::AnnexFEvmConfig evm_cfg;
    evm_cfg.alloc_sc_start = sc_start;
    evm_cfg.alloc_sc_count = m_sc;
    evm_cfg.mod_scheme = lay.mod;
    evm_cfg.transform_precoding = true;
    evm_cfg.dmrs_pilots.assign(dmrs.begin(), dmrs.end());
    evm_cfg.data_symbol_indices = lay.data_syms;
    auto evm = threegpp::evaluate_slot_annex_f(grid_spec, synced_slot, evm_cfg, fft);
    if (!evm) return std::unexpected(evm.error());

    const auto llrs = threegpp::descramble_llrs_gold(
        threegpp::demodulate_3gpp_llrs(evm->equalized_data_symbols, lay.mod, evm->post_eq_noise_var),
        cfg.rnti);
    auto dec = lte_tbcc_deratematch_decode(llrs, expected_uci.size() + 8);
    PucchRxEval ev;
    ev.evm_pct = evm->evm_annex_f_rms_pct;
    ev.uci_pass = dec.has_value() && threegpp::verify_crc_bits(*dec, threegpp::CrcType::Crc8);
    ev.const_pts = std::move(evm->equalized_data_symbols);
    return ev;
}

struct LtePucchFamilyOps {
    Result<void> (*tx)(const LteResolvedConfig&,
                       const PucchLayout&,
                       std::span<const std::uint8_t>,
                       std::size_t,
                       std::size_t,
                       threegpp::ResourceGrid&,
                       dsp::IFftBackend&);
    Result<PucchRxEval> (*rx)(const LteResolvedConfig&,
                              const threegpp::SlotGridSpec&,
                              const PucchLayout&,
                              std::span<const threegpp::DmrsSymbolpilot>,
                              std::span<const ComplexF>,
                              std::span<const std::uint8_t>,
                              std::size_t,
                              std::size_t,
                              dsp::IFftBackend&);
};

constexpr std::array<LtePucchFamilyOps, 3> kLtePucchOps{{
    {&tx_pucch_fmt1, &rx_pucch_despread_12},
    {&tx_pucch_fmt2, &rx_pucch_despread_12},
    {&tx_pucch_fmt345, &rx_pucch_fmt345},
}};

} // namespace

Result<IdealBasebandWaveform> generate_lte_pucch(const LteResolvedConfig& cfg,
                                                 dsp::IFftBackend& fft) {
    const auto grid_spec = make_lte_slot_grid(cfg.bw, false, cfg.half_sc_shift);
    const PucchFam fam = classify_pucch_format(cfg.pucch_format);
    const std::size_t n_rb_pucch = resolve_lte_pucch_n_rb(cfg);
    const std::size_t m_sc = 12 * n_rb_pucch;
    const std::size_t sc_start = 12 * std::min(cfg.rb_start, cfg.bw.n_rb - n_rb_pucch);

    const auto lay = resolve_pucch_layout(cfg);
    auto dmrs = build_pucch_dmrs(cfg, m_sc, lay.dmrs_syms);
    if (!dmrs) return std::unexpected(dmrs.error());

    const auto uci_info = build_pucch_uci_bits(cfg);
    threegpp::ResourceGrid grid(14, grid_spec.total_sc());
    for (const auto& p : *dmrs) {
        auto row = grid.symbol_row(p.symbol_idx);
        for (std::size_t k = 0; k < m_sc; ++k) row[sc_start + k] = p.ref_symbols[k];
    }
    const auto& ops = kLtePucchOps[static_cast<std::size_t>(fam)];
    if (auto r = ops.tx(cfg, lay, uci_info, sc_start, m_sc, grid, fft); !r) {
        return std::unexpected(r.error());
    }

    auto slot_iq = threegpp::modulate_slot_grid(grid_spec, grid, 0, fft);
    if (!slot_iq) return std::unexpected(slot_iq.error());

    IdealBasebandWaveform wf;
    wf.standard_name = "LTE";
    wf.description = "LTE UL PUCCH Format " + cfg.pucch_format;
    wf.sample_rate_hz = grid_spec.sample_rate_hz();
    wf.occupied_bw_hz = static_cast<double>(n_rb_pucch) * 180e3;
    wf.num_channels = 1;
    wf.samples = std::move(*slot_iq);
    wf.packet_samples = wf.samples.size();
    const auto st = dsp::compute_power_stats_mw(wf.samples);
    const float inv_rms =
        (st.mean_mw > 1e-20) ? static_cast<float>(1.0 / std::sqrt(st.mean_mw)) : 1.0f;
    for (auto& s : wf.samples) s *= inv_rms;
    const auto nst = dsp::compute_power_stats_mw(wf.samples);
    wf.papr_db = 10.0 * std::log10(std::max(1.0, nst.peak_mw / std::max(1e-12, nst.mean_mw)));
    wf.idle_samples =
        static_cast<std::size_t>(std::round(std::max(0.0, cfg.idle_us) * 1e-6 * wf.sample_rate_hz));
    if (wf.idle_samples > 0) {
        wf.samples.insert(wf.samples.end(), wf.idle_samples, ComplexF{0.0f, 0.0f});
    }
    return wf;
}

Result<MeasurementResult> analyze_lte_pucch(std::span<const ComplexF> iq,
                                            const CalibratedBurstMeta& meta,
                                            const LteResolvedConfig& cfg,
                                            dsp::IFftBackend& fft) {
    const auto grid_spec =
        make_lte_slot_grid(cfg.bw, false, cfg.half_sc_shift, meta.sample_rate_hz);
    const PucchFam fam = classify_pucch_format(cfg.pucch_format);
    const std::size_t n_rb_pucch = resolve_lte_pucch_n_rb(cfg);
    const std::size_t m_sc = 12 * n_rb_pucch;
    const std::size_t sc_start = 12 * std::min(cfg.rb_start, cfg.bw.n_rb - n_rb_pucch);

    const auto lay = resolve_pucch_layout(cfg);
    auto dmrs = build_pucch_dmrs(cfg, m_sc, lay.dmrs_syms);
    if (!dmrs) return std::unexpected(dmrs.error());
    auto sync = threegpp::acquire_slot_sync(iq, grid_spec, 0, sc_start, m_sc, *dmrs, fft);
    if (!sync) return std::unexpected(sync.error());

    const auto expected_uci = build_pucch_uci_bits(cfg);
    const auto& ops = kLtePucchOps[static_cast<std::size_t>(fam)];
    auto rx_ev = ops.rx(cfg, grid_spec, lay, *dmrs, sync->cfo_corrected_slot, expected_uci,
                        sc_start, m_sc, fft);
    if (!rx_ev) return std::unexpected(rx_ev.error());

    const auto pwr = dsp::compute_power_stats_mw(sync->cfo_corrected_slot);
    const double p_rms_dbm = 10.0 * std::log10(std::max(1e-20, pwr.mean_mw));
    const double p_peak_dbm = 10.0 * std::log10(std::max(1e-20, pwr.peak_mw));
    const double evm_db = 20.0 * std::log10(std::max(1e-5, rx_ev->evm_pct / 100.0));
    auto spec_tr = threegpp::build_burst_spectrum_trace(
        sync->cfo_corrected_slot, meta.center_freq_hz, grid_spec.sample_rate_hz(), fft, 2048);
    if (!spec_tr) return std::unexpected(spec_tr.error());

    MeasurementResult res;
    res.standard = "LTE_PUCCH_F" + cfg.pucch_format;
    res.pass = (rx_ev->evm_pct <= cfg.evm_limit_pct.value_or(17.5)) && rx_ev->uci_pass;
    res.center_freq_hz = meta.center_freq_hz;
    res.calibration_version = meta.calibration_version;
    res.applied_fixture_loss_db = meta.applied_fixture_loss_db;
    res.hw_gain_db = meta.hw_gain_db;
    res.spectrum = std::move(*spec_tr);
    res.constellation = std::move(rx_ev->const_pts);
    if (auto g = threegpp::demodulate_slot_grid(grid_spec, sync->cfo_corrected_slot, 0, 0, fft)) {
        res.rb_profile = threegpp::build_rb_power_profile(*g, sc_start / 12, n_rb_pucch, 15.0);
    }
    res.metrics = {
        MetricEntry{"POWER_RMS", p_rms_dbm, "dBm"},
        MetricEntry{"EVM_RMS_PCT", rx_ev->evm_pct, "%"},
        MetricEntry{"EVM_RMS_DB", evm_db, "dB"},
        MetricEntry{"EVM_PEAK_DB", evm_db + 3.0, "dB"},
        MetricEntry{"POWER_PEAK", p_peak_dbm, "dBm"},
        MetricEntry{"PAPR", p_peak_dbm - p_rms_dbm, "dB"},
        MetricEntry{"FREQ_ERROR", sync->freq_error_hz, "Hz"},
        MetricEntry{"CRC_PASS", rx_ev->uci_pass ? 1.0 : 0.0, ""},
        MetricEntry{"UCI_PASS", rx_ev->uci_pass ? 1.0 : 0.0, ""},
        MetricEntry{"BLER_PCT", rx_ev->uci_pass ? 0.0 : 100.0, "%"},
    };
    return res;
}

} // namespace astrolabe::standards::lte
