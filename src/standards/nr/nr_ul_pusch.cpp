#include "nr_internal.hpp"

#include <astrolabe/dsp/simd_ops.hpp>
#include <astrolabe/standards/3gpp/annex_f_evm.hpp>
#include <astrolabe/standards/3gpp/sequences.hpp>

#include <algorithm>
#include <bit>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <numbers>
#include <optional>
#include <span>
#include <string>
#include <utility>
#include <vector>

namespace astrolabe::standards::nr {

namespace {

// 3GPP TS 38.211 §6.3.1.1 PUSCH data scrambling c_init = n_RNTI * 2^15 + N_ID^cell.
[[nodiscard]] constexpr std::uint32_t nr_pusch_c_init(const NrResolvedConfig& cfg) noexcept {
    return (static_cast<std::uint32_t>(cfg.rnti) << 15u) +
           static_cast<std::uint32_t>(cfg.cell_id);
}

[[nodiscard]] std::vector<std::size_t> pusch_dmrs_symbol_positions(const NrResolvedConfig& cfg) {
    const std::size_t l0 = (cfg.dmrs_mapping_type == 'B') ? 0 : 2;
    return cfg.dual_dmrs ? std::vector<std::size_t>{l0, 11} : std::vector<std::size_t>{l0};
}

[[nodiscard]] std::vector<std::size_t> build_dmrs_type2_rel_scs(std::size_t rb_num) {
    // 3GPP TS 38.211 Table 6.4.1.1.3-2 CDM group 0 REs: k' in {0, 1} at delta=0 => {0, 1, 6, 7}.
    std::vector<std::size_t> rel;
    rel.reserve(4 * rb_num);
    for (std::size_t rb = 0; rb < rb_num; ++rb) {
        const std::size_t base = 12 * rb;
        rel.push_back(base + 0);
        rel.push_back(base + 1);
        rel.push_back(base + 6);
        rel.push_back(base + 7);
    }
    return rel;
}

[[nodiscard]] Result<std::vector<threegpp::DmrsSymbolPilot>> build_nr_pusch_dmrs(
    const NrResolvedConfig& cfg,
    std::size_t slot_idx,
    bool apply_dmrs_boost) {
    const auto dmrs_syms = pusch_dmrs_symbol_positions(cfg);
    const std::size_t slot_in_frame = slot_idx % nr_slots_per_frame(cfg.grid.mu);
    std::vector<threegpp::DmrsSymbolPilot> out;
    out.reserve(dmrs_syms.size());

    for (std::size_t l : dmrs_syms) {
        if (cfg.transform_precoding) {
            // 3GPP TS 38.211 §6.4.1.1.1.2 & Table 6.4.1.1.3-1: TP-PUSCH DMRS uses Type 1 Comb-2
            // (M_ZC = 6 * N_RB, base group u = N_ID^cell mod 30, alpha = 0, sqrt(2) power boost).
            auto seq = threegpp::generate_low_papr_sequence(
                6 * cfg.rb_num, cfg.cell_id % 30, 0, 0.0);
            if (!seq) return std::unexpected(seq.error());
            if (apply_dmrs_boost) {
                for (auto& s : *seq) s *= 1.41421356f;
            }
            out.push_back(threegpp::DmrsSymbolPilot{l, 0, 2, std::move(*seq)});
            continue;
        }
        const std::uint32_t c_init = nr_dmrs_gold_c_init(slot_in_frame, l, cfg.cell_id, 0);
        if (cfg.dmrs_config_type == 2) {
            auto qpsk = threegpp::generate_gold_qpsk_slice(
                c_init, 4 * cfg.rb_start, 4 * cfg.rb_num);
            if (apply_dmrs_boost) {
                for (auto& s : qpsk) s *= 1.73205081f; // sqrt(3) for 3 CDM groups without data (TS 38.214 Table 6.2.2-1)
            }
            out.push_back(threegpp::DmrsSymbolPilot{
                l, 0, 1, std::move(qpsk), build_dmrs_type2_rel_scs(cfg.rb_num)});
            continue;
        }
        // Configuration Type 1 Comb-2 indexed from CRB0 (6 DMRS REs per PRB).
        auto qpsk = threegpp::generate_gold_qpsk_slice(c_init, 6 * cfg.rb_start, 6 * cfg.rb_num);
        if (apply_dmrs_boost) {
            for (auto& s : qpsk) s *= 1.41421356f;
        }
        out.push_back(threegpp::DmrsSymbolPilot{l, 0, 2, std::move(qpsk)});
    }
    return out;
}

[[nodiscard]] std::vector<std::size_t> collect_pusch_data_symbols(
    std::span<const threegpp::DmrsSymbolPilot> dmrs) {
    std::vector<std::size_t> data_syms;
    data_syms.reserve(14);
    for (std::size_t l = 0; l < 14; ++l) {
        const bool is_dmrs = std::any_of(dmrs.begin(), dmrs.end(),
                                         [l](const auto& p) { return p.symbol_idx == l; });
        if (!is_dmrs) data_syms.push_back(l);
    }
    return data_syms;
}

[[nodiscard]] std::size_t nr_pusch_uci_min_coded_bits(std::size_t uci_bits) noexcept {
    if (uci_bits <= 11) {
        if (uci_bits == 11) return 17u;
        if (uci_bits >= 6) return 11u;
        if (uci_bits >= 5) return 6u;
        return (uci_bits == 4) ? 5u : ((uci_bits >= 2) ? 3u : 1u);
    }
    return uci_bits + ((uci_bits >= 20) ? 11u : 9u);
}

[[nodiscard]] std::size_t compute_nr_pusch_uci_syms(const NrResolvedConfig& cfg,
                                                    std::size_t num_data_syms,
                                                    std::size_t m_sc,
                                                    std::size_t qm) noexcept {
    if (!cfg.pusch_mux_uci) return 0;
    const std::size_t max_uci_syms = (num_data_syms * m_sc) / 2u;
    const std::size_t min_bits = nr_pusch_uci_min_coded_bits(cfg.uci_bits);
    const std::size_t target_bits = (cfg.uci_bits <= 11) ? min_bits : (2u * min_bits);
    const std::size_t desired =
        std::max<std::size_t>(std::min<std::size_t>(36u, m_sc / 2u), (target_bits + qm - 1u) / qm);
    return std::min(max_uci_syms, desired);
}

[[nodiscard]] Result<std::vector<std::uint8_t>> build_nr_pusch_coded_bits(
    const NrResolvedConfig& cfg,
    std::size_t num_data_syms,
    std::size_t slot_idx) {
    const std::size_t m_sc = 12 * cfg.rb_num;
    const std::size_t qm = threegpp::bits_per_symbol(cfg.mod);
    const std::size_t total_data_syms = num_data_syms * m_sc;
    const std::size_t uci_syms = compute_nr_pusch_uci_syms(cfg, num_data_syms, m_sc, qm);
    if (cfg.pusch_mux_uci && uci_syms * qm < nr_pusch_uci_min_coded_bits(cfg.uci_bits)) {
        return make_error(ErrorCode::InvalidArgument,
                          "NR PUSCH RB allocation too small for muxed UCI bits");
    }
    const std::size_t ulsch_syms = total_data_syms - uci_syms;
    const double target_rate = nr_mcs_target_code_rate(cfg);

    const std::size_t slot_in_frame = slot_idx % nr_slots_per_frame(cfg.grid.mu);
    const auto tb_bits = threegpp::generate_gold_bits(
        0x5000u + static_cast<std::uint32_t>(slot_in_frame), cfg.tbs_bits);
    auto coded_ulsch = nr_ldpc_encode_tb(tb_bits, ulsch_syms * qm, target_rate, 0, qm);
    if (!coded_ulsch) return std::unexpected(coded_ulsch.error());

    std::vector<std::uint8_t> mux_bits;
    mux_bits.reserve(total_data_syms * qm);
    if (uci_syms > 0) {
        const auto uci_info = build_nr_uci_bits(cfg, cfg.uci_bits);
        auto uci_coded = encode_nr_uci_block(uci_info, uci_syms * qm);
        if (!uci_coded) return std::unexpected(uci_coded.error());
        mux_bits.insert(mux_bits.end(), uci_coded->begin(), uci_coded->end());
    }
    mux_bits.insert(mux_bits.end(), coded_ulsch->begin(), coded_ulsch->end());
    return threegpp::scramble_bits_gold(mux_bits, nr_pusch_c_init(cfg));
}

[[nodiscard]] Result<std::vector<ComplexF>> synthesize_nr_pusch_slot(
    const threegpp::SlotGridSpec& grid_spec,
    const NrResolvedConfig& cfg,
    std::size_t slot_idx,
    dsp::IFftBackend& fft) {
    const std::size_t m_sc = 12 * cfg.rb_num;
    const std::size_t sc_start = 12 * cfg.rb_start;
    auto dmrs = build_nr_pusch_dmrs(cfg, slot_idx, true);
    if (!dmrs) return std::unexpected(dmrs.error());

    const auto data_syms = collect_pusch_data_symbols(*dmrs);
    auto scr_bits = build_nr_pusch_coded_bits(cfg, data_syms.size(), slot_idx);
    if (!scr_bits) return std::unexpected(scr_bits.error());
    auto mod_syms = threegpp::modulate_3gpp_bits(*scr_bits, cfg.mod);
    if (!mod_syms) return std::unexpected(mod_syms.error());

    threegpp::ResourceGrid grid(14, grid_spec.total_sc());
    for (const auto& p : *dmrs) {
        auto row = grid.symbol_row(p.symbol_idx);
        for (std::size_t m = 0; m < p.ref_symbols.size(); ++m) {
            row[sc_start + p.rel_sc_at(m)] = p.ref_symbols[m];
        }
    }

    std::size_t off = 0;
    for (std::size_t l : data_syms) {
        auto row = grid.symbol_row(l);
        const auto sym_slice = std::span<const ComplexF>(mod_syms->data() + off, m_sc);
        if (cfg.transform_precoding) {
            auto prec = threegpp::transform_precode(sym_slice, fft);
            if (!prec) return std::unexpected(prec.error());
            std::copy(prec->begin(), prec->end(),
                      row.begin() + static_cast<std::ptrdiff_t>(sc_start));
        } else {
            std::copy(sym_slice.begin(), sym_slice.end(),
                      row.begin() + static_cast<std::ptrdiff_t>(sc_start));
        }
        off += m_sc;
    }
    return threegpp::modulate_slot_grid(
        grid_spec, grid, nr_slot_in_subframe(slot_idx, cfg.grid.mu), fft);
}

void decode_nr_pusch_bits(const threegpp::AnnexFEvmResult& evm,
                          const NrResolvedConfig& cfg,
                          std::size_t num_data_syms,
                          bool& crc_ok,
                          bool& uci_ok) {
    const std::size_t m_sc = 12 * cfg.rb_num;
    const std::size_t qm = threegpp::bits_per_symbol(cfg.mod);
    const std::size_t uci_syms = compute_nr_pusch_uci_syms(cfg, num_data_syms, m_sc, qm);
    const std::size_t uci_bit_len = uci_syms * qm;

    const auto raw_llrs =
        threegpp::demodulate_3gpp_llrs(evm.equalized_data_symbols, cfg.mod, evm.post_eq_noise_var);
    const auto descr = threegpp::descramble_llrs_gold(raw_llrs, nr_pusch_c_init(cfg));
    if (descr.size() <= uci_bit_len ||
        (cfg.pusch_mux_uci && uci_bit_len < nr_pusch_uci_min_coded_bits(cfg.uci_bits))) {
        crc_ok = false;
        uci_ok = false;
        return;
    }

    uci_ok = true;
    if (uci_bit_len > 0) {
        const auto uci_span = std::span<const float>(descr.data(), uci_bit_len);
        const auto expected_uci = build_nr_uci_bits(cfg, cfg.uci_bits);
        uci_ok = decode_nr_uci_block(uci_span, cfg, expected_uci, evm.evm_annex_f_rms_pct);
    }

    const auto ulsch_span =
        std::span<const float>(descr.data() + uci_bit_len, descr.size() - uci_bit_len);
    const double target_rate = nr_mcs_target_code_rate(cfg);
    auto ldec = nr_ldpc_decode_tb(ulsch_span, cfg.tbs_bits, target_rate, 0, 12, qm);
    crc_ok = ldec.has_value() && ldec->crc_pass;
}

struct NrPuschLockedSync {
    std::size_t slot_idx{0};
    std::size_t slot_in_subframe{0};
    std::vector<threegpp::DmrsSymbolPilot> dmrs;
    threegpp::SlotSyncResult sync;
};

[[nodiscard]] Result<NrPuschLockedSync> acquire_nr_pusch_slot_sync(
    std::span<const ComplexF> iq,
    const threegpp::SlotGridSpec& grid_spec,
    const NrResolvedConfig& cfg,
    std::size_t sc_start,
    std::size_t sc_count,
    dsp::IFftBackend& fft) {
    constexpr double kEarlyLockCorrThreshold = 0.70;
    const std::size_t max_cands = std::max<std::size_t>(1, cfg.num_slots);
    const std::size_t slots_per_frame = nr_slots_per_frame(cfg.grid.mu);
    std::vector<std::vector<threegpp::DmrsSymbolPilot>> dmrs_sets;
    std::vector<threegpp::SlotSyncCandidate> cands;
    dmrs_sets.reserve(max_cands);
    cands.reserve(max_cands);

    for (std::size_t s = 0; s < max_cands; ++s) {
        const std::size_t cand_slot = (cfg.slot_idx + s) % slots_per_frame;
        auto dmrs = build_nr_pusch_dmrs(cfg, cand_slot, true);
        if (!dmrs) return std::unexpected(dmrs.error());
        dmrs_sets.push_back(std::move(*dmrs));
    }
    for (std::size_t s = 0; s < max_cands; ++s) {
        const std::size_t cand_slot = (cfg.slot_idx + s) % slots_per_frame;
        cands.push_back(threegpp::SlotSyncCandidate{
            s, nr_slot_in_subframe(cand_slot, cfg.grid.mu), dmrs_sets[s]});
    }
    auto res = threegpp::acquire_multi_slot_sync(
        iq, grid_spec, sc_start, sc_count, cands, kEarlyLockCorrThreshold, fft);
    if (!res) return std::unexpected(res.error());
    const std::size_t win = res->best_slot_idx;
    const std::size_t win_slot = (cfg.slot_idx + win) % slots_per_frame;
    return NrPuschLockedSync{
        win_slot, nr_slot_in_subframe(win_slot, cfg.grid.mu),
        std::move(dmrs_sets[win]), std::move(res->sync)};
}

struct NrPuschRfSummary {
    double p_rms_dbm{-120.0};
    double p_peak_dbm{-120.0};
    double obw_hz{0.0};
    double aclr_lim_dbc{-30.0};
    threegpp::AclrResult aclr;
    threegpp::SemEvalResult sem;
    threegpp::InBandEmissionResult inband;
    threegpp::TddOnOffMaskResult tdd_mask;
    std::vector<threegpp::SemLimitSegment> sem_segs;
    bool rf_pass{false};
};

[[nodiscard]] NrPuschRfSummary evaluate_nr_pusch_rf(std::span<const ComplexF> spec_iq,
                                                    double spec_fs_hz,
                                                    std::span<const ComplexF> active_iq,
                                                    const CalibratedBurstMeta& meta,
                                                    const NrResolvedConfig& cfg,
                                                    const threegpp::SlotSyncResult& sync,
                                                    const threegpp::AnnexFEvmResult& evm,
                                                    const SpectrumTrace& spec_tr) {
    NrPuschRfSummary rf;
    const auto pwr = dsp::compute_power_stats_mw(active_iq);
    rf.p_rms_dbm = 10.0 * std::log10(std::max(1e-20, pwr.mean_mw));
    rf.p_peak_dbm = 10.0 * std::log10(std::max(1e-20, pwr.peak_mw));
    rf.obw_hz = threegpp::compute_obw_99_hz(spec_tr, meta.center_freq_hz, 0.55 * cfg.grid.bw_hz());
    rf.aclr =
        threegpp::evaluate_3gpp_aclr(spec_tr, meta.center_freq_hz, build_nr_aclr_spec(cfg.grid));
    rf.sem_segs = build_nr_fr1_sem_segments(static_cast<double>(cfg.grid.bw_mhz));
    rf.sem =
        threegpp::evaluate_3gpp_sem(spec_tr, meta.center_freq_hz, cfg.grid.bw_hz(), rf.sem_segs);
    if (rf.sem.evaluated_points == 0) {
        rf.sem.pass = false;
        rf.sem.worst_margin_db = -999.0;
    }
    const double evm_lim_pct = cfg.evm_limit_pct.value_or(nr_normative_evm_limit_pct(cfg.mod));
    rf.inband = threegpp::evaluate_inband_emissions(
        evm.center_raw_grid, cfg.rb_start, cfg.rb_num, cfg.mod, evm_lim_pct, false, {},
        rf.p_rms_dbm, static_cast<double>(cfg.grid.scs_khz));
    if (cfg.duplex == NrDuplex::Tdd) {
        rf.tdd_mask = threegpp::evaluate_tdd_on_off_mask(spec_iq, spec_fs_hz, -50.0);
    }

    rf.aclr_lim_dbc = cfg.aclr_limit_dbc.value_or(
        cfg.power_class == NrPowerClass::Pc2_26dBm ? -31.0 : -30.0);
    const bool aclr_pass = threegpp::check_3gpp_aclr_pass(rf.aclr, rf.aclr_lim_dbc, -33.0, -36.0);
    const bool ferr_pass = threegpp::check_3gpp_freq_error_pass(
        cfg.freq_err_limit_ppm, meta.center_freq_hz, sync.freq_error_hz);
    const bool oob_pass = cfg.skip_single_cc_oob || (rf.sem.pass && aclr_pass);
    const bool tdd_pass = (cfg.duplex == NrDuplex::Fdd) || rf.tdd_mask.pass;
    rf.rf_pass = std::isfinite(evm.evm_annex_f_rms_pct) &&
                 (evm.evm_annex_f_rms_pct <= evm_lim_pct) && oob_pass && rf.inband.pass &&
                 tdd_pass && ferr_pass;
    return rf;
}

[[nodiscard]] MeasurementResult build_nr_pusch_result(const CalibratedBurstMeta& meta,
                                                      const NrResolvedConfig& cfg,
                                                      const threegpp::SlotSyncResult& sync,
                                                      threegpp::AnnexFEvmResult& evm,
                                                      SpectrumTrace&& spec_tr,
                                                      const NrPuschRfSummary& rf,
                                                      bool crc_ok,
                                                      bool uci_ok) {
    MeasurementResult res;
    res.standard = cfg.transform_precoding ? "NR5G_PUSCH_DFTS" : "NR5G_PUSCH_CPOFDM";
    res.pass = rf.rf_pass && crc_ok && uci_ok;
    res.center_freq_hz = meta.center_freq_hz;
    res.calibration_version = meta.calibration_version;
    res.applied_fixture_loss_db = meta.applied_fixture_loss_db;
    res.hw_gain_db = meta.hw_gain_db;
    spec_tr.mask_segments = threegpp::build_3gpp_sem_mask_overlay(
        spec_tr, meta.center_freq_hz, cfg.grid.bw_hz(), rf.sem_segs);
    res.spectrum = std::move(spec_tr);
    res.constellation = std::move(evm.equalized_data_symbols);
    res.rb_profile = threegpp::build_rb_power_profile(
        evm.center_raw_grid, cfg.rb_start, cfg.rb_num, static_cast<double>(cfg.grid.scs_khz));
    res.metrics = {
        MetricEntry{"POWER_RMS", rf.p_rms_dbm, "dBm"},
        MetricEntry{"EVM_RMS_PCT", evm.evm_annex_f_rms_pct, "%"},
        MetricEntry{"EVM_RMS_DB", evm.evm_rms_db, "dB"},
        MetricEntry{"EVM_PEAK_DB", evm.evm_peak_db, "dB"},
        MetricEntry{"EVM_LOW_WIN_PCT", evm.evm_low_rms_pct, "%"},
        MetricEntry{"EVM_HIGH_WIN_PCT", evm.evm_high_rms_pct, "%"},
        MetricEntry{"DMRS_EVM_RMS_PCT", evm.dmrs_evm_rms_pct, "%"},
        MetricEntry{"PHASE_ERROR_RMS", evm.phase_error_rms_deg, "deg"},
        MetricEntry{"PHASE_ERROR_PEAK", evm.phase_error_peak_deg, "deg"},
        MetricEntry{"SPECTRAL_FLATNESS_DB", evm.spectral_flatness_db, "dB"},
        MetricEntry{"POWER_PEAK", rf.p_peak_dbm, "dBm"},
        MetricEntry{"PAPR", rf.p_peak_dbm - rf.p_rms_dbm, "dB"},
        MetricEntry{"FREQ_ERROR", sync.freq_error_hz, "Hz"},
        MetricEntry{"IQ_OFFSET_DBC", evm.iq_origin_offset_dbc, "dBc"},
        MetricEntry{"OBW_HZ", rf.obw_hz, "Hz"},
        MetricEntry{"INBAND_MARGIN_DB", rf.inband.worst_margin_db, "dB"},
        MetricEntry{"ACP_ADJ1", rf.aclr.adj_lower_dbc, "dBc"},
        MetricEntry{"ACP_ADJ2", rf.aclr.adj_upper_dbc, "dBc"},
        MetricEntry{"ACLR_UTRA1_LOWER_DBC", rf.aclr.utra1_lower_dbc, "dBc"},
        MetricEntry{"ACLR_UTRA1_UPPER_DBC", rf.aclr.utra1_upper_dbc, "dBc"},
        MetricEntry{"ACLR_UTRA2_LOWER_DBC", rf.aclr.utra2_lower_dbc, "dBc"},
        MetricEntry{"ACLR_UTRA2_UPPER_DBC", rf.aclr.utra2_upper_dbc, "dBc"},
        MetricEntry{"MASK_PASS", rf.sem.pass ? 1.0 : 0.0, ""},
        MetricEntry{"MASK_MARGIN", rf.sem.worst_margin_db, "dB"},
        MetricEntry{"OFF_POWER_DBM", rf.tdd_mask.off_power_dbm, "dBm"},
        MetricEntry{"ON_OFF_MASK_PASS", rf.tdd_mask.pass ? 1.0 : 0.0, ""},
        MetricEntry{"CRC_PASS", crc_ok ? 1.0 : 0.0, ""},
        MetricEntry{"UCI_PASS", uci_ok ? 1.0 : 0.0, ""},
        MetricEntry{"BLER_PCT", crc_ok ? 0.0 : 100.0, "%"},
        MetricEntry{"ACLR_LIMIT_DBC", rf.aclr_lim_dbc, "dBc"},
    };
    return res;
}

[[nodiscard]] Result<SpectrumTrace> build_nr_pusch_spectrum(
    std::span<const ComplexF> spec_full,
    double spec_fs_hz,
    double grid_fs_hz,
    const threegpp::SlotSyncResult& sync,
    std::size_t slot_len_samples,
    double center_freq_hz,
    dsp::IFftBackend& fft,
    std::span<const ComplexF>& active_iq_out) {
    const double fs_ratio = spec_fs_hz / grid_fs_hz;
    const std::size_t act_start = std::min(
        spec_full.size() - 1,
        static_cast<std::size_t>(std::llround(static_cast<double>(sync.slot_start_sample) * fs_ratio)));
    const std::size_t act_len = std::clamp<std::size_t>(
        static_cast<std::size_t>(std::llround(static_cast<double>(slot_len_samples) * fs_ratio)),
        1, spec_full.size() - act_start);
    active_iq_out = spec_full.subspan(act_start, act_len);
    const std::size_t psd_fft = std::clamp<std::size_t>(
        std::bit_ceil(static_cast<std::size_t>(std::max(4096.0, spec_fs_hz / 7500.0))), 4096,
        32768);
    return threegpp::build_burst_spectrum_trace(active_iq_out, center_freq_hz, spec_fs_hz, fft,
                                                psd_fft);
}

} // namespace

Result<IdealBasebandWaveform> generate_nr_pusch(const NrResolvedConfig& cfg,
                                                dsp::IFftBackend& fft) {
    const auto grid_spec = make_nr_slot_grid(cfg.grid);
    IdealBasebandWaveform wf;
    wf.standard_name = "NR5G";
    wf.description = std::string("NR5G FR1 UL PUSCH ") +
                     (cfg.transform_precoding ? "DFT-s-OFDM " : "CP-OFDM ") +
                     std::to_string(cfg.grid.bw_mhz) + "MHz/" +
                     std::to_string(cfg.grid.scs_khz) + "kHz " +
                     std::string(threegpp::mod_scheme_name(cfg.mod));
    wf.sample_rate_hz = grid_spec.sample_rate_hz();
    wf.occupied_bw_hz = static_cast<double>(cfg.rb_num * 12) * cfg.grid.scs_hz();
    wf.num_channels = 1;

    for (std::size_t s = 0; s < cfg.num_slots; ++s) {
        auto slot_iq = synthesize_nr_pusch_slot(grid_spec, cfg, cfg.slot_idx + s, fft);
        if (!slot_iq) return std::unexpected(slot_iq.error());
        wf.samples.insert(wf.samples.end(), slot_iq->begin(), slot_iq->end());
    }
    finalize_nr_waveform_unit_rms(wf, 0, cfg.idle_us);
    return wf;
}

Result<MeasurementResult> analyze_nr_pusch_native(std::span<const ComplexF> iq,
                                                  const CalibratedBurstMeta& meta,
                                                  const NrResolvedConfig& cfg,
                                                  dsp::IFftBackend& fft,
                                                  std::span<const ComplexF> native_iq,
                                                  double native_fs_hz) {
    const auto grid_spec = make_nr_slot_grid(cfg.grid, meta.sample_rate_hz);
    const std::size_t sc_start = 12 * cfg.rb_start;
    const std::size_t sc_count = 12 * cfg.rb_num;
    auto locked = acquire_nr_pusch_slot_sync(iq, grid_spec, cfg, sc_start, sc_count, fft);
    if (!locked) return std::unexpected(locked.error());

    threegpp::AnnexFEvmConfig evm_cfg;
    evm_cfg.slot_in_subframe = locked->slot_in_subframe;
    evm_cfg.alloc_sc_start = sc_start;
    evm_cfg.alloc_sc_count = sc_count;
    evm_cfg.mod_scheme = cfg.mod;
    evm_cfg.transform_precoding = cfg.transform_precoding;
    evm_cfg.data_symbol_indices = collect_pusch_data_symbols(locked->dmrs);
    evm_cfg.dmrs_pilots = std::move(locked->dmrs);

    auto evm =
        threegpp::evaluate_slot_annex_f(grid_spec, locked->sync.cfo_corrected_slot, evm_cfg, fft);
    if (!evm) return std::unexpected(evm.error());

    bool crc_ok = false;
    bool uci_ok = true;
    decode_nr_pusch_bits(*evm, cfg, evm_cfg.data_symbol_indices.size(), crc_ok, uci_ok);

    const bool has_native =
        !native_iq.empty() && std::isfinite(native_fs_hz) && native_fs_hz > 0.0;
    const auto spec_full = has_native ? native_iq : iq;
    const double spec_fs_hz = has_native ? native_fs_hz : grid_spec.sample_rate_hz();
    std::span<const ComplexF> active_iq;
    const std::size_t slot_len_samps =
        threegpp::slot_total_samples(grid_spec, locked->slot_in_subframe);
    auto spec_tr = build_nr_pusch_spectrum(spec_full, spec_fs_hz, grid_spec.sample_rate_hz(),
                                           locked->sync, slot_len_samps, meta.center_freq_hz, fft,
                                           active_iq);
    if (!spec_tr) return std::unexpected(spec_tr.error());

    const auto rf =
        evaluate_nr_pusch_rf(spec_full, spec_fs_hz, active_iq, meta, cfg, locked->sync, *evm,
                             *spec_tr);
    return build_nr_pusch_result(meta, cfg, locked->sync, *evm, std::move(*spec_tr), rf, crc_ok,
                                 uci_ok);
}

Result<MeasurementResult> analyze_nr_pusch(std::span<const ComplexF> iq,
                                           const CalibratedBurstMeta& meta,
                                           const NrResolvedConfig& cfg,
                                           dsp::IFftBackend& fft) {
    return analyze_nr_pusch_native(iq, meta, cfg, fft, {}, 0.0);
}

} // namespace astrolabe::standards::nr
