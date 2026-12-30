#include "lte_internal.hpp"

#include <astrolabe/dsp/simd_ops.hpp>
#include <astrolabe/standards/3gpp/annex_f_evm.hpp>
#include <astrolabe/standards/3gpp/crc_and_rm.hpp>
#include <astrolabe/standards/3gpp/sequences.hpp>

#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <numbers>
#include <span>
#include <string>
#include <utility>
#include <vector>

namespace astrolabe::standards::lte {

namespace {

[[nodiscard]] std::uint32_t pusch_c_init(const LteResolvedConfig& cfg,
                                         std::size_t sf_idx) noexcept {
    return (static_cast<std::uint32_t>(cfg.rnti) << 14u) +
           (static_cast<std::uint32_t>(sf_idx % 10) << 9u) +
           static_cast<std::uint32_t>(cfg.cell_id);
}

// 3GPP TS 36.211 §5.5.2.1.1 PUSCH DMRS cyclic shift hopping n_PN(n_s) (groupHopping=false).
[[nodiscard]] double pusch_dmrs_alpha_rad(std::uint16_t cell_id, std::size_t slot_ns) {
    const std::uint32_t c_init =
        32u * static_cast<std::uint32_t>(cell_id / 30u) + static_cast<std::uint32_t>(cell_id % 30u);
    const auto bits = threegpp::generate_gold_slice(c_init, 8u * 7u * (slot_ns % 20u), 8u);
    std::size_t n_pn = 0;
    for (std::size_t i = 0; i < 8; ++i) {
        n_pn |= (static_cast<std::size_t>(bits[i] & 1u) << i);
    }
    return (2.0 * std::numbers::pi * static_cast<double>(n_pn % 12u)) / 12.0;
}

[[nodiscard]] Result<std::vector<threegpp::DmrsSymbolPilot>> build_pusch_dmrs(
    const LteResolvedConfig& cfg,
    std::size_t sf_idx) {
    const std::size_t m_sc = 12 * cfg.rb_num;
    const std::size_t group_u = cfg.cell_id % 30u;
    const std::size_t ns0 = 2u * (sf_idx % 10u);
    auto seq0 = threegpp::generate_low_papr_sequence(
        m_sc, group_u, 0, pusch_dmrs_alpha_rad(cfg.cell_id, ns0), true);
    if (!seq0) return std::unexpected(seq0.error());
    auto seq1 = threegpp::generate_low_papr_sequence(
        m_sc, group_u, 0, pusch_dmrs_alpha_rad(cfg.cell_id, ns0 + 1u), true);
    if (!seq1) return std::unexpected(seq1.error());

    return std::vector<threegpp::DmrsSymbolPilot>{
        {3, 0, 1, std::move(*seq0)},
        {10, 0, 1, std::move(*seq1)},
    };
}

// 3GPP TS 36.212 §5.2.2.8 Table 5.2.2.8-2 normal-CP DMRS-adjacent columns for PUSCH UCI.
constexpr std::array<std::size_t, 4> kPuschUciCols{{2, 3, 8, 9}};

[[nodiscard]] std::vector<std::uint8_t> interleave_pusch_channel_bits(
    std::span<const std::uint8_t> ulsch_bits, std::span<const std::uint8_t> uci_bits,
    std::size_t m_sc, std::size_t qm, std::size_t uci_syms) {
    constexpr std::size_t kCols = 12;
    std::vector<std::uint8_t> is_uci(m_sc * kCols, 0u), out(m_sc * kCols * qm, 0u);
    for (std::size_t i = 0; i < uci_syms; ++i) {
        const std::size_t c = kPuschUciCols[i & 3u], r = m_sc - 1u - (i / 4u);
        is_uci[r * kCols + c] = 1u;
        std::copy_n(uci_bits.data() + i * qm, qm, out.data() + (c * m_sc + r) * qm);
    }
    std::size_t u_sym = 0;
    for (std::size_t r = 0; r < m_sc; ++r) {
        for (std::size_t c = 0; c < kCols; ++c) {
            if (is_uci[r * kCols + c] != 0u) continue;
            std::copy_n(ulsch_bits.data() + (u_sym++) * qm, qm, out.data() + (c * m_sc + r) * qm);
        }
    }
    return out;
}

void deinterleave_pusch_channel_llrs(std::span<const float> descr_llrs, std::size_t m_sc,
                                     std::size_t qm, std::size_t uci_syms,
                                     std::vector<float>& ulsch_out, std::vector<float>& uci_out) {
    constexpr std::size_t kCols = 12;
    std::vector<std::uint8_t> is_uci(m_sc * kCols, 0u);
    uci_out.resize(uci_syms * qm);
    for (std::size_t i = 0; i < uci_syms; ++i) {
        const std::size_t c = kPuschUciCols[i & 3u], r = m_sc - 1u - (i / 4u);
        is_uci[r * kCols + c] = 1u;
        std::copy_n(descr_llrs.data() + (c * m_sc + r) * qm, qm, uci_out.data() + i * qm);
    }
    ulsch_out.clear();
    ulsch_out.reserve((m_sc * kCols - uci_syms) * qm);
    for (std::size_t r = 0; r < m_sc; ++r) {
        for (std::size_t c = 0; c < kCols; ++c) {
            if (is_uci[r * kCols + c] != 0u) continue;
            const auto* src = descr_llrs.data() + (c * m_sc + r) * qm;
            ulsch_out.insert(ulsch_out.end(), src, src + qm);
        }
    }
}

[[nodiscard]] std::size_t compute_pusch_uci_syms(const LteResolvedConfig& cfg,
                                                 std::size_t m_sc,
                                                 std::size_t qm) noexcept {
    if (!cfg.pusch_mux_uci) return 0;
    if (cfg.uci_bits <= 11) {
        const std::size_t min_bits = (cfg.uci_bits == 11) ? 17u : ((cfg.uci_bits >= 6) ? 11u : 6u);
        return std::min<std::size_t>(4u * m_sc, std::max<std::size_t>((min_bits + qm - 1u) / qm, std::min<std::size_t>(24u, m_sc / 2u)));
    }
    return std::min<std::size_t>(
        4u * m_sc, std::max<std::size_t>(24u, (2u * (cfg.uci_bits + 8u) + qm - 1u) / qm));
}

[[nodiscard]] Result<std::vector<std::uint8_t>> build_pusch_mux_bits(const LteResolvedConfig& cfg,
                                                                     std::size_t sf_idx) {
    const std::size_t m_sc = 12 * cfg.rb_num;
    const std::size_t qm = threegpp::bits_per_symbol(cfg.mod);
    const std::size_t uci_syms = compute_pusch_uci_syms(cfg, m_sc, qm);
    if (uci_syms > 0 && cfg.uci_bits > 11 && uci_syms * qm < cfg.uci_bits + 8u) {
        return make_error(ErrorCode::InvalidArgument,
                          "LTE PUSCH RB allocation too small for muxed UCI bits");
    }
    const std::size_t ulsch_syms = 12 * m_sc - uci_syms;

    const auto tb_bits = threegpp::generate_gold_bits(
        0xA500u + static_cast<std::uint32_t>(sf_idx % 10u), cfg.tbs_bits);
    auto coded_ulsch = (cfg.tbs_bits > 6120)
                           ? lte_turbo_encode_segmented_tb(tb_bits, ulsch_syms * qm, 0, qm)
                           : lte_turbo_encode_tb(tb_bits, ulsch_syms * qm, 0);
    if (!coded_ulsch) return std::unexpected(coded_ulsch.error());

    std::vector<std::uint8_t> uci_coded;
    if (uci_syms > 0) {
        const auto uci_info = build_lte_uci_info_bits(cfg.uci_bits, cfg.uci_payload);
        auto res =
            (uci_info.size() <= 11)
                ? threegpp::encode_small_uci_bits(uci_info, uci_syms * qm)
                : lte_tbcc_encode_ratematch(
                      threegpp::append_crc_bits(uci_info, threegpp::CrcType::Crc8), uci_syms * qm);
        if (!res) return std::unexpected(res.error());
        uci_coded = std::move(*res);
    }
    const auto interleaved =
        interleave_pusch_channel_bits(*coded_ulsch, uci_coded, m_sc, qm, uci_syms);
    return threegpp::scramble_bits_gold(interleaved, pusch_c_init(cfg, sf_idx));
}

[[nodiscard]] Result<std::vector<ComplexF>> synthesize_pusch_subframe(
    const threegpp::SlotGridSpec& grid_spec,
    const LteResolvedConfig& cfg,
    std::size_t sf_idx,
    dsp::IFftBackend& fft) {
    const std::size_t m_sc = 12 * cfg.rb_num;
    const std::size_t sc_start = 12 * cfg.rb_start;
    auto scr_bits = build_pusch_mux_bits(cfg, sf_idx);
    if (!scr_bits) return std::unexpected(scr_bits.error());
    auto all_mod = threegpp::modulate_3gpp_bits(*scr_bits, cfg.mod);
    if (!all_mod) return std::unexpected(all_mod.error());
    auto dmrs = build_pusch_dmrs(cfg, sf_idx);
    if (!dmrs) return std::unexpected(dmrs.error());

    threegpp::ResourceGrid grid(14, grid_spec.total_sc());
    std::size_t data_off = 0;
    for (std::size_t l = 0; l < 14; ++l) {
        auto row = grid.symbol_row(l);
        if (l == 3 || l == 10) {
            const auto& p = (l == 3) ? (*dmrs)[0] : (*dmrs)[1];
            for (std::size_t k = 0; k < m_sc; ++k) row[sc_start + k] = p.ref_symbols[k];
            continue;
        }
        auto prec = threegpp::transform_precode(
            std::span<const ComplexF>(all_mod->data() + data_off, m_sc), fft);
        if (!prec) return std::unexpected(prec.error());
        for (std::size_t k = 0; k < m_sc; ++k) row[sc_start + k] = (*prec)[k];
        data_off += m_sc;
    }
    return threegpp::modulate_slot_grid(grid_spec, grid, 0, fft);
}

[[nodiscard]] bool has_valid_llr_energy(std::span<const float> llrs) noexcept {
    if (llrs.empty()) return false;
    double abs_sum = 0.0;
    for (float v : llrs) {
        if (!std::isfinite(v)) return false;
        abs_sum += std::abs(static_cast<double>(v));
    }
    return (abs_sum / static_cast<double>(llrs.size())) >= 0.35;
}

[[nodiscard]] bool decode_pusch_mux_uci(std::span<const float> uci_span,
                                        const LteResolvedConfig& cfg,
                                        double evm_rms_pct) {
    if (!std::isfinite(evm_rms_pct) || evm_rms_pct > 40.0 || !has_valid_llr_energy(uci_span)) {
        return false;
    }
    if (cfg.uci_bits <= 11) {
        auto udec = threegpp::decode_small_uci_llrs(uci_span, cfg.uci_bits);
        if (!udec || compute_small_uci_rm_corr_ratio(uci_span, *udec) < 0.55) return false;
        if (cfg.expected_uci_payload.has_value()) {
            const auto expected = build_lte_uci_info_bits(cfg.uci_bits, *cfg.expected_uci_payload);
            return *udec == expected;
        }
        return true;
    }
    auto udec = lte_tbcc_deratematch_decode(uci_span, cfg.uci_bits + 8);
    if (!udec || !threegpp::verify_crc_bits(*udec, threegpp::CrcType::Crc8)) return false;
    if (cfg.expected_uci_payload.has_value()) {
        const auto expected = build_lte_uci_info_bits(cfg.uci_bits, *cfg.expected_uci_payload);
        return std::equal(expected.begin(), expected.end(), udec->begin());
    }
    return true;
}

void decode_pusch_payload_and_uci(const threegpp::AnnexFEvmResult& evm,
                                  const LteResolvedConfig& cfg,
                                  std::size_t sf_idx,
                                  bool& crc_ok,
                                  bool& uci_ok) {
    const std::size_t m_sc = 12 * cfg.rb_num;
    const std::size_t qm = threegpp::bits_per_symbol(cfg.mod);
    const std::size_t uci_syms = compute_pusch_uci_syms(cfg, m_sc, qm);
    const auto raw_llrs =
        threegpp::demodulate_3gpp_llrs(evm.equalized_data_symbols, cfg.mod, evm.post_eq_noise_var);
    const auto descr = threegpp::descramble_llrs_gold(raw_llrs, pusch_c_init(cfg, sf_idx));
    if (descr.size() != 12 * m_sc * qm) {
        crc_ok = false;
        uci_ok = false;
        return;
    }

    std::vector<float> ulsch_llrs;
    std::vector<float> uci_llrs;
    deinterleave_pusch_channel_llrs(descr, m_sc, qm, uci_syms, ulsch_llrs, uci_llrs);

    auto dec_tb = (cfg.tbs_bits > 6120)
                      ? lte_turbo_decode_segmented_tb(ulsch_llrs, cfg.tbs_bits, 0, 6, qm)
                      : lte_turbo_decode_tb(ulsch_llrs, cfg.tbs_bits, 0, 6);
    crc_ok = dec_tb.has_value() && dec_tb->crc_pass;
    uci_ok = (uci_syms == 0) || decode_pusch_mux_uci(uci_llrs, cfg, evm.evm_annex_f_rms_pct);
}

struct PuschRfEval {
    double p_rms_dbm{-120.0};
    double p_peak_dbm{-120.0};
    double obw_hz{0.0};
    double aclr_lim_dbc{-30.0};
    threegpp::AclrResult aclr{};
    threegpp::SemEvalResult sem{};
    threegpp::InBandEmissionResult inband{};
    threegpp::TddOnOffMaskResult tdd_mask{};
    bool oob_pass{false};
};

[[nodiscard]] PuschRfEval evaluate_pusch_rf_metrics(
    std::span<const ComplexF> spec_iq,
    double spec_fs_hz,
    std::span<const ComplexF> active_iq,
    const CalibratedBurstMeta& meta,
    const LteResolvedConfig& cfg,
    const threegpp::ResourceGrid& raw_grid,
    SpectrumTrace& spec_tr) {
    PuschRfEval rf;
    const auto pwr = dsp::compute_power_stats_mw(active_iq);
    rf.p_rms_dbm = 10.0 * std::log10(std::max(1e-20, pwr.mean_mw));
    rf.p_peak_dbm = 10.0 * std::log10(std::max(1e-20, pwr.peak_mw));
    rf.obw_hz = threegpp::compute_obw_99_hz(spec_tr, meta.center_freq_hz, 0.55 * cfg.bw.bw_hz());
    rf.aclr =
        threegpp::evaluate_3gpp_aclr(spec_tr, meta.center_freq_hz, build_lte_aclr_spec(cfg.bw));
    const auto sem_segs = build_lte_sem_segments(cfg.bw.bw_mhz);
    rf.sem = threegpp::evaluate_3gpp_sem(spec_tr, meta.center_freq_hz, cfg.bw.bw_hz(), sem_segs);
    if (rf.sem.evaluated_points == 0) {
        rf.sem.pass = false;
        rf.sem.worst_margin_db = -999.0;
    }
    spec_tr.mask_segments = threegpp::build_3gpp_sem_mask_overlay(
        spec_tr, meta.center_freq_hz, cfg.bw.bw_hz(), sem_segs);
    const double evm_lim_pct =
        cfg.evm_limit_pct.value_or(lte_normative_evm_limit_pct(cfg.mod));
    rf.inband = threegpp::evaluate_inband_emissions(
        raw_grid, cfg.rb_start, cfg.rb_num, cfg.mod, evm_lim_pct, false, {}, rf.p_rms_dbm);
    if (cfg.duplex == LteDuplex::Tdd) {
        rf.tdd_mask = threegpp::evaluate_tdd_on_off_mask(spec_iq, spec_fs_hz, -50.0);
    }
    rf.aclr_lim_dbc =
        cfg.aclr_limit_dbc.value_or(lte_normative_aclr_limit_dbc(cfg.power_class));
    const bool aclr_pass = check_lte_aclr_pass(rf.aclr, cfg.bw.bw_mhz, rf.aclr_lim_dbc);
    rf.oob_pass = cfg.skip_single_cc_oob || (rf.sem.pass && aclr_pass);
    return rf;
}

[[nodiscard]] MeasurementResult assemble_lte_pusch_result(const CalibratedBurstMeta& meta,
                                                          const LteResolvedConfig& cfg,
                                                          const threegpp::SlotSyncResult& sync,
                                                          threegpp::AnnexFEvmResult& evm,
                                                          const PuschRfEval& rf,
                                                          SpectrumTrace&& spec_tr,
                                                          bool crc_ok,
                                                          bool uci_ok) {
    const double evm_lim_pct =
        cfg.evm_limit_pct.value_or(lte_normative_evm_limit_pct(cfg.mod));
    const bool ferr_pass = check_lte_freq_error_pass(cfg, meta.center_freq_hz, sync.freq_error_hz);

    const bool pass = std::isfinite(evm.evm_annex_f_rms_pct) &&
                      (evm.evm_annex_f_rms_pct <= evm_lim_pct) && crc_ok && uci_ok && rf.oob_pass &&
                      rf.inband.pass && rf.tdd_mask.pass && ferr_pass;
    auto res = make_lte_base_result("LTE_PUSCH", pass, meta, std::move(spec_tr));
    res.constellation = std::move(evm.equalized_data_symbols);
    res.rb_profile =
        threegpp::build_rb_power_profile(evm.center_raw_grid, cfg.rb_start, cfg.rb_num, 15.0);
    res.metrics = {
        MetricEntry{"POWER_RMS", rf.p_rms_dbm, "dBm"},
        MetricEntry{"EVM_RMS_PCT", evm.evm_annex_f_rms_pct, "%"},
        MetricEntry{"EVM_RMS_DB", evm.evm_rms_db, "dB"},
        MetricEntry{"EVM_PEAK_DB", evm.evm_peak_db, "dB"},
        MetricEntry{"EVM_LOW_WIN_PCT", evm.evm_low_rms_pct, "%"},
        MetricEntry{"EVM_HIGH_WIN_PCT", evm.evm_high_rms_pct, "%"},
        MetricEntry{"DMRS_EVM_RMS_PCT", evm.dmrs_evm_rms_pct, "%"},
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

} // namespace

Result<IdealBasebandWaveform> generate_lte_pusch(const LteResolvedConfig& cfg,
                                                 dsp::IFftBackend& fft) {
    const auto grid_spec = make_lte_slot_grid(cfg.bw, false, cfg.half_sc_shift);
    IdealBasebandWaveform wf;
    wf.standard_name = "LTE";
    wf.description = "LTE UL PUSCH " + std::to_string(static_cast<int>(cfg.bw.bw_mhz)) + "MHz " +
                     std::string(threegpp::mod_scheme_name(cfg.mod));
    wf.sample_rate_hz = grid_spec.sample_rate_hz();
    wf.occupied_bw_hz = static_cast<double>(cfg.rb_num) * 180e3;
    wf.num_channels = 1;

    for (std::size_t sf = 0; sf < cfg.num_subframes; ++sf) {
        auto sub = synthesize_pusch_subframe(grid_spec, cfg, cfg.subframe_idx + sf, fft);
        if (!sub) return std::unexpected(sub.error());
        wf.samples.insert(wf.samples.end(), sub->begin(), sub->end());
    }
    finalize_lte_unit_rms_waveform(wf, 0, cfg.idle_us);
    return wf;
}

[[nodiscard]] std::span<const ComplexF> slice_scaled_active_subframe(
    std::span<const ComplexF> full_iq,
    double fs_ratio,
    std::size_t slot_start_sample,
    std::size_t slot_len_samples) noexcept {
    const std::size_t act_s = std::min(
        full_iq.size() - 1,
        static_cast<std::size_t>(std::round(static_cast<double>(slot_start_sample) * fs_ratio)));
    const std::size_t act_l = std::clamp<std::size_t>(
        static_cast<std::size_t>(std::round(static_cast<double>(slot_len_samples) * fs_ratio)),
        1, full_iq.size() - act_s);
    return full_iq.subspan(act_s, act_l);
}

void try_pusch_collisions_and_half_slip(
    std::span<const ComplexF> iq,
    const threegpp::SlotGridSpec& grid_spec,
    const LteResolvedConfig& cfg,
    const std::vector<std::vector<threegpp::DmrsSymbolPilot>>& dmrs_sets,
    std::size_t win,
    const threegpp::AnnexFEvmConfig& evm_cfg,
    threegpp::SlotSyncResult& sync,
    threegpp::AnnexFEvmResult& evm,
    bool& crc_ok,
    bool& uci_ok,
    dsp::IFftBackend& fft) {
    auto try_sf_set = [&](const threegpp::AnnexFEvmResult& cand_evm, bool& ok_c, bool& ok_u) {
        for (std::size_t s = 0; !ok_c && s < dmrs_sets.size(); ++s) {
            if (s != win && dmrs_sets[s][0].ref_symbols == dmrs_sets[win][0].ref_symbols &&
                dmrs_sets[s][1].ref_symbols == dmrs_sets[win][1].ref_symbols) {
                decode_pusch_payload_and_uci(cand_evm, cfg, (cfg.subframe_idx + s) % 10u, ok_c, ok_u);
            }
        }
    };
    if (!crc_ok) try_sf_set(evm, crc_ok, uci_ok);
    if (crc_ok || dmrs_sets[win].size() != 2 ||
        (dmrs_sets.size() == 1 && dmrs_sets[win][0].ref_symbols != dmrs_sets[win][1].ref_symbols)) return;
    const std::size_t slot_len = threegpp::slot_total_samples(grid_spec, 0);
    const auto half = static_cast<std::int64_t>(slot_len / 2u);
    for (std::int64_t sh : {half, -half}) {
        const std::int64_t alt_s = static_cast<std::int64_t>(sync.slot_start_sample) + sh;
        if (alt_s < 0 || static_cast<std::size_t>(alt_s) + slot_len > iq.size()) continue;
        std::vector<ComplexF> shifted(
            iq.begin() + static_cast<std::ptrdiff_t>(alt_s),
            iq.begin() + static_cast<std::ptrdiff_t>(alt_s + static_cast<std::int64_t>(slot_len)));
        dsp::frequency_shift_inplace(
            shifted, -2.0 * std::numbers::pi * sync.freq_error_hz / grid_spec.sample_rate_hz(), 0.0);
        // Try both the locked candidate (win) and every other subframe candidate s with its own
        // DMRS set so (a,a)->(a,b) half-subframe crops lock onto the intact subframe cleanly.
        for (std::size_t step = 0; step < dmrs_sets.size(); ++step) {
            const std::size_t s = (step == 0) ? win : ((step <= win) ? (step - 1) : step);
            auto alt_cfg = evm_cfg;
            alt_cfg.dmrs_pilots = dmrs_sets[s];
            auto alt_evm = threegpp::evaluate_slot_annex_f(grid_spec, shifted, alt_cfg, fft);
            if (!alt_evm) continue;
            bool alt_c = false, alt_u = true;
            decode_pusch_payload_and_uci(*alt_evm, cfg, (cfg.subframe_idx + s) % 10u, alt_c, alt_u);
            if (alt_c) {
                sync.slot_start_sample = static_cast<std::size_t>(alt_s);
                sync.cfo_corrected_slot = std::move(shifted);
                evm = std::move(*alt_evm);
                crc_ok = alt_c;
                uci_ok = alt_u;
                return;
            }
        }
    }
}

Result<MeasurementResult> analyze_lte_pusch_native(std::span<const ComplexF> iq,
                                                   const CalibratedBurstMeta& meta,
                                                   const LteResolvedConfig& cfg,
                                                   dsp::IFftBackend& fft,
                                                   std::span<const ComplexF> native_iq,
                                                   double native_fs_hz) {
    const auto grid_spec =
        make_lte_slot_grid(cfg.bw, false, cfg.half_sc_shift, meta.sample_rate_hz);
    const std::size_t sc_start = 12 * cfg.rb_start, sc_count = 12 * cfg.rb_num;
    const std::size_t max_cands = std::max<std::size_t>(1, cfg.num_subframes);
    std::vector<std::vector<threegpp::DmrsSymbolPilot>> dmrs_sets(max_cands);
    std::vector<threegpp::SlotSyncCandidate> cands;
    cands.reserve(max_cands);
    for (std::size_t s = 0; s < max_cands; ++s) {
        auto dmrs = build_pusch_dmrs(cfg, (cfg.subframe_idx + s) % 10u);
        if (!dmrs) return std::unexpected(dmrs.error());
        dmrs_sets[s] = std::move(*dmrs);
        cands.push_back(threegpp::SlotSyncCandidate{s, 0, dmrs_sets[s]});
    }
    auto msync = threegpp::acquire_multi_slot_sync(iq, grid_spec, sc_start, sc_count, cands, 0.72, fft);
    if (!msync) return std::unexpected(msync.error());
    const std::size_t win = msync->best_slot_idx;

    threegpp::AnnexFEvmConfig evm_cfg{};
    evm_cfg.alloc_sc_start = sc_start;
    evm_cfg.alloc_sc_count = sc_count;
    evm_cfg.mod_scheme = cfg.mod;
    evm_cfg.transform_precoding = true;
    evm_cfg.enable_ptrs_cpe = false;
    evm_cfg.is_lte_window = true;
    evm_cfg.dmrs_pilots = dmrs_sets[win];
    evm_cfg.data_symbol_indices = {0, 1, 2, 4, 5, 6, 7, 8, 9, 11, 12, 13};
    auto evm = threegpp::evaluate_slot_annex_f(grid_spec, msync->sync.cfo_corrected_slot, evm_cfg, fft);
    if (!evm) return std::unexpected(evm.error());

    bool crc_ok = false, uci_ok = true;
    decode_pusch_payload_and_uci(*evm, cfg, (cfg.subframe_idx + win) % 10u, crc_ok, uci_ok);
    try_pusch_collisions_and_half_slip(iq, grid_spec, cfg, dmrs_sets, win, evm_cfg, msync->sync,
                                       *evm, crc_ok, uci_ok, fft);

    const bool has_native = !native_iq.empty() && std::isfinite(native_fs_hz) && native_fs_hz > 0.0;
    const auto spec_full = has_native ? native_iq : iq;
    const double spec_fs_hz = has_native ? native_fs_hz : grid_spec.sample_rate_hz();
    const auto active_iq = slice_scaled_active_subframe(
        spec_full, spec_fs_hz / grid_spec.sample_rate_hz(), msync->sync.slot_start_sample,
        threegpp::slot_total_samples(grid_spec, 0));
    const std::size_t psd_fft = std::clamp<std::size_t>(
        std::bit_ceil(static_cast<std::size_t>(std::max(4096.0, spec_fs_hz / 7500.0))), 4096, 32768);
    auto spec_tr = threegpp::build_burst_spectrum_trace(
        active_iq, meta.center_freq_hz, spec_fs_hz, fft, psd_fft);
    if (!spec_tr) return std::unexpected(spec_tr.error());
    const auto rf = evaluate_pusch_rf_metrics(spec_full, spec_fs_hz, active_iq, meta, cfg, evm->center_raw_grid, *spec_tr);
    return assemble_lte_pusch_result(meta, cfg, msync->sync, *evm, rf, std::move(*spec_tr), crc_ok, uci_ok);
}

Result<MeasurementResult> analyze_lte_pusch(std::span<const ComplexF> iq, const CalibratedBurstMeta& meta,
                                            const LteResolvedConfig& cfg, dsp::IFftBackend& fft) {
    return analyze_lte_pusch_native(iq, meta, cfg, fft, {}, 0.0);
}

} // namespace astrolabe::standards::lte
