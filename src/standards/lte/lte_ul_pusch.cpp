#include "lte_internal.hpp"

#include <astrolabe/dsp/simd_ops.hpp>
#include <astrolabe/standards/3gpp/annex_f_evm.hpp>
#include <astrolabe/standards/3gpp/crc_and_rm.hpp>
#include <astrolabe/standards/3gpp/sequences.hpp>

#include <algorithm>
#include <bit>
#include <cmath>
#include <numbers>

namespace astrolabe::standards::lte {

namespace {

std::uint32_t pusch_c_init(const LteResolvedConfig& cfg, std::size_t sf_idx) noexcept {
    return (static_cast<std::uint32_t>(cfg.rnti) << 14u) +
           (static_cast<std::uint32_t>(sf_idx % 10) << 9u) +
           static_cast<std::uint32_t>(cfg.cell_id);
}

Result<std::vector<threegpp::DmrsSymbolpilot>> build_pusch_dmrs(const LteResolvedConfig& cfg,
                                                                std::size_t sf_idx) {
    const std::size_t m_sc = 12 * cfg.rb_num;
    const std::size_t group_u = (cfg.cell_id + sf_idx) % 30;
    auto seq0 = threegpp::generate_low_papr_sequence(m_sc, group_u, 0, 0.0);
    if (!seq0) return std::unexpected(seq0.error());
    auto seq1 = threegpp::generate_low_papr_sequence(m_sc, group_u, 0, std::numbers::pi / 3.0);
    if (!seq1) return std::unexpected(seq1.error());

    return std::vector<threegpp::DmrsSymbolpilot>{
        threegpp::DmrsSymbolpilot{3, 0, 1, std::move(*seq0)},
        threegpp::DmrsSymbolpilot{10, 0, 1, std::move(*seq1)},
    };
}

std::vector<std::uint8_t> build_uci_info_bits(const LteResolvedConfig& cfg) {
    std::vector<std::uint8_t> uci(cfg.uci_bits, 0u);
    for (std::size_t i = 0; i < cfg.uci_bits; ++i) {
        uci[i] = (i < 32) ? static_cast<std::uint8_t>((cfg.uci_payload >> i) & 1u)
                          : static_cast<std::uint8_t>((i + 1) & 1u);
    }
    return uci;
}

Result<std::vector<std::uint8_t>> build_pusch_mux_bits(const LteResolvedConfig& cfg,
                                                       std::size_t sf_idx) {
    const std::size_t m_sc = 12 * cfg.rb_num;
    const std::size_t qm = threegpp::bits_per_symbol(cfg.mod);
    const std::size_t uci_syms = cfg.pusch_mux_uci ? std::min<std::size_t>(24, m_sc / 2) : 0;
    const std::size_t total_data_syms = 12 * m_sc;
    const std::size_t ulsch_syms = total_data_syms - uci_syms;

    const auto tb_bits =
        threegpp::generate_gold_bits(0xA500u + static_cast<std::uint32_t>(sf_idx), cfg.tbs_bits);
    auto coded_ulsch = lte_turbo_encode_tb(tb_bits, ulsch_syms * qm, 0);
    if (!coded_ulsch) return std::unexpected(coded_ulsch.error());

    std::vector<std::uint8_t> mux_bits;
    mux_bits.reserve(total_data_syms * qm);
    const std::size_t sym2_bit_pos = 2 * m_sc * qm;
    mux_bits.insert(mux_bits.end(), coded_ulsch->begin(),
                    coded_ulsch->begin() + static_cast<std::ptrdiff_t>(sym2_bit_pos));
    if (uci_syms > 0) {
        const auto uci_info = build_uci_info_bits(cfg);
        auto uci_coded =
            (uci_info.size() <= 11)
                ? threegpp::encode_small_uci_bits(uci_info, uci_syms * qm)
                : lte_tbcc_encode_ratematch(
                      threegpp::append_crc_bits(uci_info, threegpp::CrcType::Crc8), uci_syms * qm);
        if (!uci_coded) return std::unexpected(uci_coded.error());
        mux_bits.insert(mux_bits.end(), uci_coded->begin(), uci_coded->end());
    }
    mux_bits.insert(mux_bits.end(),
                    coded_ulsch->begin() + static_cast<std::ptrdiff_t>(sym2_bit_pos),
                    coded_ulsch->end());
    return threegpp::scramble_bits_gold(mux_bits, pusch_c_init(cfg, sf_idx));
}

Result<std::vector<ComplexF>> synthesize_pusch_subframe(const threegpp::SlotGridSpec& grid_spec,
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

void decode_pusch_payload_and_uci(const threegpp::AnnexFEvmResult& evm,
                                  const LteResolvedConfig& cfg,
                                  std::size_t sf_idx,
                                  bool& crc_ok,
                                  bool& uci_ok) {
    const std::size_t m_sc = 12 * cfg.rb_num;
    const std::size_t qm = threegpp::bits_per_symbol(cfg.mod);
    const std::size_t uci_syms = cfg.pusch_mux_uci ? std::min<std::size_t>(24, m_sc / 2) : 0;
    const auto raw_llrs =
        threegpp::demodulate_3gpp_llrs(evm.equalized_data_symbols, cfg.mod, evm.post_eq_noise_var);
    const auto descr = threegpp::descramble_llrs_gold(raw_llrs, pusch_c_init(cfg, sf_idx));

    const std::size_t split = std::min(2 * m_sc * qm, descr.size());
    const std::size_t uci_bit_len = uci_syms * qm;
    std::vector<float> ulsch_llrs(descr.begin(), descr.begin() + static_cast<std::ptrdiff_t>(split));
    if (split + uci_bit_len < descr.size()) {
        ulsch_llrs.insert(ulsch_llrs.end(),
                          descr.begin() + static_cast<std::ptrdiff_t>(split + uci_bit_len),
                          descr.end());
    }

    auto dec_tb = lte_turbo_decode_tb(ulsch_llrs, cfg.tbs_bits, 0, 6);
    crc_ok = dec_tb.has_value() && dec_tb->crc_pass;
    uci_ok = true;
    if (uci_syms > 0 && split + uci_bit_len <= descr.size()) {
        const auto uci_span = std::span<const float>(descr.data() + split, uci_bit_len);
        const auto expected_uci = build_uci_info_bits(cfg);
        if (cfg.uci_bits <= 11) {
            auto udec = threegpp::decode_small_uci_llrs(uci_span, cfg.uci_bits);
            uci_ok = udec.has_value() && (*udec == expected_uci);
        } else {
            auto udec = lte_tbcc_deratematch_decode(uci_span, cfg.uci_bits + 8);
            uci_ok = udec.has_value() && threegpp::verify_crc_bits(*udec, threegpp::CrcType::Crc8);
        }
    }
}

void finalize_unit_rms_waveform(IdealBasebandWaveform& wf, double idle_us) {
    wf.packet_samples = wf.samples.size();
    const auto st = dsp::compute_power_stats_mw(wf.samples);
    const float inv_rms =
        (st.mean_mw > 1e-20) ? static_cast<float>(1.0 / std::sqrt(st.mean_mw)) : 1.0f;
    for (auto& s : wf.samples) s *= inv_rms;
    const auto nst = dsp::compute_power_stats_mw(wf.samples);
    wf.papr_db = 10.0 * std::log10(std::max(1.0, nst.peak_mw / std::max(1e-12, nst.mean_mw)));
    wf.idle_samples =
        static_cast<std::size_t>(std::round(std::max(0.0, idle_us) * 1e-6 * wf.sample_rate_hz));
    if (wf.idle_samples > 0) {
        wf.samples.insert(wf.samples.end(), wf.idle_samples, ComplexF{0.0f, 0.0f});
    }
}

MeasurementResult build_lte_pusch_result(std::span<const ComplexF> spec_iq,
                                         double spec_fs_hz,
                                         std::span<const ComplexF> active_iq,
                                         const CalibratedBurstMeta& meta,
                                         const LteResolvedConfig& cfg,
                                         const threegpp::SlotSyncResult& sync,
                                         threegpp::AnnexFEvmResult& evm,
                                         SpectrumTrace&& spec_tr,
                                         bool crc_ok,
                                         bool uci_ok) {
    const auto pwr = dsp::compute_power_stats_mw(active_iq);
    const double p_rms_dbm = 10.0 * std::log10(std::max(1e-20, pwr.mean_mw));
    const double p_peak_dbm = 10.0 * std::log10(std::max(1e-20, pwr.peak_mw));
    const double obw_hz =
        threegpp::compute_obw_99_hz(spec_tr, meta.center_freq_hz, 0.55 * cfg.bw.bw_hz());
    const auto aclr =
        threegpp::evaluate_3gpp_aclr(spec_tr, meta.center_freq_hz, build_lte_aclr_spec(cfg.bw));
    const auto sem_segs = build_lte_sem_segments(cfg.bw.bw_mhz);
    auto sem =
        threegpp::evaluate_3gpp_sem(spec_tr, meta.center_freq_hz, cfg.bw.bw_hz(), sem_segs);
    if (sem.evaluated_points == 0) {
        sem.pass = false;
        sem.worst_margin_db = -999.0;
    }
    const auto inband =
        threegpp::evaluate_inband_emissions(evm.center_raw_grid, cfg.rb_start, cfg.rb_num);
    const auto tdd_mask =
        threegpp::evaluate_tdd_on_off_mask(spec_iq, spec_fs_hz, -50.0);

    const double evm_lim = cfg.evm_limit_pct.value_or(lte_normative_evm_limit_pct(cfg.mod));
    const bool aclr_pass = !aclr.available || (aclr.worst_adj_dbc <= cfg.aclr_limit_dbc.value_or(-30.0));
    const bool ferr_pass = !cfg.freq_err_limit_ppm.has_value() || !(meta.center_freq_hz > 0.0) ||
                           (std::isfinite(sync.freq_error_hz) &&
                            std::abs(sync.freq_error_hz) <=
                                meta.center_freq_hz * (*cfg.freq_err_limit_ppm) * 1e-6 + 15.0);
    const bool oob_pass = cfg.skip_single_cc_oob || (sem.pass && aclr_pass);

    MeasurementResult res;
    res.standard = "LTE_PUSCH";
    res.pass = std::isfinite(evm.evm_annex_f_rms_pct) && std::isfinite(sync.freq_error_hz) &&
               (evm.evm_annex_f_rms_pct <= evm_lim) && crc_ok && uci_ok && oob_pass &&
               inband.pass && tdd_mask.pass && ferr_pass;
    res.center_freq_hz = meta.center_freq_hz;
    res.calibration_version = meta.calibration_version;
    res.applied_fixture_loss_db = meta.applied_fixture_loss_db;
    res.hw_gain_db = meta.hw_gain_db;
    spec_tr.mask_segments = threegpp::build_3gpp_sem_mask_overlay(
        spec_tr, meta.center_freq_hz, cfg.bw.bw_hz(), sem.reference_power_dbm, sem_segs);
    res.spectrum = std::move(spec_tr);
    res.constellation = std::move(evm.equalized_data_symbols);
    res.rb_profile =
        threegpp::build_rb_power_profile(evm.center_raw_grid, cfg.rb_start, cfg.rb_num, 15.0);
    res.metrics = {
        MetricEntry{"POWER_RMS", p_rms_dbm, "dBm"},
        MetricEntry{"EVM_RMS_PCT", evm.evm_annex_f_rms_pct, "%"},
        MetricEntry{"EVM_RMS_DB", evm.evm_rms_db, "dB"},
        MetricEntry{"EVM_PEAK_DB", evm.evm_peak_db, "dB"},
        MetricEntry{"EVM_LOW_WIN_PCT", evm.evm_low_rms_pct, "%"},
        MetricEntry{"EVM_HIGH_WIN_PCT", evm.evm_high_rms_pct, "%"},
        MetricEntry{"DMRS_EVM_RMS_PCT", evm.dmrs_evm_rms_pct, "%"},
        MetricEntry{"POWER_PEAK", p_peak_dbm, "dBm"},
        MetricEntry{"PAPR", p_peak_dbm - p_rms_dbm, "dB"},
        MetricEntry{"FREQ_ERROR", sync.freq_error_hz, "Hz"},
        MetricEntry{"IQ_OFFSET_DBC", evm.iq_origin_offset_dbc, "dBc"},
        MetricEntry{"OBW_HZ", obw_hz, "Hz"},
        MetricEntry{"INBAND_MARGIN_DB", inband.worst_margin_db, "dB"},
        MetricEntry{"ACP_ADJ1", aclr.adj_lower_dbc, "dBc"},
        MetricEntry{"ACP_ADJ2", aclr.adj_upper_dbc, "dBc"},
        MetricEntry{"ACLR_UTRA1_LOWER_DBC", aclr.utra1_lower_dbc, "dBc"},
        MetricEntry{"ACLR_UTRA1_UPPER_DBC", aclr.utra1_upper_dbc, "dBc"},
        MetricEntry{"MASK_PASS", sem.pass ? 1.0 : 0.0, ""},
        MetricEntry{"MASK_MARGIN", sem.worst_margin_db, "dB"},
        MetricEntry{"OFF_POWER_DBM", tdd_mask.off_power_dbm, "dBm"},
        MetricEntry{"ON_OFF_MASK_PASS", tdd_mask.pass ? 1.0 : 0.0, ""},
        MetricEntry{"CRC_PASS", crc_ok ? 1.0 : 0.0, ""},
        MetricEntry{"UCI_PASS", uci_ok ? 1.0 : 0.0, ""},
        MetricEntry{"BLER_PCT", crc_ok ? 0.0 : 100.0, "%"},
        MetricEntry{"ACLR_LIMIT_DBC", cfg.aclr_limit_dbc.value_or(-30.0), "dBc"},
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
    finalize_unit_rms_waveform(wf, cfg.idle_us);
    return wf;
}

Result<MeasurementResult> analyze_lte_pusch_native(std::span<const ComplexF> iq,
                                                   const CalibratedBurstMeta& meta,
                                                   const LteResolvedConfig& cfg,
                                                   dsp::IFftBackend& fft,
                                                   std::span<const ComplexF> native_iq,
                                                   double native_fs_hz) {
    const auto grid_spec =
        make_lte_slot_grid(cfg.bw, false, cfg.half_sc_shift, meta.sample_rate_hz);
    auto dmrs0 = build_pusch_dmrs(cfg, cfg.subframe_idx);
    if (!dmrs0) return std::unexpected(dmrs0.error());

    const std::size_t sc_start = 12 * cfg.rb_start;
    const std::size_t sc_count = 12 * cfg.rb_num;
    auto sync = threegpp::acquire_slot_sync(iq, grid_spec, 0, sc_start, sc_count, *dmrs0, fft);
    if (!sync) return std::unexpected(sync.error());

    threegpp::AnnexFEvmConfig evm_cfg;
    evm_cfg.slot_in_subframe = 0;
    evm_cfg.alloc_sc_start = sc_start;
    evm_cfg.alloc_sc_count = sc_count;
    evm_cfg.mod_scheme = cfg.mod;
    evm_cfg.transform_precoding = true;
    evm_cfg.dmrs_pilots = *dmrs0;
    evm_cfg.data_symbol_indices = {0, 1, 2, 4, 5, 6, 7, 8, 9, 11, 12, 13};

    auto evm = threegpp::evaluate_slot_annex_f(grid_spec, sync->cfo_corrected_slot, evm_cfg, fft);
    if (!evm) return std::unexpected(evm.error());

    bool crc_ok = false, uci_ok = true;
    decode_pusch_payload_and_uci(*evm, cfg, cfg.subframe_idx, crc_ok, uci_ok);

    const bool has_native = !native_iq.empty() && std::isfinite(native_fs_hz) && native_fs_hz > 0.0;
    const auto spec_full = has_native ? native_iq : iq;
    const double spec_fs = has_native ? native_fs_hz : grid_spec.sample_rate_hz();
    const double fs_ratio = spec_fs / grid_spec.sample_rate_hz();
    const std::size_t act_s = std::min(
        spec_full.size() - 1,
        static_cast<std::size_t>(std::round(static_cast<double>(sync->active_burst_start) * fs_ratio)));
    const std::size_t act_l = std::clamp<std::size_t>(
        static_cast<std::size_t>(std::round(static_cast<double>(sync->active_burst_len) * fs_ratio)),
        1, spec_full.size() - act_s);
    const auto active_iq = spec_full.subspan(act_s, act_l);
    const std::size_t psd_fft = std::clamp<std::size_t>(
        std::bit_ceil(static_cast<std::size_t>(std::max(4096.0, spec_fs / 7500.0))), 4096, 16384);
    auto spec_tr = threegpp::build_burst_spectrum_trace(
        active_iq, meta.center_freq_hz, spec_fs, fft, psd_fft);
    if (!spec_tr) return std::unexpected(spec_tr.error());

    return build_lte_pusch_result(spec_full, spec_fs, active_iq, meta, cfg, *sync, *evm,
                                  std::move(*spec_tr), crc_ok, uci_ok);
}

Result<MeasurementResult> analyze_lte_pusch(std::span<const ComplexF> iq,
                                            const CalibratedBurstMeta& meta,
                                            const LteResolvedConfig& cfg,
                                            dsp::IFftBackend& fft) {
    return analyze_lte_pusch_native(iq, meta, cfg, fft, {}, 0.0);
}

} // namespace astrolabe::standards::lte
