#include "nr_internal.hpp"

#include <astrolabe/dsp/simd_ops.hpp>
#include <astrolabe/standards/3gpp/annex_f_evm.hpp>
#include <astrolabe/standards/3gpp/sequences.hpp>

#include <algorithm>
#include <bit>
#include <cmath>
#include <numbers>

namespace astrolabe::standards::nr {

namespace {

std::uint32_t nr_pusch_c_init(const NrResolvedConfig& cfg, std::size_t slot_idx) noexcept {
    return (static_cast<std::uint32_t>(cfg.rnti) << 15u) +
           (static_cast<std::uint32_t>(slot_idx & 0x1Fu) << 10u) +
           static_cast<std::uint32_t>(cfg.cell_id);
}

std::vector<std::size_t> pusch_dmrs_symbol_positions(const NrResolvedConfig& cfg) {
    const std::size_t l0 = (cfg.dmrs_mapping_type == 'B') ? 0 : 2;
    return cfg.dual_dmrs ? std::vector<std::size_t>{l0, 11} : std::vector<std::size_t>{l0};
}

Result<std::vector<threegpp::DmrsSymbolpilot>> build_nr_pusch_dmrs(const NrResolvedConfig& cfg,
                                                                   std::size_t slot_idx) {
    const std::size_t m_sc = 12 * cfg.rb_num;
    const auto dmrs_syms = pusch_dmrs_symbol_positions(cfg);
    std::vector<threegpp::DmrsSymbolpilot> out;
    out.reserve(dmrs_syms.size());

    for (std::size_t l : dmrs_syms) {
        if (cfg.transform_precoding) {
            const double alpha = (l >= 7) ? (std::numbers::pi / 3.0) : 0.0;
            auto seq = threegpp::generate_low_papr_sequence(
                m_sc, (cfg.cell_id + slot_idx) % 30, 0, alpha);
            if (!seq) return std::unexpected(seq.error());
            out.push_back(threegpp::DmrsSymbolpilot{l, 0, 1, std::move(*seq)});
            continue;
        }
        const std::uint32_t c_init =
            ((1u << 17u) * static_cast<std::uint32_t>(14 * slot_idx + l + 1) *
                 static_cast<std::uint32_t>(2 * cfg.cell_id + 1) +
             static_cast<std::uint32_t>(2 * cfg.cell_id)) &
            0x7FFFFFFFu;
        out.push_back(threegpp::DmrsSymbolpilot{l, 0, 2, threegpp::generate_gold_qpsk(c_init, m_sc / 2)});
    }
    return out;
}

std::vector<std::uint8_t> build_nr_uci_bits(const NrResolvedConfig& cfg) {
    std::vector<std::uint8_t> bits(cfg.uci_bits, 0u);
    for (std::size_t i = 0; i < cfg.uci_bits; ++i) {
        bits[i] = (i < 32) ? static_cast<std::uint8_t>((cfg.uci_payload >> i) & 1u)
                           : static_cast<std::uint8_t>((i + 1) & 1u);
    }
    return bits;
}

Result<std::vector<std::uint8_t>> build_nr_pusch_coded_bits(const NrResolvedConfig& cfg,
                                                            std::size_t num_data_syms,
                                                            std::size_t slot_idx) {
    const std::size_t m_sc = 12 * cfg.rb_num;
    const std::size_t qm = threegpp::bits_per_symbol(cfg.mod);
    const std::size_t total_data_syms = num_data_syms * m_sc;
    const std::size_t uci_syms = cfg.pusch_mux_uci ? std::min<std::size_t>(36, m_sc / 2) : 0;
    const std::size_t ulsch_syms = total_data_syms - uci_syms;
    const double nom_rate =
        static_cast<double>(cfg.tbs_bits) / static_cast<double>(std::max<std::size_t>(1, ulsch_syms * qm));

    const auto tb_bits =
        threegpp::generate_gold_bits(0x5000u + static_cast<std::uint32_t>(slot_idx), cfg.tbs_bits);
    auto coded_ulsch = nr_ldpc_encode_tb(tb_bits, ulsch_syms * qm, nom_rate, 0);
    if (!coded_ulsch) return std::unexpected(coded_ulsch.error());

    std::vector<std::uint8_t> mux_bits;
    mux_bits.reserve(total_data_syms * qm);
    if (uci_syms > 0) {
        const auto uci_info = build_nr_uci_bits(cfg);
        const auto ct = (uci_info.size() >= 20) ? threegpp::CrcType::Crc11 : threegpp::CrcType::Crc6;
        auto uci_coded = (uci_info.size() <= 11)
                             ? threegpp::encode_small_uci_bits(uci_info, uci_syms * qm)
                             : nr_polar_encode_with_crc(uci_info, ct, uci_syms * qm);
        if (!uci_coded) return std::unexpected(uci_coded.error());
        mux_bits.insert(mux_bits.end(), uci_coded->begin(), uci_coded->end());
    }
    mux_bits.insert(mux_bits.end(), coded_ulsch->begin(), coded_ulsch->end());
    return threegpp::scramble_bits_gold(mux_bits, nr_pusch_c_init(cfg, slot_idx));
}

Result<std::vector<ComplexF>> synthesize_nr_pusch_slot(const threegpp::SlotGridSpec& grid_spec,
                                                       const NrResolvedConfig& cfg,
                                                       std::size_t slot_idx,
                                                       dsp::IFftBackend& fft) {
    const std::size_t m_sc = 12 * cfg.rb_num;
    const std::size_t sc_start = 12 * cfg.rb_start;
    auto dmrs = build_nr_pusch_dmrs(cfg, slot_idx);
    if (!dmrs) return std::unexpected(dmrs.error());

    std::vector<std::size_t> data_syms;
    for (std::size_t l = 0; l < 14; ++l) {
        const bool is_dmrs = std::any_of(dmrs->begin(), dmrs->end(),
                                         [l](const auto& p) { return p.symbol_idx == l; });
        if (!is_dmrs) data_syms.push_back(l);
    }

    auto scr_bits = build_nr_pusch_coded_bits(cfg, data_syms.size(), slot_idx);
    if (!scr_bits) return std::unexpected(scr_bits.error());
    auto mod_syms = threegpp::modulate_3gpp_bits(*scr_bits, cfg.mod);
    if (!mod_syms) return std::unexpected(mod_syms.error());

    threegpp::ResourceGrid grid(14, grid_spec.total_sc());
    for (const auto& p : *dmrs) {
        auto row = grid.symbol_row(p.symbol_idx);
        const float boost = (p.sc_stride == 2) ? 1.41421356f : 1.0f;
        for (std::size_t m = 0; m < p.ref_symbols.size(); ++m) {
            row[sc_start + p.sc_offset + m * p.sc_stride] = p.ref_symbols[m] * boost;
        }
    }

    std::size_t off = 0;
    for (std::size_t l : data_syms) {
        auto row = grid.symbol_row(l);
        const auto sym_slice = std::span<const ComplexF>(mod_syms->data() + off, m_sc);
        if (cfg.transform_precoding) {
            auto prec = threegpp::transform_precode(sym_slice, fft);
            if (!prec) return std::unexpected(prec.error());
            std::copy(prec->begin(), prec->end(), row.begin() + static_cast<std::ptrdiff_t>(sc_start));
        } else {
            std::copy(sym_slice.begin(), sym_slice.end(), row.begin() + static_cast<std::ptrdiff_t>(sc_start));
        }
        off += m_sc;
    }
    return threegpp::modulate_slot_grid(grid_spec, grid, slot_idx, fft);
}

void decode_nr_pusch_bits(const threegpp::AnnexFEvmResult& evm,
                          const NrResolvedConfig& cfg,
                          std::size_t slot_idx,
                          bool& crc_ok,
                          bool& uci_ok) {
    const std::size_t m_sc = 12 * cfg.rb_num;
    const std::size_t qm = threegpp::bits_per_symbol(cfg.mod);
    const std::size_t uci_syms = cfg.pusch_mux_uci ? std::min<std::size_t>(36, m_sc / 2) : 0;
    const std::size_t uci_bit_len = uci_syms * qm;

    const auto raw_llrs =
        threegpp::demodulate_3gpp_llrs(evm.equalized_data_symbols, cfg.mod, evm.post_eq_noise_var);
    const auto descr = threegpp::descramble_llrs_gold(raw_llrs, nr_pusch_c_init(cfg, slot_idx));
    if (descr.size() <= uci_bit_len) {
        crc_ok = false;
        uci_ok = false;
        return;
    }

    uci_ok = true;
    if (uci_bit_len > 0) {
        const auto uci_span = std::span<const float>(descr.data(), uci_bit_len);
        const auto expected_uci = build_nr_uci_bits(cfg);
        if (cfg.uci_bits <= 11) {
            auto udec = threegpp::decode_small_uci_llrs(uci_span, cfg.uci_bits);
            uci_ok = udec.has_value() && (*udec == expected_uci);
        } else {
            const auto ct =
                (cfg.uci_bits >= 20) ? threegpp::CrcType::Crc11 : threegpp::CrcType::Crc6;
            auto pdec = nr_polar_decode_with_crc(uci_span, cfg.uci_bits, ct);
            uci_ok = pdec.has_value() && pdec->crc_pass;
        }
    }

    const auto ulsch_span =
        std::span<const float>(descr.data() + uci_bit_len, descr.size() - uci_bit_len);
    const double nom_rate =
        static_cast<double>(cfg.tbs_bits) / static_cast<double>(std::max<std::size_t>(1, ulsch_span.size()));
    auto ldec = nr_ldpc_decode_tb(ulsch_span, cfg.tbs_bits, nom_rate, 0, 12);
    crc_ok = ldec.has_value() && ldec->crc_pass;
}

MeasurementResult build_nr_pusch_result(std::span<const ComplexF> spec_iq,
                                        double spec_fs_hz,
                                        std::span<const ComplexF> active_iq,
                                        const CalibratedBurstMeta& meta,
                                        const NrResolvedConfig& cfg,
                                        const threegpp::SlotSyncResult& sync,
                                        threegpp::AnnexFEvmResult& evm,
                                        SpectrumTrace&& spec_tr,
                                        bool crc_ok,
                                        bool uci_ok) {
    const auto pwr = dsp::compute_power_stats_mw(active_iq);
    const double p_rms_dbm = 10.0 * std::log10(std::max(1e-20, pwr.mean_mw));
    const double p_peak_dbm = 10.0 * std::log10(std::max(1e-20, pwr.peak_mw));
    const double obw_hz =
        threegpp::compute_obw_99_hz(spec_tr, meta.center_freq_hz, 0.55 * cfg.grid.bw_hz());
    const auto aclr =
        threegpp::evaluate_3gpp_aclr(spec_tr, meta.center_freq_hz, build_nr_aclr_spec(cfg.grid));
    const auto sem_segs = build_nr_fr1_sem_segments(static_cast<double>(cfg.grid.bw_mhz));
    auto sem =
        threegpp::evaluate_3gpp_sem(spec_tr, meta.center_freq_hz, cfg.grid.bw_hz(), sem_segs);
    if (sem.evaluated_points == 0) {
        sem.pass = false;
        sem.worst_margin_db = -999.0;
    }
    const auto inband =
        threegpp::evaluate_inband_emissions(evm.center_raw_grid, cfg.rb_start, cfg.rb_num);
    const auto tdd_mask =
        threegpp::evaluate_tdd_on_off_mask(spec_iq, spec_fs_hz, -50.0);

    const double evm_lim = cfg.evm_limit_pct.value_or(nr_normative_evm_limit_pct(cfg.mod));
    const double aclr_lim = cfg.aclr_limit_dbc.value_or(
        cfg.power_class == NrPowerClass::Pc2_26dBm ? -31.0 : -30.0);
    const bool aclr_pass = !aclr.available || (aclr.worst_adj_dbc <= aclr_lim);
    const bool ferr_pass = !cfg.freq_err_limit_ppm.has_value() || !(meta.center_freq_hz > 0.0) ||
                           (std::isfinite(sync.freq_error_hz) &&
                            std::abs(sync.freq_error_hz) <=
                                meta.center_freq_hz * (*cfg.freq_err_limit_ppm) * 1e-6 + 15.0);
    const bool oob_pass = cfg.skip_single_cc_oob || (sem.pass && aclr_pass);

    MeasurementResult res;
    res.standard = cfg.transform_precoding ? "NR5G_PUSCH_DFTS" : "NR5G_PUSCH_CPOFDM";
    res.pass = std::isfinite(evm.evm_annex_f_rms_pct) && std::isfinite(sync.freq_error_hz) &&
               (evm.evm_annex_f_rms_pct <= evm_lim) && crc_ok && uci_ok && oob_pass &&
               inband.pass && tdd_mask.pass && ferr_pass;
    res.center_freq_hz = meta.center_freq_hz;
    res.calibration_version = meta.calibration_version;
    res.applied_fixture_loss_db = meta.applied_fixture_loss_db;
    res.hw_gain_db = meta.hw_gain_db;
    spec_tr.mask_segments = threegpp::build_3gpp_sem_mask_overlay(
        spec_tr, meta.center_freq_hz, cfg.grid.bw_hz(), sem.reference_power_dbm, sem_segs);
    res.spectrum = std::move(spec_tr);
    res.constellation = std::move(evm.equalized_data_symbols);
    res.rb_profile = threegpp::build_rb_power_profile(
        evm.center_raw_grid, cfg.rb_start, cfg.rb_num, static_cast<double>(cfg.grid.scs_khz));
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
        MetricEntry{"ACLR_LIMIT_DBC", aclr_lim, "dBc"},
    };
    return res;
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
    wf.packet_samples = wf.samples.size();
    const auto st = dsp::compute_power_stats_mw(wf.samples);
    const float inv_rms =
        (st.mean_mw > 1e-20) ? static_cast<float>(1.0 / std::sqrt(st.mean_mw)) : 1.0f;
    for (auto& x : wf.samples) x *= inv_rms;
    const auto nst = dsp::compute_power_stats_mw(wf.samples);
    wf.papr_db = 10.0 * std::log10(std::max(1.0, nst.peak_mw / std::max(1e-12, nst.mean_mw)));
    wf.idle_samples =
        static_cast<std::size_t>(std::round(std::max(0.0, cfg.idle_us) * 1e-6 * wf.sample_rate_hz));
    if (wf.idle_samples > 0) wf.samples.insert(wf.samples.end(), wf.idle_samples, {0.0f, 0.0f});
    return wf;
}

Result<MeasurementResult> analyze_nr_pusch_native(std::span<const ComplexF> iq,
                                                  const CalibratedBurstMeta& meta,
                                                  const NrResolvedConfig& cfg,
                                                  dsp::IFftBackend& fft,
                                                  std::span<const ComplexF> native_iq,
                                                  double native_fs_hz) {
    const auto grid_spec = make_nr_slot_grid(cfg.grid, meta.sample_rate_hz);
    auto dmrs = build_nr_pusch_dmrs(cfg, cfg.slot_idx);
    if (!dmrs) return std::unexpected(dmrs.error());
    if (!cfg.transform_precoding) {
        for (auto& p : *dmrs) {
            for (auto& s : p.ref_symbols) s *= 1.41421356f;
        }
    }

    const std::size_t sc_start = 12 * cfg.rb_start;
    const std::size_t sc_count = 12 * cfg.rb_num;
    auto sync =
        threegpp::acquire_slot_sync(iq, grid_spec, cfg.slot_idx, sc_start, sc_count, *dmrs, fft);
    if (!sync) return std::unexpected(sync.error());

    threegpp::AnnexFEvmConfig evm_cfg;
    evm_cfg.slot_in_subframe = cfg.slot_idx;
    evm_cfg.alloc_sc_start = sc_start;
    evm_cfg.alloc_sc_count = sc_count;
    evm_cfg.mod_scheme = cfg.mod;
    evm_cfg.transform_precoding = cfg.transform_precoding;
    evm_cfg.dmrs_pilots = *dmrs;
    for (std::size_t l = 0; l < 14; ++l) {
        const bool is_dmrs = std::any_of(dmrs->begin(), dmrs->end(),
                                         [l](const auto& p) { return p.symbol_idx == l; });
        if (!is_dmrs) evm_cfg.data_symbol_indices.push_back(l);
    }

    auto evm = threegpp::evaluate_slot_annex_f(grid_spec, sync->cfo_corrected_slot, evm_cfg, fft);
    if (!evm) return std::unexpected(evm.error());

    bool crc_ok = false, uci_ok = true;
    decode_nr_pusch_bits(*evm, cfg, cfg.slot_idx, crc_ok, uci_ok);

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

    return build_nr_pusch_result(spec_full, spec_fs, active_iq, meta, cfg, *sync, *evm,
                                 std::move(*spec_tr), crc_ok, uci_ok);
}

Result<MeasurementResult> analyze_nr_pusch(std::span<const ComplexF> iq,
                                           const CalibratedBurstMeta& meta,
                                           const NrResolvedConfig& cfg,
                                           dsp::IFftBackend& fft) {
    return analyze_nr_pusch_native(iq, meta, cfg, fft, {}, 0.0);
}

} // namespace astrolabe::standards::nr
