#include "lte_internal.hpp"

#include <astrolabe/core/string_utils.hpp>
#include <astrolabe/dsp/fft.hpp>
#include <astrolabe/dsp/rational_resampler.hpp>
#include <astrolabe/dsp/simd_ops.hpp>
#include <astrolabe/plugin/scpi_param_rule.hpp>
#include <astrolabe/standards/3gpp/ca_combiner.hpp>
#include <astrolabe/standards/3gpp/param_merge.hpp>
#include <astrolabe/standards/lte/lte_module.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <memory>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace astrolabe::standards {

namespace {

using namespace lte;

struct LteUlDispatchRow {
    LteUlChannel ch;
    Result<MeasurementResult> (*analyze)(std::span<const ComplexF>,
                                         const CalibratedBurstMeta&,
                                         const LteResolvedConfig&,
                                         dsp::IFftBackend&);
    Result<IdealBasebandWaveform> (*generate)(const LteResolvedConfig&, dsp::IFftBackend&);
};

constexpr std::array<LteUlDispatchRow, 4> kLteUlTable{{
    {LteUlChannel::Pusch, &analyze_lte_pusch, &generate_lte_pusch},
    {LteUlChannel::Pucch, &analyze_lte_pucch, &generate_lte_pucch},
    {LteUlChannel::Prach, &analyze_lte_prach, &generate_lte_prach},
    {LteUlChannel::Srs, &analyze_lte_srs, &generate_lte_srs},
}};

constexpr auto kLteScpiRules = std::to_array<ScpiParamRule>({
    {"PRESet", "preset", "", "NONE", "", ScpiParamArity::Single},
    {"DUPLex", "duplex", "", "FDD", "", ScpiParamArity::Single},
    {"DIRection", "dir", "", "UL", "", ScpiParamArity::Single},
    {"BANDwidth", "bw", "", "20", "", ScpiParamArity::Single},
    {"BW", "bw", "", "20", "", ScpiParamArity::Single},
    {"CHANnel", "ch", "", "PUSCH", "", ScpiParamArity::Single},
    {"CELLid", "cell_id", "", "0", "", ScpiParamArity::Single},
    {"RNTI", "rnti", "", "61", "", ScpiParamArity::Single},
    {"SUBFrame", "subframe_idx", "", "2", "", ScpiParamArity::Single},
    {"SUBFrames", "subframes", "", "1", "", ScpiParamArity::Single},
    {"POWer:CLASs", "pc", "", "PC3", "", ScpiParamArity::Single},
    {"CA", "ca", "", "1CC", "", ScpiParamArity::Single},
    {"CA:STATe", "ca", "", "1CC", "", ScpiParamArity::Single},
    {"PUSCh:RB", "rb_start", "rb_num", "0", "100", ScpiParamArity::PairCsv, "ch", "PUSCH"},
    {"PUSCh:MODulation", "mod", "", "64QAM", "", ScpiParamArity::Single, "ch", "PUSCH"},
    {"PUSCh:MCS", "mcs", "", "16", "", ScpiParamArity::Single, "ch", "PUSCH"},
    {"PUCCh:FORMat", "pucch_fmt", "", "1A", "", ScpiParamArity::Single, "ch", "PUCCH"},
    {"PUCCh:BITS", "uci_bits", "", "4", "", ScpiParamArity::Single, "ch", "PUCCH"},
    {"PRACh:FORMat", "prach_fmt", "", "0", "", ScpiParamArity::Single, "ch", "PRACH"},
    {"PRACh:INDex", "prach_idx", "", "3", "", ScpiParamArity::Single, "ch", "PRACH"},
    {"PRACh:ROOT", "prach_root", "", "22", "", ScpiParamArity::Single, "ch", "PRACH"},
    {"PRACh:NCS", "prach_ncs", "", "13", "", ScpiParamArity::Single, "ch", "PRACH"},
    {"SRS:COMB", "srs_comb", "", "0", "", ScpiParamArity::Single, "ch", "SRS"},
    {"CC#:BANDwidth", "cc#.bw", "", "20", "", ScpiParamArity::Single},
    {"CC#:BW", "cc#.bw", "", "20", "", ScpiParamArity::Single},
    {"CC#:CHANnel", "cc#.ch", "", "PUSCH", "", ScpiParamArity::Single},
    {"CC#:CELLid", "cc#.cell_id", "", "0", "", ScpiParamArity::Single},
    {"CC#:RNTI", "cc#.rnti", "", "61", "", ScpiParamArity::Single},
    {"CC#:SUBFrame", "cc#.subframe_idx", "", "2", "", ScpiParamArity::Single},
    {"CC#:PUSCh:RB", "cc#.rb_start", "cc#.rb_num", "0", "100", ScpiParamArity::PairCsv, "cc#.ch", "PUSCH"},
    {"CC#:PUSCh:MODulation", "cc#.mod", "", "64QAM", "", ScpiParamArity::Single, "cc#.ch", "PUSCH"},
    {"CC#:PUSCh:MCS", "cc#.mcs", "", "16", "", ScpiParamArity::Single, "cc#.ch", "PUSCH"},
    {"CC#:PUCCh:FORMat", "cc#.pucch_fmt", "", "1A", "", ScpiParamArity::Single, "cc#.ch", "PUCCH"},
    {"CC#:PUCCh:BITS", "cc#.uci_bits", "", "4", "", ScpiParamArity::Single, "cc#.ch", "PUCCH"},
    {"CC#:PRACh:FORMat", "cc#.prach_fmt", "", "0", "", ScpiParamArity::Single, "cc#.ch", "PRACH"},
    {"CC#:PRACh:INDex", "cc#.prach_idx", "", "3", "", ScpiParamArity::Single, "cc#.ch", "PRACH"},
    {"CC#:PRACh:ROOT", "cc#.prach_root", "", "22", "", ScpiParamArity::Single, "cc#.ch", "PRACH"},
    {"CC#:PRACh:NCS", "cc#.prach_ncs", "", "13", "", ScpiParamArity::Single, "cc#.ch", "PRACH"},
    {"CC#:SRS:COMB", "cc#.srs_comb", "", "0", "", ScpiParamArity::Single, "cc#.ch", "SRS"},
});

[[nodiscard]] bool is_2cc_enabled(const ParameterMap& params) {
    if (auto it = params.find("ca"); it != params.end()) {
        const std::string u = to_upper(trim(it->second));
        return u == "2CC" || u == "ON" || u == "2" || u == "1" || u == "TRUE";
    }
    return false;
}

[[nodiscard]] Result<MeasurementResult> analyze_single_lte_cc(const CalibratedIqBurst& burst,
                                                              const LteResolvedConfig& cfg,
                                                              dsp::IFftBackend& fft) {
    auto raw_iq_res = threegpp::validate_3gpp_burst_iq(burst, "LTE");
    if (!raw_iq_res) return std::unexpected(raw_iq_res.error());
    if (cfg.dir == LteLinkDir::Downlink) {
        return make_error(ErrorCode::NotSupported,
                          "LTE Downlink presets/channels are for VSG TX or stitched SEM/ACLR; "
                          "VSA demodulates UL (PUSCH/PUCCH/PRACH/SRS)");
    }
    const auto raw_iq = *raw_iq_res;
    const double raw_fs_hz = burst.meta.sample_rate_hz;
    const auto grid = make_lte_slot_grid(cfg.bw, false, cfg.half_sc_shift, raw_fs_hz);
    const double target_fs_hz = grid.sample_rate_hz();
    std::vector<ComplexF> resampled_buf;
    std::span<const ComplexF> work_iq = raw_iq;
    CalibratedBurstMeta work_meta = burst.meta;

    if (!dsp::is_exact_sample_rate(raw_fs_hz, target_fs_hz, 2.0)) {
        auto r = dsp::resample_iq(work_iq, raw_fs_hz, target_fs_hz);
        if (!r) return std::unexpected(r.error());
        resampled_buf = std::move(*r);
        work_iq = resampled_buf;
        work_meta.sample_rate_hz = target_fs_hz;
    }

    if (cfg.ul_ch == LteUlChannel::Pusch) {
        return analyze_lte_pusch_native(work_iq, work_meta, cfg, fft, raw_iq, raw_fs_hz);
    }
    for (const auto& row : kLteUlTable) {
        if (row.ch == cfg.ul_ch) return row.analyze(work_iq, work_meta, cfg, fft);
    }
    return make_error(ErrorCode::NotSupported, "Unsupported LTE UL channel");
}

[[nodiscard]] Result<IdealBasebandWaveform> generate_single_lte_cc(const LteResolvedConfig& cfg,
                                                                   dsp::IFftBackend& fft) {
    if (cfg.dir == LteLinkDir::Downlink) return generate_lte_downlink(cfg, fft);
    for (const auto& row : kLteUlTable) {
        if (row.ch == cfg.ul_ch) return row.generate(cfg, fft);
    }
    return make_error(ErrorCode::NotSupported, "Unsupported LTE channel for generation");
}

[[nodiscard]] Result<MeasurementResult> analyze_lte_2cc(const CalibratedIqBurst& burst,
                                                        const ParameterMap& params,
                                                        dsp::IFftBackend& fft) {
    auto cfg0 = resolve_lte_config(params, "cc0.");
    if (!cfg0) return std::unexpected(cfg0.error());
    auto cfg1 = resolve_lte_config(params, "cc1.");
    if (!cfg1) return std::unexpected(cfg1.error());
    cfg0->skip_single_cc_oob = true;
    cfg1->skip_single_cc_oob = true;

    const double spacing_hz = threegpp::compute_lte_2cc_spacing_hz(cfg0->bw.bw_mhz, cfg1->bw.bw_mhz);
    const auto [off0_hz, off1_hz] =
        threegpp::compute_2cc_center_offsets_hz(cfg0->bw.bw_hz(), cfg1->bw.bw_hz(), spacing_hz);
    const double agg_bw_hz = spacing_hz + 0.5 * (cfg0->bw.bw_hz() + cfg1->bw.bw_hz());

    const double fs0_hz = make_lte_slot_grid(cfg0->bw, false, cfg0->half_sc_shift).sample_rate_hz();
    const double fs1_hz = make_lte_slot_grid(cfg1->bw, false, cfg1->half_sc_shift).sample_rate_hz();
    const double occ0_hz = cfg0->bw.occupied_bw_hz();
    const double occ1_hz = cfg1->bw.occupied_bw_hz();
    auto sub0 = threegpp::extract_cc_subburst(
        burst, off0_hz, fs0_hz, cfg0->bw.bw_hz(), occ0_hz, spacing_hz - 0.5 * occ1_hz);
    if (!sub0) return std::unexpected(sub0.error());
    auto sub1 = threegpp::extract_cc_subburst(
        burst, off1_hz, fs1_hz, cfg1->bw.bw_hz(), occ1_hz, spacing_hz - 0.5 * occ0_hz);
    if (!sub1) return std::unexpected(sub1.error());

    auto res0 = analyze_single_lte_cc(*sub0, *cfg0, fft);
    if (!res0) return std::unexpected(res0.error());
    auto res1 = analyze_single_lte_cc(*sub1, *cfg1, fft);
    if (!res1) return std::unexpected(res1.error());
    const auto segs = build_lte_sem_segments(agg_bw_hz / 1e6);
    const double norm_aclr_dbc = std::min(lte_normative_aclr_limit_dbc(cfg0->power_class),
                                          lte_normative_aclr_limit_dbc(cfg1->power_class));
    const double aclr_lim_dbc =
        cfg0->aclr_limit_dbc.value_or(cfg1->aclr_limit_dbc.value_or(norm_aclr_dbc));
    return threegpp::merge_2cc_results("LTE_CA_2CC", burst, *res0, *res1, agg_bw_hz, segs, fft,
                                       aclr_lim_dbc);
}

class LteDemodulator final : public IDemodulator {
public:
    LteDemodulator() : fft_(dsp::create_default_fft_backend()) {}

    Result<MeasurementResult> analyze(const CalibratedIqBurst& burst,
                                      const ParameterMap& params) override {
        if (auto v = threegpp::validate_3gpp_burst_iq(burst, "LTE"); !v) {
            return std::unexpected(v.error());
        }
        if (!is_2cc_enabled(params)) {
            auto cfg = resolve_lte_config(params);
            if (!cfg) return std::unexpected(cfg.error());
            return analyze_single_lte_cc(burst, *cfg, *fft_);
        }
        return analyze_lte_2cc(burst, params, *fft_);
    }

private:
    std::unique_ptr<dsp::IFftBackend> fft_;
};

[[nodiscard]] double compute_lte_nyquist_span_hz(const LteResolvedConfig& cfg,
                                                 double occupied_bw_hz) noexcept {
    if (cfg.dir == LteLinkDir::Downlink) {
        return std::max(occupied_bw_hz, cfg.bw.occupied_bw_hz());
    }
    const double half_rb = 0.5 * static_cast<double>(cfg.bw.n_rb);
    const std::size_t r0 =
        (cfg.ul_ch == LteUlChannel::Prach) ? cfg.prach_rb_offset : cfg.rb_start;
    const double r_span =
        (cfg.ul_ch == LteUlChannel::Prach) ? 6.0 : static_cast<double>(cfg.rb_num);
    const double max_off_rb =
        std::max(std::abs(static_cast<double>(r0) - half_rb),
                 std::abs(static_cast<double>(r0) + r_span - half_rb));
    return std::max(occupied_bw_hz, 2.0 * max_off_rb * 180e3);
}

class LteWaveformGenerator final : public IWaveformGenerator {
public:
    LteWaveformGenerator() : fft_(dsp::create_default_fft_backend()) {}

    Result<IdealBasebandWaveform> generate(const ParameterMap& params) override {
        std::optional<double> target_srate_hz;
        if (auto it = params.find("srate"); it != params.end()) {
            auto v = parse_double(it->second);
            if (!v || !std::isfinite(*v) || *v <= 0.0) {
                return make_error(ErrorCode::InvalidArgument, "Invalid srate");
            }
            target_srate_hz = *v;
        }
        if (!is_2cc_enabled(params)) {
            auto cfg = resolve_lte_config(params);
            if (!cfg) return std::unexpected(cfg.error());
            auto wf = generate_single_lte_cc(*cfg, *fft_);
            if (!wf) return wf;
            const double nyquist_span_hz = compute_lte_nyquist_span_hz(*cfg, wf->occupied_bw_hz);
            if (auto r = threegpp::resample_3gpp_waveform_if_needed(
                    *wf, target_srate_hz, nyquist_span_hz, "LTE");
                !r) {
                return std::unexpected(r.error());
            }
            return wf;
        }

        auto cfg0 = resolve_lte_config(params, "cc0.");
        if (!cfg0) return std::unexpected(cfg0.error());
        auto cfg1 = resolve_lte_config(params, "cc1.");
        if (!cfg1) return std::unexpected(cfg1.error());
        auto wf0 = generate_single_lte_cc(*cfg0, *fft_);
        if (!wf0) return wf0;
        auto wf1 = generate_single_lte_cc(*cfg1, *fft_);
        if (!wf1) return wf1;

        const double spacing_hz = threegpp::compute_lte_2cc_spacing_hz(cfg0->bw.bw_mhz, cfg1->bw.bw_mhz);
        const auto [off0_hz, off1_hz] =
            threegpp::compute_2cc_center_offsets_hz(cfg0->bw.bw_hz(), cfg1->bw.bw_hz(), spacing_hz);
        const double agg_bw_hz = spacing_hz + 0.5 * (cfg0->bw.bw_hz() + cfg1->bw.bw_hz());
        const double wide_fs_hz = target_srate_hz.value_or(61.44e6);
        const double min_fs_hz =
            2.0 * std::max(std::abs(off0_hz) + 0.5 * cfg0->bw.bw_hz(),
                           std::abs(off1_hz) + 0.5 * cfg1->bw.bw_hz());
        if (wide_fs_hz + 1.0 < min_fs_hz) {
            return make_error(ErrorCode::InvalidArgument,
                              "Requested 2CC sample rate violates Nyquist for LTE CA span");
        }
        return threegpp::combine_2cc_waveforms(*wf0, *wf1, off0_hz, off1_hz, wide_fs_hz, agg_bw_hz);
    }

private:
    std::unique_ptr<dsp::IFftBackend> fft_;
};

struct StitchedMaskParams {
    double bw_mhz{20.0};
    double aclr_lim_dbc{-30.0};
    threegpp::AclrSpec aclr_spec{};
};

[[nodiscard]] Result<StitchedMaskParams> resolve_stitched_mask_params(const ParameterMap& params) {
    StitchedMaskParams out;
    if (is_2cc_enabled(params)) {
        auto c0 = resolve_lte_config(params, "cc0.");
        auto c1 = resolve_lte_config(params, "cc1.");
        if (!c0) return std::unexpected(c0.error());
        if (!c1) return std::unexpected(c1.error());
        const double norm_dbc = std::min(lte_normative_aclr_limit_dbc(c0->power_class),
                                         lte_normative_aclr_limit_dbc(c1->power_class));
        out.aclr_lim_dbc = c0->aclr_limit_dbc.value_or(c1->aclr_limit_dbc.value_or(norm_dbc));
        const double sp_hz = threegpp::compute_lte_2cc_spacing_hz(c0->bw.bw_mhz, c1->bw.bw_mhz);
        out.bw_mhz = (sp_hz + 0.5 * (c0->bw.bw_hz() + c1->bw.bw_hz())) / 1e6;
        out.aclr_spec.carrier_bw_hz = out.bw_mhz * 1e6;
        out.aclr_spec.main_integ_bw_hz = 0.94 * out.bw_mhz * 1e6;
        out.aclr_spec.adj_offset_hz = out.bw_mhz * 1e6;
        out.aclr_spec.adj_integ_bw_hz = 0.94 * out.bw_mhz * 1e6;
        out.aclr_spec.utra1_offset_hz = 0.5 * out.bw_mhz * 1e6 + 2.5e6;
        out.aclr_spec.utra2_offset_hz = 0.5 * out.bw_mhz * 1e6 + 7.5e6;
        return out;
    }
    auto cfg = resolve_lte_config(params);
    if (!cfg) return std::unexpected(cfg.error());
    out.bw_mhz = cfg->bw.bw_mhz;
    out.aclr_lim_dbc =
        cfg->aclr_limit_dbc.value_or(lte_normative_aclr_limit_dbc(cfg->power_class));
    out.aclr_spec = build_lte_aclr_spec(cfg->bw);
    return out;
}

} // namespace

std::unique_ptr<IDemodulator> LteModule::create_demodulator() const {
    return std::make_unique<LteDemodulator>();
}

std::unique_ptr<IWaveformGenerator> LteModule::create_waveform_generator() const {
    return std::make_unique<LteWaveformGenerator>();
}

SignalCharacteristics LteModule::signal_characteristics(const VsaConfig& vsa,
                                                        const ParameterMap& params) const {
    SignalCharacteristics sc;
    sc.papr_db = is_2cc_enabled(params) ? 10.5 : 8.5;
    sc.occupied_bw_hz =
        (std::isfinite(vsa.bandwidth_hz) && vsa.bandwidth_hz > 0.0) ? vsa.bandwidth_hz : 18.0e6;
    sc.min_required_snr_db = 18.0;
    sc.required_evm_floor_db = -30.0;

    auto apply_mod_reqs = [&](threegpp::ModScheme m) {
        if (m == threegpp::ModScheme::Qam256) {
            sc.min_required_snr_db = std::max(sc.min_required_snr_db, 32.0);
            sc.required_evm_floor_db = std::min(sc.required_evm_floor_db, -36.0);
        } else if (m == threegpp::ModScheme::Qam64) {
            sc.min_required_snr_db = std::max(sc.min_required_snr_db, 24.0);
            sc.required_evm_floor_db = std::min(sc.required_evm_floor_db, -32.0);
        }
    };
    if (is_2cc_enabled(params)) {
        auto c0 = resolve_lte_config(params, "cc0.");
        auto c1 = resolve_lte_config(params, "cc1.");
        if (c0 && c1) {
            const double sp_hz = threegpp::compute_lte_2cc_spacing_hz(c0->bw.bw_mhz, c1->bw.bw_mhz);
            sc.occupied_bw_hz = sp_hz + 0.5 * (c0->bw.occupied_bw_hz() + c1->bw.occupied_bw_hz());
            apply_mod_reqs(c0->mod);
            apply_mod_reqs(c1->mod);
        }
        return sc;
    }
    if (auto cfg = resolve_lte_config(params)) {
        sc.occupied_bw_hz = cfg->bw.occupied_bw_hz();
        apply_mod_reqs(cfg->mod);
    }
    return sc;
}

Result<MeasurementResult> LteModule::evaluate_stitched_mask(const SpectrumTrace& trace,
                                                            double center_freq_hz,
                                                            const ParameterMap& params) const {
    if (!std::isfinite(center_freq_hz) ||
        (!trace.power_dbm.empty() &&
         (!std::isfinite(trace.start_freq_hz) || !std::isfinite(trace.bin_spacing_hz) ||
          trace.bin_spacing_hz <= 0.0 || !std::isfinite(trace.rbw_hz) || trace.rbw_hz <= 0.0 ||
          !std::isfinite(trace.start_freq_hz +
                         static_cast<double>(trace.power_dbm.size() - 1) *
                             trace.bin_spacing_hz)))) {
        return make_error(ErrorCode::InvalidArgument,
                          "Invalid SpectrumTrace geometry for LTE stitched spectral mask");
    }
    for (float p_dbm : trace.power_dbm) {
        if (!std::isfinite(p_dbm)) {
            return make_error(ErrorCode::InvalidArgument,
                              "LTE stitched SpectrumTrace contains non-finite PSD bin");
        }
    }
    auto mp = resolve_stitched_mask_params(params);
    if (!mp) return std::unexpected(mp.error());

    const auto segs = build_lte_sem_segments(mp->bw_mhz);
    auto eval = threegpp::evaluate_3gpp_sem(trace, center_freq_hz, mp->bw_mhz * 1e6, segs);
    if (eval.evaluated_points == 0) {
        eval.pass = false;
        eval.worst_margin_db = -999.0;
    }
    const auto aclr = threegpp::evaluate_3gpp_aclr(trace, center_freq_hz, mp->aclr_spec);
    const bool aclr_ok = check_lte_aclr_pass(aclr, mp->bw_mhz, mp->aclr_lim_dbc);

    MeasurementResult res;
    res.standard = "LTE_MASK";
    res.pass = eval.pass && aclr_ok;
    res.spectrum = trace;
    if (eval.evaluated_points > 0) {
        res.spectrum.mask_segments = threegpp::build_3gpp_sem_mask_overlay(
            res.spectrum, center_freq_hz, mp->bw_mhz * 1e6, segs);
    }
    res.metrics = {
        MetricEntry{"MASK_PASS", eval.pass ? 1.0 : 0.0, ""},
        MetricEntry{"MASK_MARGIN", eval.worst_margin_db, "dB"},
        MetricEntry{"MASK_WORST_OFFSET", eval.worst_offset_hz, "Hz"},
        MetricEntry{"MASK_REF_PEAK", eval.reference_power_dbm, "dBm"},
        MetricEntry{"ACP_ADJ1", aclr.adj_lower_dbc, "dBc"},
        MetricEntry{"ACP_ADJ2", aclr.adj_upper_dbc, "dBc"},
        MetricEntry{"ACLR_UTRA1_LOWER_DBC", aclr.utra1_lower_dbc, "dBc"},
        MetricEntry{"ACLR_UTRA1_UPPER_DBC", aclr.utra1_upper_dbc, "dBc"},
        MetricEntry{"ACLR_UTRA2_LOWER_DBC", aclr.utra2_lower_dbc, "dBc"},
        MetricEntry{"ACLR_UTRA2_UPPER_DBC", aclr.utra2_upper_dbc, "dBc"},
        MetricEntry{"ACLR_LIMIT_DBC", mp->aclr_lim_dbc, "dBc"},
        MetricEntry{"STITCHED_SEGMENTS", static_cast<double>(trace.stitched_segments), ""},
    };
    return res;
}

std::span<const ScpiParamRule> LteModule::scpi_param_rules() const noexcept {
    return kLteScpiRules;
}

void LteModule::merge_param_entry(ParameterMap& params,
                                  std::string_view key,
                                  std::string_view value) const {
    threegpp::merge_3gpp_param_entry(params, key, value);
}

void LteModule::merge_param_map(ParameterMap& dst, const ParameterMap& incoming) const {
    threegpp::merge_3gpp_param_map(dst, incoming);
}

std::shared_ptr<IStandardModule> create_lte_module() {
    return std::make_shared<LteModule>();
}

} // namespace astrolabe::standards
