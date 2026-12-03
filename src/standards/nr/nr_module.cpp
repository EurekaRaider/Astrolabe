#include "nr_internal.hpp"

#include <astrolabe/core/string_utils.hpp>
#include <astrolabe/dsp/fft.hpp>
#include <astrolabe/dsp/rational_resampler.hpp>
#include <astrolabe/dsp/simd_ops.hpp>
#include <astrolabe/standards/3gpp/ca_combiner.hpp>
#include <astrolabe/standards/nr/nr_module.hpp>

#include <algorithm>
#include <array>
#include <cmath>

namespace astrolabe::standards {

namespace {

using namespace nr;

struct NrUlDispatchRow {
    NrUlChannel ch;
    Result<MeasurementResult> (*analyze)(std::span<const ComplexF>,
                                         const CalibratedBurstMeta&,
                                         const NrResolvedConfig&,
                                         dsp::IFftBackend&);
    Result<IdealBasebandWaveform> (*generate)(const NrResolvedConfig&, dsp::IFftBackend&);
};

constexpr std::array<NrUlDispatchRow, 4> kNrUlTable{{
    {NrUlChannel::Pusch, &analyze_nr_pusch, &generate_nr_pusch},
    {NrUlChannel::Pucch, &analyze_nr_pucch, &generate_nr_pucch},
    {NrUlChannel::Prach, &analyze_nr_prach, &generate_nr_prach},
    {NrUlChannel::Srs, &analyze_nr_srs, &generate_nr_srs},
}};

constexpr std::array<ScpiParamRule, 33> kNrScpiRules{{
    {"PRESet", "preset", "", "NONE", "", ScpiParamArity::Single},
    {"DUPLex", "duplex", "", "TDD", "", ScpiParamArity::Single},
    {"DIRection", "dir", "", "UL", "", ScpiParamArity::Single},
    {"BANDwidth", "bw", "", "20", "", ScpiParamArity::Single},
    {"BW", "bw", "", "20", "", ScpiParamArity::Single},
    {"SCS", "scs", "", "30", "", ScpiParamArity::Single},
    {"CHANnel", "ch", "", "PUSCH", "", ScpiParamArity::Single},
    {"CELLid", "cell_id", "", "0", "", ScpiParamArity::Single},
    {"RNTI", "rnti", "", "17921", "", ScpiParamArity::Single},
    {"CA", "ca", "", "1CC", "", ScpiParamArity::Single},
    {"CA:STATe", "ca", "", "1CC", "", ScpiParamArity::Single},
    {"PUSCh:RB", "rb_start", "rb_num", "0", "51", ScpiParamArity::PairCsv},
    {"PUSCh:MODulation", "mod", "", "64QAM", "", ScpiParamArity::Single},
    {"PUSCh:MCS", "mcs", "", "17", "", ScpiParamArity::Single},
    {"PUSCh:TP", "tp", "", "0", "", ScpiParamArity::Single},
    {"PUSCh:WAVEform", "waveform", "", "CPOFDM", "", ScpiParamArity::Single},
    {"PUCCh:FORMat", "pucch_fmt", "", "2", "", ScpiParamArity::Single},
    {"PRACh:FORMat", "prach_fmt", "", "A1", "", ScpiParamArity::Single},
    {"PRACh:INDex", "prach_idx", "", "23", "", ScpiParamArity::Single},
    {"SRS:COMB", "srs_comb", "", "2", "", ScpiParamArity::Single},
    {"CC#:BANDwidth", "cc#.bw", "", "100", "", ScpiParamArity::Single},
    {"CC#:BW", "cc#.bw", "", "100", "", ScpiParamArity::Single},
    {"CC#:SCS", "cc#.scs", "", "30", "", ScpiParamArity::Single},
    {"CC#:CHANnel", "cc#.ch", "", "PUSCH", "", ScpiParamArity::Single},
    {"CC#:PUSCh:RB", "cc#.rb_start", "cc#.rb_num", "0", "273", ScpiParamArity::PairCsv},
    {"CC#:PUSCh:MODulation", "cc#.mod", "", "64QAM", "", ScpiParamArity::Single},
    {"CC#:PUSCh:MCS", "cc#.mcs", "", "17", "", ScpiParamArity::Single},
    {"CC#:PUSCh:TP", "cc#.tp", "", "0", "", ScpiParamArity::Single},
    {"CC#:PUSCh:WAVEform", "cc#.waveform", "", "CPOFDM", "", ScpiParamArity::Single},
    {"CC#:PUCCh:FORMat", "cc#.pucch_fmt", "", "2", "", ScpiParamArity::Single},
    {"CC#:PRACh:FORMat", "cc#.prach_fmt", "", "A1", "", ScpiParamArity::Single},
    {"CC#:PRACh:INDex", "cc#.prach_idx", "", "23", "", ScpiParamArity::Single},
    {"CC#:SRS:COMB", "cc#.srs_comb", "", "2", "", ScpiParamArity::Single},
}};

bool is_nr_2cc(const ParameterMap& params) {
    if (auto it = params.find("ca"); it != params.end()) {
        const std::string u = to_upper(trim(it->second));
        return u == "2CC" || u == "ON" || u == "2" || u == "1" || u == "TRUE";
    }
    return false;
}

Result<void> validate_nr_burst_iq(const CalibratedIqBurst& burst) {
    if (burst.meta.num_channels == 0 || burst.channel_view(0).empty() ||
        !std::isfinite(burst.meta.sample_rate_hz) || !(burst.meta.sample_rate_hz > 0.0)) {
        return make_error(ErrorCode::InvalidArgument, "Empty or invalid IQ burst for NR5G analysis");
    }
    for (const auto& s : burst.channel_view(0)) {
        if (!std::isfinite(s.real()) || !std::isfinite(s.imag())) {
            return make_error(ErrorCode::InvalidArgument, "Non-finite IQ samples in NR5G burst");
        }
    }
    return {};
}

Result<MeasurementResult> analyze_single_nr_cc(const CalibratedIqBurst& burst,
                                               const NrResolvedConfig& cfg,
                                               dsp::IFftBackend& fft) {
    if (auto v = validate_nr_burst_iq(burst); !v) return std::unexpected(v.error());
    if (cfg.dir == NrLinkDir::Downlink) {
        return make_error(ErrorCode::NotSupported,
                          "NR5G Downlink presets/channels are for VSG TX or stitched SEM/ACLR; "
                          "VSA demodulates UL (PUSCH/PUCCH/PRACH/SRS)");
    }
    const auto raw_iq = burst.channel_view(0);
    const double raw_fs = burst.meta.sample_rate_hz;
    const auto grid = make_nr_slot_grid(cfg.grid, raw_fs);
    const double target_fs = grid.sample_rate_hz();
    std::vector<ComplexF> resampled_buf;
    std::span<const ComplexF> work_iq = raw_iq;
    CalibratedBurstMeta work_meta = burst.meta;

    if (!dsp::is_exact_sample_rate(raw_fs, target_fs, 4.0)) {
        auto r = dsp::resample_iq(work_iq, raw_fs, target_fs);
        if (!r) return std::unexpected(r.error());
        resampled_buf = std::move(*r);
        work_iq = resampled_buf;
        work_meta.sample_rate_hz = target_fs;
    }

    if (cfg.ul_ch == NrUlChannel::Pusch) {
        return analyze_nr_pusch_native(work_iq, work_meta, cfg, fft, raw_iq, raw_fs);
    }
    for (const auto& row : kNrUlTable) {
        if (row.ch == cfg.ul_ch) {
            return row.analyze(work_iq, work_meta, cfg, fft);
        }
    }
    return make_error(ErrorCode::NotSupported, "Unsupported NR5G UL channel");
}

Result<IdealBasebandWaveform> generate_single_nr_cc(const NrResolvedConfig& cfg,
                                                    dsp::IFftBackend& fft) {
    if (cfg.dir == NrLinkDir::Downlink) {
        return generate_nr_downlink(cfg, fft);
    }
    for (const auto& row : kNrUlTable) {
        if (row.ch == cfg.ul_ch) {
            return row.generate(cfg, fft);
        }
    }
    return make_error(ErrorCode::NotSupported, "Unsupported NR5G channel for generation");
}

double default_nr_2cc_sample_rate(double agg_bw_hz) noexcept {
    if (agg_bw_hz <= 55.0e6) return 61.44e6;
    if (agg_bw_hz <= 110.0e6) return 122.88e6;
    return 245.76e6; // Covers up to 200 MHz 2CC (100+100 MHz) cleanly on X410!
}

class NrDemodulator final : public IDemodulator {
public:
    NrDemodulator() : fft_(dsp::create_default_fft_backend()) {}

    Result<MeasurementResult> analyze(const CalibratedIqBurst& burst,
                                      const ParameterMap& params) override {
        if (auto v = validate_nr_burst_iq(burst); !v) return std::unexpected(v.error());
        if (!is_nr_2cc(params)) {
            auto cfg = resolve_nr_config(params);
            if (!cfg) return std::unexpected(cfg.error());
            return analyze_single_nr_cc(burst, *cfg, *fft_);
        }

        auto cfg0 = resolve_nr_config(params, "cc0.");
        if (!cfg0) return std::unexpected(cfg0.error());
        auto cfg1 = resolve_nr_config(params, "cc1.");
        if (!cfg1) return std::unexpected(cfg1.error());
        cfg0->skip_single_cc_oob = true;
        cfg1->skip_single_cc_oob = true;

        const double max_scs =
            static_cast<double>(std::max(cfg0->grid.scs_khz, cfg1->grid.scs_khz));
        const double spacing = threegpp::compute_nr_fr1_2cc_spacing_hz(
            static_cast<double>(cfg0->grid.bw_mhz), static_cast<double>(cfg1->grid.bw_mhz), max_scs);
        const auto [off0, off1] = threegpp::compute_2cc_center_offsets_hz(
            cfg0->grid.bw_hz(), cfg1->grid.bw_hz(), spacing);
        const double agg_bw = spacing + 0.5 * (cfg0->grid.bw_hz() + cfg1->grid.bw_hz());

        const double fs0 = make_nr_slot_grid(cfg0->grid).sample_rate_hz();
        const double fs1 = make_nr_slot_grid(cfg1->grid).sample_rate_hz();
        auto sub0 = threegpp::extract_cc_subburst(burst, off0, fs0, cfg0->grid.bw_hz());
        if (!sub0) return std::unexpected(sub0.error());
        auto sub1 = threegpp::extract_cc_subburst(burst, off1, fs1, cfg1->grid.bw_hz());
        if (!sub1) return std::unexpected(sub1.error());

        auto res0 = analyze_single_nr_cc(*sub0, *cfg0, *fft_);
        if (!res0) return std::unexpected(res0.error());
        auto res1 = analyze_single_nr_cc(*sub1, *cfg1, *fft_);
        if (!res1) return std::unexpected(res1.error());
        const auto segs = build_nr_fr1_sem_segments(agg_bw / 1e6);
        const double def_lim =
            (cfg0->power_class == NrPowerClass::Pc2_26dBm ||
             cfg1->power_class == NrPowerClass::Pc2_26dBm)
                ? -31.0
                : -30.0;
        const double aclr_lim = cfg0->aclr_limit_dbc.value_or(cfg1->aclr_limit_dbc.value_or(def_lim));
        return threegpp::merge_2cc_results("NR5G_CA_2CC", burst, *res0, *res1, agg_bw, segs, *fft_,
                                           aclr_lim);
    }

private:
    std::unique_ptr<dsp::IFftBackend> fft_;
};

Result<IdealBasebandWaveform> resample_nr_wf_if_needed(IdealBasebandWaveform&& wf,
                                                       double target_srate) {
    if (!(target_srate > 0.0) || dsp::is_exact_sample_rate(wf.sample_rate_hz, target_srate)) {
        return std::move(wf);
    }
    const std::size_t pre_pkt = std::min(wf.packet_samples, wf.samples.size());
    const double pre_pkt_mean =
        (pre_pkt > 0) ? dsp::compute_power_stats_mw(std::span<const ComplexF>(wf.samples).subspan(0, pre_pkt)).mean_mw
                      : 1.0;
    auto rs = dsp::resample_iq(wf.samples, wf.sample_rate_hz, target_srate);
    if (!rs) return std::unexpected(rs.error());
    const double ratio = target_srate / wf.sample_rate_hz;
    wf.packet_samples = std::min<std::size_t>(
        rs->size(), std::max<std::size_t>(1, static_cast<std::size_t>(std::round(wf.packet_samples * ratio))));
    wf.samples = std::move(*rs);
    wf.idle_samples = wf.samples.size() - wf.packet_samples;
    wf.sample_rate_hz = target_srate;
    const auto post_st = dsp::compute_power_stats_mw(
        std::span<const ComplexF>(wf.samples).subspan(0, wf.packet_samples));
    if (pre_pkt_mean > 1e-20 && post_st.mean_mw > 1e-20) {
        const auto gain = static_cast<float>(std::sqrt(pre_pkt_mean / post_st.mean_mw));
        for (auto& s : wf.samples) s *= gain;
        const double scaled_peak = post_st.peak_mw * (pre_pkt_mean / post_st.mean_mw);
        wf.papr_db = 10.0 * std::log10(std::max(1.0, scaled_peak));
    }
    return std::move(wf);
}

class NrWaveformGenerator final : public IWaveformGenerator {
public:
    NrWaveformGenerator() : fft_(dsp::create_default_fft_backend()) {}

    Result<IdealBasebandWaveform> generate(const ParameterMap& params) override {
        double target_srate = 0.0;
        if (auto it = params.find("srate"); it != params.end()) {
            auto v = parse_double(it->second);
            if (!v || *v <= 0.0) return make_error(ErrorCode::InvalidArgument, "Invalid srate");
            target_srate = *v;
        }
        if (!is_nr_2cc(params)) {
            auto cfg = resolve_nr_config(params);
            if (!cfg) return std::unexpected(cfg.error());
            auto wf = generate_single_nr_cc(*cfg, *fft_);
            if (!wf) return wf;
            return resample_nr_wf_if_needed(std::move(*wf), target_srate);
        }

        auto cfg0 = resolve_nr_config(params, "cc0.");
        if (!cfg0) return std::unexpected(cfg0.error());
        auto cfg1 = resolve_nr_config(params, "cc1.");
        if (!cfg1) return std::unexpected(cfg1.error());
        auto wf0 = generate_single_nr_cc(*cfg0, *fft_);
        if (!wf0) return wf0;
        auto wf1 = generate_single_nr_cc(*cfg1, *fft_);
        if (!wf1) return wf1;

        const double max_scs =
            static_cast<double>(std::max(cfg0->grid.scs_khz, cfg1->grid.scs_khz));
        const double spacing = threegpp::compute_nr_fr1_2cc_spacing_hz(
            static_cast<double>(cfg0->grid.bw_mhz), static_cast<double>(cfg1->grid.bw_mhz), max_scs);
        const auto [off0, off1] = threegpp::compute_2cc_center_offsets_hz(
            cfg0->grid.bw_hz(), cfg1->grid.bw_hz(), spacing);
        const double agg_bw = spacing + 0.5 * (cfg0->grid.bw_hz() + cfg1->grid.bw_hz());
        const double wide_fs =
            (target_srate > 0.0) ? target_srate : default_nr_2cc_sample_rate(agg_bw);
        return threegpp::combine_2cc_waveforms(*wf0, *wf1, off0, off1, wide_fs, agg_bw);
    }

private:
    std::unique_ptr<dsp::IFftBackend> fft_;
};

} // namespace

std::unique_ptr<IDemodulator> NrModule::create_demodulator() const {
    return std::make_unique<NrDemodulator>();
}

std::unique_ptr<IWaveformGenerator> NrModule::create_waveform_generator() const {
    return std::make_unique<NrWaveformGenerator>();
}

SignalCharacteristics NrModule::signal_characteristics(const VsaConfig& vsa,
                                                       const ParameterMap& params) const {
    SignalCharacteristics sc;
    sc.papr_db = is_nr_2cc(params) ? 11.5 : 10.5;
    sc.occupied_bw_hz = (vsa.bandwidth_hz > 0.0) ? vsa.bandwidth_hz : 18.36e6;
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
    if (is_nr_2cc(params)) {
        auto c0 = resolve_nr_config(params, "cc0.");
        auto c1 = resolve_nr_config(params, "cc1.");
        if (c0 && c1) {
            sc.occupied_bw_hz = c0->grid.occupied_bw_hz() + c1->grid.occupied_bw_hz();
            apply_mod_reqs(c0->mod);
            apply_mod_reqs(c1->mod);
        }
        return sc;
    }
    if (auto cfg = resolve_nr_config(params)) {
        if (cfg->transform_precoding) {
            sc.papr_db = (cfg->mod == threegpp::ModScheme::Pi2Bpsk) ? 6.0 : 8.5;
        }
        sc.occupied_bw_hz = cfg->grid.occupied_bw_hz();
        apply_mod_reqs(cfg->mod);
    }
    return sc;
}

Result<MeasurementResult> NrModule::evaluate_stitched_mask(const SpectrumTrace& trace,
                                                           double center_freq_hz,
                                                           const ParameterMap& params) const {
    double bw_mhz = 100.0;
    double aclr_lim = -30.0;
    threegpp::AclrSpec aclr_spec;
    if (is_nr_2cc(params)) {
        auto c0 = resolve_nr_config(params, "cc0.");
        auto c1 = resolve_nr_config(params, "cc1.");
        if (!c0) return std::unexpected(c0.error());
        if (!c1) return std::unexpected(c1.error());
        const double def_lim =
            (c0->power_class == NrPowerClass::Pc2_26dBm ||
             c1->power_class == NrPowerClass::Pc2_26dBm)
                ? -31.0
                : -30.0;
        aclr_lim = c0->aclr_limit_dbc.value_or(c1->aclr_limit_dbc.value_or(def_lim));
        const double max_scs =
            static_cast<double>(std::max(c0->grid.scs_khz, c1->grid.scs_khz));
        const double sp = threegpp::compute_nr_fr1_2cc_spacing_hz(
            static_cast<double>(c0->grid.bw_mhz), static_cast<double>(c1->grid.bw_mhz), max_scs);
        bw_mhz = (sp + 0.5 * (c0->grid.bw_hz() + c1->grid.bw_hz())) / 1e6;
        aclr_spec.carrier_bw_hz = bw_mhz * 1e6;
        aclr_spec.main_integ_bw_hz = 0.95 * bw_mhz * 1e6;
        aclr_spec.adj_offset_hz = bw_mhz * 1e6;
        aclr_spec.adj_integ_bw_hz = 0.95 * bw_mhz * 1e6;
        aclr_spec.utra1_offset_hz = 0.5 * bw_mhz * 1e6 + 2.5e6;
        aclr_spec.utra2_offset_hz = 0.5 * bw_mhz * 1e6 + 7.5e6;
    } else if (auto cfg = resolve_nr_config(params)) {
        bw_mhz = static_cast<double>(cfg->grid.bw_mhz);
        aclr_lim = cfg->aclr_limit_dbc.value_or(
            cfg->power_class == NrPowerClass::Pc2_26dBm ? -31.0 : -30.0);
        aclr_spec = build_nr_aclr_spec(cfg->grid);
    } else {
        return std::unexpected(cfg.error());
    }

    const auto segs = build_nr_fr1_sem_segments(bw_mhz);
    auto eval = threegpp::evaluate_3gpp_sem(trace, center_freq_hz, bw_mhz * 1e6, segs);
    if (eval.evaluated_points == 0) {
        eval.pass = false;
        eval.worst_margin_db = -999.0;
    }
    const auto aclr = threegpp::evaluate_3gpp_aclr(trace, center_freq_hz, aclr_spec);
    const bool aclr_ok = !aclr.available || (aclr.worst_adj_dbc <= aclr_lim);

    MeasurementResult res;
    res.standard = "NR5G_MASK";
    res.pass = eval.pass && aclr_ok;
    res.spectrum = trace;
    if (eval.evaluated_points > 0) {
        res.spectrum.mask_segments = threegpp::build_3gpp_sem_mask_overlay(
            res.spectrum, center_freq_hz, bw_mhz * 1e6, eval.reference_power_dbm, segs);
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
        MetricEntry{"ACLR_LIMIT_DBC", aclr_lim, "dBc"},
        MetricEntry{"STITCHED_SEGMENTS", static_cast<double>(trace.stitched_segments), ""},
    };
    return res;
}

std::span<const ScpiParamRule> NrModule::scpi_param_rules() const noexcept {
    return kNrScpiRules;
}

std::shared_ptr<IStandardModule> create_nr_module() {
    return std::make_shared<NrModule>();
}

} // namespace astrolabe::standards
