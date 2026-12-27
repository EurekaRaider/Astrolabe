#include "nr_internal.hpp"

#include <astrolabe/core/string_utils.hpp>
#include <astrolabe/dsp/fft.hpp>
#include <astrolabe/dsp/rational_resampler.hpp>
#include <astrolabe/dsp/simd_ops.hpp>
#include <astrolabe/plugin/scpi_param_rule.hpp>
#include <astrolabe/standards/3gpp/ca_combiner.hpp>
#include <astrolabe/standards/3gpp/param_merge.hpp>
#include <astrolabe/standards/nr/nr_module.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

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

constexpr auto kNrScpiRules = std::to_array<ScpiParamRule>({
    {"PRESet", "preset", "", "NONE", "", ScpiParamArity::Single},
    {"DUPLex", "duplex", "", "TDD", "", ScpiParamArity::Single},
    {"DIRection", "dir", "", "UL", "", ScpiParamArity::Single},
    {"BANDwidth", "bw", "", "20", "", ScpiParamArity::Single},
    {"BW", "bw", "", "20", "", ScpiParamArity::Single},
    {"SCS", "scs", "", "30", "", ScpiParamArity::Single},
    {"CHANnel", "ch", "", "PUSCH", "", ScpiParamArity::Single},
    {"CELLid", "cell_id", "", "0", "", ScpiParamArity::Single},
    {"RNTI", "rnti", "", "17921", "", ScpiParamArity::Single},
    {"SLOT", "slot_idx", "", "0", "", ScpiParamArity::Single},
    {"SLOTS", "slots", "", "1", "", ScpiParamArity::Single},
    {"POWer:CLASs", "pc", "", "PC3", "", ScpiParamArity::Single},
    {"CA", "ca", "", "1CC", "", ScpiParamArity::Single},
    {"CA:STATe", "ca", "", "1CC", "", ScpiParamArity::Single},
    {"PUSCh:RB", "rb_start", "rb_num", "0", "51", ScpiParamArity::PairCsv, "ch", "PUSCH"},
    {"PUSCh:MODulation", "mod", "", "64QAM", "", ScpiParamArity::Single, "ch", "PUSCH"},
    {"PUSCh:MCS", "mcs", "", "17", "", ScpiParamArity::Single, "ch", "PUSCH"},
    {"PUSCh:TP", "tp", "", "0", "", ScpiParamArity::Single, "ch", "PUSCH"},
    {"PUSCh:WAVEform", "waveform", "", "CPOFDM", "", ScpiParamArity::Single, "ch", "PUSCH"},
    {"PUSCh:DMRS:MAP", "dmrs_type_map", "", "A", "", ScpiParamArity::Single, "ch", "PUSCH"},
    {"PUSCh:DMRS:TYPE", "dmrs_type", "", "1", "", ScpiParamArity::Single, "ch", "PUSCH"},
    {"PUSCh:DMRS:DUAL", "dual_dmrs", "", "1", "", ScpiParamArity::Single, "ch", "PUSCH"},
    {"PUSCh:TBS", "tbs", "", "1536", "", ScpiParamArity::Single, "ch", "PUSCH"},
    {"PUSCh:UCI", "mux_uci", "", "0", "", ScpiParamArity::Single, "ch", "PUSCH"},
    {"PUCCh:FORMat", "pucch_fmt", "", "2", "", ScpiParamArity::Single, "ch", "PUCCH"},
    {"PUCCh:RB", "rb_start", "rb_num", "0", "1", ScpiParamArity::PairCsv, "ch", "PUCCH"},
    {"PUCCh:MODulation", "mod", "", "QPSK", "", ScpiParamArity::Single, "ch", "PUCCH"},
    {"PUCCh:DMRS:DUAL", "dual_dmrs", "", "1", "", ScpiParamArity::Single, "ch", "PUCCH"},
    {"PUCCh:BITS", "uci_bits", "", "16", "", ScpiParamArity::Single, "ch", "PUCCH"},
    {"PUCCh:OCC:LENgth", "pucch_occ_len", "", "2", "", ScpiParamArity::Single, "ch", "PUCCH"},
    {"PUCCh:OCC:INDex", "pucch_occ_idx", "", "0", "", ScpiParamArity::Single, "ch", "PUCCH"},
    {"PUCCh:PAYLoad", "uci_payload", "", "23100", "", ScpiParamArity::Single, "ch", "PUCCH"},
    {"PRACh:FORMat", "prach_fmt", "", "A1", "", ScpiParamArity::Single, "ch", "PRACH"},
    {"PRACh:INDex", "prach_idx", "", "23", "", ScpiParamArity::Single, "ch", "PRACH"},
    {"PRACh:ROOT", "prach_root", "", "1", "", ScpiParamArity::Single, "ch", "PRACH"},
    {"PRACh:NCS", "prach_ncs", "", "2", "", ScpiParamArity::Single, "ch", "PRACH"},
    {"PRACh:RBOFfset", "prach_rb_offset", "", "2", "", ScpiParamArity::Single, "ch", "PRACH"},
    {"SRS:RB", "rb_start", "rb_num", "0", "48", ScpiParamArity::PairCsv, "ch", "SRS"},
    {"SRS:COMB", "srs_comb", "", "2", "", ScpiParamArity::Single, "ch", "SRS"},
    {"SRS:COMB:OFFSet", "srs_comb_off", "", "0", "", ScpiParamArity::Single, "ch", "SRS"},
    {"SRS:SYMBols", "srs_symbols", "", "1", "", ScpiParamArity::Single, "ch", "SRS"},
    {"CC#:BANDwidth", "cc#.bw", "", "100", "", ScpiParamArity::Single},
    {"CC#:BW", "cc#.bw", "", "100", "", ScpiParamArity::Single},
    {"CC#:SCS", "cc#.scs", "", "30", "", ScpiParamArity::Single},
    {"CC#:CHANnel", "cc#.ch", "", "PUSCH", "", ScpiParamArity::Single},
    {"CC#:CELLid", "cc#.cell_id", "", "0", "", ScpiParamArity::Single},
    {"CC#:RNTI", "cc#.rnti", "", "17921", "", ScpiParamArity::Single},
    {"CC#:SLOT", "cc#.slot_idx", "", "0", "", ScpiParamArity::Single},
    {"CC#:PUSCh:RB", "cc#.rb_start", "cc#.rb_num", "0", "273", ScpiParamArity::PairCsv, "cc#.ch", "PUSCH"},
    {"CC#:PUSCh:MODulation", "cc#.mod", "", "64QAM", "", ScpiParamArity::Single, "cc#.ch", "PUSCH"},
    {"CC#:PUSCh:MCS", "cc#.mcs", "", "17", "", ScpiParamArity::Single, "cc#.ch", "PUSCH"},
    {"CC#:PUSCh:TP", "cc#.tp", "", "0", "", ScpiParamArity::Single, "cc#.ch", "PUSCH"},
    {"CC#:PUSCh:WAVEform", "cc#.waveform", "", "CPOFDM", "", ScpiParamArity::Single, "cc#.ch", "PUSCH"},
    {"CC#:PUSCh:DMRS:MAP", "cc#.dmrs_type_map", "", "A", "", ScpiParamArity::Single, "cc#.ch", "PUSCH"},
    {"CC#:PUSCh:DMRS:TYPE", "cc#.dmrs_type", "", "1", "", ScpiParamArity::Single, "cc#.ch", "PUSCH"},
    {"CC#:PUSCh:DMRS:DUAL", "cc#.dual_dmrs", "", "1", "", ScpiParamArity::Single, "cc#.ch", "PUSCH"},
    {"CC#:PUSCh:TBS", "cc#.tbs", "", "1536", "", ScpiParamArity::Single, "cc#.ch", "PUSCH"},
    {"CC#:PUSCh:UCI", "cc#.mux_uci", "", "0", "", ScpiParamArity::Single, "cc#.ch", "PUSCH"},
    {"CC#:PUCCh:FORMat", "cc#.pucch_fmt", "", "2", "", ScpiParamArity::Single, "cc#.ch", "PUCCH"},
    {"CC#:PUCCh:RB", "cc#.rb_start", "cc#.rb_num", "0", "1", ScpiParamArity::PairCsv, "cc#.ch", "PUCCH"},
    {"CC#:PUCCh:MODulation", "cc#.mod", "", "QPSK", "", ScpiParamArity::Single, "cc#.ch", "PUCCH"},
    {"CC#:PUCCh:DMRS:DUAL", "cc#.dual_dmrs", "", "1", "", ScpiParamArity::Single, "cc#.ch", "PUCCH"},
    {"CC#:PUCCh:BITS", "cc#.uci_bits", "", "16", "", ScpiParamArity::Single, "cc#.ch", "PUCCH"},
    {"CC#:PUCCh:OCC:LENgth", "cc#.pucch_occ_len", "", "2", "", ScpiParamArity::Single, "cc#.ch", "PUCCH"},
    {"CC#:PUCCh:OCC:INDex", "cc#.pucch_occ_idx", "", "0", "", ScpiParamArity::Single, "cc#.ch", "PUCCH"},
    {"CC#:PRACh:FORMat", "cc#.prach_fmt", "", "A1", "", ScpiParamArity::Single, "cc#.ch", "PRACH"},
    {"CC#:PRACh:INDex", "cc#.prach_idx", "", "23", "", ScpiParamArity::Single, "cc#.ch", "PRACH"},
    {"CC#:PRACh:ROOT", "cc#.prach_root", "", "1", "", ScpiParamArity::Single, "cc#.ch", "PRACH"},
    {"CC#:PRACh:NCS", "cc#.prach_ncs", "", "2", "", ScpiParamArity::Single, "cc#.ch", "PRACH"},
    {"CC#:PRACh:RBOFfset", "cc#.prach_rb_offset", "", "2", "", ScpiParamArity::Single, "cc#.ch", "PRACH"},
    {"CC#:SRS:RB", "cc#.rb_start", "cc#.rb_num", "0", "48", ScpiParamArity::PairCsv, "cc#.ch", "SRS"},
    {"CC#:SRS:COMB", "cc#.srs_comb", "", "2", "", ScpiParamArity::Single, "cc#.ch", "SRS"},
    {"CC#:SRS:COMB:OFFSet", "cc#.srs_comb_off", "", "0", "", ScpiParamArity::Single, "cc#.ch", "SRS"},
    {"CC#:SRS:SYMBols", "cc#.srs_symbols", "", "1", "", ScpiParamArity::Single, "cc#.ch", "SRS"},
});

[[nodiscard]] bool is_nr_2cc(const ParameterMap& params) {
    if (auto it = params.find("ca"); it != params.end()) {
        const std::string u = to_upper(trim(it->second));
        return u == "2CC" || u == "ON" || u == "2" || u == "1" || u == "TRUE";
    }
    return false;
}

[[nodiscard]] Result<MeasurementResult> analyze_single_nr_cc(const CalibratedIqBurst& burst,
                                                             const NrResolvedConfig& cfg,
                                                             dsp::IFftBackend& fft) {
    auto raw_iq_res = threegpp::validate_3gpp_burst_iq(burst, "NR5G");
    if (!raw_iq_res) return std::unexpected(raw_iq_res.error());
    if (cfg.dir == NrLinkDir::Downlink) {
        return make_error(ErrorCode::NotSupported,
                          "NR5G Downlink presets/channels are for VSG TX or stitched SEM/ACLR; "
                          "VSA demodulates UL (PUSCH/PUCCH/PRACH/SRS)");
    }
    const auto raw_iq = *raw_iq_res;
    const double raw_fs_hz = burst.meta.sample_rate_hz;
    const auto grid = make_nr_slot_grid(cfg.grid, raw_fs_hz);
    const double target_fs_hz = grid.sample_rate_hz();
    std::vector<ComplexF> resampled_buf;
    std::span<const ComplexF> work_iq = raw_iq;
    CalibratedBurstMeta work_meta = burst.meta;

    if (!dsp::is_exact_sample_rate(raw_fs_hz, target_fs_hz, 4.0)) {
        auto r = dsp::resample_iq(work_iq, raw_fs_hz, target_fs_hz);
        if (!r) return std::unexpected(r.error());
        resampled_buf = std::move(*r);
        work_iq = resampled_buf;
        work_meta.sample_rate_hz = target_fs_hz;
    }

    if (cfg.ul_ch == NrUlChannel::Pusch) {
        return analyze_nr_pusch_native(work_iq, work_meta, cfg, fft, raw_iq, raw_fs_hz);
    }
    for (const auto& row : kNrUlTable) {
        if (row.ch == cfg.ul_ch) return row.analyze(work_iq, work_meta, cfg, fft);
    }
    return make_error(ErrorCode::NotSupported, "Unsupported NR5G UL channel");
}

[[nodiscard]] Result<MeasurementResult> analyze_nr_2cc(const CalibratedIqBurst& burst,
                                                       const ParameterMap& params,
                                                       dsp::IFftBackend& fft) {
    auto cfg0 = resolve_nr_config(params, "cc0.");
    if (!cfg0) return std::unexpected(cfg0.error());
    auto cfg1 = resolve_nr_config(params, "cc1.");
    if (!cfg1) return std::unexpected(cfg1.error());
    cfg0->skip_single_cc_oob = true;
    cfg1->skip_single_cc_oob = true;

    const double max_scs_khz =
        static_cast<double>(std::max(cfg0->grid.scs_khz, cfg1->grid.scs_khz));
    const double spacing_hz = threegpp::compute_nr_fr1_2cc_spacing_hz(
        static_cast<double>(cfg0->grid.bw_mhz), static_cast<double>(cfg1->grid.bw_mhz),
        max_scs_khz, static_cast<double>(cfg0->grid.scs_khz),
        static_cast<double>(cfg1->grid.scs_khz));
    const auto [off0_hz, off1_hz] =
        threegpp::compute_2cc_center_offsets_hz(cfg0->grid.bw_hz(), cfg1->grid.bw_hz(), spacing_hz);
    const double agg_bw_hz = spacing_hz + 0.5 * (cfg0->grid.bw_hz() + cfg1->grid.bw_hz());

    const double fs0_hz = make_nr_slot_grid(cfg0->grid).sample_rate_hz();
    const double fs1_hz = make_nr_slot_grid(cfg1->grid).sample_rate_hz();
    const double occ0_hz = cfg0->grid.occupied_bw_hz(), occ1_hz = cfg1->grid.occupied_bw_hz();
    auto sub0 = threegpp::extract_cc_subburst(
        burst, off0_hz, fs0_hz, cfg0->grid.bw_hz(), occ0_hz, spacing_hz - 0.5 * occ1_hz);
    if (!sub0) return std::unexpected(sub0.error());
    auto sub1 = threegpp::extract_cc_subburst(
        burst, off1_hz, fs1_hz, cfg1->grid.bw_hz(), occ1_hz, spacing_hz - 0.5 * occ0_hz);
    if (!sub1) return std::unexpected(sub1.error());

    auto res0 = analyze_single_nr_cc(*sub0, *cfg0, fft);
    if (!res0) return std::unexpected(res0.error());
    auto res1 = analyze_single_nr_cc(*sub1, *cfg1, fft);
    if (!res1) return std::unexpected(res1.error());
    const auto segs = build_nr_fr1_sem_segments(agg_bw_hz / 1e6);
    const double def_lim_dbc =
        (cfg0->power_class == NrPowerClass::Pc2_26dBm ||
         cfg1->power_class == NrPowerClass::Pc2_26dBm)
            ? -31.0
            : -30.0;
    const double aclr_lim_dbc =
        cfg0->aclr_limit_dbc.value_or(cfg1->aclr_limit_dbc.value_or(def_lim_dbc));
    return threegpp::merge_2cc_results("NR5G_CA_2CC", burst, *res0, *res1, agg_bw_hz, segs, fft,
                                       aclr_lim_dbc);
}

[[nodiscard]] Result<IdealBasebandWaveform> generate_single_nr_cc(const NrResolvedConfig& cfg,
                                                                  dsp::IFftBackend& fft) {
    if (cfg.dir == NrLinkDir::Downlink) return generate_nr_downlink(cfg, fft);
    for (const auto& row : kNrUlTable) {
        if (row.ch == cfg.ul_ch) return row.generate(cfg, fft);
    }
    return make_error(ErrorCode::NotSupported, "Unsupported NR5G channel for generation");
}

[[nodiscard]] double default_nr_2cc_sample_rate_hz(double agg_bw_hz) noexcept {
    if (agg_bw_hz <= 55.0e6) return 61.44e6;
    if (agg_bw_hz <= 110.0e6) return 122.88e6;
    return 245.76e6; // Covers up to 200 MHz 2CC (100+100 MHz) cleanly on X410.
}

class NrDemodulator final : public IDemodulator {
public:
    NrDemodulator() : fft_(dsp::create_default_fft_backend()) {}

    Result<MeasurementResult> analyze(const CalibratedIqBurst& burst,
                                      const ParameterMap& params) override {
        if (auto v = threegpp::validate_3gpp_burst_iq(burst, "NR5G"); !v) {
            return std::unexpected(v.error());
        }
        if (is_nr_2cc(params)) return analyze_nr_2cc(burst, params, *fft_);
        auto cfg = resolve_nr_config(params);
        if (!cfg) return std::unexpected(cfg.error());
        return analyze_single_nr_cc(burst, *cfg, *fft_);
    }

private:
    std::unique_ptr<dsp::IFftBackend> fft_;
};

[[nodiscard]] Result<IdealBasebandWaveform> generate_nr_2cc(
    const ParameterMap& params,
    std::optional<double> target_srate_hz,
    dsp::IFftBackend& fft) {
    auto cfg0 = resolve_nr_config(params, "cc0.");
    if (!cfg0) return std::unexpected(cfg0.error());
    auto cfg1 = resolve_nr_config(params, "cc1.");
    if (!cfg1) return std::unexpected(cfg1.error());
    auto wf0 = generate_single_nr_cc(*cfg0, fft);
    if (!wf0) return wf0;
    auto wf1 = generate_single_nr_cc(*cfg1, fft);
    if (!wf1) return wf1;

    const double max_scs_khz =
        static_cast<double>(std::max(cfg0->grid.scs_khz, cfg1->grid.scs_khz));
    const double spacing_hz = threegpp::compute_nr_fr1_2cc_spacing_hz(
        static_cast<double>(cfg0->grid.bw_mhz), static_cast<double>(cfg1->grid.bw_mhz),
        max_scs_khz, static_cast<double>(cfg0->grid.scs_khz),
        static_cast<double>(cfg1->grid.scs_khz));
    const auto [off0_hz, off1_hz] = threegpp::compute_2cc_center_offsets_hz(
        cfg0->grid.bw_hz(), cfg1->grid.bw_hz(), spacing_hz);
    const double agg_bw_hz = spacing_hz + 0.5 * (cfg0->grid.bw_hz() + cfg1->grid.bw_hz());
    const double wide_fs_hz =
        target_srate_hz.value_or(default_nr_2cc_sample_rate_hz(agg_bw_hz));
    const double min_fs_hz =
        2.0 * std::max(std::abs(off0_hz) + 0.5 * cfg0->grid.bw_hz(),
                       std::abs(off1_hz) + 0.5 * cfg1->grid.bw_hz());
    if (wide_fs_hz + 1.0 < min_fs_hz) {
        return make_error(ErrorCode::InvalidArgument,
                          "Requested 2CC sample rate violates Nyquist for NR5G CA span");
    }
    return threegpp::combine_2cc_waveforms(*wf0, *wf1, off0_hz, off1_hz, wide_fs_hz, agg_bw_hz);
}

[[nodiscard]] double compute_nr_nyquist_span_hz(const NrResolvedConfig& cfg,
                                                double occupied_bw_hz) noexcept {
    if (cfg.dir == NrLinkDir::Downlink) {
        return std::max(occupied_bw_hz, cfg.grid.occupied_bw_hz());
    }
    const double half_rb = 0.5 * static_cast<double>(cfg.grid.max_rb);
    const std::size_t r0 =
        (cfg.ul_ch == NrUlChannel::Prach) ? cfg.prach_rb_offset : cfg.rb_start;
    const double r_span = (cfg.ul_ch == NrUlChannel::Prach)
                              ? (occupied_bw_hz / (12.0 * cfg.grid.scs_hz()))
                              : static_cast<double>(cfg.rb_num);
    const double max_off_rb =
        std::max(std::abs(static_cast<double>(r0) - half_rb),
                 std::abs(static_cast<double>(r0) + r_span - half_rb));
    return std::max(occupied_bw_hz, 2.0 * max_off_rb * 12.0 * cfg.grid.scs_hz());
}

class NrWaveformGenerator final : public IWaveformGenerator {
public:
    NrWaveformGenerator() : fft_(dsp::create_default_fft_backend()) {}

    Result<IdealBasebandWaveform> generate(const ParameterMap& params) override {
        std::optional<double> target_srate_hz;
        if (auto it = params.find("srate"); it != params.end()) {
            auto v = parse_double(it->second);
            if (!v || !std::isfinite(*v) || *v <= 0.0) {
                return make_error(ErrorCode::InvalidArgument, "Invalid srate");
            }
            target_srate_hz = *v;
        }
        if (is_nr_2cc(params)) return generate_nr_2cc(params, target_srate_hz, *fft_);
        auto cfg = resolve_nr_config(params);
        if (!cfg) return std::unexpected(cfg.error());
        auto wf = generate_single_nr_cc(*cfg, *fft_);
        if (!wf) return wf;
        const double nyquist_span_hz = compute_nr_nyquist_span_hz(*cfg, wf->occupied_bw_hz);
        if (auto r = threegpp::resample_3gpp_waveform_if_needed(
                *wf, target_srate_hz, nyquist_span_hz, "NR5G");
            !r) {
            return std::unexpected(r.error());
        }
        return wf;
    }

private:
    std::unique_ptr<dsp::IFftBackend> fft_;
};

struct NrStitchedMaskSpec {
    double bw_mhz{100.0};
    double aclr_lim_dbc{-30.0};
    threegpp::AclrSpec aclr_spec;
};

[[nodiscard]] Result<NrStitchedMaskSpec> resolve_nr_stitched_mask_spec(
    const ParameterMap& params) {
    NrStitchedMaskSpec out;
    if (!is_nr_2cc(params)) {
        auto cfg = resolve_nr_config(params);
        if (!cfg) return std::unexpected(cfg.error());
        out.bw_mhz = static_cast<double>(cfg->grid.bw_mhz);
        out.aclr_lim_dbc = cfg->aclr_limit_dbc.value_or(
            cfg->power_class == NrPowerClass::Pc2_26dBm ? -31.0 : -30.0);
        out.aclr_spec = build_nr_aclr_spec(cfg->grid);
        return out;
    }
    auto c0 = resolve_nr_config(params, "cc0.");
    if (!c0) return std::unexpected(c0.error());
    auto c1 = resolve_nr_config(params, "cc1.");
    if (!c1) return std::unexpected(c1.error());
    const double def_lim_dbc =
        (c0->power_class == NrPowerClass::Pc2_26dBm || c1->power_class == NrPowerClass::Pc2_26dBm)
            ? -31.0
            : -30.0;
    out.aclr_lim_dbc = c0->aclr_limit_dbc.value_or(c1->aclr_limit_dbc.value_or(def_lim_dbc));
    const double max_scs_khz = static_cast<double>(std::max(c0->grid.scs_khz, c1->grid.scs_khz));
    const double sp_hz = threegpp::compute_nr_fr1_2cc_spacing_hz(
        static_cast<double>(c0->grid.bw_mhz), static_cast<double>(c1->grid.bw_mhz), max_scs_khz,
        static_cast<double>(c0->grid.scs_khz), static_cast<double>(c1->grid.scs_khz));
    const double agg_bw_hz = sp_hz + 0.5 * (c0->grid.bw_hz() + c1->grid.bw_hz());
    out.bw_mhz = agg_bw_hz / 1e6;
    out.aclr_spec.carrier_bw_hz = agg_bw_hz;
    out.aclr_spec.main_integ_bw_hz = 0.95 * agg_bw_hz;
    out.aclr_spec.adj_offset_hz = agg_bw_hz;
    out.aclr_spec.adj_integ_bw_hz = 0.95 * agg_bw_hz;
    out.aclr_spec.utra1_offset_hz = 0.5 * agg_bw_hz + 2.5e6;
    out.aclr_spec.utra2_offset_hz = 0.5 * agg_bw_hz + 7.5e6;
    return out;
}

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
    sc.occupied_bw_hz =
        (std::isfinite(vsa.bandwidth_hz) && vsa.bandwidth_hz > 0.0) ? vsa.bandwidth_hz : 18.36e6;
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
            const double max_scs_khz =
                static_cast<double>(std::max(c0->grid.scs_khz, c1->grid.scs_khz));
            const double sp_hz = threegpp::compute_nr_fr1_2cc_spacing_hz(
                static_cast<double>(c0->grid.bw_mhz), static_cast<double>(c1->grid.bw_mhz),
                max_scs_khz, static_cast<double>(c0->grid.scs_khz),
                static_cast<double>(c1->grid.scs_khz));
            sc.occupied_bw_hz =
                sp_hz + 0.5 * (c0->grid.occupied_bw_hz() + c1->grid.occupied_bw_hz());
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

[[nodiscard]] Result<void> validate_nr_stitched_trace(const SpectrumTrace& trace,
                                                      double center_freq_hz) {
    const bool bad_geom =
        !std::isfinite(center_freq_hz) ||
        (!trace.power_dbm.empty() &&
         (!std::isfinite(trace.start_freq_hz) || !std::isfinite(trace.bin_spacing_hz) ||
          trace.bin_spacing_hz <= 0.0 || !std::isfinite(trace.rbw_hz) || trace.rbw_hz <= 0.0 ||
          !std::isfinite(trace.start_freq_hz +
                         static_cast<double>(trace.power_dbm.size() - 1) * trace.bin_spacing_hz)));
    if (bad_geom) return make_error(ErrorCode::InvalidArgument, "Invalid NR5G stitched trace geometry");
    for (float p_dbm : trace.power_dbm) {
        if (!std::isfinite(p_dbm)) {
            return make_error(ErrorCode::InvalidArgument, "NR5G stitched trace has non-finite PSD bin");
        }
    }
    return {};
}

Result<MeasurementResult> NrModule::evaluate_stitched_mask(const SpectrumTrace& trace,
                                                           double center_freq_hz,
                                                           const ParameterMap& params) const {
    if (auto r = validate_nr_stitched_trace(trace, center_freq_hz); !r) {
        return std::unexpected(r.error());
    }
    auto spec = resolve_nr_stitched_mask_spec(params);
    if (!spec) return std::unexpected(spec.error());

    const auto segs = build_nr_fr1_sem_segments(spec->bw_mhz);
    auto eval = threegpp::evaluate_3gpp_sem(trace, center_freq_hz, spec->bw_mhz * 1e6, segs);
    if (eval.evaluated_points == 0) {
        eval.pass = false;
        eval.worst_margin_db = -999.0;
    }
    const auto aclr = threegpp::evaluate_3gpp_aclr(trace, center_freq_hz, spec->aclr_spec);
    const bool aclr_ok = threegpp::check_3gpp_aclr_pass(aclr, spec->aclr_lim_dbc, -33.0, -36.0);

    MeasurementResult res;
    res.standard = "NR5G_MASK";
    res.pass = eval.pass && aclr_ok;
    res.spectrum = trace;
    if (eval.evaluated_points > 0) {
        res.spectrum.mask_segments = threegpp::build_3gpp_sem_mask_overlay(
            res.spectrum, center_freq_hz, spec->bw_mhz * 1e6, segs);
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
        MetricEntry{"ACLR_LIMIT_DBC", spec->aclr_lim_dbc, "dBc"},
        MetricEntry{"STITCHED_SEGMENTS", static_cast<double>(trace.stitched_segments), ""},
    };
    return res;
}

std::span<const ScpiParamRule> NrModule::scpi_param_rules() const noexcept { return kNrScpiRules; }

void NrModule::merge_param_entry(ParameterMap& params, std::string_view key, std::string_view value) const {
    threegpp::merge_3gpp_param_entry(params, key, value);
}

void NrModule::merge_param_map(ParameterMap& dst, const ParameterMap& incoming) const {
    threegpp::merge_3gpp_param_map(dst, incoming);
}

std::shared_ptr<IStandardModule> create_nr_module() { return std::make_shared<NrModule>(); }

} // namespace astrolabe::standards
