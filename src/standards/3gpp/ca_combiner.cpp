#include <astrolabe/dsp/rational_resampler.hpp>
#include <astrolabe/dsp/simd_ops.hpp>
#include <astrolabe/standards/3gpp/ca_combiner.hpp>
#include <astrolabe/standards/3gpp/rf_spectrum_time.hpp>

#include <algorithm>
#include <cmath>
#include <numbers>

namespace astrolabe::standards::threegpp {

double compute_lte_2cc_spacing_hz(double bw0_mhz, double bw1_mhz) noexcept {
    // 3GPP TS 36.101 §5.7.1A: floor((BW1 + BW2 - 0.1 * |BW1 - BW2|) / 0.6) * 0.3 MHz
    const double raw = (bw0_mhz + bw1_mhz - 0.1 * std::abs(bw0_mhz - bw1_mhz)) / 0.6;
    return std::max(0.3, std::floor(raw + 1e-9) * 0.3) * 1e6;
}

double compute_nr_fr1_2cc_spacing_hz(double bw0_mhz,
                                     double bw1_mhz,
                                     double max_scs_khz) noexcept {
    // 3GPP TS 38.101-1 §5.4.1.2: quantized to step = lcm(15 kHz, scs_max) => 15/30/60 kHz step.
    const double step_mhz = std::max(0.015, max_scs_khz * 1e-3);
    const double nominal_mhz = 0.5 * (bw0_mhz + bw1_mhz);
    return std::floor(nominal_mhz / step_mhz + 1e-9) * step_mhz * 1e6;
}

std::pair<double, double> compute_2cc_center_offsets_hz(double bw0_hz,
                                                        double bw1_hz,
                                                        double spacing_hz) noexcept {
    // Place lower edge of CC0 at -W_agg/2 and upper edge of CC1 at +W_agg/2:
    //   W_agg = spacing + 0.5*(bw0 + bw1)
    //   cc0_center = -W_agg/2 + bw0/2 = -0.5*spacing + 0.25*(bw0 - bw1)
    //   cc1_center = cc0_center + spacing
    const double cc0_off = -0.5 * spacing_hz + 0.25 * (bw0_hz - bw1_hz);
    const double cc1_off = cc0_off + spacing_hz;
    return {cc0_off, cc1_off};
}

Result<IdealBasebandWaveform> combine_2cc_waveforms(const IdealBasebandWaveform& cc0,
                                                    const IdealBasebandWaveform& cc1,
                                                    double cc0_offset_hz,
                                                    double cc1_offset_hz,
                                                    double wide_sample_rate_hz,
                                                    double aggregated_bw_hz) {
    if (cc0.samples.empty() || cc1.samples.empty() || !(wide_sample_rate_hz > 0.0)) {
        return make_error(ErrorCode::InvalidArgument, "Invalid single-CC waveforms for 2CC combine");
    }
    auto up0 = dsp::resample_iq(cc0.samples, cc0.sample_rate_hz, wide_sample_rate_hz);
    if (!up0) return std::unexpected(up0.error());
    auto up1 = dsp::resample_iq(cc1.samples, cc1.sample_rate_hz, wide_sample_rate_hz);
    if (!up1) return std::unexpected(up1.error());

    dsp::frequency_shift_inplace(
        *up0, 2.0 * std::numbers::pi * cc0_offset_hz / wide_sample_rate_hz, 0.0);
    dsp::frequency_shift_inplace(
        *up1, 2.0 * std::numbers::pi * cc1_offset_hz / wide_sample_rate_hz, 0.0);

    const std::size_t n_len = std::min(up0->size(), up1->size());
    if (n_len == 0) {
        return make_error(ErrorCode::InvalidArgument, "Resampled 2CC waveform is empty");
    }

    IdealBasebandWaveform wf;
    wf.standard_name = cc0.standard_name + "_2CC";
    wf.description = cc0.description + " + " + cc1.description;
    wf.sample_rate_hz = wide_sample_rate_hz;
    wf.occupied_bw_hz = aggregated_bw_hz;
    wf.num_channels = 1;
    wf.samples.resize(n_len);
    for (std::size_t i = 0; i < n_len; ++i) {
        wf.samples[i] = (*up0)[i] + (*up1)[i];
    }

    const double ratio0 = (cc0.sample_rate_hz > 0.0) ? (wide_sample_rate_hz / cc0.sample_rate_hz) : 1.0;
    wf.packet_samples = std::min<std::size_t>(
        n_len, std::max<std::size_t>(1, static_cast<std::size_t>(std::round(cc0.packet_samples * ratio0))));
    wf.idle_samples = n_len - wf.packet_samples;

    const auto stats = dsp::compute_power_stats_mw(
        std::span<const ComplexF>(wf.samples.data(), wf.packet_samples));
    const float inv_rms =
        (stats.mean_mw > 1e-20) ? static_cast<float>(1.0 / std::sqrt(stats.mean_mw)) : 1.0f;
    for (auto& s : wf.samples) {
        s *= inv_rms;
    }
    const auto norm_stats = dsp::compute_power_stats_mw(
        std::span<const ComplexF>(wf.samples.data(), wf.packet_samples));
    wf.papr_db = 10.0 * std::log10(std::max(1.0, norm_stats.peak_mw / std::max(1e-12, norm_stats.mean_mw)));
    return wf;
}

Result<CalibratedIqBurst> extract_cc_subburst(const CalibratedIqBurst& wide_burst,
                                              double cc_offset_hz,
                                              double target_cc_sample_rate_hz,
                                              double cc_bw_hz) {
    const auto wide_ch = wide_burst.channel_view(0);
    if (wide_ch.empty() || !(wide_burst.meta.sample_rate_hz > 0.0) ||
        !(target_cc_sample_rate_hz > 0.0)) {
        return make_error(ErrorCode::InvalidArgument, "Invalid wideband burst for CC extraction");
    }
    if (std::abs(cc_offset_hz) + 0.5 * cc_bw_hz > 0.5 * wide_burst.meta.sample_rate_hz * 1.02) {
        return make_error(ErrorCode::InvalidArgument,
                          "Wideband sample rate insufficient to cover 2CC component offset");
    }

    std::vector<ComplexF> shifted(wide_ch.begin(), wide_ch.end());
    dsp::frequency_shift_inplace(
        shifted, -2.0 * std::numbers::pi * cc_offset_hz / wide_burst.meta.sample_rate_hz, 0.0);

    auto resampled =
        dsp::resample_iq(shifted, wide_burst.meta.sample_rate_hz, target_cc_sample_rate_hz);
    if (!resampled) return std::unexpected(resampled.error());

    CalibratedIqBurst sub;
    sub.meta = wide_burst.meta;
    sub.meta.center_freq_hz = wide_burst.meta.center_freq_hz + cc_offset_hz;
    sub.meta.sample_rate_hz = target_cc_sample_rate_hz;
    sub.meta.bandwidth_hz = cc_bw_hz;
    sub.meta.num_channels = 1;
    sub.meta.samples_per_channel = resampled->size();
    sub.samples = std::move(*resampled);
    return sub;
}

Result<MeasurementResult> merge_2cc_results(const std::string& standard_label,
                                            const CalibratedIqBurst& wide_burst,
                                            const MeasurementResult& cc0,
                                            const MeasurementResult& cc1,
                                            double aggregated_bw_hz,
                                            dsp::IFftBackend& fft) {
    const auto wide_iq = wide_burst.channel_view(0);
    const auto pwr = dsp::compute_power_stats_mw(wide_iq);
    const double p_rms_dbm = 10.0 * std::log10(std::max(1e-20, pwr.mean_mw));
    const double p_peak_dbm = 10.0 * std::log10(std::max(1e-20, pwr.peak_mw));
    const double papr_db = p_peak_dbm - p_rms_dbm;

    auto tr_res = build_burst_spectrum_trace(
        wide_iq, wide_burst.meta.center_freq_hz, wide_burst.meta.sample_rate_hz, fft, 4096);
    if (!tr_res) return std::unexpected(tr_res.error());
    const double agg_obw_hz =
        compute_obw_99_hz(*tr_res, wide_burst.meta.center_freq_hz, 0.55 * aggregated_bw_hz);

    AclrSpec aclr_spec;
    aclr_spec.carrier_bw_hz = aggregated_bw_hz;
    aclr_spec.main_integ_bw_hz = 0.94 * aggregated_bw_hz;
    aclr_spec.adj_offset_hz = aggregated_bw_hz;
    aclr_spec.adj_integ_bw_hz = 0.94 * aggregated_bw_hz;
    const auto aclr = evaluate_3gpp_aclr(*tr_res, wide_burst.meta.center_freq_hz, aclr_spec);

    auto get_val = [](const MeasurementResult& r, std::string_view k, double def = 0.0) -> double {
        const auto* m = r.find_metric(k);
        return m ? m->value : def;
    };
    const double evm0_pct = get_val(cc0, "EVM_RMS_PCT");
    const double evm1_pct = get_val(cc1, "EVM_RMS_PCT");
    const double comp_evm_pct = std::sqrt(0.5 * (evm0_pct * evm0_pct + evm1_pct * evm1_pct));
    const double comp_evm_db = 20.0 * std::log10(std::max(1e-5, comp_evm_pct / 100.0));
    const double peak_evm_db =
        std::max(get_val(cc0, "EVM_PEAK_DB", -40.0), get_val(cc1, "EVM_PEAK_DB", -40.0));
    const double ferr_hz = 0.5 * (get_val(cc0, "FREQ_ERROR") + get_val(cc1, "FREQ_ERROR"));
    const double bler_pct = 0.5 * (get_val(cc0, "BLER_PCT") + get_val(cc1, "BLER_PCT"));
    const double mask_margin =
        std::min(get_val(cc0, "MASK_MARGIN", 10.0), get_val(cc1, "MASK_MARGIN", 10.0));
    const double mask_pass =
        (get_val(cc0, "MASK_PASS", 1.0) >= 0.5 && get_val(cc1, "MASK_PASS", 1.0) >= 0.5) ? 1.0 : 0.0;

    MeasurementResult out;
    out.standard = standard_label;
    out.pass = cc0.pass && cc1.pass;
    out.center_freq_hz = wide_burst.meta.center_freq_hz;
    out.calibration_version = wide_burst.meta.calibration_version;
    out.applied_fixture_loss_db = wide_burst.meta.applied_fixture_loss_db;
    out.hw_gain_db = wide_burst.meta.hw_gain_db;
    out.spectrum = std::move(*tr_res);
    out.constellation = cc0.constellation;
    out.constellation.insert(out.constellation.end(), cc1.constellation.begin(),
                             cc1.constellation.end());

    out.metrics = {
        MetricEntry{"POWER_RMS", p_rms_dbm, "dBm"},
        MetricEntry{"EVM_RMS_PCT", comp_evm_pct, "%"},
        MetricEntry{"EVM_RMS_DB", comp_evm_db, "dB"},
        MetricEntry{"EVM_PEAK_DB", peak_evm_db, "dB"},
        MetricEntry{"POWER_PEAK", p_peak_dbm, "dBm"},
        MetricEntry{"PAPR", papr_db, "dB"},
        MetricEntry{"FREQ_ERROR", ferr_hz, "Hz"},
        MetricEntry{"OBW_HZ", agg_obw_hz, "Hz"},
        MetricEntry{"ACP_ADJ1", aclr.adj_lower_dbc, "dBc"},
        MetricEntry{"ACP_ADJ2", aclr.adj_upper_dbc, "dBc"},
        MetricEntry{"MASK_PASS", mask_pass, ""},
        MetricEntry{"MASK_MARGIN", mask_margin, "dB"},
        MetricEntry{"BLER_PCT", bler_pct, "%"},
        MetricEntry{"CC0_POWER_RMS", get_val(cc0, "POWER_RMS", p_rms_dbm - 3.0), "dBm"},
        MetricEntry{"CC1_POWER_RMS", get_val(cc1, "POWER_RMS", p_rms_dbm - 3.0), "dBm"},
        MetricEntry{"CC0_EVM_RMS_PCT", evm0_pct, "%"},
        MetricEntry{"CC1_EVM_RMS_PCT", evm1_pct, "%"},
        MetricEntry{"CC0_CRC_PASS", get_val(cc0, "CRC_PASS", 1.0), ""},
        MetricEntry{"CC1_CRC_PASS", get_val(cc1, "CRC_PASS", 1.0), ""},
    };
    return out;
}

} // namespace astrolabe::standards::threegpp
