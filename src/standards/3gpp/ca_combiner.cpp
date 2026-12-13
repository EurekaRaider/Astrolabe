#include <astrolabe/dsp/rational_resampler.hpp>
#include <astrolabe/dsp/simd_ops.hpp>
#include <astrolabe/standards/3gpp/ca_combiner.hpp>
#include <astrolabe/standards/3gpp/rf_spectrum_time.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <numbers>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace astrolabe::standards::threegpp {

namespace {

[[nodiscard]] std::size_t resolve_upsampled_active_len(const IdealBasebandWaveform& cc,
                                                       std::size_t resampled_len,
                                                       double wide_sample_rate_hz) noexcept {
    if (resampled_len == 0) return 0;
    const std::size_t raw_pkt =
        (cc.packet_samples > 0 && cc.packet_samples <= cc.samples.size()) ? cc.packet_samples
                                                                          : cc.samples.size();
    if (raw_pkt >= cc.samples.size()) return resampled_len;
    const double ratio =
        (cc.sample_rate_hz > 0.0) ? (wide_sample_rate_hz / cc.sample_rate_hz) : 1.0;
    const auto scaled = static_cast<std::size_t>(
        std::max(1.0, std::round(static_cast<double>(raw_pkt) * ratio)));
    return std::min(resampled_len, scaled);
}

[[nodiscard]] std::vector<ComplexF> tile_and_shift_carrier(std::span<const ComplexF> up_iq,
                                                           std::size_t src_active_len,
                                                           std::size_t dst_active_len,
                                                           std::size_t total_len,
                                                           double offset_hz,
                                                           double wide_sample_rate_hz) {
    std::vector<ComplexF> out(total_len, ComplexF{0.0f, 0.0f});
    const std::size_t wrap_len = std::max<std::size_t>(1, std::min(src_active_len, up_iq.size()));
    for (std::size_t i = 0; i < dst_active_len; ++i) {
        out[i] = up_iq[i % wrap_len];
    }
    dsp::frequency_shift_inplace(
        std::span<ComplexF>(out.data(), dst_active_len),
        2.0 * std::numbers::pi * offset_hz / wide_sample_rate_hz, 0.0);
    return out;
}

[[nodiscard]] ResourceBlockProfile merge_2cc_rb_profiles(const MeasurementResult& cc0,
                                                         const MeasurementResult& cc1,
                                                         double p0_dbm,
                                                         double p1_dbm) {
    const auto& r0 = cc0.rb_profile;
    const auto& r1 = cc1.rb_profile;
    const bool ok0 = r0.total_rb > 0 && r0.rb_power_dbc.size() == r0.total_rb &&
                     r0.rb_allocated.size() == r0.total_rb;
    const bool ok1 = r1.total_rb > 0 && r1.rb_power_dbc.size() == r1.total_rb &&
                     r1.rb_allocated.size() == r1.total_rb;
    if (ok0 && !ok1) return r0;
    if (!ok0 && ok1) return r1;
    if (!ok0 && !ok1) return {};

    auto alloc_cnt = [](const ResourceBlockProfile& r) {
        std::size_t cnt = 0;
        for (std::uint8_t a : r.rb_allocated) cnt += (a != 0 ? 1u : 0u);
        return std::max<std::size_t>(1, cnt);
    };
    const double psd0_db =
        p0_dbm -
        10.0 * std::log10(static_cast<double>(alloc_cnt(r0)) * std::max(1.0, r0.scs_khz));
    const double psd1_db =
        p1_dbm -
        10.0 * std::log10(static_cast<double>(alloc_cnt(r1)) * std::max(1.0, r1.scs_khz));
    const double peak_psd_db = std::max(psd0_db, psd1_db);
    const float off0_db = static_cast<float>(
        std::isfinite(psd0_db - peak_psd_db) ? (psd0_db - peak_psd_db) : 0.0);
    const float off1_db = static_cast<float>(
        std::isfinite(psd1_db - peak_psd_db) ? (psd1_db - peak_psd_db) : 0.0);

    ResourceBlockProfile out;
    out.total_rb = r0.total_rb + r1.total_rb;
    out.cc_split_rb = r0.total_rb;
    out.scs_khz = r0.scs_khz;
    out.rb_power_dbc.reserve(out.total_rb);
    for (float v : r0.rb_power_dbc) out.rb_power_dbc.push_back(std::clamp(v + off0_db, -85.0f, 20.0f));
    for (float v : r1.rb_power_dbc) out.rb_power_dbc.push_back(std::clamp(v + off1_db, -85.0f, 20.0f));
    out.rb_allocated = r0.rb_allocated;
    out.rb_allocated.insert(out.rb_allocated.end(), r1.rb_allocated.begin(), r1.rb_allocated.end());
    return out;
}

[[nodiscard]] double metric_or_default(const MeasurementResult& r,
                                       std::string_view key,
                                       double fallback = 0.0) noexcept {
    const auto* m = r.find_metric(key);
    return m ? m->value : fallback;
}

void populate_2cc_metrics(const MeasurementResult& cc0,
                          const MeasurementResult& cc1,
                          double p_rms_dbm,
                          double p_peak_dbm,
                          double agg_obw_hz,
                          const AclrResult& aclr,
                          const SemEvalResult& sem,
                          double aclr_limit_dbc,
                          std::vector<MetricEntry>& metrics_out) {
    const double papr_db = p_peak_dbm - p_rms_dbm;
    const double evm0_pct = metric_or_default(cc0, "EVM_RMS_PCT");
    const double evm1_pct = metric_or_default(cc1, "EVM_RMS_PCT");
    const double comp_evm_pct = std::sqrt(0.5 * (evm0_pct * evm0_pct + evm1_pct * evm1_pct));
    const double comp_evm_db = 20.0 * std::log10(std::max(1e-5, comp_evm_pct / 100.0));
    const double peak_evm_db = std::max(metric_or_default(cc0, "EVM_PEAK_DB", -40.0),
                                        metric_or_default(cc1, "EVM_PEAK_DB", -40.0));
    const double ferr_hz =
        0.5 * (metric_or_default(cc0, "FREQ_ERROR") + metric_or_default(cc1, "FREQ_ERROR"));
    const double bler_pct =
        0.5 * (metric_or_default(cc0, "BLER_PCT") + metric_or_default(cc1, "BLER_PCT"));
    const double p0_dbm = metric_or_default(cc0, "POWER_RMS", p_rms_dbm - 3.0);
    const double p1_dbm = metric_or_default(cc1, "POWER_RMS", p_rms_dbm - 3.0);
    const double evm0_db = 20.0 * std::log10(std::max(1e-5, evm0_pct / 100.0));
    const double evm1_db = 20.0 * std::log10(std::max(1e-5, evm1_pct / 100.0));

    metrics_out = {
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
        MetricEntry{"ACLR_UTRA1_LOWER_DBC", aclr.utra1_lower_dbc, "dBc"},
        MetricEntry{"ACLR_UTRA1_UPPER_DBC", aclr.utra1_upper_dbc, "dBc"},
        MetricEntry{"MASK_PASS", sem.pass ? 1.0 : 0.0, ""},
        MetricEntry{"MASK_MARGIN", sem.worst_margin_db, "dB"},
        MetricEntry{"BLER_PCT", bler_pct, "%"},
        MetricEntry{"CC0_POWER_RMS", p0_dbm, "dBm"},
        MetricEntry{"CC1_POWER_RMS", p1_dbm, "dBm"},
        MetricEntry{"CC0_EVM_RMS_PCT", evm0_pct, "%"},
        MetricEntry{"CC1_EVM_RMS_PCT", evm1_pct, "%"},
        MetricEntry{"CC0_CRC_PASS", metric_or_default(cc0, "CRC_PASS", 1.0), ""},
        MetricEntry{"CC1_CRC_PASS", metric_or_default(cc1, "CRC_PASS", 1.0), ""},
        MetricEntry{"CC0_EVM_RMS_DB", metric_or_default(cc0, "EVM_RMS_DB", evm0_db), "dB"},
        MetricEntry{"CC1_EVM_RMS_DB", metric_or_default(cc1, "EVM_RMS_DB", evm1_db), "dB"},
        MetricEntry{"CC0_PAPR", metric_or_default(cc0, "PAPR", papr_db), "dB"},
        MetricEntry{"CC1_PAPR", metric_or_default(cc1, "PAPR", papr_db), "dB"},
        MetricEntry{"CC0_FREQ_ERROR", metric_or_default(cc0, "FREQ_ERROR", ferr_hz), "Hz"},
        MetricEntry{"CC1_FREQ_ERROR", metric_or_default(cc1, "FREQ_ERROR", ferr_hz), "Hz"},
        MetricEntry{"CC0_OBW_HZ", metric_or_default(cc0, "OBW_HZ", 0.0), "Hz"},
        MetricEntry{"CC1_OBW_HZ", metric_or_default(cc1, "OBW_HZ", 0.0), "Hz"},
        MetricEntry{"ACLR_LIMIT_DBC", aclr_limit_dbc, "dBc"},
    };
}

} // namespace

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
    const double cc0_off_hz = -0.5 * spacing_hz + 0.25 * (bw0_hz - bw1_hz);
    const double cc1_off_hz = cc0_off_hz + spacing_hz;
    return {cc0_off_hz, cc1_off_hz};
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
    if (up0->empty() || up1->empty()) {
        return make_error(ErrorCode::InvalidArgument, "Resampled 2CC waveform is empty");
    }

    const std::size_t act0 = resolve_upsampled_active_len(cc0, up0->size(), wide_sample_rate_hz);
    const std::size_t act1 = resolve_upsampled_active_len(cc1, up1->size(), wide_sample_rate_hz);
    const std::size_t active_len = std::max<std::size_t>(1, std::max(act0, act1));
    const std::size_t idle_len = std::max(up0->size() - act0, up1->size() - act1);
    const std::size_t n_len = std::max(std::max(up0->size(), up1->size()), active_len + idle_len);

    // Tile shorter carrier's active samples (e.g. 0.5 ms 30 kHz SCS across 1.0 ms 15 kHz SCS)
    // before frequency shifting so phase rotation remains strictly continuous across wrap points.
    const auto sh0 = tile_and_shift_carrier(*up0, act0, active_len, n_len, cc0_offset_hz,
                                            wide_sample_rate_hz);
    const auto sh1 = tile_and_shift_carrier(*up1, act1, active_len, n_len, cc1_offset_hz,
                                            wide_sample_rate_hz);

    IdealBasebandWaveform wf;
    wf.standard_name = cc0.standard_name + "_2CC";
    wf.description = cc0.description + " + " + cc1.description;
    wf.sample_rate_hz = wide_sample_rate_hz;
    wf.occupied_bw_hz = aggregated_bw_hz;
    wf.num_channels = 1;
    wf.packet_samples = active_len;
    wf.idle_samples = n_len - active_len;
    wf.samples.resize(n_len);
    for (std::size_t i = 0; i < n_len; ++i) {
        wf.samples[i] = sh0[i] + sh1[i];
    }

    const auto stats = dsp::compute_power_stats_mw(
        std::span<const ComplexF>(wf.samples.data(), wf.packet_samples));
    const float inv_rms =
        (stats.mean_mw > 1e-20) ? static_cast<float>(1.0 / std::sqrt(stats.mean_mw)) : 1.0f;
    for (auto& s : wf.samples) s *= inv_rms;
    const auto norm_stats = dsp::compute_power_stats_mw(
        std::span<const ComplexF>(wf.samples.data(), wf.packet_samples));
    wf.papr_db =
        10.0 * std::log10(std::max(1.0, norm_stats.peak_mw / std::max(1e-12, norm_stats.mean_mw)));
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
                                            std::span<const SemLimitSegment> agg_sem_segments,
                                            dsp::IFftBackend& fft,
                                            double aclr_limit_dbc) {
    const auto wide_iq = wide_burst.channel_view(0);
    const auto pwr = dsp::compute_power_stats_mw(wide_iq);
    const double p_rms_dbm = 10.0 * std::log10(std::max(1e-20, pwr.mean_mw));
    const double p_peak_dbm = 10.0 * std::log10(std::max(1e-20, pwr.peak_mw));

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
    aclr_spec.utra1_offset_hz = 0.5 * aggregated_bw_hz + 2.5e6;
    aclr_spec.utra2_offset_hz = 0.5 * aggregated_bw_hz + 7.5e6;
    const auto aclr = evaluate_3gpp_aclr(*tr_res, wide_burst.meta.center_freq_hz, aclr_spec);
    auto sem = evaluate_3gpp_sem(
        *tr_res, wide_burst.meta.center_freq_hz, aggregated_bw_hz, agg_sem_segments);
    if (sem.evaluated_points == 0) {
        sem.pass = false;
        sem.worst_margin_db = -999.0;
    }
    tr_res->mask_segments = build_3gpp_sem_mask_overlay(
        *tr_res, wide_burst.meta.center_freq_hz, aggregated_bw_hz, sem.reference_power_dbm,
        agg_sem_segments);

    const bool aclr_ok = !aclr.available || (aclr.worst_adj_dbc <= aclr_limit_dbc);
    const double p0_dbm = metric_or_default(cc0, "POWER_RMS", p_rms_dbm - 3.0);
    const double p1_dbm = metric_or_default(cc1, "POWER_RMS", p_rms_dbm - 3.0);

    MeasurementResult out;
    out.standard = standard_label;
    out.pass = cc0.pass && cc1.pass && sem.pass && aclr_ok;
    out.center_freq_hz = wide_burst.meta.center_freq_hz;
    out.calibration_version = wide_burst.meta.calibration_version;
    out.applied_fixture_loss_db = wide_burst.meta.applied_fixture_loss_db;
    out.hw_gain_db = wide_burst.meta.hw_gain_db;
    out.spectrum = std::move(*tr_res);
    out.constellation = cc0.constellation;
    out.constellation.insert(out.constellation.end(), cc1.constellation.begin(),
                             cc1.constellation.end());
    out.rb_profile = merge_2cc_rb_profiles(cc0, cc1, p0_dbm, p1_dbm);
    populate_2cc_metrics(cc0, cc1, p_rms_dbm, p_peak_dbm, agg_obw_hz, aclr, sem, aclr_limit_dbc,
                         out.metrics);
    return out;
}

} // namespace astrolabe::standards::threegpp
