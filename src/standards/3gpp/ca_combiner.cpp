#include <astrolabe/dsp/fft.hpp>
#include <astrolabe/dsp/fir_filter.hpp>
#include <astrolabe/dsp/rational_resampler.hpp>
#include <astrolabe/dsp/simd_ops.hpp>
#include <astrolabe/standards/3gpp/ca_combiner.hpp>
#include <astrolabe/standards/3gpp/phy_common.hpp>
#include <astrolabe/standards/3gpp/rf_spectrum_time.hpp>

#include <algorithm>
#include <array>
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

// 3GPP TS 38.101-1 Table 5.3.3-1 exact FR1 minimum guardband (MHz).
[[nodiscard]] double nr_fr1_min_guardband_mhz(double bw_mhz, double scs_khz) noexcept {
    const int bw_i = static_cast<int>(std::llround(bw_mhz));
    const int scs_i = static_cast<int>(std::llround(scs_khz));
    const double scs_mhz = std::max(0.015, scs_khz * 1e-3);
    for (const auto& e : kNrFr1CanonicalRbTable) {
        if (e.bw_mhz == bw_i && e.scs_khz == scs_i) {
            return 0.5 * (bw_mhz - 12.0 * static_cast<double>(e.max_rb) * scs_mhz) - 0.5 * scs_mhz;
        }
    }
    return 0.05 * bw_mhz;
}

[[nodiscard]] std::size_t native_active_samples(const IdealBasebandWaveform& cc) noexcept {
    return (cc.packet_samples > 0 && cc.packet_samples <= cc.samples.size()) ? cc.packet_samples
                                                                             : cc.samples.size();
}

// Tile shorter periodic carrier active slot at its native sample rate BEFORE polyphase resampling
// so mixed-numerology wrap points (e.g. 0.5 ms 30 kHz + 1.0 ms 15 kHz) incur zero FIR transients.
[[nodiscard]] Result<std::pair<std::vector<ComplexF>, std::size_t>>
tile_and_resample_cc(const IdealBasebandWaveform& cc,
                     double target_active_s,
                     double target_idle_s,
                     double wide_sample_rate_hz) {
    const std::size_t act_native = std::max<std::size_t>(1, native_active_samples(cc));
    const auto tiled_act_native = static_cast<std::size_t>(
        std::max(1.0, std::round(target_active_s * cc.sample_rate_hz)));
    const auto tiled_idle_native = static_cast<std::size_t>(
        std::max(0.0, std::round(target_idle_s * cc.sample_rate_hz)));

    std::vector<ComplexF> native_buf(tiled_act_native + tiled_idle_native, ComplexF{0.0f, 0.0f});
    for (std::size_t i = 0; i < tiled_act_native; ++i) {
        native_buf[i] = cc.samples[i % act_native];
    }
    auto up = dsp::resample_iq(native_buf, cc.sample_rate_hz, wide_sample_rate_hz);
    if (!up) return std::unexpected(up.error());
    if (up->empty()) {
        return make_error(ErrorCode::InvalidArgument, "Resampled 2CC waveform is empty");
    }
    const std::size_t up_act = (tiled_idle_native == 0)
                                   ? up->size()
                                   : std::min<std::size_t>(
                                         up->size(),
                                         static_cast<std::size_t>(std::max(
                                             1.0, std::round(target_active_s * wide_sample_rate_hz))));
    return std::make_pair(std::move(*up), up_act);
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
        MetricEntry{"ACLR_UTRA2_LOWER_DBC", aclr.utra2_lower_dbc, "dBc"},
        MetricEntry{"ACLR_UTRA2_UPPER_DBC", aclr.utra2_upper_dbc, "dBc"},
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

[[nodiscard]] std::span<const ComplexF> gate_2cc_active_iq(std::span<const ComplexF> wide_iq,
                                                           double fs_hz) noexcept {
    const double raw_blk =
        (std::isfinite(fs_hz) && fs_hz > 0.0) ? std::clamp(fs_hz * 10e-6, 32.0, 4096.0) : 32.0;
    const auto blk_samples = static_cast<std::size_t>(raw_blk);
    const std::size_t n_blk = wide_iq.size() / blk_samples;
    if (n_blk < 4) return wide_iq;

    std::vector<double> blk_mw(n_blk, 0.0);
    double peak_mw = 0.0;
    for (std::size_t b = 0; b < n_blk; ++b) {
        blk_mw[b] = dsp::compute_power_stats_mw(wide_iq.subspan(b * blk_samples, blk_samples)).mean_mw;
        peak_mw = std::max(peak_mw, blk_mw[b]);
    }
    if (!(peak_mw > 1e-20)) return wide_iq;

    const double on_thresh = 0.02 * peak_mw;
    std::size_t on_cnt = 0;
    std::size_t best_start = 0, best_len = 0, cur_start = 0, cur_len = 0;
    for (std::size_t b = 0; b < n_blk; ++b) {
        if (blk_mw[b] >= on_thresh) {
            ++on_cnt;
            if (cur_len == 0) cur_start = b;
            ++cur_len;
            if (cur_len > best_len) {
                best_start = cur_start;
                best_len = cur_len;
            }
        } else {
            cur_len = 0;
        }
    }
    if (on_cnt == n_blk || best_len == 0) return wide_iq;
    return wide_iq.subspan(best_start * blk_samples, best_len * blk_samples);
}

void apply_rc_channel_mask(std::span<ComplexF> fd, double fs_hz,
                           double f_pass, double f_stop) noexcept {
    const std::size_t n_fft = fd.size(), half = n_fft / 2;
    const double df = fs_hz / static_cast<double>(n_fft);
    for (std::size_t k = 0; k < n_fft; ++k) {
        const double abs_f = static_cast<double>((k <= half) ? k : (n_fft - k)) * df;
        if (abs_f >= f_stop) fd[k] = ComplexF{0.0f, 0.0f};
        else if (abs_f > f_pass) {
            const double t = (abs_f - f_pass) / (f_stop - f_pass);
            fd[k] *= static_cast<float>(0.5 * (1.0 + std::cos(std::numbers::pi * t)));
        }
    }
}

[[nodiscard]] Result<void> apply_cc_channel_select_filter(std::vector<ComplexF>& iq, double fs_hz,
                                                          double cc_bw_hz, double cc_occupied_bw_hz,
                                                          double adjacent_edge_hz) {
    if (iq.empty() || !(cc_bw_hz > 0.0)) return {};
    double f_pass = 0.492 * cc_bw_hz;
    double f_stop = std::min(0.498 * fs_hz, std::max(f_pass + 1e3, 0.504 * cc_bw_hz));
    const double pass_half = 0.5 * cc_occupied_bw_hz;
    const double eff_adj = std::min(adjacent_edge_hz, 0.5 * fs_hz);
    if (cc_occupied_bw_hz > 0.0 && eff_adj > pass_half) {
        const double gap = std::max(2.0e3, eff_adj - pass_half);
        f_pass = pass_half + 0.15 * gap;
        f_stop = std::min(0.498 * fs_hz, pass_half + 0.85 * gap);
    }
    if (!(f_stop > f_pass) || f_pass >= 0.495 * fs_hz) return {};
    auto fft = dsp::create_default_fft_backend();
    if (iq.size() > (1u << 20)) {
        constexpr std::size_t kBlkFft = 65536, kHalfOv = 4096, kStep = kBlkFft - 2 * kHalfOv;
        std::vector<ComplexF> td(kBlkFft), fd(kBlkFft), out(iq.size());
        for (std::size_t pos = 0; pos < iq.size(); pos += kStep) {
            std::fill(td.begin(), td.end(), ComplexF{0.0f, 0.0f});
            const std::size_t src0 = (pos >= kHalfOv) ? (pos - kHalfOv) : 0;
            const std::size_t dst0 = (pos >= kHalfOv) ? 0 : (kHalfOv - pos);
            const std::size_t copy_n = std::min(iq.size() - src0, kBlkFft - dst0);
            std::copy_n(iq.begin() + static_cast<std::ptrdiff_t>(src0), copy_n,
                        td.begin() + static_cast<std::ptrdiff_t>(dst0));
            if (auto r = fft->forward(td, fd); !r) return r;
            apply_rc_channel_mask(fd, fs_hz, f_pass, f_stop);
            if (auto r = fft->inverse(fd, td); !r) return r;
            std::copy_n(td.begin() + static_cast<std::ptrdiff_t>(kHalfOv),
                        std::min(kStep, iq.size() - pos),
                        out.begin() + static_cast<std::ptrdiff_t>(pos));
        }
        iq = std::move(out);
        return {};
    }
    const std::size_t pad = std::clamp<std::size_t>(iq.size() / 4, 256, 4096);
    std::size_t n_fft = 1024;
    while (n_fft < iq.size() + pad) n_fft <<= 1;
    std::vector<ComplexF> td(n_fft, ComplexF{0.0f, 0.0f}), fd(n_fft);
    std::copy(iq.begin(), iq.end(), td.begin());
    if (auto r = fft->forward(td, fd); !r) return r;
    apply_rc_channel_mask(fd, fs_hz, f_pass, f_stop);
    if (auto r = fft->inverse(fd, td); !r) return r;
    std::copy_n(td.begin(), iq.size(), iq.begin());
    return {};
}

} // namespace

double compute_lte_2cc_spacing_hz(double bw0_mhz, double bw1_mhz) noexcept {
    // 3GPP TS 36.101 §5.7.1A: floor((BW1 + BW2 - 0.1 * |BW1 - BW2|) / 0.6) * 0.3 MHz
    const double raw = (bw0_mhz + bw1_mhz - 0.1 * std::abs(bw0_mhz - bw1_mhz)) / 0.6;
    return std::max(0.3, std::floor(raw + 1e-9) * 0.3) * 1e6;
}

double compute_nr_fr1_2cc_spacing_hz(double bw0_mhz,
                                     double bw1_mhz,
                                     double max_scs_khz,
                                     double scs0_khz,
                                     double scs1_khz) noexcept {
    // 3GPP TS 38.101-1 §5.4A.1: floor((BW0 + BW1 - 2 * |GB0 - GB1|) / (2 * step)) * step.
    const double eff_scs0 = (scs0_khz > 0.0) ? scs0_khz : max_scs_khz;
    const double eff_scs1 = (scs1_khz > 0.0) ? scs1_khz : max_scs_khz;
    const double step_mhz = std::max(0.015, std::max({max_scs_khz, eff_scs0, eff_scs1}) * 1e-3);
    const double gb_diff_mhz =
        std::abs(nr_fr1_min_guardband_mhz(bw0_mhz, eff_scs0) -
                 nr_fr1_min_guardband_mhz(bw1_mhz, eff_scs1));
    const double nominal_mhz = std::max(step_mhz, 0.5 * (bw0_mhz + bw1_mhz - 2.0 * gb_diff_mhz));
    return std::floor(nominal_mhz / step_mhz + 1e-9) * step_mhz * 1e6;
}

std::pair<double, double> compute_2cc_center_offsets_hz(double bw0_hz,
                                                        double bw1_hz,
                                                        double spacing_hz) noexcept {
    const double cc0_off_hz = -0.5 * spacing_hz + 0.25 * (bw0_hz - bw1_hz);
    const double cc1_off_hz = cc0_off_hz + spacing_hz;
    return {cc0_off_hz, cc1_off_hz};
}

[[nodiscard]] Result<void> validate_2cc_combine_inputs(const IdealBasebandWaveform& cc0,
                                                       const IdealBasebandWaveform& cc1,
                                                       double cc0_offset_hz,
                                                       double cc1_offset_hz,
                                                       double wide_sample_rate_hz,
                                                       double aggregated_bw_hz) {
    if (cc0.samples.empty() || cc1.samples.empty() || !std::isfinite(cc0.sample_rate_hz) ||
        !(cc0.sample_rate_hz > 0.0) || !std::isfinite(cc1.sample_rate_hz) ||
        !(cc1.sample_rate_hz > 0.0) || !std::isfinite(wide_sample_rate_hz) ||
        !(wide_sample_rate_hz > 0.0) || !std::isfinite(cc0_offset_hz) ||
        !std::isfinite(cc1_offset_hz) || !std::isfinite(aggregated_bw_hz) ||
        !(aggregated_bw_hz > 0.0) || !std::isfinite(cc0.occupied_bw_hz) ||
        cc0.occupied_bw_hz < 0.0 || !std::isfinite(cc1.occupied_bw_hz) ||
        cc1.occupied_bw_hz < 0.0) {
        return make_error(ErrorCode::InvalidArgument, "Invalid single-CC waveforms for 2CC combine");
    }
    const double req_half_span_hz =
        std::max({0.5 * aggregated_bw_hz,
                  std::abs(cc0_offset_hz) + 0.5 * cc0.occupied_bw_hz,
                  std::abs(cc1_offset_hz) + 0.5 * cc1.occupied_bw_hz});
    if (0.5 * wide_sample_rate_hz + 0.5 < req_half_span_hz) {
        return make_error(ErrorCode::InvalidArgument,
                          "Wideband sample rate below Nyquist for 2CC carrier offsets/bandwidths");
    }
    return {};
}

Result<IdealBasebandWaveform> combine_2cc_waveforms(const IdealBasebandWaveform& cc0,
                                                    const IdealBasebandWaveform& cc1,
                                                    double cc0_offset_hz,
                                                    double cc1_offset_hz,
                                                    double wide_sample_rate_hz,
                                                    double aggregated_bw_hz) {
    if (auto r = validate_2cc_combine_inputs(cc0, cc1, cc0_offset_hz, cc1_offset_hz,
                                             wide_sample_rate_hz, aggregated_bw_hz);
        !r) {
        return std::unexpected(r.error());
    }
    const std::size_t act0_n = native_active_samples(cc0);
    const std::size_t act1_n = native_active_samples(cc1);
    const double dur_act_s = std::max(static_cast<double>(act0_n) / cc0.sample_rate_hz,
                                      static_cast<double>(act1_n) / cc1.sample_rate_hz);
    const double dur_idle_s =
        std::max(static_cast<double>(cc0.samples.size() - act0_n) / cc0.sample_rate_hz,
                 static_cast<double>(cc1.samples.size() - act1_n) / cc1.sample_rate_hz);

    auto up0 = tile_and_resample_cc(cc0, dur_act_s, dur_idle_s, wide_sample_rate_hz);
    if (!up0) return std::unexpected(up0.error());
    auto up1 = tile_and_resample_cc(cc1, dur_act_s, dur_idle_s, wide_sample_rate_hz);
    if (!up1) return std::unexpected(up1.error());

    const std::size_t active_len = std::max<std::size_t>(1, std::min(up0->second, up1->second));
    const std::size_t n_len = std::max(active_len, std::max(up0->first.size(), up1->first.size()));
    up0->first.resize(n_len, ComplexF{0.0f, 0.0f});
    up1->first.resize(n_len, ComplexF{0.0f, 0.0f});
    dsp::frequency_shift_inplace(up0->first,
                                 2.0 * std::numbers::pi * cc0_offset_hz / wide_sample_rate_hz, 0.0);
    dsp::frequency_shift_inplace(up1->first,
                                 2.0 * std::numbers::pi * cc1_offset_hz / wide_sample_rate_hz, 0.0);

    IdealBasebandWaveform wf{cc0.standard_name + "_2CC",
                             cc0.description + " + " + cc1.description,
                             wide_sample_rate_hz,
                             aggregated_bw_hz,
                             0.0,
                             1,
                             active_len,
                             n_len - active_len,
                             std::vector<ComplexF>(n_len)};
    for (std::size_t i = 0; i < n_len; ++i) wf.samples[i] = up0->first[i] + up1->first[i];

    const auto stats = dsp::compute_power_stats_mw(std::span<const ComplexF>(wf.samples.data(), active_len));
    const float inv_rms = (stats.mean_mw > 1e-20) ? static_cast<float>(1.0 / std::sqrt(stats.mean_mw)) : 1.0f;
    for (auto& s : wf.samples) s *= inv_rms;
    const auto norm_stats =
        dsp::compute_power_stats_mw(std::span<const ComplexF>(wf.samples.data(), active_len));
    wf.papr_db =
        10.0 * std::log10(std::max(1.0, norm_stats.peak_mw / std::max(1e-12, norm_stats.mean_mw)));
    return wf;
}

Result<CalibratedIqBurst> extract_cc_subburst(const CalibratedIqBurst& wide_burst,
                                              double cc_offset_hz,
                                              double target_cc_sample_rate_hz,
                                              double cc_bw_hz,
                                              double cc_occupied_bw_hz,
                                              double adjacent_edge_hz) {
    const auto wide_ch = wide_burst.channel_view(0);
    if (wide_ch.empty() || !std::isfinite(wide_burst.meta.sample_rate_hz) ||
        !(wide_burst.meta.sample_rate_hz > 0.0) || !std::isfinite(target_cc_sample_rate_hz) ||
        !(target_cc_sample_rate_hz > 0.0) || !std::isfinite(cc_offset_hz) ||
        !std::isfinite(cc_bw_hz) || cc_bw_hz < 0.0 || !std::isfinite(cc_occupied_bw_hz) ||
        cc_occupied_bw_hz < 0.0 || !std::isfinite(adjacent_edge_hz) || adjacent_edge_hz < 0.0 ||
        !dsp::all_finite_iq(wide_ch)) {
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
    if (auto f_res = apply_cc_channel_select_filter(
            *resampled, target_cc_sample_rate_hz, cc_bw_hz, cc_occupied_bw_hz, adjacent_edge_hz);
        !f_res) {
        return std::unexpected(f_res.error());
    }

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
    auto wide_iq_res = validate_3gpp_burst_iq(wide_burst, standard_label);
    if (!wide_iq_res) return std::unexpected(wide_iq_res.error());
    const auto active_iq = gate_2cc_active_iq(*wide_iq_res, wide_burst.meta.sample_rate_hz);
    const auto pwr = dsp::compute_power_stats_mw(active_iq);
    const double p_rms_dbm = 10.0 * std::log10(std::max(1e-20, pwr.mean_mw));
    const double p_peak_dbm = 10.0 * std::log10(std::max(1e-20, pwr.peak_mw));

    auto tr_res = build_burst_spectrum_trace(
        active_iq, wide_burst.meta.center_freq_hz, wide_burst.meta.sample_rate_hz, fft, 4096);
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
        *tr_res, wide_burst.meta.center_freq_hz, aggregated_bw_hz, agg_sem_segments);

    const bool aclr_ok = (!aclr.available || (aclr.worst_adj_dbc <= aclr_limit_dbc)) &&
                         (!aclr.utra1_available || (std::max(aclr.utra1_lower_dbc, aclr.utra1_upper_dbc) <= -33.0)) &&
                         (!aclr.utra2_available || (std::max(aclr.utra2_lower_dbc, aclr.utra2_upper_dbc) <= -36.0));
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
