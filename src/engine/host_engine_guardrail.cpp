#include "host_engine_internal.hpp"

#include <astrolabe/dsp/fft.hpp>
#include <astrolabe/dsp/simd_ops.hpp>
#include <astrolabe/dsp/spectrum_stitcher.hpp>

#include <algorithm>
#include <bit>
#include <cmath>
#include <cstddef>
#include <limits>
#include <span>
#include <string>
#include <utility>

namespace astrolabe::engine_detail {

namespace {

[[nodiscard]] float mw_to_dbm_f32(double power_mw) noexcept {
    return static_cast<float>(10.0 * std::log10(std::max(1e-18, power_mw)));
}

// Single-pass O(N) peak-preserving Min/Avg/Max envelope in dBm at the DUT reference plane.
[[nodiscard]] TimeDomainEnvelope compute_time_domain_envelope(std::span<const ComplexF> iq,
                                                              const CalibratedBurstMeta& meta,
                                                              double trigger_level_dbm,
                                                              std::size_t max_buckets = 1024) {
    TimeDomainEnvelope env;
    env.sample_rate_hz = meta.sample_rate_hz;
    env.total_samples = iq.size();
    env.duration_s =
        (meta.sample_rate_hz > 0.0) ? (static_cast<double>(iq.size()) / meta.sample_rate_hz) : 0.0;
    env.trigger_level_dbm = trigger_level_dbm;
    const double ch0_loss_db = !meta.channel_fixture_loss_db.empty()
                                   ? meta.channel_fixture_loss_db[0]
                                   : meta.applied_fixture_loss_db;
    env.adc_full_scale_dbm = meta.adc_full_scale_dbm + ch0_loss_db;
    env.is_saturated = meta.is_saturated;

    if (iq.empty() || max_buckets == 0) return env;

    const std::size_t buckets = std::min(iq.size(), max_buckets);
    env.min_dbm.resize(buckets);
    env.avg_dbm.resize(buckets);
    env.max_dbm.resize(buckets);

    for (std::size_t b = 0; b < buckets; ++b) {
        const std::size_t start = (b * iq.size()) / buckets;
        const std::size_t end = std::max(start + 1, ((b + 1) * iq.size()) / buckets);
        double min_mw = std::numeric_limits<double>::infinity();
        double max_mw = 0.0;
        double sum_mw = 0.0;
        for (std::size_t i = start; i < end; ++i) {
            const double re = static_cast<double>(iq[i].real());
            const double im = static_cast<double>(iq[i].imag());
            const double mw = re * re + im * im;
            min_mw = std::min(min_mw, mw);
            max_mw = std::max(max_mw, mw);
            sum_mw += mw;
        }
        env.min_dbm[b] = mw_to_dbm_f32(min_mw);
        env.avg_dbm[b] = mw_to_dbm_f32(sum_mw / static_cast<double>(end - start));
        env.max_dbm[b] = mw_to_dbm_f32(max_mw);
    }
    return env;
}

[[nodiscard]] double estimate_active_burst_rms_dbm(std::span<const ComplexF> ch_iq,
                                                   const dsp::PowerStats& pstats,
                                                   double ch_rms_dbm,
                                                   double ch_peak_dbm,
                                                   double papr_db) noexcept {
    if (!(pstats.peak_mw > 0.0) || (ch_peak_dbm - ch_rms_dbm) <= (papr_db + 6.0)) {
        return ch_rms_dbm;
    }
    const double gate_thresh_mw = pstats.peak_mw * 0.01;
    double active_sum_mw = 0.0;
    std::size_t active_count = 0;
    for (const auto& s : ch_iq) {
        const double re = static_cast<double>(s.real());
        const double im = static_cast<double>(s.imag());
        const double sample_mw = re * re + im * im;
        if (sample_mw >= gate_thresh_mw) {
            active_sum_mw += sample_mw;
            ++active_count;
        }
    }
    if (active_count == 0) return ch_rms_dbm;
    return 10.0 * std::log10(std::max(1e-20, active_sum_mw / static_cast<double>(active_count)));
}

struct PostCaptureDrSummary {
    double worst_conn_peak_dbm{-std::numeric_limits<double>::infinity()};
    double worst_meas_peak_dbm{-std::numeric_limits<double>::infinity()};
    double best_margin_db{-std::numeric_limits<double>::infinity()};
    double best_meas_rms_dbm{-200.0};
    double best_eff_min_dbm{-200.0};
    double best_loss_db{0.0};
};

[[nodiscard]] PostCaptureDrSummary summarize_post_capture_channels(
    const HardwareCapabilities& caps,
    const SignalCharacteristics& sig,
    const CalibratedIqBurst& burst,
    double bw_hz) noexcept {
    PostCaptureDrSummary sum;
    sum.best_loss_db = burst.meta.applied_fixture_loss_db;
    const std::size_t n_ch = std::max<std::size_t>(1, burst.meta.num_channels);

    for (std::size_t c = 0; c < n_ch; ++c) {
        const auto ch_iq = burst.channel_view(c);
        const auto pstats = dsp::compute_power_stats_mw(ch_iq);
        const double ch_loss_db = (c < burst.meta.channel_fixture_loss_db.size())
                                      ? burst.meta.channel_fixture_loss_db[c]
                                      : burst.meta.applied_fixture_loss_db;
        const double ch_adc_fs_dbm =
            (c < burst.meta.channel_hw_gains_db.size())
                ? std::min(caps.rx_max_peak_input_dbm,
                           caps.rx_zero_dbfs_gain_db - burst.meta.channel_hw_gains_db[c])
                : burst.meta.adc_full_scale_dbm;
        const double ch_rms_dbm = 10.0 * std::log10(std::max(1e-20, pstats.mean_mw));
        const double ch_peak_dbm = 10.0 * std::log10(std::max(1e-20, pstats.peak_mw));
        const double eval_rms_dbm =
            estimate_active_burst_rms_dbm(ch_iq, pstats, ch_rms_dbm, ch_peak_dbm, sig.papr_db);
        const double ch_conn_peak_dbm = ch_peak_dbm - ch_loss_db;
        if (ch_conn_peak_dbm > sum.worst_conn_peak_dbm) {
            sum.worst_conn_peak_dbm = ch_conn_peak_dbm;
            sum.worst_meas_peak_dbm = ch_peak_dbm;
        }
        const double thermal_min_dbm = burst.meta.noise_floor_dbm_hz + 10.0 * std::log10(bw_hz) +
                                       ch_loss_db + sig.min_required_snr_db;
        const double adc_min_dbm =
            ch_adc_fs_dbm + ch_loss_db - caps.rx_instantaneous_dr_db + sig.min_required_snr_db;
        const double ch_eff_min_dbm = std::max(thermal_min_dbm, adc_min_dbm);
        const double margin_db = eval_rms_dbm - ch_eff_min_dbm;
        if (margin_db > sum.best_margin_db) {
            sum.best_margin_db = margin_db;
            sum.best_meas_rms_dbm = eval_rms_dbm;
            sum.best_eff_min_dbm = ch_eff_min_dbm;
            sum.best_loss_db = ch_loss_db;
        }
    }
    return sum;
}

[[nodiscard]] Result<void> make_post_overload_error(const HardwareCapabilities& caps,
                                                    const VsaConfig& cfg,
                                                    const CalibratedBurstMeta& meta,
                                                    const PostCaptureDrSummary& sum) {
    if (cfg.hw_gain_override_db) {
        const double suggested_gain_db =
            std::max(caps.rx_min_gain_db,
                     std::floor(caps.rx_zero_dbfs_gain_db - sum.worst_conn_peak_dbm - 4.0));
        return make_error(
            ErrorCode::DynamicRangeOverload,
            "Signal overdriven (dynamic range overload / ADC clipping): measured peak " +
                fmt_db(sum.worst_meas_peak_dbm) + " dBm (connector " +
                fmt_db(sum.worst_conn_peak_dbm) + " dBm) exceeded ADC/RF ceiling " +
                fmt_db(meta.adc_full_scale_dbm) + " dBm at manual VSA:GAIN=" +
                fmt_db(*cfg.hw_gain_override_db) + " dB. How to fix: lower VSA:GAIN (e.g. to <= " +
                fmt_db(suggested_gain_db) +
                " dB, or set VSA:GAIN AUTO), add external RF attenuation, or reduce DUT TX power.");
    }
    const double suggested_refl_dbm =
        std::min(caps.rx_max_ref_level_dbm, std::ceil(sum.worst_conn_peak_dbm - 2.0));
    return make_error(
        ErrorCode::DynamicRangeOverload,
        "Signal overdriven (dynamic range overload / ADC clipping): measured peak " +
            fmt_db(sum.worst_meas_peak_dbm) + " dBm (connector " +
            fmt_db(sum.worst_conn_peak_dbm) + " dBm) exceeded ADC/RF ceiling " +
            fmt_db(meta.adc_full_scale_dbm) + " dBm. How to fix: raise VSA:REFL (e.g. to >= " +
            fmt_db(suggested_refl_dbm) +
            " dBm), lower VSA:GAIN (or set VSA:GAIN AUTO), add external RF attenuation, or "
            "reduce DUT TX power.");
}

[[nodiscard]] Result<void> make_post_underload_error(const HardwareCapabilities& caps,
                                                     const VsaConfig& cfg,
                                                     const SignalCharacteristics& sig,
                                                     double bw_hz,
                                                     const PostCaptureDrSummary& sum) {
    if (cfg.hw_gain_override_db) {
        const double suggested_gain_db = std::min(
            caps.rx_max_gain_db,
            std::ceil((caps.rx_zero_dbfs_gain_db - 6.0) - (sum.best_meas_rms_dbm - sum.best_loss_db)));
        return make_error(
            ErrorCode::DynamicRangeUnderload,
            "Signal underdriven (dynamic range underload): measured signal " +
                fmt_db(sum.best_meas_rms_dbm) + " dBm is below minimum usable floor " +
                fmt_db(sum.best_eff_min_dbm) + " dBm at manual VSA:GAIN=" +
                fmt_db(*cfg.hw_gain_override_db) + " dB. How to fix: raise VSA:GAIN (e.g. to ~" +
                fmt_db(suggested_gain_db) +
                " dB, or set VSA:GAIN AUTO), check RF cable connection, or increase DUT TX power.");
    }
    const double suggested_refl_dbm = std::max(
        caps.rx_min_ref_level_dbm, std::floor((sum.best_meas_rms_dbm - sum.best_loss_db) + 6.0));
    return make_error(
        ErrorCode::DynamicRangeUnderload,
        "Signal underdriven (dynamic range underload): measured signal " +
            fmt_db(sum.best_meas_rms_dbm) + " dBm is below minimum usable floor " +
            fmt_db(sum.best_eff_min_dbm) + " dBm (required SNR " +
            fmt_db(sig.min_required_snr_db) + " dB at BW " + fmt_db(bw_hz / 1e6) +
            " MHz, REFL=" + fmt_db(cfg.ref_level_dbm) +
            " dBm). How to fix: lower VSA:REFL (e.g. to ~" + fmt_db(suggested_refl_dbm) +
            " dBm), raise VSA:GAIN (or set VSA:GAIN AUTO), check RF cable connection, or "
            "increase DUT TX power.");
}

[[nodiscard]] bool has_any_channel_saturation(const CalibratedBurstMeta& meta) noexcept {
    if (meta.is_saturated) return true;
    return std::any_of(meta.channel_saturated.begin(), meta.channel_saturated.end(),
                       [](std::uint8_t v) noexcept { return v != 0u; });
}

} // namespace

Result<void> check_pre_capture_dynamic_range(const HardwareCapabilities& caps,
                                             const VsaConfig& cfg,
                                             const SignalCharacteristics& sig) {
    if (!cfg.hw_gain_override_db) {
        if (cfg.ref_level_dbm > caps.rx_max_ref_level_dbm) {
            return make_error(
                ErrorCode::DynamicRangeOverload,
                "Signal overdriven (dynamic range overload): VSA:REFL (" +
                    fmt_db(cfg.ref_level_dbm) + " dBm) exceeds " + caps.model_name +
                    " max reference level (" + fmt_db(caps.rx_max_ref_level_dbm) +
                    " dBm). How to fix: lower VSA:REFL to <= " +
                    fmt_db(caps.rx_max_ref_level_dbm) +
                    " dBm and insert an external RF attenuator (configured in ROUT:VSA:LOSS) if "
                    "DUT power is higher.");
        }
        if (cfg.ref_level_dbm < caps.rx_min_ref_level_dbm) {
            return make_error(
                ErrorCode::DynamicRangeUnderload,
                "Signal underdriven (dynamic range underload): VSA:REFL (" +
                    fmt_db(cfg.ref_level_dbm) + " dBm) is below " + caps.model_name +
                    " min reference level (" + fmt_db(caps.rx_min_ref_level_dbm) +
                    " dBm). How to fix: raise VSA:REFL to >= " +
                    fmt_db(caps.rx_min_ref_level_dbm) +
                    " dBm, reduce external fixture loss, or use an external low-noise amplifier.");
        }
        const double expected_peak_dbm = cfg.ref_level_dbm + sig.papr_db;
        if (expected_peak_dbm > caps.rx_max_peak_input_dbm) {
            return make_error(
                ErrorCode::DynamicRangeOverload,
                "Signal overdriven (dynamic range overload): expected signal peak (REFL " +
                    fmt_db(cfg.ref_level_dbm) + " + PAPR " + fmt_db(sig.papr_db) + " = " +
                    fmt_db(expected_peak_dbm) + " dBm) exceeds " + caps.model_name +
                    " peak ceiling (" + fmt_db(caps.rx_max_peak_input_dbm) +
                    " dBm). How to fix: add external attenuation, lower VSA:REFL to <= " +
                    fmt_db(caps.rx_max_peak_input_dbm - sig.papr_db) +
                    " dBm, or reduce DUT TX power.");
        }
    }
    if (sig.required_evm_floor_db < caps.typical_evm_floor_db) {
        return make_error(
            ErrorCode::DynamicRangeUnderload,
            "Dynamic range insufficient: signal requires residual EVM floor <= " +
                fmt_db(sig.required_evm_floor_db) + " dB, but " + caps.model_name +
                " hardware floor is " + fmt_db(caps.typical_evm_floor_db) +
                " dB. How to fix: switch to a higher-linearity front-end (e.g. X410 ZBX) or test "
                "a lower modulation order.");
    }
    return {};
}

Result<void> check_post_capture_dynamic_range(const HardwareCapabilities& caps,
                                              const VsaConfig& cfg,
                                              const SignalCharacteristics& sig,
                                              const CalibratedIqBurst& burst) {
    const double bw_hz = std::max(1.0, sig.occupied_bw_hz);
    const auto sum = summarize_post_capture_channels(caps, sig, burst, bw_hz);

    if (has_any_channel_saturation(burst.meta) ||
        sum.worst_conn_peak_dbm > caps.rx_max_peak_input_dbm) {
        return make_post_overload_error(caps, cfg, burst.meta, sum);
    }
    if (sum.best_margin_db < 0.0) {
        return make_post_underload_error(caps, cfg, sig, bw_hz, sum);
    }
    return {};
}

void attach_capture_visuals(MeasurementResult& res,
                            const CalibratedIqBurst& burst,
                            const VsaConfig& cfg) {
    res.center_freq_hz = burst.meta.center_freq_hz;
    res.applied_fixture_loss_db = burst.meta.applied_fixture_loss_db;
    res.hw_gain_db = burst.meta.hw_gain_db;
    if (res.calibration_version == 0) res.calibration_version = burst.meta.calibration_version;
    if (res.timestamp_ms == 0) res.timestamp_ms = utc_now_epoch_ms();

    const auto iq = burst.channel_view(0);
    if (iq.empty()) return;
    if (res.time_domain.avg_dbm.empty()) {
        res.time_domain = compute_time_domain_envelope(iq, burst.meta, cfg.trigger_level_dbm, 1024);
    }
    if (res.spectrum.power_dbm.empty() && iq.size() >= 64 && burst.meta.sample_rate_hz > 0.0) {
        const std::size_t slice_len = std::min<std::size_t>(iq.size(), 16384);
        const std::size_t n_fft = std::clamp<std::size_t>(std::bit_floor(slice_len), 64, 2048);
        auto fft = dsp::create_default_fft_backend();
        auto psd = dsp::SegmentedSpectrumStitcher::compute_segment_psd_dbm(
            iq.subspan(0, slice_len), burst.meta.center_freq_hz, burst.meta.sample_rate_hz, n_fft,
            *fft);
        if (psd && !psd->power_dbm.empty()) {
            res.spectrum.start_freq_hz =
                burst.meta.center_freq_hz - 0.5 * burst.meta.sample_rate_hz;
            res.spectrum.bin_spacing_hz = psd->bin_spacing_hz;
            res.spectrum.rbw_hz = (psd->rbw_hz > 0.0) ? psd->rbw_hz : (psd->bin_spacing_hz * 1.5);
            res.spectrum.power_dbm = std::move(psd->power_dbm);
            res.spectrum.stitched_segments = 1;
        }
    }
}

} // namespace astrolabe::engine_detail
