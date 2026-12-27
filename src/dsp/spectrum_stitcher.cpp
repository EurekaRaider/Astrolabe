#include <astrolabe/dsp/simd_ops.hpp>
#include <astrolabe/dsp/spectrum_stitcher.hpp>

#include <algorithm>
#include <bit>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <numbers>
#include <span>
#include <utility>
#include <vector>

namespace astrolabe::dsp {

namespace {

constexpr double kMaxStitchSpanHz = 10.0e9;
constexpr double kMaxStitchedBins = 1048576.0;
constexpr std::size_t kMaxSegments = 256;

[[nodiscard]] bool validate_planner_inputs(double center_freq_hz,
                                           double total_span_hz,
                                           double hw_usable_flat_bw_hz,
                                           double hw_max_sample_rate_hz,
                                           double target_rbw_hz) noexcept {
    return std::isfinite(center_freq_hz) && std::isfinite(total_span_hz) &&
           std::isfinite(hw_usable_flat_bw_hz) && std::isfinite(hw_max_sample_rate_hz) &&
           std::isfinite(target_rbw_hz) && total_span_hz > 0.0 &&
           total_span_hz <= kMaxStitchSpanHz && hw_usable_flat_bw_hz > 0.0 &&
           hw_max_sample_rate_hz > 0.0 && hw_usable_flat_bw_hz <= hw_max_sample_rate_hz &&
           target_rbw_hz > 0.0;
}

[[nodiscard]] std::size_t compute_planned_total_bins(double total_span_hz,
                                                     double df_hz,
                                                     double desired_fs_hz,
                                                     std::size_t num_segments) noexcept {
    const auto half_bins = static_cast<std::size_t>(
        std::max(1.0, std::ceil(0.5 * total_span_hz / df_hz - 1e-9)));
    const std::size_t symmetric_bins = 2 * half_bins + 1;
    const double total_nyquist_hz = static_cast<double>(num_segments) * desired_fs_hz;
    if (total_nyquist_hz + 0.25 * df_hz < static_cast<double>(symmetric_bins) * df_hz) {
        return std::max<std::size_t>(1, 2 * half_bins);
    }
    return symmetric_bins;
}

void build_periodic_hann_window(std::size_t len,
                                std::vector<float>& win_out,
                                double& norm_out) {
    win_out.resize(len);
    double win_sum = 0.0;
    for (std::size_t i = 0; i < len; ++i) {
        const float w =
            (len > 1)
                ? (0.5f * (1.0f - std::cos(2.0f * std::numbers::pi_v<float> *
                                           static_cast<float>(i) / static_cast<float>(len))))
                : 1.0f;
        win_out[i] = w;
        win_sum += static_cast<double>(w);
    }
    norm_out = 1.0 / std::max(1e-18, win_sum * win_sum);
}

double prepare_welch_frame(std::span<const ComplexF> calibrated_iq,
                           std::size_t start,
                           std::size_t fft_size,
                           std::span<const float> full_win,
                           double full_norm,
                           std::vector<ComplexF>& frame_win) {
    const std::size_t avail =
        start < calibrated_iq.size() ? std::min(fft_size, calibrated_iq.size() - start) : 0;
    if (avail == fft_size) {
        apply_real_window(calibrated_iq.subspan(start, fft_size), full_win, frame_win);
        return full_norm;
    }

    std::fill(frame_win.begin(), frame_win.end(), ComplexF{0.0f, 0.0f});
    if (avail == 0) {
        return full_norm;
    }
    std::vector<float> short_win;
    double short_norm = full_norm;
    build_periodic_hann_window(avail, short_win, short_norm);
    apply_real_window(calibrated_iq.subspan(start, avail), short_win,
                      std::span<ComplexF>(frame_win.data(), avail));
    return short_norm;
}

[[nodiscard]] Result<void> finalize_shifted_psd_dbm(std::span<const double> accum_mw,
                                                    std::size_t num_frames,
                                                    std::vector<float>& out_dbm) {
    const std::size_t fft_size = accum_mw.size();
    const std::size_t half = fft_size / 2;
    const double inv_frames = 1.0 / static_cast<double>(num_frames);
    out_dbm.resize(fft_size);
    for (std::size_t k = 0; k < fft_size; ++k) {
        if (!std::isfinite(accum_mw[k])) {
            return make_error(ErrorCode::InvalidArgument, "Non-finite samples in PSD input");
        }
        const std::size_t shifted_idx = (k + half) % fft_size;
        const double p_mw = std::max(1e-20, accum_mw[k] * inv_frames);
        out_dbm[shifted_idx] = static_cast<float>(10.0 * std::log10(p_mw));
    }
    return {};
}

[[nodiscard]] Result<void> validate_stitch_inputs(const SpectrumSegmentPlan& plan,
                                                  const std::vector<SegmentPsd>& segments) {
    if (plan.segments.empty() || segments.size() != plan.segments.size() ||
        !std::isfinite(plan.bin_spacing_hz) || plan.bin_spacing_hz <= 0.0 ||
        !std::isfinite(plan.total_span_hz) || plan.total_span_hz <= 0.0 ||
        !std::isfinite(plan.start_freq_hz) || !std::isfinite(plan.rbw_hz) ||
        plan.rbw_hz < 0.0 || (plan.total_span_hz / plan.bin_spacing_hz) > kMaxStitchedBins) {
        return make_error(ErrorCode::InvalidArgument,
                          "Invalid SpectrumSegmentPlan or mismatched segment PSD count");
    }

    for (std::size_t s = 0; s < segments.size(); ++s) {
        const auto& spec = plan.segments[s];
        const auto& psd = segments[s];
        if (psd.power_dbm.empty() || !std::isfinite(psd.bin_spacing_hz) ||
            psd.bin_spacing_hz <= 0.0 || !std::isfinite(psd.center_freq_hz) ||
            !std::isfinite(psd.sample_rate_hz) || psd.sample_rate_hz <= 0.0 ||
            !std::isfinite(psd.rbw_hz) || psd.rbw_hz < 0.0 ||
            !std::isfinite(spec.keep_start_freq_hz) || !std::isfinite(spec.keep_end_freq_hz) ||
            spec.keep_end_freq_hz < spec.keep_start_freq_hz) {
            return make_error(ErrorCode::InvalidArgument,
                              "Invalid segment specification or PSD metadata in spectrum stitch");
        }
        for (float val_dbm : psd.power_dbm) {
            if (!std::isfinite(val_dbm)) {
                return make_error(ErrorCode::InvalidArgument,
                                  "Non-finite bin value in segment PSD");
            }
        }
    }
    return {};
}

[[nodiscard]] Result<std::size_t> resolve_stitch_total_bins(
    const SpectrumSegmentPlan& plan,
    const std::vector<SegmentPsd>& segments) {
    const double df_hz = plan.bin_spacing_hz;
    double max_keep_end_hz = plan.segments.front().keep_end_freq_hz;
    double max_psd_freq_hz = -1.0e300;
    for (std::size_t s = 0; s < segments.size(); ++s) {
        max_keep_end_hz = std::max(max_keep_end_hz, plan.segments[s].keep_end_freq_hz);
        const auto& psd = segments[s];
        const double seg_start_hz =
            psd.center_freq_hz - static_cast<double>(psd.power_dbm.size() / 2) * psd.bin_spacing_hz;
        const double seg_max_hz =
            seg_start_hz + static_cast<double>(psd.power_dbm.size() - 1) * psd.bin_spacing_hz;
        max_psd_freq_hz = std::max(max_psd_freq_hz, seg_max_hz);
    }

    const double span_hz = max_keep_end_hz - plan.start_freq_hz;
    if (!std::isfinite(span_hz) || span_hz < -0.5 * df_hz ||
        (span_hz / df_hz) > (kMaxStitchedBins + 2.0)) {
        return make_error(ErrorCode::InvalidArgument,
                          "Segment keep bounds do not match stitched trace start frequency");
    }

    auto total_bins = static_cast<std::size_t>(
        std::max<long long>(1, std::llround(span_hz / df_hz) + 1));
    const double last_bin_hz = plan.start_freq_hz + static_cast<double>(total_bins - 1) * df_hz;
    if (total_bins > 1 && last_bin_hz > max_psd_freq_hz + 0.25 * df_hz &&
        (last_bin_hz - df_hz) <= max_psd_freq_hz + 0.25 * df_hz) {
        --total_bins;
    }
    return total_bins;
}

[[nodiscard]] Result<void> splice_single_segment(const SegmentSpec& spec,
                                                 const SegmentPsd& psd,
                                                 SpectrumTrace& trace,
                                                 std::vector<std::uint8_t>& covered) {
    const double df_hz = trace.bin_spacing_hz;
    const double tol_hz = 1e-6 * df_hz;
    const std::size_t total_bins = trace.power_dbm.size();
    const double b_lo_f = std::floor((spec.keep_start_freq_hz - trace.start_freq_hz) / df_hz);
    const double b_hi_f = std::ceil((spec.keep_end_freq_hz - trace.start_freq_hz) / df_hz);
    if (!std::isfinite(b_lo_f) || !std::isfinite(b_hi_f) ||
        b_hi_f < 0.0 || b_lo_f >= static_cast<double>(total_bins)) {
        return make_error(ErrorCode::InvalidArgument,
                          "Segment keep frequency window lies outside stitched trace");
    }

    const auto b_lo = static_cast<std::size_t>(std::max(0.0, b_lo_f));
    const auto b_hi =
        static_cast<std::size_t>(std::min(static_cast<double>(total_bins - 1), b_hi_f));
    const std::size_t seg_n = psd.power_dbm.size();
    const double seg_start_freq_hz =
        psd.center_freq_hz - static_cast<double>(seg_n / 2) * psd.bin_spacing_hz;

    for (std::size_t b = b_lo; b <= b_hi; ++b) {
        const double f_hz = trace.start_freq_hz + static_cast<double>(b) * df_hz;
        if (f_hz < spec.keep_start_freq_hz - tol_hz || f_hz > spec.keep_end_freq_hz + tol_hz) {
            continue;
        }
        const double raw_idx = (f_hz - seg_start_freq_hz) / psd.bin_spacing_hz;
        if (!std::isfinite(raw_idx) || raw_idx < -0.5 ||
            raw_idx > static_cast<double>(seg_n) - 0.5) {
            return make_error(ErrorCode::InvalidArgument,
                              "Segment PSD frequency span does not cover planned keep range");
        }
        const long long seg_idx = std::llround(raw_idx);
        if (seg_idx < 0 || static_cast<std::size_t>(seg_idx) >= seg_n) {
            return make_error(ErrorCode::InvalidArgument,
                              "Segment PSD bin index out of bounds during stitch");
        }
        trace.power_dbm[b] = psd.power_dbm[static_cast<std::size_t>(seg_idx)];
        covered[b] = 1u;
    }
    return {};
}

[[nodiscard]] double resolve_stitched_rbw_hz(const SpectrumSegmentPlan& plan,
                                             const std::vector<SegmentPsd>& segments) noexcept {
    double eff_rbw_hz = (segments.size() == 1 && segments[0].rbw_hz > 0.0)
                            ? segments[0].rbw_hz
                            : plan.rbw_hz;
    for (const auto& psd : segments) {
        if (psd.rbw_hz > eff_rbw_hz) {
            eff_rbw_hz = psd.rbw_hz;
        }
    }
    return eff_rbw_hz;
}

void build_segment_specs(SpectrumSegmentPlan& plan,
                         std::size_t total_bins,
                         std::size_t num_segments,
                         double desired_fs_hz) {
    const double df_hz = plan.bin_spacing_hz;
    const double grid_span_hz = static_cast<double>(total_bins - 1) * df_hz;
    const double slice_bw_hz = grid_span_hz / static_cast<double>(num_segments);
    const double inband_half_hz = plan.total_span_hz / 6.0;
    plan.segments.reserve(num_segments);

    for (std::size_t i = 0; i < num_segments; ++i) {
        const double keep_lo_hz = plan.start_freq_hz + static_cast<double>(i) * slice_bw_hz;
        const double keep_hi_hz = (i + 1 == num_segments) ? (plan.start_freq_hz + grid_span_hz)
                                                          : (keep_lo_hz + slice_bw_hz);
        const double raw_center_hz = 0.5 * (keep_lo_hz + keep_hi_hz);
        // Even-N FFT bins span [-N/2, N/2 - 1] * df_hz (midpoint at -0.5 * df_hz); shift
        // multi-segment centers by +0.5 * df_hz before snapping so upper bins stay covered.
        const double seg_center_hz =
            (num_segments == 1)
                ? plan.center_freq_hz
                : (plan.center_freq_hz +
                   std::round((raw_center_hz + 0.5 * df_hz - plan.center_freq_hz) / df_hz) *
                       df_hz);
        plan.segments.push_back(SegmentSpec{
            .center_freq_hz = seg_center_hz,
            .sample_rate_hz = desired_fs_hz,
            .keep_start_freq_hz = keep_lo_hz,
            .keep_end_freq_hz = keep_hi_hz,
            .is_outer_shoulder =
                std::abs(seg_center_hz - plan.center_freq_hz) > (inband_half_hz + 0.5 * slice_bw_hz),
        });
    }
}

} // namespace

Result<SpectrumSegmentPlan> SegmentedSpectrumStitcher::plan_segments(
    double center_freq_hz,
    double total_span_hz,
    double hw_usable_flat_bw_hz,
    double hw_max_sample_rate_hz,
    double target_rbw_hz,
    bool lock_sample_rate) {
    if (!validate_planner_inputs(center_freq_hz, total_span_hz, hw_usable_flat_bw_hz,
                                 hw_max_sample_rate_hz, target_rbw_hz)) {
        return make_error(ErrorCode::InvalidArgument,
                          "Invalid span/bandwidth parameters for spectrum stitching");
    }

    const double desired_fs_hz =
        lock_sample_rate
            ? hw_max_sample_rate_hz
            : std::min(hw_max_sample_rate_hz,
                       std::max(hw_usable_flat_bw_hz * 1.25,
                                std::min(total_span_hz * 1.25, hw_max_sample_rate_hz)));
    const double ideal_n = 1.5 * desired_fs_hz / target_rbw_hz;
    const auto clamped_n = static_cast<std::size_t>(std::clamp(ideal_n, 256.0, 32768.0));
    const std::size_t fft_size = std::bit_ceil(clamped_n);
    const double df_hz = desired_fs_hz / static_cast<double>(fft_size);

    const double num_seg_f = std::max(1.0, std::ceil(total_span_hz / hw_usable_flat_bw_hz));
    if (num_seg_f > static_cast<double>(kMaxSegments) ||
        (total_span_hz / df_hz) > kMaxStitchedBins) {
        return make_error(ErrorCode::InvalidArgument,
                          "Requested stitched spectrum span/RBW exceeds maximum bin/segment limit");
    }
    const auto num_segments = static_cast<std::size_t>(num_seg_f);
    const std::size_t total_bins =
        compute_planned_total_bins(total_span_hz, df_hz, desired_fs_hz, num_segments);

    SpectrumSegmentPlan plan;
    plan.center_freq_hz = center_freq_hz;
    plan.total_span_hz = total_span_hz;
    plan.start_freq_hz =
        center_freq_hz - std::floor(0.5 * static_cast<double>(total_bins)) * df_hz;
    plan.bin_spacing_hz = df_hz;
    plan.rbw_hz = 1.5 * df_hz;
    plan.fft_size = fft_size;
    build_segment_specs(plan, total_bins, num_segments, desired_fs_hz);
    return plan;
}

Result<SegmentPsd> SegmentedSpectrumStitcher::compute_segment_psd_dbm(
    std::span<const ComplexF> calibrated_iq,
    double segment_center_freq_hz,
    double sample_rate_hz,
    std::size_t fft_size,
    IFftBackend& fft) {
    if (calibrated_iq.empty() || fft_size < 16 || fft_size > 1048576 ||
        !std::isfinite(segment_center_freq_hz) || !std::isfinite(sample_rate_hz) ||
        sample_rate_hz <= 0.0) {
        return make_error(ErrorCode::InvalidArgument, "Invalid inputs to compute_segment_psd_dbm");
    }

    double full_norm = 1.0;
    std::vector<float> fallback_win;
    std::span<const float> full_win = cached_periodic_hann_window(fft_size, &full_norm);
    if (full_win.empty()) {
        build_periodic_hann_window(fft_size, fallback_win, full_norm);
        full_win = fallback_win;
    }

    const std::size_t hop = fft_size / 2;
    const std::size_t num_frames =
        calibrated_iq.size() < fft_size ? 1 : (1 + (calibrated_iq.size() - fft_size) / hop);

    constexpr std::size_t kMaxRetainedWelchBins = 65536;
    struct WelchScratch {
        std::vector<double> accum_mw;
        std::vector<ComplexF> frame_win;
        std::vector<ComplexF> frame_out;
    };
    thread_local WelchScratch tl_ws;
    WelchScratch scoped_ws;
    auto& ws = (fft_size <= kMaxRetainedWelchBins) ? tl_ws : scoped_ws;
    ws.accum_mw.assign(fft_size, 0.0);
    ws.frame_win.resize(fft_size);
    ws.frame_out.resize(fft_size);

    for (std::size_t f = 0; f < num_frames; ++f) {
        const double frame_norm = prepare_welch_frame(
            calibrated_iq, f * hop, fft_size, full_win, full_norm, ws.frame_win);
        if (auto r = fft.forward(ws.frame_win, ws.frame_out); !r) {
            return std::unexpected(r.error());
        }
        for (std::size_t k = 0; k < fft_size; ++k) {
            const double re = ws.frame_out[k].real();
            const double im = ws.frame_out[k].imag();
            ws.accum_mw[k] += (re * re + im * im) * frame_norm;
        }
    }

    const std::size_t eff_window_len = std::min(calibrated_iq.size(), fft_size);
    SegmentPsd psd;
    psd.center_freq_hz = segment_center_freq_hz;
    psd.sample_rate_hz = sample_rate_hz;
    psd.bin_spacing_hz = sample_rate_hz / static_cast<double>(fft_size);
    psd.rbw_hz = 1.5 * sample_rate_hz / static_cast<double>(eff_window_len);
    if (auto fin = finalize_shifted_psd_dbm(ws.accum_mw, num_frames, psd.power_dbm); !fin) {
        return std::unexpected(fin.error());
    }
    return psd;
}

Result<SpectrumTrace> SegmentedSpectrumStitcher::stitch(
    const SpectrumSegmentPlan& plan,
    const std::vector<SegmentPsd>& segments) {
    if (auto v = validate_stitch_inputs(plan, segments); !v) {
        return std::unexpected(v.error());
    }
    auto bins_res = resolve_stitch_total_bins(plan, segments);
    if (!bins_res) {
        return std::unexpected(bins_res.error());
    }
    const std::size_t total_bins = *bins_res;

    SpectrumTrace trace;
    trace.start_freq_hz = plan.start_freq_hz;
    trace.bin_spacing_hz = plan.bin_spacing_hz;
    trace.rbw_hz = resolve_stitched_rbw_hz(plan, segments);
    trace.stitched_segments = segments.size();
    trace.power_dbm.assign(total_bins, -200.0f);

    std::vector<std::uint8_t> covered(total_bins, 0u);
    for (std::size_t s = 0; s < segments.size(); ++s) {
        if (auto r = splice_single_segment(plan.segments[s], segments[s], trace, covered); !r) {
            return std::unexpected(r.error());
        }
    }
    for (std::uint8_t is_cov : covered) {
        if (is_cov == 0u) {
            return make_error(ErrorCode::InvalidArgument,
                              "Segment keep ranges leave uncovered frequency gaps in trace");
        }
    }
    return trace;
}

} // namespace astrolabe::dsp
