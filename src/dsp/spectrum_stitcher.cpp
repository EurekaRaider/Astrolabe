#include <astrolabe/dsp/simd_ops.hpp>
#include <astrolabe/dsp/spectrum_stitcher.hpp>

#include <algorithm>
#include <bit>
#include <cmath>
#include <numbers>

namespace astrolabe::dsp {

Result<SpectrumSegmentPlan> SegmentedSpectrumStitcher::plan_segments(
    double center_freq_hz,
    double total_span_hz,
    double hw_usable_flat_bw_hz,
    double hw_max_sample_rate_hz,
    double target_rbw_hz) {
    if (total_span_hz <= 0.0 || hw_usable_flat_bw_hz <= 0.0 || hw_max_sample_rate_hz <= 0.0 ||
        target_rbw_hz <= 0.0) {
        return make_error(ErrorCode::InvalidArgument,
                          "Invalid span/bandwidth parameters for spectrum stitching");
    }

    // Effective segment sample rate must cover usable flat BW with margin for anti-aliasing
    const double desired_fs = std::min(hw_max_sample_rate_hz,
                                       std::max(hw_usable_flat_bw_hz * 1.25,
                                                std::min(total_span_hz * 1.25, hw_max_sample_rate_hz)));

    // Choose power-of-2 FFT size so Hann window ENBW (~1.5 * df) approximates target_rbw_hz
    const double ideal_n = 1.5 * desired_fs / target_rbw_hz;
    const std::size_t fft_size =
        std::clamp<std::size_t>(std::bit_ceil(static_cast<std::size_t>(std::max(64.0, ideal_n))),
                                256, 32768);
    const double df = desired_fs / static_cast<double>(fft_size);

    // Number of segments needed so every kept slice fits strictly inside hw_usable_flat_bw_hz
    const auto num_segments = static_cast<std::size_t>(
        std::max(1.0, std::ceil(total_span_hz / hw_usable_flat_bw_hz)));

    SpectrumSegmentPlan plan;
    plan.center_freq_hz = center_freq_hz;
    plan.total_span_hz = total_span_hz;
    plan.start_freq_hz = center_freq_hz - 0.5 * total_span_hz;
    plan.bin_spacing_hz = df;
    plan.rbw_hz = 1.5 * df; // Hann ENBW
    plan.fft_size = fft_size;
    plan.segments.reserve(num_segments);

    const double slice_bw = total_span_hz / static_cast<double>(num_segments);
    const double inband_half_approx = total_span_hz / 6.0; // Heuristic for 3x-BW SEM shoulders

    for (std::size_t i = 0; i < num_segments; ++i) {
        const double keep_lo = plan.start_freq_hz + static_cast<double>(i) * slice_bw;
        const double keep_hi =
            (i + 1 == num_segments) ? (plan.start_freq_hz + total_span_hz) : (keep_lo + slice_bw);
        const double raw_center = 0.5 * (keep_lo + keep_hi);
        // Snap segment LO to exact integer multiple of df relative to plan.center_freq_hz
        // for mathematically exact bin-to-bin alignment!
        const double snapped_offset = std::round((raw_center - center_freq_hz) / df) * df;
        const double seg_center = center_freq_hz + snapped_offset;

        SegmentSpec spec;
        spec.center_freq_hz = seg_center;
        spec.sample_rate_hz = desired_fs;
        spec.keep_start_freq_hz = keep_lo;
        spec.keep_end_freq_hz = keep_hi;
        spec.is_outer_shoulder = (std::abs(seg_center - center_freq_hz) >
                                  (inband_half_approx + 0.5 * slice_bw));
        plan.segments.push_back(spec);
    }

    return plan;
}

Result<SegmentPsd> SegmentedSpectrumStitcher::compute_segment_psd_dbm(
    std::span<const ComplexF> calibrated_iq,
    double segment_center_freq_hz,
    double sample_rate_hz,
    std::size_t fft_size,
    IFftBackend& fft) {
    if (calibrated_iq.empty() || fft_size < 16 || sample_rate_hz <= 0.0) {
        return make_error(ErrorCode::InvalidArgument, "Invalid inputs to compute_segment_psd_dbm");
    }

    // Build periodic Hann window and coherent gain normalization.
    // For Hann window, ENBW = 1.5*df and sum(w^2) = 3N/8, so 1.5 / (N * sum(w^2)) == 1 / (sum(w))^2,
    // which yields exact CW tone power in mW AND exact noise power per RBW bin simultaneously.
    std::vector<float> win(fft_size);
    double win_sum = 0.0;
    for (std::size_t i = 0; i < fft_size; ++i) {
        const float w =
            0.5f * (1.0f - std::cos(2.0f * std::numbers::pi_v<float> * static_cast<float>(i) /
                                    static_cast<float>(fft_size)));
        win[i] = w;
        win_sum += static_cast<double>(w);
    }
    const double norm = 1.0 / (win_sum * win_sum);

    const std::size_t hop = fft_size / 2;
    const std::size_t num_frames =
        calibrated_iq.size() < fft_size ? 1 : (1 + (calibrated_iq.size() - fft_size) / hop);

    std::vector<double> accum_mw(fft_size, 0.0);
    std::vector<ComplexF> frame_in(fft_size, ComplexF{0.0f, 0.0f});
    std::vector<ComplexF> frame_win(fft_size);
    std::vector<ComplexF> frame_out(fft_size);

    for (std::size_t f = 0; f < num_frames; ++f) {
        const std::size_t start = f * hop;
        const std::size_t avail =
            start < calibrated_iq.size() ? std::min(fft_size, calibrated_iq.size() - start) : 0;
        std::fill(frame_in.begin(), frame_in.end(), ComplexF{0.0f, 0.0f});
        if (avail > 0) {
            std::copy_n(calibrated_iq.data() + start, avail, frame_in.data());
        }
        apply_real_window(frame_in, win, frame_win);
        if (auto r = fft.forward(frame_win, frame_out); !r) {
            return std::unexpected(r.error());
        }
        for (std::size_t k = 0; k < fft_size; ++k) {
            const double re = frame_out[k].real();
            const double im = frame_out[k].imag();
            accum_mw[k] += (re * re + im * im) * norm;
        }
    }

    const double inv_frames = 1.0 / static_cast<double>(num_frames);
    SegmentPsd psd;
    psd.center_freq_hz = segment_center_freq_hz;
    psd.sample_rate_hz = sample_rate_hz;
    psd.bin_spacing_hz = sample_rate_hz / static_cast<double>(fft_size);
    psd.power_dbm.resize(fft_size);

    // FFT-shift: index [0 .. N/2-1] maps to [-fs/2 .. -df], [N/2 .. N-1] maps to [0 .. +fs/2-df]
    const std::size_t half = fft_size / 2;
    for (std::size_t k = 0; k < fft_size; ++k) {
        const std::size_t shifted_idx = (k + half) % fft_size;
        const double p_mw = std::max(1e-20, accum_mw[k] * inv_frames);
        psd.power_dbm[shifted_idx] = static_cast<float>(10.0 * std::log10(p_mw));
    }

    return psd;
}

Result<SpectrumTrace> SegmentedSpectrumStitcher::stitch(
    const SpectrumSegmentPlan& plan,
    const std::vector<SegmentPsd>& segments) {
    if (plan.segments.empty() || segments.size() != plan.segments.size()) {
        return make_error(ErrorCode::InvalidArgument,
                          "Segment PSD count does not match SpectrumSegmentPlan");
    }

    const double df = plan.bin_spacing_hz;
    const auto total_bins =
        static_cast<std::size_t>(std::max<std::int64_t>(
            1, static_cast<std::int64_t>(std::round(plan.total_span_hz / df))));

    SpectrumTrace trace;
    trace.start_freq_hz = plan.start_freq_hz;
    trace.bin_spacing_hz = df;
    trace.rbw_hz = plan.rbw_hz;
    trace.stitched_segments = segments.size();
    trace.power_dbm.assign(total_bins, -200.0f);

    for (std::size_t s = 0; s < segments.size(); ++s) {
        const auto& spec = plan.segments[s];
        const auto& psd = segments[s];
        if (psd.power_dbm.empty()) {
            continue;
        }
        const double seg_start_freq = psd.center_freq_hz - 0.5 * psd.sample_rate_hz;
        const std::size_t seg_n = psd.power_dbm.size();

        for (std::size_t b = 0; b < total_bins; ++b) {
            const double f = trace.start_freq_hz + (static_cast<double>(b) + 0.5) * df;
            if (f < spec.keep_start_freq_hz || f > spec.keep_end_freq_hz) {
                continue;
            }
            const auto seg_bin = static_cast<std::int64_t>(
                std::round((f - seg_start_freq) / psd.bin_spacing_hz));
            if (seg_bin >= 0 && static_cast<std::size_t>(seg_bin) < seg_n) {
                trace.power_dbm[b] = psd.power_dbm[static_cast<std::size_t>(seg_bin)];
            }
        }
    }

    return trace;
}

} // namespace astrolabe::dsp
