#pragma once

#include <astrolabe/core/types.hpp>
#include <astrolabe/dsp/fft.hpp>

#include <cstddef>
#include <span>
#include <vector>

namespace astrolabe::dsp {

struct SegmentSpec {
    double center_freq_hz{0.0};
    double sample_rate_hz{0.0};
    double keep_start_freq_hz{0.0};
    double keep_end_freq_hz{0.0};
    bool is_outer_shoulder{false};
};

struct SpectrumSegmentPlan {
    double center_freq_hz{0.0};
    double total_span_hz{0.0};
    double start_freq_hz{0.0};
    double bin_spacing_hz{0.0};
    double rbw_hz{100e3};
    std::size_t fft_size{0};
    std::vector<SegmentSpec> segments;
};

struct SegmentPsd {
    double center_freq_hz{0.0};
    double sample_rate_hz{0.0};
    double bin_spacing_hz{0.0};
    double rbw_hz{0.0};
    // FFT-shifted PSD bins from [center - fs/2, center + fs/2) in dBm/RBW
    std::vector<float> power_dbm;
};

// Adaptive N-segment overlapping spectrum planner & stitcher for Spectral Emission Mask.
// Automatically handles single-shot (1 segment), Left/Right 2-half split (e.g., 56 MHz B200
// measuring an 80 MHz band as Left 40 MHz + Right 40 MHz), and general N-segment wide masks
// (e.g., 240/480/960 MHz IEEE 802.11 3x-BW masks).
class SegmentedSpectrumStitcher {
public:
    [[nodiscard]] static Result<SpectrumSegmentPlan> plan_segments(
        double center_freq_hz,
        double total_span_hz,
        double hw_usable_flat_bw_hz,
        double hw_max_sample_rate_hz,
        double target_rbw_hz = 100e3,
        bool lock_sample_rate = false);

    // Compute Welch overlapped Hann-windowed PSD (FFT-shifted) in dBm per RBW bin
    // from calibrated baseband IQ (units = sqrt(mW)).
    [[nodiscard]] static Result<SegmentPsd> compute_segment_psd_dbm(
        std::span<const ComplexF> calibrated_iq,
        double segment_center_freq_hz,
        double sample_rate_hz,
        std::size_t fft_size,
        IFftBackend& fft);

    // Crop rolled-off passband edges and splice all segment PSDs onto a single exact RBW grid.
    [[nodiscard]] static Result<SpectrumTrace> stitch(
        const SpectrumSegmentPlan& plan,
        const std::vector<SegmentPsd>& segments);
};

} // namespace astrolabe::dsp
