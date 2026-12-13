#pragma once

#include <astrolabe/core/types.hpp>

#include <cmath>
#include <span>
#include <vector>

namespace astrolabe::dsp {

// High-dynamic-range polyphase Kaiser-windowed sinc resampler for arbitrary sample-rate
// conversion (e.g. adapting 25/50/100/200/250 MSps SDR captures to 30.72M-family 3GPP grids).
//
// Invariants:
//   - Preserves mean(|x|^2) power calibration (sqrt(mW) Sacred Baseband Contract) across rate
//     changes within < 0.02 dB across [-0.42 * min(in_fs, out_fs), +0.42 * min(in_fs, out_fs)].
//   - Zero group-delay offset: out[m] samples the continuous waveform at t = m / out_rate_hz.
//   - Exact fast path: when |in_rate_hz - out_rate_hz| <= 1e-3 Hz, copies samples verbatim.
//   - Re-entrant and lock-free: uses read-only precomputed prototype tables.
[[nodiscard]] Result<std::vector<ComplexF>> resample_iq(std::span<const ComplexF> in,
                                                        double in_rate_hz,
                                                        double out_rate_hz);

// Returns true when `sample_rate_hz` matches `target_rate_hz` within sub-Hz tolerance, allowing
// callers to take a zero-copy span fast path without allocating a resampled buffer.
[[nodiscard]] inline bool is_exact_sample_rate(double sample_rate_hz,
                                               double target_rate_hz,
                                               double tol_hz = 1.0) noexcept {
    return std::isfinite(sample_rate_hz) && std::isfinite(target_rate_hz) &&
           sample_rate_hz > 0.0 && target_rate_hz > 0.0 &&
           std::abs(sample_rate_hz - target_rate_hz) <= tol_hz;
}

} // namespace astrolabe::dsp
