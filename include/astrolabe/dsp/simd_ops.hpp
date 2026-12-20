#pragma once

#include <astrolabe/core/types.hpp>

#include <span>
#include <string_view>

namespace astrolabe::dsp {

struct PowerStats {
    double mean_mw{0.0};
    double peak_mw{0.0};
};

struct PowerBurstBounds {
    std::size_t start{0};
    std::size_t count{0};
    double peak_mw{0.0};
};

// Identifies the compiled SIMD backend ("ARM64-NEON", "x86-AVX2", or "Scalar-C++23").
[[nodiscard]] std::string_view simd_backend_name() noexcept;

// Fast finite-sample check (returns false if any I or Q component is NaN or Inf).
[[nodiscard]] bool all_finite_iq(std::span<const ComplexF> iq) noexcept;

// Sliding-window active RF burst envelope detector (returns full span if continuous or empty).
[[nodiscard]] PowerBurstBounds detect_power_burst(std::span<const ComplexF> iq,
                                                  std::size_t smooth_win,
                                                  double rel_threshold = 0.10,
                                                  std::size_t pre_margin = 0,
                                                  std::size_t post_margin = 0) noexcept;

// Vectorized computation of mean(|x|^2) and max(|x|^2) over calibrated IQ samples.
[[nodiscard]] PowerStats compute_power_stats_mw(std::span<const ComplexF> iq) noexcept;
[[nodiscard]] PowerStats compute_power_stats_mw_scalar(std::span<const ComplexF> iq) noexcept;

// Fused single-pass RX linear calibration kernel (NEON + AVX2 + Scalar):
//   x_dc = x - dc_offset
//   I_out = m00 * x_dc.I + m01 * x_dc.Q
//   Q_out = m10 * x_dc.I + m11 * x_dc.Q
void apply_rx_linear_cal_inplace(std::span<ComplexF> iq,
                                 ComplexF dc_offset,
                                 float m00,
                                 float m01,
                                 float m10,
                                 float m11) noexcept;
void apply_rx_linear_cal_inplace_scalar(std::span<ComplexF> iq,
                                        ComplexF dc_offset,
                                        float m00,
                                        float m01,
                                        float m10,
                                        float m11) noexcept;

// Vectorized real window multiplication (NEON + AVX2 + Scalar): out[i] = in[i] * win[i].
void apply_real_window(std::span<const ComplexF> in,
                       std::span<const float> win,
                       std::span<ComplexF> out) noexcept;
void apply_real_window_scalar(std::span<const ComplexF> in,
                              std::span<const float> win,
                              std::span<ComplexF> out) noexcept;

// High-speed complex NCO frequency shift in-place:
//   iq[n] *= exp(j * (initial_phase_rad + n * dphi_rad))
// Uses block-reanchored complex phasor recurrence (10x faster than per-sample sin/cos
// with < 1e-14 rad phase drift).
void frequency_shift_inplace(std::span<ComplexF> iq,
                             double dphi_rad,
                             double initial_phase_rad = 0.0) noexcept;

} // namespace astrolabe::dsp
