#pragma once

#include <astrolabe/core/types.hpp>

#include <span>
#include <string_view>

namespace astrolabe::dsp {

struct PowerStats {
    double mean_mw{0.0};
    double peak_mw{0.0};
};

// Identifies the compiled SIMD backend ("ARM64-NEON", "x86-AVX2", or "Scalar-C++23").
[[nodiscard]] std::string_view simd_backend_name() noexcept;

// Vectorized computation of mean(|x|^2) and max(|x|^2) over calibrated IQ samples.
[[nodiscard]] PowerStats compute_power_stats_mw(std::span<const ComplexF> iq) noexcept;

// Fused single-pass RX linear calibration kernel:
//   x_dc = x - dc_offset
//   I_out = m00 * x_dc.I + m01 * x_dc.Q
//   Q_out = m10 * x_dc.I + m11 * x_dc.Q
// Eliminates redundant memory passes by fusing DC removal, 2x2 IQ imbalance correction,
// and amplitude scaling (including hardware gain + fixture path loss) into one SIMD loop.
void apply_rx_linear_cal_inplace(std::span<ComplexF> iq,
                                 ComplexF dc_offset,
                                 float m00,
                                 float m01,
                                 float m10,
                                 float m11) noexcept;

// Vectorized real window multiplication: out[i] = in[i] * win[i].
void apply_real_window(std::span<const ComplexF> in,
                       std::span<const float> win,
                       std::span<ComplexF> out) noexcept;

} // namespace astrolabe::dsp
