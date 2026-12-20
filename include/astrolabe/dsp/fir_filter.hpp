#pragma once

#include <astrolabe/core/types.hpp>

#include <cstddef>
#include <span>
#include <vector>

namespace astrolabe::dsp {

// Build unit-energy Root-Raised-Cosine (RRC) pulse-shaping / matched-filter taps.
[[nodiscard]] std::vector<float> build_rrc_taps(std::size_t sps,
                                                double alpha,
                                                int span_syms);

// Build unit-DC-gain Blackman-windowed sinc low-pass FIR filter taps.
// cutoff_norm is normalized frequency f_c / f_s in (0.0, 0.5).
[[nodiscard]] std::vector<float> build_lowpass_fir(double cutoff_norm,
                                                   std::size_t num_taps);

// Same-length symmetric zero-padded real-tap FIR convolution over complex IQ samples.
[[nodiscard]] std::vector<ComplexF> convolve_same_real_fir(std::span<const ComplexF> in,
                                                           std::span<const float> taps);

// Vectorized (NEON/AVX2/Scalar) complex-by-real FIR inner product sum_{k=0}^{M-1} src[k] * taps[k].
[[nodiscard]] ComplexF dot_complex_real_fir(const ComplexF* src,
                                            std::span<const float> taps) noexcept;

} // namespace astrolabe::dsp
