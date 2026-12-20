#pragma once

#include <astrolabe/core/types.hpp>

#include <memory>
#include <span>
#include <string_view>

namespace astrolabe::dsp {

// Pluggable FFT backend contract:
//   1. Primary: FFTW3 single-precision SIMD ("FFTW3-Single-SIMD", GPLv3) with
//      globally mutex-guarded plan creation and lock-free thread-local aligned execution.
//   2. Fallback: Apple Accelerate vDSP on macOS, or zero-allocation Radix-2/Bluestein.
class IFftBackend {
public:
    virtual ~IFftBackend() = default;

    [[nodiscard]] virtual std::string_view name() const noexcept = 0;

    // Unnormalized forward DFT: X[k] = sum_{n=0}^{N-1} x[n] * exp(-j 2 pi k n / N)
    [[nodiscard]] virtual Result<void> forward(std::span<const ComplexF> in,
                                               std::span<ComplexF> out) = 0;

    // Normalized inverse DFT: x[n] = (1/N) * sum_{k=0}^{N-1} X[k] * exp(+j 2 pi k n / N)
    [[nodiscard]] virtual Result<void> inverse(std::span<const ComplexF> in,
                                               std::span<ComplexF> out) = 0;
};

[[nodiscard]] std::unique_ptr<IFftBackend> create_default_fft_backend();
[[nodiscard]] std::unique_ptr<IFftBackend> create_fft_backend_by_name(std::string_view name);
[[nodiscard]] std::string_view default_fft_backend_name() noexcept;

// Precomputed zero-allocation periodic Hann window for powers of two in [16, 32768].
// Returns an empty span for sizes outside that power-of-two range.
// When norm_out != nullptr, writes 1.0 / (sum(w)^2) for exact Welch PSD power normalization.
[[nodiscard]] std::span<const float> cached_periodic_hann_window(
    std::size_t n_fft,
    double* norm_out = nullptr) noexcept;

// Sub-Hz single-tone baseband frequency estimator (Hann-windowed FFT + log-parabolic peak
// interpolation + block-phasor unwrapped least-squares phase slope).
[[nodiscard]] Result<double> estimate_cw_frequency_hz(std::span<const ComplexF> iq,
                                                      double sample_rate_hz,
                                                      IFftBackend& fft);

} // namespace astrolabe::dsp
