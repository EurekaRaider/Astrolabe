#pragma once

#include <astrolabe/core/types.hpp>

#include <memory>
#include <span>
#include <string_view>

namespace astrolabe::dsp {

// Pluggable FFT backend contract (Apple vDSP on macOS, native MIT/BSD Radix-2/Bluestein
// on Linux/Windows, with clean seam for PocketFFT / Intel MKL / IPP).
class IFftBackend {
public:
    virtual ~IFftBackend() = default;

    [[nodiscard]] virtual std::string_view name() const noexcept = 0;

    // Unnormalized forward DFT: X[k] = sum_{n=0}^{N-1} x[n] * exp(-j 2 pi k n / N)
    virtual Result<void> forward(std::span<const ComplexF> in, std::span<ComplexF> out) = 0;

    // Normalized inverse DFT: x[n] = (1/N) * sum_{k=0}^{N-1} X[k] * exp(+j 2 pi k n / N)
    virtual Result<void> inverse(std::span<const ComplexF> in, std::span<ComplexF> out) = 0;
};

[[nodiscard]] std::unique_ptr<IFftBackend> create_default_fft_backend();

} // namespace astrolabe::dsp
