#pragma once

#include <astrolabe/dsp/fft.hpp>

#include <cstddef>
#include <memory>
#include <span>
#include <string_view>

namespace astrolabe::dsp::fft_detail {

inline constexpr std::size_t kMaxFftSize = 16777216u;

[[nodiscard]] inline Result<void> validate_fft_buffers(std::span<const ComplexF> in,
                                                       std::span<ComplexF> out) {
    const std::size_t n = in.size();
    if (n == 0 || n > kMaxFftSize) {
        return make_error(ErrorCode::InvalidArgument, "FFT size exceeds 16M limit");
    }
    if (n != out.size()) {
        return make_error(ErrorCode::InvalidArgument, "FFT input/output size mismatch");
    }
    return {};
}

[[nodiscard]] Result<void> native_fft_transform(std::span<const ComplexF> in,
                                                std::span<ComplexF> out,
                                                bool invert);

[[nodiscard]] std::unique_ptr<IFftBackend> make_native_fft_backend();
[[nodiscard]] std::unique_ptr<IFftBackend> make_fftw3_fft_backend();
[[nodiscard]] std::unique_ptr<IFftBackend> make_apple_vdsp_fft_backend();
[[nodiscard]] std::string_view platform_default_fft_backend_name() noexcept;

} // namespace astrolabe::dsp::fft_detail
