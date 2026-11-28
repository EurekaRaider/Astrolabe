#include <astrolabe/dsp/fft.hpp>

#include <bit>
#include <cmath>
#include <mutex>
#include <numbers>
#include <unordered_map>
#include <vector>

#if defined(ASTROLABE_HAS_ACCELERATE)
#include <Accelerate/Accelerate.h>
#endif

namespace astrolabe::dsp {

namespace {

// Zero-dependency MIT Radix-2 Cooley-Tukey + Bluestein arbitrary-size O(N log N) FFT.
void radix2_fft_inplace(std::vector<std::complex<double>>& a, bool invert) {
    const std::size_t n = a.size();
    for (std::size_t i = 1, j = 0; i < n; ++i) {
        std::size_t bit = n >> 1;
        for (; j & bit; bit >>= 1) {
            j ^= bit;
        }
        j ^= bit;
        if (i < j) {
            std::swap(a[i], a[j]);
        }
    }

    for (std::size_t len = 2; len <= n; len <<= 1) {
        const double ang = 2.0 * std::numbers::pi / static_cast<double>(len) * (invert ? 1.0 : -1.0);
        const std::complex<double> wlen(std::cos(ang), std::sin(ang));
        for (std::size_t i = 0; i < n; i += len) {
            std::complex<double> w(1.0, 0.0);
            const std::size_t half = len >> 1;
            for (std::size_t j = 0; j < half; ++j) {
                const auto u = a[i + j];
                const auto v = a[i + j + half] * w;
                a[i + j] = u + v;
                a[i + j + half] = u - v;
                w *= wlen;
            }
        }
    }

    if (invert) {
        const double inv_n = 1.0 / static_cast<double>(n);
        for (auto& x : a) {
            x *= inv_n;
        }
    }
}

void bluestein_fft(std::span<const ComplexF> in, std::span<ComplexF> out, bool invert) {
    const std::size_t n = in.size();
    const std::size_t m = std::bit_ceil(2 * n - 1);
    const double sign = invert ? 1.0 : -1.0;

    std::vector<std::complex<double>> chirp(n);
    for (std::size_t k = 0; k < n; ++k) {
        const double angle =
            sign * std::numbers::pi * static_cast<double>(k * k % (2 * n)) / static_cast<double>(n);
        chirp[k] = std::complex<double>(std::cos(angle), std::sin(angle));
    }

    std::vector<std::complex<double>> a(m, {0.0, 0.0});
    std::vector<std::complex<double>> b(m, {0.0, 0.0});
    for (std::size_t k = 0; k < n; ++k) {
        a[k] = std::complex<double>(in[k].real(), in[k].imag()) * chirp[k];
    }
    b[0] = std::conj(chirp[0]);
    for (std::size_t k = 1; k < n; ++k) {
        b[k] = std::conj(chirp[k]);
        b[m - k] = std::conj(chirp[k]);
    }

    radix2_fft_inplace(a, false);
    radix2_fft_inplace(b, false);
    for (std::size_t k = 0; k < m; ++k) {
        a[k] *= b[k];
    }
    radix2_fft_inplace(a, true);

    const double scale = invert ? (1.0 / static_cast<double>(n)) : 1.0;
    for (std::size_t k = 0; k < n; ++k) {
        const auto val = a[k] * chirp[k] * scale;
        out[k] = ComplexF(static_cast<float>(val.real()), static_cast<float>(val.imag()));
    }
}

class NativeFftBackend final : public IFftBackend {
public:
    std::string_view name() const noexcept override { return "Native-Radix2-Bluestein"; }

    Result<void> forward(std::span<const ComplexF> in, std::span<ComplexF> out) override {
        return transform(in, out, false);
    }

    Result<void> inverse(std::span<const ComplexF> in, std::span<ComplexF> out) override {
        return transform(in, out, true);
    }

    static Result<void> transform(std::span<const ComplexF> in,
                                  std::span<ComplexF> out,
                                  bool invert) {
        if (in.empty() || in.size() != out.size()) {
            return make_error(ErrorCode::InvalidArgument, "FFT input/output size mismatch");
        }
        const std::size_t n = in.size();
        if (n == 1) {
            out[0] = in[0];
            return {};
        }
        if (std::has_single_bit(n)) {
            std::vector<std::complex<double>> buf(n);
            for (std::size_t i = 0; i < n; ++i) {
                buf[i] = std::complex<double>(in[i].real(), in[i].imag());
            }
            radix2_fft_inplace(buf, invert);
            for (std::size_t i = 0; i < n; ++i) {
                out[i] = ComplexF(static_cast<float>(buf[i].real()),
                                  static_cast<float>(buf[i].imag()));
            }
            return {};
        }
        bluestein_fft(in, out, invert);
        return {};
    }
};

#if defined(ASTROLABE_HAS_ACCELERATE)
class AppleVdspFftBackend final : public IFftBackend {
public:
    ~AppleVdspFftBackend() override {
        std::lock_guard<std::mutex> lock(mu_);
        for (auto& [_, setup] : setups_) {
            if (setup) {
                vDSP_destroy_fftsetup(setup);
            }
        }
    }

    std::string_view name() const noexcept override { return "Apple-Accelerate-vDSP"; }

    Result<void> forward(std::span<const ComplexF> in, std::span<ComplexF> out) override {
        return run_vdsp(in, out, false);
    }

    Result<void> inverse(std::span<const ComplexF> in, std::span<ComplexF> out) override {
        return run_vdsp(in, out, true);
    }

private:
    FFTSetup get_setup(vDSP_Length log2n) {
        std::lock_guard<std::mutex> lock(mu_);
        auto it = setups_.find(log2n);
        if (it != setups_.end()) {
            return it->second;
        }
        FFTSetup s = vDSP_create_fftsetup(log2n, kFFTRadix2);
        setups_.emplace(log2n, s);
        return s;
    }

    Result<void> run_vdsp(std::span<const ComplexF> in,
                          std::span<ComplexF> out,
                          bool invert) {
        if (in.empty() || in.size() != out.size()) {
            return make_error(ErrorCode::InvalidArgument, "FFT input/output size mismatch");
        }
        const std::size_t n = in.size();
        if (n < 4 || !std::has_single_bit(n)) {
            return NativeFftBackend::transform(in, out, invert);
        }

        const auto log2n = static_cast<vDSP_Length>(std::countr_zero(n));
        FFTSetup setup = get_setup(log2n);
        if (!setup) {
            return NativeFftBackend::transform(in, out, invert);
        }

        std::vector<float> realp(n);
        std::vector<float> imagp(n);
        for (std::size_t i = 0; i < n; ++i) {
            realp[i] = in[i].real();
            imagp[i] = in[i].imag();
        }

        DSPSplitComplex split{realp.data(), imagp.data()};
        vDSP_fft_zip(setup, &split, 1, log2n,
                     invert ? kFFTDirection_Inverse : kFFTDirection_Forward);

        const float scale = invert ? (1.0f / static_cast<float>(n)) : 1.0f;
        for (std::size_t i = 0; i < n; ++i) {
            out[i] = ComplexF(realp[i] * scale, imagp[i] * scale);
        }
        return {};
    }

    std::mutex mu_;
    std::unordered_map<vDSP_Length, FFTSetup> setups_;
};
#endif

} // namespace

std::unique_ptr<IFftBackend> create_default_fft_backend() {
#if defined(ASTROLABE_HAS_ACCELERATE)
    return std::make_unique<AppleVdspFftBackend>();
#else
    return std::make_unique<NativeFftBackend>();
#endif
}

} // namespace astrolabe::dsp
