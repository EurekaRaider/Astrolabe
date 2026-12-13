#include "fft_internal.hpp"

#include <astrolabe/core/string_utils.hpp>
#include <astrolabe/dsp/fft.hpp>

#include <algorithm>
#include <bit>
#include <cmath>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <numbers>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace astrolabe::dsp {

namespace {

constexpr std::size_t kMaxBluesteinCacheEntries = 32;
constexpr std::size_t kMaxBluesteinCachedElements = 2097152; // ~32 MB per thread cap

void bit_reverse_permute(std::span<std::complex<double>> a) noexcept {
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
}

// Zero-dependency Radix-2 Cooley-Tukey O(N log N) in-place FFT.
void radix2_fft_inplace(std::span<std::complex<double>> a, bool invert) noexcept {
    const std::size_t n = a.size();
    bit_reverse_permute(a);

    for (std::size_t len = 2; len <= n; len <<= 1) {
        const double ang_rad =
            2.0 * std::numbers::pi / static_cast<double>(len) * (invert ? 1.0 : -1.0);
        const std::complex<double> wlen(std::cos(ang_rad), std::sin(ang_rad));
        const std::size_t half = len >> 1;
        for (std::size_t i = 0; i < n; i += len) {
            std::complex<double> w(1.0, 0.0);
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

struct BluesteinTable {
    std::size_t n{0};
    std::size_t m{0};
    bool invert{false};
    std::uint64_t last_tick{0};
    std::vector<std::complex<double>> chirp;
    std::vector<std::complex<double>> fft_b;
};

[[nodiscard]] BluesteinTable build_bluestein_table(std::size_t n, bool invert) {
    BluesteinTable tbl;
    tbl.n = n;
    tbl.m = std::bit_ceil(2 * n - 1);
    tbl.invert = invert;
    tbl.chirp.resize(n);
    tbl.fft_b.assign(tbl.m, {0.0, 0.0});

    const double sign = invert ? 1.0 : -1.0;
    const std::uint64_t mod2n = 2ULL * static_cast<std::uint64_t>(n);
    for (std::size_t k = 0; k < n; ++k) {
        const std::uint64_t k_mod = static_cast<std::uint64_t>(k) % mod2n;
        const std::uint64_t kk_mod = (k_mod * k_mod) % mod2n;
        const double angle_rad =
            sign * std::numbers::pi * static_cast<double>(kk_mod) / static_cast<double>(n);
        tbl.chirp[k] = std::complex<double>(std::cos(angle_rad), std::sin(angle_rad));
    }

    tbl.fft_b[0] = std::conj(tbl.chirp[0]);
    for (std::size_t k = 1; k < n; ++k) {
        const auto cc = std::conj(tbl.chirp[k]);
        tbl.fft_b[k] = cc;
        tbl.fft_b[tbl.m - k] = cc;
    }
    radix2_fft_inplace(tbl.fft_b, false);
    return tbl;
}

class ThreadLocalBluesteinCache {
public:
    [[nodiscard]] const BluesteinTable& get_or_build(std::size_t n, bool invert) {
        for (auto& entry : entries_) {
            if (entry.n == n && entry.invert == invert) {
                entry.last_tick = ++tick_;
                return entry;
            }
        }

        const std::size_t m = std::bit_ceil(2 * n - 1);
        if (m > kMaxBluesteinCachedElements) {
            oversized_ = build_bluestein_table(n, invert);
            return oversized_;
        }

        while (!entries_.empty() &&
               (entries_.size() >= kMaxBluesteinCacheEntries ||
                (cached_elements_ + m) > kMaxBluesteinCachedElements)) {
            auto lru_it = std::min_element(
                entries_.begin(), entries_.end(),
                [](const BluesteinTable& a, const BluesteinTable& b) {
                    return a.last_tick < b.last_tick;
                });
            cached_elements_ -= lru_it->m;
            *lru_it = std::move(entries_.back());
            entries_.pop_back();
        }

        BluesteinTable built = build_bluestein_table(n, invert);
        built.last_tick = ++tick_;
        cached_elements_ += built.m;
        entries_.push_back(std::move(built));
        return entries_.back();
    }

private:
    std::uint64_t tick_{0};
    std::size_t cached_elements_{0};
    std::vector<BluesteinTable> entries_;
    BluesteinTable oversized_;
};

void execute_bluestein_fft(std::span<const ComplexF> in,
                           std::span<ComplexF> out,
                           bool invert) {
    const std::size_t n = in.size();
    thread_local ThreadLocalBluesteinCache tl_cache;
    thread_local std::vector<std::complex<double>> a;

    const BluesteinTable& tbl = tl_cache.get_or_build(n, invert);
    a.assign(tbl.m, {0.0, 0.0});
    for (std::size_t k = 0; k < n; ++k) {
        a[k] = std::complex<double>(in[k].real(), in[k].imag()) * tbl.chirp[k];
    }

    radix2_fft_inplace(a, false);
    for (std::size_t k = 0; k < tbl.m; ++k) {
        a[k] *= tbl.fft_b[k];
    }
    radix2_fft_inplace(a, true);

    const double scale = invert ? (1.0 / static_cast<double>(n)) : 1.0;
    for (std::size_t k = 0; k < n; ++k) {
        const auto val = a[k] * tbl.chirp[k] * scale;
        out[k] = ComplexF(static_cast<float>(val.real()), static_cast<float>(val.imag()));
    }
}

class NativeFftBackend final : public IFftBackend {
public:
    [[nodiscard]] std::string_view name() const noexcept override {
        return "Native-Radix2-Bluestein";
    }

    [[nodiscard]] Result<void> forward(std::span<const ComplexF> in,
                                       std::span<ComplexF> out) override {
        return transform(in, out, false);
    }

    [[nodiscard]] Result<void> inverse(std::span<const ComplexF> in,
                                       std::span<ComplexF> out) override {
        return transform(in, out, true);
    }

    [[nodiscard]] static Result<void> transform(std::span<const ComplexF> in,
                                                std::span<ComplexF> out,
                                                bool invert) {
        if (auto v = fft_detail::validate_fft_buffers(in, out); !v) {
            return v;
        }
        const std::size_t n = in.size();
        if (n == 1) {
            out[0] = in[0];
            return {};
        }
        if (std::has_single_bit(n)) {
            thread_local std::vector<std::complex<double>> buf;
            buf.resize(n);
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
        execute_bluestein_fft(in, out, invert);
        return {};
    }
};

} // namespace

namespace fft_detail {

Result<void> native_fft_transform(std::span<const ComplexF> in,
                                  std::span<ComplexF> out,
                                  bool invert) {
    return NativeFftBackend::transform(in, out, invert);
}

std::unique_ptr<IFftBackend> make_native_fft_backend() {
    return std::make_unique<NativeFftBackend>();
}

} // namespace fft_detail

std::string_view default_fft_backend_name() noexcept {
    return fft_detail::platform_default_fft_backend_name();
}

std::unique_ptr<IFftBackend> create_default_fft_backend() {
    if (auto fftw = fft_detail::make_fftw3_fft_backend()) {
        return fftw;
    }
    if (auto vdsp = fft_detail::make_apple_vdsp_fft_backend()) {
        return vdsp;
    }
    return fft_detail::make_native_fft_backend();
}

std::unique_ptr<IFftBackend> create_fft_backend_by_name(std::string_view name) {
    const std::string key = to_upper(trim(name));
    if (key.empty() || key == "DEFAULT") {
        return create_default_fft_backend();
    }
    if (key == "NATIVE" || key == "NATIVE-RADIX2-BLUESTEIN") {
        return fft_detail::make_native_fft_backend();
    }
    if (key == "VDSP" || key == "ACCELERATE" || key == "APPLE-ACCELERATE-VDSP") {
        return fft_detail::make_apple_vdsp_fft_backend();
    }
    if (key == "FFTW" || key == "FFTW3" || key == "FFTW3-SINGLE-SIMD") {
        return fft_detail::make_fftw3_fft_backend();
    }
    return nullptr;
}

} // namespace astrolabe::dsp
