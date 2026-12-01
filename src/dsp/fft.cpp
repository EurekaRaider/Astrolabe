#include <astrolabe/core/string_utils.hpp>
#include <astrolabe/dsp/fft.hpp>

#include <algorithm>
#include <bit>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <mutex>
#include <numbers>
#include <unordered_map>
#include <vector>

#if defined(ASTROLABE_HAS_FFTW3)
#include <fftw3.h>
#endif

#if defined(ASTROLABE_HAS_ACCELERATE)
#include <Accelerate/Accelerate.h>
#endif

namespace astrolabe::dsp {

namespace {

// Zero-dependency Radix-2 Cooley-Tukey + Bluestein arbitrary-size O(N log N) fallback FFT
// using thread_local scratch buffers to avoid repeated heap allocations.
void radix2_fft_inplace(std::span<std::complex<double>> a, bool invert) {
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
        const double ang =
            2.0 * std::numbers::pi / static_cast<double>(len) * (invert ? 1.0 : -1.0);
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

    thread_local std::vector<std::complex<double>> chirp;
    thread_local std::vector<std::complex<double>> a;
    thread_local std::vector<std::complex<double>> b;
    chirp.resize(n);
    a.assign(m, {0.0, 0.0});
    b.assign(m, {0.0, 0.0});

    const std::uint64_t mod2n = 2ULL * static_cast<std::uint64_t>(n);
    for (std::size_t k = 0; k < n; ++k) {
        const std::uint64_t k_mod = static_cast<std::uint64_t>(k) % mod2n;
        const std::uint64_t kk_mod = (k_mod * k_mod) % mod2n;
        const double angle =
            sign * std::numbers::pi * static_cast<double>(kk_mod) /
            static_cast<double>(n);
        chirp[k] = std::complex<double>(std::cos(angle), std::sin(angle));
    }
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
        bluestein_fft(in, out, invert);
        return {};
    }
};

#if defined(ASTROLABE_HAS_FFTW3)
static_assert(sizeof(ComplexF) == sizeof(fftwf_complex),
              "ComplexF layout must match fftwf_complex for memcpy fast path");
// Process-wide thread-safe FFTW3 single-precision plan registry:
//   - Plan creation & destruction are strictly serialized under a global mutex
//     (satisfying FFTW3's planner thread-safety contract!).
//   - Hot-path execution uses thread_local plan mirrors + thread_local SIMD-aligned
//     fftwf_malloc scratch buffers via New-Array Execute (fftwf_execute_dft):
//     ZERO locks and ZERO heap allocations on the DSP hot path!
class GlobalFftwPlanRegistry {
public:
    static GlobalFftwPlanRegistry& instance() {
        static GlobalFftwPlanRegistry reg;
        return reg;
    }

    fftwf_plan get_or_create(std::size_t n, bool invert) {
        if (n == 0 || n > 16777216u) {
            return nullptr;
        }
        const std::uint64_t key = (static_cast<std::uint64_t>(n) << 1) | (invert ? 1ULL : 0ULL);
        std::lock_guard<std::mutex> lock(planner_mu_);
        auto it = plans_.find(key);
        if (it != plans_.end()) {
            return it->second;
        }

        auto* tmp_in = static_cast<fftwf_complex*>(fftwf_malloc(sizeof(fftwf_complex) * n));
        auto* tmp_out = static_cast<fftwf_complex*>(fftwf_malloc(sizeof(fftwf_complex) * n));
        if (!tmp_in || !tmp_out) {
            if (tmp_in) fftwf_free(tmp_in);
            if (tmp_out) fftwf_free(tmp_out);
            return nullptr;
        }
        fftwf_plan plan = fftwf_plan_dft_1d(
            static_cast<int>(n),
            tmp_in,
            tmp_out,
            invert ? FFTW_BACKWARD : FFTW_FORWARD,
            FFTW_ESTIMATE);
        fftwf_free(tmp_in);
        fftwf_free(tmp_out);

        if (plan) {
            plans_.emplace(key, plan);
        }
        return plan;
    }

    ~GlobalFftwPlanRegistry() {
        std::lock_guard<std::mutex> lock(planner_mu_);
        for (auto& [_, p] : plans_) {
            if (p) {
                fftwf_destroy_plan(p);
            }
        }
        plans_.clear();
    }

private:
    GlobalFftwPlanRegistry() {
        // Pre-warm standard IEEE 802.11 / Bluetooth / 3GPP LTE & NR / Stitcher FFT sizes
        for (std::size_t n : {12u, 24u, 36u, 48u, 60u, 64u, 72u, 128u, 180u, 256u, 300u,
                              512u, 600u, 900u, 1024u, 1200u, 1536u, 1620u, 2048u, 3240u,
                              3276u, 4096u, 8192u}) {
            (void)get_or_create(n, false);
            (void)get_or_create(n, true);
        }
    }

    // Guards plans_ map during plan creation and destruction.
    std::mutex planner_mu_;
    std::unordered_map<std::uint64_t, fftwf_plan> plans_;
};

struct FftwAlignedScratch {
    fftwf_complex* in{nullptr};
    fftwf_complex* out{nullptr};
    std::size_t cap{0};

    FftwAlignedScratch() = default;
    FftwAlignedScratch(const FftwAlignedScratch&) = delete;
    FftwAlignedScratch& operator=(const FftwAlignedScratch&) = delete;
    FftwAlignedScratch(FftwAlignedScratch&&) = delete;
    FftwAlignedScratch& operator=(FftwAlignedScratch&&) = delete;

    bool ensure(std::size_t n) {
        if (n <= cap) return true;
        if (in) fftwf_free(in);
        if (out) fftwf_free(out);
        in = static_cast<fftwf_complex*>(fftwf_malloc(sizeof(fftwf_complex) * n));
        out = static_cast<fftwf_complex*>(fftwf_malloc(sizeof(fftwf_complex) * n));
        if (!in || !out) {
            if (in) fftwf_free(in);
            if (out) fftwf_free(out);
            in = nullptr;
            out = nullptr;
            cap = 0;
            return false;
        }
        cap = n;
        return true;
    }

    ~FftwAlignedScratch() {
        if (in) fftwf_free(in);
        if (out) fftwf_free(out);
    }
};

class Fftw3FftBackend final : public IFftBackend {
public:
    std::string_view name() const noexcept override { return "FFTW3-Single-SIMD"; }

    Result<void> forward(std::span<const ComplexF> in, std::span<ComplexF> out) override {
        return run_fftw(in, out, false);
    }

    Result<void> inverse(std::span<const ComplexF> in, std::span<ComplexF> out) override {
        return run_fftw(in, out, true);
    }

private:
    static Result<void> run_fftw(std::span<const ComplexF> in,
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

        const std::uint64_t key = (static_cast<std::uint64_t>(n) << 1) | (invert ? 1ULL : 0ULL);
        thread_local std::unordered_map<std::uint64_t, fftwf_plan> tl_plans;
        fftwf_plan plan = nullptr;
        if (auto it = tl_plans.find(key); it != tl_plans.end()) {
            plan = it->second;
        } else {
            plan = GlobalFftwPlanRegistry::instance().get_or_create(n, invert);
            if (plan) {
                tl_plans.emplace(key, plan);
            }
        }
        if (!plan) {
            return NativeFftBackend::transform(in, out, invert);
        }

        thread_local FftwAlignedScratch tl_scratch;
        if (!tl_scratch.ensure(n)) {
            return make_error(ErrorCode::OutOfMemory, "FFTW3 aligned buffer allocation failed");
        }

        std::memcpy(tl_scratch.in, in.data(), n * sizeof(ComplexF));
        fftwf_execute_dft(plan, tl_scratch.in, tl_scratch.out);

        if (!invert) {
            std::memcpy(out.data(), tl_scratch.out, n * sizeof(ComplexF));
        } else {
            const float inv_n = 1.0f / static_cast<float>(n);
            const auto* raw_out = reinterpret_cast<const float*>(tl_scratch.out);
            auto* dst = reinterpret_cast<float*>(out.data());
            for (std::size_t i = 0; i < 2 * n; ++i) {
                dst[i] = raw_out[i] * inv_n;
            }
        }
        return {};
    }
};
#endif

#if defined(ASTROLABE_HAS_ACCELERATE)
// Process-wide thread-safe Apple vDSP FFTSetup registry:
//   - Setup creation & destruction are serialized under planner_mu_.
//   - Hot-path execution caches immutable FFTSetup handles in thread_local mirrors:
//     ZERO locks and ZERO heap allocations on steady-state DSP hot paths.
class GlobalVdspSetupRegistry {
public:
    static GlobalVdspSetupRegistry& instance() {
        static GlobalVdspSetupRegistry reg;
        return reg;
    }

    FFTSetup get_or_create(vDSP_Length log2n) {
        if (log2n < 2 || log2n > 24) {
            return nullptr;
        }
        std::lock_guard<std::mutex> lock(planner_mu_);
        auto it = setups_.find(log2n);
        if (it != setups_.end()) {
            return it->second;
        }
        FFTSetup s = vDSP_create_fftsetup(log2n, kFFTRadix2);
        if (s) {
            setups_.emplace(log2n, s);
        }
        return s;
    }

    ~GlobalVdspSetupRegistry() {
        std::lock_guard<std::mutex> lock(planner_mu_);
        for (auto& [_, setup] : setups_) {
            if (setup) {
                vDSP_destroy_fftsetup(setup);
            }
        }
        setups_.clear();
    }

private:
    GlobalVdspSetupRegistry() {
        for (vDSP_Length log2n : {6u, 7u, 8u, 9u, 10u, 11u, 12u, 13u}) {
            (void)get_or_create(log2n);
        }
    }

    // Guards setups_ map during setup creation and destruction.
    std::mutex planner_mu_;
    std::unordered_map<vDSP_Length, FFTSetup> setups_;
};

class AppleVdspFftBackend final : public IFftBackend {
public:
    std::string_view name() const noexcept override { return "Apple-Accelerate-vDSP"; }

    Result<void> forward(std::span<const ComplexF> in, std::span<ComplexF> out) override {
        return run_vdsp(in, out, false);
    }

    Result<void> inverse(std::span<const ComplexF> in, std::span<ComplexF> out) override {
        return run_vdsp(in, out, true);
    }

private:
    static Result<void> run_vdsp(std::span<const ComplexF> in,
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
        thread_local std::unordered_map<vDSP_Length, FFTSetup> tl_setups;
        FFTSetup setup = nullptr;
        if (auto it = tl_setups.find(log2n); it != tl_setups.end()) {
            setup = it->second;
        } else {
            setup = GlobalVdspSetupRegistry::instance().get_or_create(log2n);
            if (setup) {
                tl_setups.emplace(log2n, setup);
            }
        }
        if (!setup) {
            return NativeFftBackend::transform(in, out, invert);
        }

        thread_local std::vector<float> realp;
        thread_local std::vector<float> imagp;
        realp.resize(n);
        imagp.resize(n);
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
};
#endif

} // namespace

std::string_view default_fft_backend_name() noexcept {
#if defined(ASTROLABE_HAS_FFTW3)
    return "FFTW3-Single-SIMD";
#elif defined(ASTROLABE_HAS_ACCELERATE)
    return "Apple-Accelerate-vDSP";
#else
    return "Native-Radix2-Bluestein";
#endif
}

std::unique_ptr<IFftBackend> create_default_fft_backend() {
#if defined(ASTROLABE_HAS_FFTW3)
    return std::make_unique<Fftw3FftBackend>();
#elif defined(ASTROLABE_HAS_ACCELERATE)
    return std::make_unique<AppleVdspFftBackend>();
#else
    return std::make_unique<NativeFftBackend>();
#endif
}

std::unique_ptr<IFftBackend> create_fft_backend_by_name(std::string_view name) {
    const std::string key = to_upper(trim(name));
    if (key.empty() || key == "DEFAULT") {
        return create_default_fft_backend();
    }
    if (key == "NATIVE" || key == "NATIVE-RADIX2-BLUESTEIN") {
        return std::make_unique<NativeFftBackend>();
    }
#if defined(ASTROLABE_HAS_ACCELERATE)
    if (key == "VDSP" || key == "ACCELERATE" || key == "APPLE-ACCELERATE-VDSP") {
        return std::make_unique<AppleVdspFftBackend>();
    }
#endif
#if defined(ASTROLABE_HAS_FFTW3)
    if (key == "FFTW" || key == "FFTW3" || key == "FFTW3-SINGLE-SIMD") {
        return std::make_unique<Fftw3FftBackend>();
    }
#endif
    return nullptr;
}


} // namespace astrolabe::dsp
