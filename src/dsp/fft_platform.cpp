#include "fft_internal.hpp"

#include <algorithm>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <memory>
#include <mutex>
#include <span>
#include <string_view>
#include <unordered_map>
#include <utility>
#include <vector>

#if defined(ASTROLABE_HAS_FFTW3)
#include <fftw3.h>
#endif

#if defined(ASTROLABE_HAS_ACCELERATE)
#include <Accelerate/Accelerate.h>
#endif

namespace astrolabe::dsp {

#if defined(ASTROLABE_HAS_FFTW3)
namespace {

static_assert(sizeof(ComplexF) == sizeof(fftwf_complex),
              "ComplexF layout must match fftwf_complex for memcpy fast path");

constexpr std::size_t kMaxFftwCachedPlans = 64;
constexpr std::size_t kMaxRetainedFftwScratch = 262144; // ~4 MB per thread cap

[[nodiscard]] std::mutex& fftw_planner_mutex() {
    static std::mutex mu;
    return mu;
}

// Reference-counted FFTW plan wrapper so thread_local mirrors or active executions
// never suffer use-after-free when the bounded global registry evicts an older size.
struct FftwPlanHandle {
    fftwf_plan plan{nullptr};

    explicit FftwPlanHandle(fftwf_plan p) noexcept : plan(p) {}
    ~FftwPlanHandle() {
        if (plan) {
            std::lock_guard<std::mutex> lock(fftw_planner_mutex());
            fftwf_destroy_plan(plan);
        }
    }

    FftwPlanHandle(const FftwPlanHandle&) = delete;
    FftwPlanHandle& operator=(const FftwPlanHandle&) = delete;
};

struct FftwPlanEntry {
    std::uint64_t key{0};
    std::uint64_t last_tick{0};
    std::shared_ptr<const FftwPlanHandle> handle;
};

[[nodiscard]] std::shared_ptr<const FftwPlanHandle> insert_bounded_fftw_plan(
    std::vector<FftwPlanEntry>& entries,
    std::uint64_t& tick,
    std::uint64_t key,
    std::shared_ptr<const FftwPlanHandle> handle) {
    if (entries.size() < kMaxFftwCachedPlans) {
        entries.push_back(FftwPlanEntry{key, ++tick, std::move(handle)});
        return nullptr;
    }
    auto lru_it = std::min_element(
        entries.begin(), entries.end(),
        [](const FftwPlanEntry& a, const FftwPlanEntry& b) { return a.last_tick < b.last_tick; });
    auto evicted = std::move(lru_it->handle);
    *lru_it = FftwPlanEntry{key, ++tick, std::move(handle)};
    return evicted;
}

// Process-wide thread-safe FFTW3 single-precision plan registry (capped at 64 entries).
class GlobalFftwPlanRegistry {
public:
    [[nodiscard]] static GlobalFftwPlanRegistry& instance() {
        static GlobalFftwPlanRegistry reg;
        return reg;
    }

    [[nodiscard]] std::shared_ptr<const FftwPlanHandle> get_or_create(std::size_t n, bool invert) {
        if (n == 0 || n > fft_detail::kMaxFftSize) {
            return nullptr;
        }
        const std::uint64_t key = (static_cast<std::uint64_t>(n) << 1) | (invert ? 1ULL : 0ULL);
        // Destroy any evicted FftwPlanHandle outside fftw_planner_mutex() so ~FftwPlanHandle()
        // never re-locks fftw_planner_mutex() on the same thread.
        std::shared_ptr<const FftwPlanHandle> evicted;
        std::shared_ptr<const FftwPlanHandle> handle;
        {
            std::lock_guard<std::mutex> lock(fftw_planner_mutex());
            for (auto& entry : entries_) {
                if (entry.key == key) {
                    entry.last_tick = ++tick_;
                    return entry.handle;
                }
            }

            auto* tmp_in = static_cast<fftwf_complex*>(fftwf_malloc(sizeof(fftwf_complex) * n));
            auto* tmp_out = static_cast<fftwf_complex*>(fftwf_malloc(sizeof(fftwf_complex) * n));
            if (!tmp_in || !tmp_out) {
                if (tmp_in) fftwf_free(tmp_in);
                if (tmp_out) fftwf_free(tmp_out);
                return nullptr;
            }
            fftwf_plan raw_plan = fftwf_plan_dft_1d(
                static_cast<int>(n), tmp_in, tmp_out,
                invert ? FFTW_BACKWARD : FFTW_FORWARD, FFTW_ESTIMATE);
            fftwf_free(tmp_in);
            fftwf_free(tmp_out);
            if (!raw_plan) {
                return nullptr;
            }

            handle = std::make_shared<const FftwPlanHandle>(raw_plan);
            evicted = insert_bounded_fftw_plan(entries_, tick_, key, handle);
        }
        (void)evicted;
        return handle;
    }

private:
    GlobalFftwPlanRegistry() {
        (void)fftw_planner_mutex();
        entries_.reserve(kMaxFftwCachedPlans);
        for (std::size_t n : {64u, 128u, 256u, 512u, 1024u, 1200u, 1536u, 2048u, 3240u, 4096u,
                              8192u}) {
            (void)get_or_create(n, false);
            (void)get_or_create(n, true);
        }
    }

    // Guarded by fftw_planner_mutex().
    std::uint64_t tick_{0};
    std::vector<FftwPlanEntry> entries_;
};

struct FftwAlignedScratch {
    fftwf_complex* in{nullptr};
    fftwf_complex* out{nullptr};
    std::size_t cap{0};

    FftwAlignedScratch() = default;
    FftwAlignedScratch(const FftwAlignedScratch&) = delete;
    FftwAlignedScratch& operator=(const FftwAlignedScratch&) = delete;

    [[nodiscard]] bool ensure(std::size_t n) {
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

[[nodiscard]] std::shared_ptr<const FftwPlanHandle> lookup_thread_local_fftw_plan(
    std::size_t n,
    bool invert) {
    struct ThreadPlanCache {
        std::uint64_t tick{0};
        std::vector<FftwPlanEntry> entries;
    };
    thread_local ThreadPlanCache tl_plans;

    const std::uint64_t key = (static_cast<std::uint64_t>(n) << 1) | (invert ? 1ULL : 0ULL);
    for (auto& entry : tl_plans.entries) {
        if (entry.key == key) {
            entry.last_tick = ++tl_plans.tick;
            return entry.handle;
        }
    }
    auto handle = GlobalFftwPlanRegistry::instance().get_or_create(n, invert);
    if (handle) {
        (void)insert_bounded_fftw_plan(tl_plans.entries, tl_plans.tick, key, handle);
    }
    return handle;
}

class Fftw3FftBackend final : public IFftBackend {
public:
    [[nodiscard]] std::string_view name() const noexcept override { return "FFTW3-Single-SIMD"; }

    [[nodiscard]] Result<void> forward(std::span<const ComplexF> in,
                                       std::span<ComplexF> out) override {
        return run_fftw(in, out, false);
    }

    [[nodiscard]] Result<void> inverse(std::span<const ComplexF> in,
                                       std::span<ComplexF> out) override {
        return run_fftw(in, out, true);
    }

private:
    [[nodiscard]] static Result<void> run_fftw(std::span<const ComplexF> in,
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

        const auto handle = lookup_thread_local_fftw_plan(n, invert);
        if (!handle || !handle->plan) {
            return fft_detail::native_fft_transform(in, out, invert);
        }

        thread_local FftwAlignedScratch tl_scratch;
        FftwAlignedScratch scoped_scratch;
        auto& scratch = (n <= kMaxRetainedFftwScratch) ? tl_scratch : scoped_scratch;
        if (!scratch.ensure(n)) {
            return make_error(ErrorCode::OutOfMemory, "FFTW3 aligned buffer allocation failed");
        }

        std::memcpy(scratch.in, in.data(), n * sizeof(ComplexF));
        fftwf_execute_dft(handle->plan, scratch.in, scratch.out);

        if (!invert) {
            std::memcpy(out.data(), scratch.out, n * sizeof(ComplexF));
            return {};
        }
        const float inv_n = 1.0f / static_cast<float>(n);
        const auto* raw_out = reinterpret_cast<const float*>(scratch.out);
        auto* dst = reinterpret_cast<float*>(out.data());
        for (std::size_t i = 0; i < 2 * n; ++i) {
            dst[i] = raw_out[i] * inv_n;
        }
        return {};
    }
};

} // namespace
#endif // defined(ASTROLABE_HAS_FFTW3)

#if defined(ASTROLABE_HAS_ACCELERATE)
namespace {

class GlobalVdspSetupRegistry {
public:
    [[nodiscard]] static GlobalVdspSetupRegistry& instance() {
        static GlobalVdspSetupRegistry reg;
        return reg;
    }

    [[nodiscard]] FFTSetup get_or_create(vDSP_Length log2n) {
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
    [[nodiscard]] std::string_view name() const noexcept override {
        return "Apple-Accelerate-vDSP";
    }

    [[nodiscard]] Result<void> forward(std::span<const ComplexF> in,
                                       std::span<ComplexF> out) override {
        return run_vdsp(in, out, false);
    }

    [[nodiscard]] Result<void> inverse(std::span<const ComplexF> in,
                                       std::span<ComplexF> out) override {
        return run_vdsp(in, out, true);
    }

private:
    [[nodiscard]] static Result<void> run_vdsp(std::span<const ComplexF> in,
                                               std::span<ComplexF> out,
                                               bool invert) {
        if (auto v = fft_detail::validate_fft_buffers(in, out); !v) {
            return v;
        }
        const std::size_t n = in.size();
        if (n < 4 || !std::has_single_bit(n)) {
            return fft_detail::native_fft_transform(in, out, invert);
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
            return fft_detail::native_fft_transform(in, out, invert);
        }

        thread_local std::vector<float> tl_realp;
        thread_local std::vector<float> tl_imagp;
        std::vector<float> scoped_realp;
        std::vector<float> scoped_imagp;
        constexpr std::size_t kMaxRetainedVdspScratch = 262144;
        auto& realp = (n <= kMaxRetainedVdspScratch) ? tl_realp : scoped_realp;
        auto& imagp = (n <= kMaxRetainedVdspScratch) ? tl_imagp : scoped_imagp;
        realp.resize(n);
        imagp.resize(n);

        DSPSplitComplex split{realp.data(), imagp.data()};
        vDSP_ctoz(reinterpret_cast<const DSPComplex*>(in.data()), 2, &split, 1,
                  static_cast<vDSP_Length>(n));
        vDSP_fft_zip(setup, &split, 1, log2n,
                     invert ? kFFTDirection_Inverse : kFFTDirection_Forward);
        vDSP_ztoc(&split, 1, reinterpret_cast<DSPComplex*>(out.data()), 2,
                  static_cast<vDSP_Length>(n));
        if (invert) {
            const float scale = 1.0f / static_cast<float>(n);
            auto* out_f = reinterpret_cast<float*>(out.data());
            vDSP_vsmul(out_f, 1, &scale, out_f, 1, static_cast<vDSP_Length>(2 * n));
        }
        return {};
    }
};

} // namespace
#endif // defined(ASTROLABE_HAS_ACCELERATE)

namespace fft_detail {

std::unique_ptr<IFftBackend> make_fftw3_fft_backend() {
#if defined(ASTROLABE_HAS_FFTW3)
    return std::make_unique<Fftw3FftBackend>();
#else
    return nullptr;
#endif
}

std::unique_ptr<IFftBackend> make_apple_vdsp_fft_backend() {
#if defined(ASTROLABE_HAS_ACCELERATE)
    return std::make_unique<AppleVdspFftBackend>();
#else
    return nullptr;
#endif
}

std::string_view platform_default_fft_backend_name() noexcept {
#if defined(ASTROLABE_HAS_FFTW3)
    return "FFTW3-Single-SIMD";
#elif defined(ASTROLABE_HAS_ACCELERATE)
    return "Apple-Accelerate-vDSP";
#else
    return "Native-Radix2-Bluestein";
#endif
}

} // namespace fft_detail

} // namespace astrolabe::dsp
