#include "../test_utils.hpp"

#include "json_codec.hpp"
#include "trace_encoder.hpp"

#include <astrolabe/cal/calibration_store.hpp>
#include <astrolabe/dsp/fft.hpp>
#include <astrolabe/engine/host_engine.hpp>
#include <astrolabe/hal/virtual/virtual_rf_device.hpp>
#include <astrolabe/plugin/standard_module.hpp>
#include <astrolabe/scpi/scpi_router.hpp>
#include <astrolabe/standards/bluetooth/bt_module.hpp>
#include <astrolabe/standards/gprf/gprf_module.hpp>
#include <astrolabe/standards/lte/lte_module.hpp>
#include <astrolabe/standards/nr/nr_module.hpp>
#include <astrolabe/standards/wifi/wifi_module.hpp>

#include <gtest/gtest.h>

#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <memory>
#include <numbers>
#include <string>
#include <vector>

#if defined(__APPLE__)
#include <mach/mach.h>
#elif defined(_WIN32)
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#include <psapi.h>
#elif defined(__linux__)
#include <unistd.h>
#endif

#if defined(__SANITIZE_ADDRESS__)
#define ASTROLABE_ASAN_ACTIVE 1
#elif defined(__has_feature)
#if __has_feature(address_sanitizer)
#define ASTROLABE_ASAN_ACTIVE 1
#endif
#endif

#if defined(ASTROLABE_ASAN_ACTIVE) && __has_include(<sanitizer/allocator_interface.h>)
#include <sanitizer/allocator_interface.h>
#define ASTROLABE_HAS_SANITIZER_ALLOC_STATS 1
#endif

namespace astrolabe::test {
namespace {

#if defined(ASTROLABE_ASAN_ACTIVE) || defined(__SANITIZE_THREAD__)
constexpr bool kSanitizerBuild = true;
#elif defined(__has_feature)
#if __has_feature(thread_sanitizer)
constexpr bool kSanitizerBuild = true;
#else
constexpr bool kSanitizerBuild = false;
#endif
#else
constexpr bool kSanitizerBuild = false;
#endif

std::size_t current_process_rss_bytes() noexcept {
#if defined(ASTROLABE_HAS_SANITIZER_ALLOC_STATS)
    // Query exact live heap bytes directly so ASan's 256 MiB quarantine ring does not mask or
    // falsely inflate live allocation drift!
    return __sanitizer_get_current_allocated_bytes();
#elif defined(__APPLE__)
    mach_task_basic_info_data_t info{};
    mach_msg_type_number_t count = MACH_TASK_BASIC_INFO_COUNT;
    if (task_info(mach_task_self(), MACH_TASK_BASIC_INFO, reinterpret_cast<task_info_t>(&info),
                  &count) == KERN_SUCCESS) {
        return static_cast<std::size_t>(info.resident_size);
    }
    return 0;
#elif defined(__linux__)
    std::ifstream statm("/proc/self/statm");
    std::size_t total_pages = 0;
    std::size_t rss_pages = 0;
    if (statm >> total_pages >> rss_pages) {
        const long page_sz = ::sysconf(_SC_PAGESIZE);
        return rss_pages * static_cast<std::size_t>(page_sz > 0 ? page_sz : 4096);
    }
    return 0;
#elif defined(_WIN32)
    PROCESS_MEMORY_COUNTERS pmc{};
    if (GetProcessMemoryInfo(GetCurrentProcess(), &pmc, sizeof(pmc))) {
        return static_cast<std::size_t>(pmc.WorkingSetSize);
    }
    return 0;
#else
    return 0;
#endif
}

std::size_t configured_soak_iters() noexcept {
    if (const char* env = std::getenv("ASTROLABE_SOAK_ITERS")) {
        const long v = std::strtol(env, nullptr, 10);
        if (v >= 60) return static_cast<std::size_t>(v);
    }
    return kSanitizerBuild ? 180u : 600u;
}

CalibratedIqBurst make_burst_from_waveform(const IdealBasebandWaveform& wf, double fc_hz) {
    CalibratedIqBurst b;
    b.meta.num_channels = std::max<std::size_t>(1, wf.num_channels);
    b.meta.samples_per_channel = wf.samples.size() / b.meta.num_channels;
    b.meta.center_freq_hz = fc_hz;
    b.meta.sample_rate_hz = wf.sample_rate_hz;
    b.meta.bandwidth_hz = std::max(1.0e6, wf.occupied_bw_hz);
    const float amp = std::sqrt(0.1f); // -10 dBm in Sacred Baseband sqrt(mW) units
    b.samples.resize(wf.samples.size());
    for (std::size_t i = 0; i < wf.samples.size(); ++i) {
        b.samples[i] = wf.samples[i] * amp;
    }
    return b;
}

CalibratedIqBurst make_zigbee_oqpsk_burst(double fc_hz) {
    static constexpr int kPn0[32] = {1,  1,  -1, 1,  1,  -1, -1, 1,  1,  1, -1, -1, -1, -1, 1,  1,
                                     -1, 1,  -1, 1,  -1, -1, 1,  -1, -1, -1, 1, -1, 1,  1,  1, -1};
    constexpr std::size_t kSyms = 24;
    constexpr std::size_t kSps2Tc = 16; // 16 MSps -> Tc = 8 samples, 2*Tc = 16 samples
    const std::size_t n_iq = kSyms * 16 * kSps2Tc + 64;
    CalibratedIqBurst b;
    b.meta.num_channels = 1;
    b.meta.samples_per_channel = n_iq;
    b.meta.center_freq_hz = fc_hz;
    b.meta.sample_rate_hz = 16.0e6;
    b.meta.bandwidth_hz = 4.0e6;
    b.samples.assign(n_iq, ComplexF{0.0f, 0.0f});
    for (std::size_t sym = 0; sym < kSyms; ++sym) {
        for (std::size_t m = 0; m < 16; ++m) {
            const float a = static_cast<float>(kPn0[2 * m]) * 0.25f;
            const float qv = static_cast<float>(kPn0[2 * m + 1]) * 0.25f;
            const std::size_t i0 = 16 + (sym * 16 + m) * kSps2Tc;
            const std::size_t q0 = i0 + (kSps2Tc / 2);
            for (std::size_t k = 0; k < kSps2Tc; ++k) {
                const float hs = static_cast<float>(std::sin(
                    std::numbers::pi * (static_cast<double>(k) + 0.5) / static_cast<double>(kSps2Tc)));
                b.samples[i0 + k] += ComplexF{a * hs, 0.0f};
                b.samples[q0 + k] += ComplexF{0.0f, qv * hs};
            }
        }
    }
    return b;
}

struct StandardFixture {
    std::string name;
    std::shared_ptr<IStandardModule> mod;
    ParameterMap params;
    double fc_hz{2.44e9};
    double max_release_avg_us{20000.0};
    CalibratedIqBurst burst;
    double total_us{0.0};
    std::size_t runs{0};
};

std::vector<StandardFixture> prepare_standard_fixtures(StandardRegistry& reg) {
    struct Spec {
        const char* prefix;
        ParameterMap params;
        double fc_hz;
        double limit_us;
    };
    const std::array<Spec, 6> specs{{
        {"GPRF", {{"mode", "CONT"}}, 2.44e9, 2500.0},
        {"BT", {{"mode", "EDR3"}, {"len", "40"}}, 2.441e9, 6000.0},
        {"WIFI", {{"mode", "11AG"}, {"mcs", "2"}, {"len", "64"}}, 5.18e9, 12000.0},
        {"LTE", {{"bw", "5"}, {"mcs", "6"}, {"rb_num", "12"}}, 1.95e9, 25000.0},
        {"NR5G", {{"bw", "20"}, {"scs", "30"}, {"mcs", "4"}, {"rb_num", "16"}}, 3.5e9, 35000.0},
        {"ZIGB", {{"chan", "11"}}, 2.405e9, 6000.0},
    }};

    std::vector<StandardFixture> out;
    out.reserve(specs.size());
    for (const auto& sp : specs) {
        auto mod = reg.find_by_prefix(sp.prefix);
        EXPECT_NE(mod, nullptr) << "Missing standard " << sp.prefix;
        if (!mod) continue;
        StandardFixture fx;
        fx.name = sp.prefix;
        fx.mod = mod;
        fx.params = sp.params;
        fx.fc_hz = sp.fc_hz;
        fx.max_release_avg_us = sp.limit_us;
        if (mod->supports_waveform_generation()) {
            auto wf = mod->create_waveform_generator()->generate(sp.params);
            EXPECT_TRUE(wf.has_value()) << "Generator failed for " << sp.prefix;
            if (!wf) continue;
            fx.burst = make_burst_from_waveform(*wf, sp.fc_hz);
        } else {
            fx.burst = make_zigbee_oqpsk_burst(sp.fc_hz);
        }
        out.push_back(std::move(fx));
    }
    return out;
}

void exercise_bluestein_and_web_codecs(dsp::IFftBackend& fft,
                                       const MeasurementResult& last_res,
                                       std::size_t iter) {
    // Rotate across 48 distinct odd/non-power-of-2 Bluestein lengths to verify plan-cache eviction!
    const std::size_t n_fft = 257 + 6 * (iter % 48);
    std::vector<ComplexF> in(n_fft, ComplexF{0.25f, -0.15f});
    std::vector<ComplexF> out(n_fft);
    EXPECT_TRUE(fft.forward(in, out).has_value());
    EXPECT_TRUE(fft.inverse(out, in).has_value());

    if ((iter % 6) == 0) {
        EXPECT_TRUE(web::JsonValue::parse(R"({"standard":"WIFI","params":{"mcs":7,"bw":20}})")
                        .has_value());
        EXPECT_FALSE(web::encode_spectrum_binary(last_res.spectrum, 256).empty());
        TimeDomainEnvelope env;
        env.sample_rate_hz = 20e6;
        env.duration_s = 1e-3;
        env.min_dbm.assign(128, -45.0f);
        env.avg_dbm.assign(128, -10.0f);
        env.max_dbm.assign(128, -7.0f);
        EXPECT_FALSE(web::encode_timedomain_binary(env, 64).empty());
        EXPECT_FALSE(
            web::encode_constellation_binary(last_res.constellation, true, 64, 256).empty());
    }
}

void exercise_engine_hotcal_and_multidut_rst(HostEngine& engine,
                                             scpi::ScpiRouter& router,
                                             std::size_t iter) {
    if ((iter % 12) == 0) {
        (void)router.execute_line(
            "ROUT:INST1:BIND 0; :ROUT:INST1:CONF GPRF,2.44e9; *RST; *CLS");
        const auto err = router.execute_line("SYST:ERR?");
        EXPECT_TRUE(err.has_value() && err->rfind("0,", 0) == 0) << (err ? *err : "<no response>");
    }
    if ((iter % 36) == 0) {
        CalibrationPoint pt{};
        pt.type = CalEntryType::RxPower;
        pt.channel = 0;
        pt.freq_hz = 2.44e9 + static_cast<double>(iter % 5) * 1e6;
        pt.gain_db = 30.0;
        pt.bw_hz = 20e6;
        pt.reference_value = -10.0;
        pt.measured_value = -10.2;
        EXPECT_TRUE(engine.record_calibration_point(pt).has_value());
        EXPECT_TRUE(engine.commit_calibration().has_value());
    }
}

void verify_soak_rss_and_latency(std::size_t total_iters,
                                 std::size_t rss_baseline_bytes,
                                 std::size_t rss_final_bytes,
                                 const std::vector<StandardFixture>& fixtures) {
    const std::int64_t rss_delta_bytes =
        static_cast<std::int64_t>(rss_final_bytes) - static_cast<std::int64_t>(rss_baseline_bytes);
    const double rss_base_mib = static_cast<double>(rss_baseline_bytes) / (1024.0 * 1024.0);
    const double rss_final_mib = static_cast<double>(rss_final_bytes) / (1024.0 * 1024.0);
    const double rss_delta_mib = static_cast<double>(rss_delta_bytes) / (1024.0 * 1024.0);
    std::cout << "[SOAK] iters=" << total_iters << " RSS baseline=" << rss_base_mib
              << " MiB -> final=" << rss_final_mib << " MiB (delta=" << rss_delta_mib << " MiB)\n";
#if defined(__APPLE__) || defined(__linux__) || defined(_WIN32)
    EXPECT_GT(rss_baseline_bytes, 0u) << "Process RSS telemetry returned 0 on supported OS";
#endif

    // Strict < 8 MiB ceiling on live heap (ASan) / physical RSS (Release/Fallback/Coverage);
    // 48 MiB slack only for TSan per-thread shadow history buffers.
#if defined(ASTROLABE_HAS_SANITIZER_ALLOC_STATS)
    const double max_rss_growth_mib = 4.0;
#else
    const double max_rss_growth_mib = kSanitizerBuild ? 48.0 : 8.0;
#endif
    EXPECT_LT(rss_delta_mib, max_rss_growth_mib)
        << "Unbounded RSS memory drift detected during " << total_iters << "-iteration soak!";

    for (const auto& fx : fixtures) {
        ASSERT_GT(fx.runs, 0u);
        const double avg_us = fx.total_us / static_cast<double>(fx.runs);
        std::cout << "[PERF] " << fx.name << ": avg=" << avg_us << " us/frame (" << fx.runs
                  << " frames)\n";
#if defined(NDEBUG)
        if constexpr (!kSanitizerBuild) {
            EXPECT_LT(avg_us, fx.max_release_avg_us) << fx.name << " demod latency regression!";
        }
#endif
    }
}

void register_all_soak_standards(HostEngine& engine) {
    ASSERT_TRUE(engine.standards().register_module(standards::create_gprf_module()).has_value());
    ASSERT_TRUE(engine.standards().register_module(standards::create_bluetooth_module()).has_value());
    ASSERT_TRUE(engine.standards().register_module(standards::create_wifi_module()).has_value());
    ASSERT_TRUE(engine.standards().register_module(standards::create_lte_module()).has_value());
    ASSERT_TRUE(engine.standards().register_module(standards::create_nr_module()).has_value());
    auto loaded = engine.standards().load_external_plugins_from_dir(ASTROLABE_PLUGINS_DIR);
    ASSERT_TRUE(loaded.has_value());
    ASSERT_GE(*loaded, 1u);
}

TEST(SoakMemoryAndPerfTest, ZeroRssDriftAndDeterministicDemodLatencyAcrossAllStandards) {
    const ScopedTempPath tmp("astrolabe_soak_gate");
    std::filesystem::create_directories(tmp.path());
    auto store = std::make_shared<SqliteCalibrationStore>((tmp.path() / "cal.db").string());
    ASSERT_TRUE(store->initialize().has_value());
    auto dev = std::make_unique<hal::VirtualRfDevice>(hal::VirtualUsrpProfile::X410, "VIRT-SOAK-1");
    HostEngine engine(std::move(dev), store, 2);

    register_all_soak_standards(engine);
    ASSERT_TRUE(engine.initialize().has_value());

    scpi::ScpiRouter router(engine);
    auto fft = dsp::create_default_fft_backend();
    auto fixtures = prepare_standard_fixtures(engine.standards());
    ASSERT_EQ(fixtures.size(), 6u);

    const std::size_t total_iters = configured_soak_iters();
    const std::size_t warmup_iters = std::min<std::size_t>(total_iters / 4, 400u);
    std::size_t rss_baseline_bytes = 0;

    for (std::size_t iter = 0; iter < total_iters; ++iter) {
        if (iter == warmup_iters) rss_baseline_bytes = current_process_rss_bytes();
        auto& fx = fixtures[iter % fixtures.size()];
        if ((iter % 24) == 0 && fx.mod->supports_waveform_generation()) {
            ASSERT_TRUE(fx.mod->create_waveform_generator()->generate(fx.params).has_value());
        }
        auto demod = fx.mod->create_demodulator();
        const auto t0 = std::chrono::steady_clock::now();
        auto res = demod->analyze(fx.burst, fx.params);
        const auto t1 = std::chrono::steady_clock::now();
        ASSERT_TRUE(res.has_value()) << fx.name << " failed at iter " << iter;
        EXPECT_TRUE(res->pass) << fx.name << " did not pass clean burst at iter " << iter;

        if (iter >= warmup_iters) {
            fx.total_us += std::chrono::duration<double, std::micro>(t1 - t0).count();
            ++fx.runs;
        }
        exercise_bluestein_and_web_codecs(*fft, *res, iter);
        exercise_engine_hotcal_and_multidut_rst(engine, router, iter);
    }

    verify_soak_rss_and_latency(total_iters, rss_baseline_bytes, current_process_rss_bytes(),
                                fixtures);
}

} // namespace
} // namespace astrolabe::test
