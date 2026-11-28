#include <astrolabe/cal/calibration_store.hpp>
#include <astrolabe/core/aligned_pool.hpp>
#include <astrolabe/core/async_logger.hpp>
#include <astrolabe/core/atomic_snapshot.hpp>
#include <astrolabe/core/spsc_queue.hpp>
#include <astrolabe/dsp/fft.hpp>
#include <astrolabe/dsp/simd_ops.hpp>
#include <astrolabe/dsp/spectrum_stitcher.hpp>
#include <astrolabe/scpi/scpi_parser.hpp>

#include <atomic>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <iostream>
#include <numbers>
#include <thread>
#include <vector>

namespace {

int g_failures = 0;

void check(bool cond, const char* expr, const char* file, int line) {
    if (!cond) {
        std::cerr << "[FAIL] " << file << ":" << line << " -> " << expr << "\n";
        ++g_failures;
    }
}

#define CHECK(expr) check((expr), #expr, __FILE__, __LINE__)

void test_aligned_pool() {
    astrolabe::AlignedSlabPool<astrolabe::ComplexF> pool(4, 1024);
    CHECK(pool.available() == 4);
    {
        auto lease = pool.acquire();
        CHECK(static_cast<bool>(lease));
        CHECK(reinterpret_cast<std::uintptr_t>(lease.data()) % 64 == 0);
        CHECK(pool.available() == 3);
    }
    CHECK(pool.available() == 4);
}

void test_spsc_queue() {
    astrolabe::SpscRingBuffer<int> q(1024);
    constexpr int kCount = 50000;
    std::int64_t sum = 0;

    std::thread prod([&]() {
        for (int i = 1; i <= kCount; ++i) {
            while (!q.try_push(i)) {
                std::this_thread::yield();
            }
        }
    });
    std::thread cons([&]() {
        int got = 0;
        while (got < kCount) {
            if (auto v = q.try_pop()) {
                sum += *v;
                ++got;
            } else {
                std::this_thread::yield();
            }
        }
    });
    prod.join();
    cons.join();
    CHECK(sum == static_cast<std::int64_t>(kCount) * (kCount + 1) / 2);
}

void test_epoch_rcu_snapshot() {
    struct Payload {
        std::uint64_t version{0};
        double gain{0.0};
    };

    astrolabe::AtomicSnapshot<Payload> snap(std::make_unique<const Payload>(Payload{1, 1.0}));
    std::atomic<bool> done{false};
    std::atomic<bool> monotonic_ok{true};

    std::vector<std::thread> readers;
    for (int t = 0; t < 6; ++t) {
        readers.emplace_back([&]() {
            std::uint64_t prev = 0;
            while (!done.load(std::memory_order_acquire)) {
                auto g = snap.acquire();
                if (!g || g->version < prev ||
                    std::abs(g->gain - static_cast<double>(g->version)) > 1e-6) {
                    monotonic_ok.store(false, std::memory_order_relaxed);
                }
                prev = g->version;
            }
        });
    }

    for (std::uint64_t v = 2; v <= 300; ++v) {
        snap.publish(std::make_unique<const Payload>(Payload{v, static_cast<double>(v)}));
    }
    done.store(true, std::memory_order_release);
    for (auto& th : readers) th.join();
    snap.try_reclaim();

    CHECK(monotonic_ok.load());
    auto final_g = snap.acquire();
    CHECK(final_g && final_g->version == 300);
    CHECK(snap.retired_count() == 0);
}

void test_simd_and_fft() {
    constexpr std::size_t kN = 1024;
    std::vector<astrolabe::ComplexF> iq(kN);
    // Tone with amplitude 2.0 -> mean power = 4.0 mW
    for (std::size_t i = 0; i < kN; ++i) {
        const double ph = 2.0 * std::numbers::pi * 17.0 * static_cast<double>(i) / kN;
        iq[i] = astrolabe::ComplexF(static_cast<float>(2.0 * std::cos(ph)),
                                    static_cast<float>(2.0 * std::sin(ph)));
    }

    const auto stats = astrolabe::dsp::compute_power_stats_mw(iq);
    CHECK(std::abs(stats.mean_mw - 4.0) < 1e-3);
    CHECK(std::abs(stats.peak_mw - 4.0) < 1e-3);

    // Test fused DC + scale SIMD kernel
    auto copy = iq;
    for (auto& s : copy) s += astrolabe::ComplexF(0.5f, -0.25f);
    astrolabe::dsp::apply_rx_linear_cal_inplace(copy, astrolabe::ComplexF(0.5f, -0.25f),
                                                0.5f, 0.0f, 0.0f, 0.5f);
    const auto stats2 = astrolabe::dsp::compute_power_stats_mw(copy);
    CHECK(std::abs(stats2.mean_mw - 1.0) < 1e-3);

    // Test default FFT backend on power-of-2 AND non-power-of-2 (Bluestein)
    auto fft = astrolabe::dsp::create_default_fft_backend();
    std::vector<astrolabe::ComplexF> spec(kN);
    std::vector<astrolabe::ComplexF> recon(kN);
    CHECK(fft->forward(iq, spec).has_value());
    CHECK(std::abs(spec[17]) > 2000.0f);
    CHECK(fft->inverse(spec, recon).has_value());
    CHECK(std::abs(recon[10] - iq[10]) < 1e-3f);

    // Non-power-of-2 (120 points)
    std::vector<astrolabe::ComplexF> np2(120, astrolabe::ComplexF(1.0f, 0.0f));
    std::vector<astrolabe::ComplexF> np2_out(120);
    CHECK(fft->forward(np2, np2_out).has_value());
    CHECK(std::abs(np2_out[0].real() - 120.0f) < 1e-2f);
}

void test_segmented_spectrum_planner() {
    // Case 1: 56 MHz B200 (40 MHz flat) measuring 80 MHz span -> splits into Left + Right 2 halves!
    auto p2 = astrolabe::dsp::SegmentedSpectrumStitcher::plan_segments(
        5.210e9, 80e6, 40e6, 61.44e6, 100e3);
    CHECK(p2.has_value());
    CHECK(p2->segments.size() == 2);
    CHECK(p2->segments[0].center_freq_hz < 5.210e9);
    CHECK(p2->segments[1].center_freq_hz > 5.210e9);

    // Case 2: 56 MHz B200 measuring full 240 MHz 3x-BW 80 MHz IEEE SEM -> 6 segments!
    auto p6 = astrolabe::dsp::SegmentedSpectrumStitcher::plan_segments(
        5.210e9, 240e6, 40e6, 61.44e6, 100e3);
    CHECK(p6.has_value());
    CHECK(p6->segments.size() == 6);

    // Case 3: 400 MHz X410 (320 MHz flat) measuring 960 MHz full 320 MHz Wi-Fi 7 SEM -> 3 segments!
    auto p3 = astrolabe::dsp::SegmentedSpectrumStitcher::plan_segments(
        6.265e9, 960e6, 320e6, 491.52e6, 100e3);
    CHECK(p3.has_value());
    CHECK(p3->segments.size() == 3);
}

void test_sqlite_calibration_store() {
    const auto tmp = std::filesystem::temp_directory_path() / "astrolabe_unit_cal.db";
    std::error_code ec;
    std::filesystem::remove(tmp, ec);

    astrolabe::SqliteCalibrationStore store(tmp.string());
    CHECK(store.initialize().has_value());

    auto v1 = store.save_and_activate("virtual_x410", "SN001", "model_v1", "kv_v1", "rx=5e9,30,1.5");
    CHECK(v1.has_value() && *v1 == 1);
    auto v2 = store.save_and_activate("virtual_x410", "SN001", "model_v1", "kv_v1", "rx=5e9,30,2.5");
    CHECK(v2.has_value() && *v2 == 2);

    auto active = store.load_active("virtual_x410", "SN001");
    CHECK(active.has_value() && active->has_value());
    CHECK((*active)->version == 2);

    auto rb = store.activate_version("virtual_x410", "SN001", 1);
    CHECK(rb.has_value() && rb->version == 1);

    CHECK(store.upsert_fixture_loss({"PORT1", "DEFAULT", 5.18e9, 1.75}).has_value());
    auto losses = store.load_fixture_losses("PORT1", "DEFAULT");
    CHECK(losses.has_value() && losses->size() == 1);
    CHECK(std::abs((*losses)[0].loss_db - 1.75) < 1e-6);

    std::filesystem::remove(tmp, ec);
}

void test_async_logger_daily_rotation() {
    namespace fs = std::filesystem;
    const auto log_dir = fs::temp_directory_path() / "astrolabe_unit_logs";
    std::error_code ec;
    fs::remove_all(log_dir, ec);

    // Deterministic fake clock jumping forward by 24 hours to verify strict 24h rotation!
    auto fake_now = std::chrono::sys_days{std::chrono::year{2026} / 11 / 28} +
                    std::chrono::hours(10);
    std::mutex clk_mu;
    astrolabe::AsyncLogger logger(
        log_dir.string(), std::chrono::hours(24), 1024, 14, [&]() {
            std::lock_guard<std::mutex> lock(clk_mu);
            return fake_now;
        });

    // Must be OFF by default and create zero files!
    CHECK(!logger.is_enabled());
    logger.log(astrolabe::LogLevel::Info, "TEST", "should not be written");
    CHECK(!fs::exists(log_dir));

    // Turn ON -> writes day 1 file
    CHECK(logger.set_enabled(true).has_value());
    logger.log(astrolabe::LogLevel::Info, "TEST", "day 1 line");
    logger.flush();
    const std::string file_day1 = logger.stats().active_file;
    CHECK(!file_day1.empty());
    CHECK(file_day1.find("2026-11-28") != std::string::npos);

    // Advance clock by 24 hours -> must automatically rotate to new day 2 file!
    {
        std::lock_guard<std::mutex> lock(clk_mu);
        fake_now += std::chrono::hours(24);
    }
    logger.log(astrolabe::LogLevel::Info, "TEST", "day 2 line after 24h");
    logger.flush();
    const auto st = logger.stats();
    CHECK(st.active_file != file_day1);
    CHECK(st.active_file.find("2026-11-29") != std::string::npos);
    CHECK(st.rotation_count >= 1);
    CHECK(st.written_count == 2);

    CHECK(logger.set_enabled(false).has_value());
    fs::remove_all(log_dir, ec);
}

void test_scpi_parser() {
    auto cmds = astrolabe::scpi::ScpiParser::parse_line(
        "VSA:FREQ 5.18e9; :VSA:REFL -5.0; :FETC:GPRF:POW?");
    CHECK(cmds.size() == 3);
    CHECK(astrolabe::scpi::ScpiParser::match_mnemonic(cmds[0].header_nodes[1], "FREQuency"));
    CHECK(cmds[2].is_query);

    const std::byte raw[4] = {std::byte{1}, std::byte{2}, std::byte{3}, std::byte{4}};
    const std::string blk = astrolabe::scpi::ScpiParser::format_binary_block(raw);
    CHECK(blk.size() == 7 && blk.rfind("#14", 0) == 0);
}

} // namespace

int main() {
    test_aligned_pool();
    test_spsc_queue();
    test_epoch_rcu_snapshot();
    test_simd_and_fft();
    test_segmented_spectrum_planner();
    test_sqlite_calibration_store();
    test_async_logger_daily_rotation();
    test_scpi_parser();

    if (g_failures == 0) {
        std::cout << "[PASS] All unit_core_dsp_cal tests passed! (SIMD="
                  << astrolabe::dsp::simd_backend_name() << ")\n";
        return 0;
    }
    std::cerr << "[FAIL] " << g_failures << " unit test check(s) failed.\n";
    return 1;
}
