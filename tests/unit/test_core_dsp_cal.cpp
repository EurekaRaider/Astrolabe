#include "../test_utils.hpp"

#include <astrolabe/cal/calibration_store.hpp>
#include <astrolabe/core/aligned_pool.hpp>
#include <astrolabe/core/async_logger.hpp>
#include <astrolabe/core/atomic_snapshot.hpp>
#include <astrolabe/core/spsc_queue.hpp>
#include <astrolabe/core/string_utils.hpp>
#include <astrolabe/core/thread_pool.hpp>
#include <astrolabe/dsp/fft.hpp>
#include <astrolabe/dsp/fir_filter.hpp>
#include <astrolabe/dsp/simd_ops.hpp>
#include <astrolabe/dsp/spectrum_stitcher.hpp>
#include <astrolabe/hal/linear_cal_codec.hpp>
#include <astrolabe/scpi/scpi_parser.hpp>

#include <atomic>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <iostream>
#include <limits>
#include <memory>
#include <numbers>
#include <stdexcept>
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
    // Odd element count (13) verifies 64-byte stride rounding across all slabs
    astrolabe::AlignedSlabPool<astrolabe::ComplexF> pool(2, 13);
    CHECK(pool.available() == 2);
    CHECK(pool.slab_capacity() == 13);
    {
        auto lease1 = pool.acquire();
        auto lease2 = pool.acquire();
        auto exhausted = pool.acquire();
        CHECK(static_cast<bool>(lease1));
        CHECK(static_cast<bool>(lease2));
        CHECK(!static_cast<bool>(exhausted));
        CHECK(reinterpret_cast<std::uintptr_t>(lease1.data()) % 64 == 0);
        CHECK(reinterpret_cast<std::uintptr_t>(lease2.data()) % 64 == 0);
        CHECK(lease1.span(5).size() == 5);
        CHECK(lease1.span(999).size() == 13);
        CHECK(pool.available() == 0);

        // Move-assign lease2 -> lease1 must return lease1's slab immediately
        lease1 = std::move(lease2);
        CHECK(pool.available() == 1);
    }
    CHECK(pool.available() == 2);
}

void test_spsc_queue() {
    // Edge checks: empty pop, full push, and move-only element support
    {
        astrolabe::SpscRingBuffer<std::unique_ptr<int>> mq(4);
        CHECK(mq.capacity() >= 4);
        CHECK(!mq.try_pop().has_value());
        std::size_t pushed = 0;
        while (mq.try_push(std::make_unique<int>(static_cast<int>(pushed + 10)))) {
            ++pushed;
        }
        CHECK(pushed == mq.capacity());
        CHECK(!mq.try_push(std::make_unique<int>(999)));
        for (std::size_t i = 0; i < pushed; ++i) {
            auto p = mq.try_pop();
            CHECK(p.has_value() && **p == static_cast<int>(i + 10));
        }
        CHECK(!mq.try_pop().has_value());
    }

    // ThreadPool: backlog drain + exception propagation without killing worker threads
    {
        astrolabe::ThreadPool tp(2);
        auto bad = tp.submit([]() -> int { throw std::runtime_error("boom"); });
        bool caught = false;
        try {
            (void)bad.get();
        } catch (const std::runtime_error&) {
            caught = true;
        }
        CHECK(caught);

        std::vector<std::future<int>> futs;
        for (int i = 0; i < 32; ++i) {
            futs.push_back(tp.submit([i]() { return i * i; }));
        }
        int acc = 0;
        for (int i = 0; i < 32; ++i) {
            acc += futs[static_cast<std::size_t>(i)].get();
        }
        CHECK(acc == (31 * 32 * 63) / 6);
    }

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
    // Deterministic pinned-reader deferred reclamation test
    {
        static std::atomic<int> live_objs{0};
        struct Tracked {
            int id{0};
            explicit Tracked(int v) : id(v) { live_objs.fetch_add(1, std::memory_order_relaxed); }
            ~Tracked() { live_objs.fetch_sub(1, std::memory_order_relaxed); }
        };
        live_objs.store(0);
        {
            astrolabe::AtomicSnapshot<Tracked> ts(std::make_unique<const Tracked>(1));
            auto pinned = ts.acquire();
            CHECK(pinned && pinned->id == 1);
            ts.publish(std::make_unique<const Tracked>(2));
            ts.publish(std::make_unique<const Tracked>(3));
            ts.try_reclaim();
            // Pinned reader holds epoch 1 -> v1 cannot be freed yet!
            CHECK(pinned->id == 1);
            CHECK(live_objs.load() >= 2);
            pinned.release();
            ts.try_reclaim();
            CHECK(ts.retired_count() == 0);
            CHECK(live_objs.load() == 1);
        }
        CHECK(live_objs.load() == 0);
    }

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
#if defined(ASTROLABE_HAS_FFTW3)
    CHECK(astrolabe::dsp::default_fft_backend_name() == "FFTW3-Single-SIMD");
    CHECK(fft->name() == "FFTW3-Single-SIMD");
#endif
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

    // Cross-check ALL compiled FFT backends (Native, vDSP, FFTW3) on power-of-2 (256) and prime (73)
    auto native_fft = astrolabe::dsp::create_fft_backend_by_name("native");
    CHECK(native_fft != nullptr);
    CHECK(!native_fft->forward({}, np2_out).has_value());
    for (const char* bname : {"vdsp", "fftw3"}) {
        auto cand = astrolabe::dsp::create_fft_backend_by_name(bname);
        if (!cand) continue;
        for (std::size_t len : {std::size_t{256}, std::size_t{73}}) {
            std::vector<astrolabe::ComplexF> x(len);
            for (std::size_t i = 0; i < len; ++i) {
                x[i] = astrolabe::ComplexF(std::cos(0.31f * static_cast<float>(i)),
                                           std::sin(0.17f * static_cast<float>(i)));
            }
            std::vector<astrolabe::ComplexF> y_nat(len), y_cand(len), inv_cand(len);
            CHECK(native_fft->forward(x, y_nat).has_value());
            CHECK(cand->forward(x, y_cand).has_value());
            CHECK(cand->inverse(y_cand, inv_cand).has_value());
            for (std::size_t i = 0; i < len; ++i) {
                CHECK(std::abs(y_nat[i] - y_cand[i]) < 2e-3f);
                CHECK(std::abs(inv_cand[i] - x[i]) < 2e-3f);
            }
        }
    }

    // Cross-check SIMD vs Scalar on odd/tail lengths and full off-diagonal IQ matrix
    for (std::size_t len : {std::size_t{0}, std::size_t{1}, std::size_t{3}, std::size_t{5},
                            std::size_t{7}, std::size_t{15}, std::size_t{1027}}) {
        std::vector<astrolabe::ComplexF> v_simd(len);
        std::vector<float> win(len);
        for (std::size_t i = 0; i < len; ++i) {
            v_simd[i] = astrolabe::ComplexF(
                0.7f * static_cast<float>(static_cast<int>(i % 11) - 5),
                -0.4f * static_cast<float>(static_cast<int>(i % 7) - 3));
            win[i] = 0.25f + 0.05f * static_cast<float>(i % 9);
        }
        auto v_scal = v_simd;
        const auto p_simd = astrolabe::dsp::compute_power_stats_mw(v_simd);
        const auto p_scal = astrolabe::dsp::compute_power_stats_mw_scalar(v_scal);
        CHECK(std::abs(p_simd.mean_mw - p_scal.mean_mw) < 1e-4);
        CHECK(std::abs(p_simd.peak_mw - p_scal.peak_mw) < 1e-4);

        std::vector<astrolabe::ComplexF> w_simd(len), w_scal(len);
        astrolabe::dsp::apply_real_window(v_simd, win, w_simd);
        astrolabe::dsp::apply_real_window_scalar(v_scal, win, w_scal);
        astrolabe::dsp::apply_rx_linear_cal_inplace(
            v_simd, astrolabe::ComplexF(0.12f, -0.09f), 1.03f, -0.15f, 0.22f, 0.97f);
        astrolabe::dsp::apply_rx_linear_cal_inplace_scalar(
            v_scal, astrolabe::ComplexF(0.12f, -0.09f), 1.03f, -0.15f, 0.22f, 0.97f);
        for (std::size_t i = 0; i < len; ++i) {
            CHECK(std::abs(w_simd[i] - w_scal[i]) < 1e-5f);
            CHECK(std::abs(v_simd[i] - v_scal[i]) < 1e-5f);
        }
    }

    // Verify RRC edge cases (alpha=0 sinc, 4*alpha*t == 1 singularity, sps=0 guard) & FIR
    const auto rrc0 = astrolabe::dsp::build_rrc_taps(4, 0.0, 6);
    const auto rrc_sing = astrolabe::dsp::build_rrc_taps(4, 0.25, 8);
    const auto rrc_guard = astrolabe::dsp::build_rrc_taps(0, 0.5, 0);
    CHECK(!rrc0.empty() && !rrc_sing.empty() && !rrc_guard.empty());
    for (float t : rrc0) CHECK(std::isfinite(t));
    for (float t : rrc_sing) CHECK(std::isfinite(t));

    // Verify 2D LinearIqCalState multi-gain/multi-channel interpolation & malformed blob error
    astrolabe::hal::LinearIqCalState cal_st;
    cal_st.tx_dc_offset = astrolabe::ComplexF(0.01f, -0.02f);
    cal_st.tx_iq_gain = 0.03;
    cal_st.tx_iq_phase = -0.015;
    astrolabe::CalibrationPoint p0{.type = astrolabe::CalEntryType::RxPower,
                                   .channel = 0,
                                   .freq_hz = 2.4e9,
                                   .gain_db = 20.0,
                                   .reference_value = -10.0,
                                   .measured_value = -11.0};
    astrolabe::CalibrationPoint p1{.type = astrolabe::CalEntryType::RxPower,
                                   .channel = 0,
                                   .freq_hz = 2.4e9,
                                   .gain_db = 40.0,
                                   .reference_value = -10.0,
                                   .measured_value = -13.0};
    astrolabe::CalibrationPoint p2{.type = astrolabe::CalEntryType::RxPower,
                                   .channel = 1,
                                   .freq_hz = 2.4e9,
                                   .gain_db = 20.0,
                                   .reference_value = -10.0,
                                   .measured_value = -15.0};
    (void)astrolabe::hal::apply_cal_point_to_state(cal_st, p0);
    (void)astrolabe::hal::apply_cal_point_to_state(cal_st, p1);
    (void)astrolabe::hal::apply_cal_point_to_state(cal_st, p2);
    const std::string blob = astrolabe::hal::serialize_linear_iq_cal_state(cal_st);
    const auto parsed_cal = astrolabe::hal::parse_linear_iq_cal_state(blob);
    CHECK(parsed_cal.has_value());
    CHECK(std::abs(astrolabe::hal::interpolate_cal_table_2d(parsed_cal->rx_table, 2.4e9, 30.0, 0) - 2.0) < 1e-6);
    CHECK(std::abs(astrolabe::hal::interpolate_cal_table_2d(parsed_cal->rx_table, 2.4e9, 20.0, 1) - 5.0) < 1e-6);
    CHECK(std::abs(parsed_cal->tx_iq_gain - 0.03) < 1e-6);
    CHECK(!astrolabe::hal::parse_linear_iq_cal_state("rx=corrupt_not_a_number\n").has_value());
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
    const auto tmp = astrolabe::test::unique_temp_path("astrolabe_unit_cal.db");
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

    // Batch replace + multi-fixture persistence
    std::vector<astrolabe::FixturePathLossPoint> jig_a_pts = {
        {"PORT1", "JIG_A", 2.4e9, 1.0},
        {"PORT1", "JIG_A", 5.0e9, 2.0},
        {"PORT1", "JIG_A", 6.0e9, 4.0},
    };
    CHECK(store.replace_fixture_losses("PORT1", "JIG_A", jig_a_pts).has_value());
    std::vector<astrolabe::FixturePathLossPoint> vsg_only_pts = {
        {"VSG1", "JIG_B", 5.0e9, 3.5},
    };
    CHECK(store.upsert_fixture_losses(vsg_only_pts).has_value());
    CHECK(store.set_active_fixture("JIG_A").has_value());
    auto af = store.get_active_fixture();
    CHECK(af.has_value() && *af == "JIG_A");
    auto fixtures = store.list_fixtures();
    CHECK(fixtures.has_value() && fixtures->size() == 3);

    // Verify directional lookup never cross-contaminates VSG-only into VSA
    auto jig_a_loaded = store.load_fixture_losses("", "JIG_A");
    CHECK(jig_a_loaded.has_value() && jig_a_loaded->size() == 3);
    CHECK(std::abs(astrolabe::interpolate_channel_fixture_loss_db(
                       *jig_a_loaded, 5.5e9, 0, astrolabe::RfDirection::Rx) -
                   3.0) < 1e-6);
    CHECK(std::abs(astrolabe::interpolate_channel_fixture_loss_db(
                       *jig_a_loaded, 5.5e9, 0, astrolabe::RfDirection::Tx) -
                   3.0) < 1e-6);

    auto jig_b_loaded = store.load_fixture_losses("", "JIG_B");
    CHECK(jig_b_loaded.has_value() && jig_b_loaded->size() == 1);
    CHECK(std::abs(astrolabe::interpolate_channel_fixture_loss_db(
                       *jig_b_loaded, 5.0e9, 0, astrolabe::RfDirection::Tx) -
                   3.5) < 1e-6);
    CHECK(std::abs(astrolabe::interpolate_channel_fixture_loss_db(
                       *jig_b_loaded, 5.0e9, 0, astrolabe::RfDirection::Rx) -
                   0.0) < 1e-6);

    std::filesystem::remove(tmp, ec);
}

void test_async_logger_daily_rotation() {
    namespace fs = std::filesystem;
    const auto log_dir = astrolabe::test::unique_temp_path("astrolabe_unit_logs");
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

    // Level filtering + retention pruning across 4 days (retention_days = 2)
    const auto prune_dir = astrolabe::test::unique_temp_path("astrolabe_unit_logs_prune");
    fs::remove_all(prune_dir, ec);
    auto p_now = std::chrono::sys_days{std::chrono::year{2026} / 11 / 20} + std::chrono::hours(8);
    astrolabe::AsyncLogger plog(prune_dir.string(), std::chrono::hours(24), 16, 2, [&]() {
        std::lock_guard<std::mutex> lock(clk_mu);
        return p_now;
    });
    plog.set_level(astrolabe::LogLevel::Warn);
    CHECK(plog.set_enabled(true).has_value());
    plog.log(astrolabe::LogLevel::Info, "TEST", "filtered info");
    plog.flush();
    CHECK(plog.stats().written_count == 0);

    for (int d = 0; d < 4; ++d) {
        plog.log(astrolabe::LogLevel::Error, "TEST", "day error");
        plog.flush();
        std::lock_guard<std::mutex> lock(clk_mu);
        p_now += std::chrono::hours(25);
    }
    CHECK(plog.stats().written_count == 4);
    std::size_t kept_files = 0;
    for (const auto& ent : fs::directory_iterator(prune_dir, ec)) {
        if (ent.is_regular_file()) ++kept_files;
    }
    CHECK(kept_files <= 3);
    CHECK(plog.set_enabled(false).has_value());
    fs::remove_all(prune_dir, ec);
}

void test_scpi_parser() {
    auto cmds = astrolabe::scpi::ScpiParser::parse_line(
        "VSA:FREQ 5.18e9; SRAT 20e6; :FETC:GPRF:POW? ; SYST:LOG:DIR 'a''b'");
    CHECK(cmds.size() == 4);
    CHECK(!cmds[0].has_leading_colon);
    CHECK(!cmds[1].has_leading_colon);
    CHECK(cmds[2].has_leading_colon);
    CHECK(cmds[2].is_query);
    CHECK(cmds[3].args.size() == 1 && cmds[3].args[0] == "a'b");

    const std::byte raw[4] = {std::byte{1}, std::byte{2}, std::byte{3}, std::byte{4}};
    const std::string blk = astrolabe::scpi::ScpiParser::format_binary_block(raw);
    CHECK(blk.size() == 7 && blk.rfind("#14", 0) == 0);
}

void test_ragged_2d_cal_table_bisection_and_incremental_ceiling() {
    using namespace astrolabe::hal;

    // 1. S1: Ragged 2D saturation table (2.4 GHz swept 30..60 dB @ +1.0 dB,
    //    5.8 GHz saturated early at 50 dB -> swept 30..50 dB @ +4.0 dB).
    //    Querying (5.8 GHz, 60 dB) MUST clamp to 5.8 GHz's own 50 dB ceiling (+4.0 dB)
    //    without bleeding 2.4 GHz's 60 dB row (+1.0 dB)!
    std::vector<CalPoint2D> ragged = {
        {2.4e9, 30.0, 1.0, 0}, {2.4e9, 40.0, 1.0, 0},
        {2.4e9, 50.0, 1.0, 0}, {2.4e9, 60.0, 1.0, 0},
        {5.8e9, 30.0, 4.0, 0}, {5.8e9, 40.0, 4.0, 0},
        {5.8e9, 50.0, 4.0, 0},
    };
    CHECK(std::abs(interpolate_cal_table_2d(ragged, 5.8e9, 60.0, 0) - 4.0) < 1e-9);
    CHECK(std::abs(interpolate_cal_table_2d(ragged, 2.4e9, 60.0, 0) - 1.0) < 1e-9);
    CHECK(std::abs(interpolate_cal_table_2d(ragged, 4.1e9, 55.0, 0) - 2.5) < 1e-9);
    const auto ragged_idx = IndexedCalTable2D::build(ragged);
    CHECK(std::abs(ragged_idx.interpolate(5.8e9, 60.0, 0) - 4.0) < 1e-9);
    CHECK(std::abs(ragged_idx.interpolate(2.4e9, 60.0, 0) - 1.0) < 1e-9);
    CHECK(std::abs(ragged_idx.interpolate(4.1e9, 55.0, 0) - 2.5) < 1e-9);

    // 2. S1: Steep DSA carry step (off(50.0)=+0.6, off(50.5)=-0.6 -> off'=-2.4 <= -1).
    //    Bisection solver must solve g* - base - off(g*) = 0 accurately without 2-cycle oscillation!
    std::vector<CalPoint2D> steep = {
        {5.18e9, 50.0, +0.6, 0},
        {5.18e9, 50.5, -0.6, 0},
    };
    constexpr double kBaseGain = 50.2;
    const double eff_off =
        resolve_calibrated_tx_gain_offset_db(steep, 5.18e9, kBaseGain, 0.0, 89.75, 0);
    const auto steep_idx = IndexedCalTable2D::build(steep);
    CHECK(std::abs(steep_idx.resolve_tx_gain_offset(5.18e9, kBaseGain, 0.0, 89.75, 0) -
                   eff_off) < 1e-9);
    const double g_star = kBaseGain + eff_off;
    const double residual = g_star - kBaseGain - interpolate_cal_table_2d(steep, 5.18e9, g_star, 0);
    CHECK(std::abs(residual) < 1e-4);

    // 3. S2: Incremental re-calibration above an old ceiling after lowering external SG power.
    std::vector<CalPoint2D> pts;
    std::vector<CalGainCeiling> ceilings;
    CHECK(!check_and_upsert_cal_gain_point(pts, ceilings, {5.18e9, 30.0, 2.0, 0}).gain_saturated);
    CHECK(!check_and_upsert_cal_gain_point(pts, ceilings, {5.18e9, 40.0, 2.0, 0}).gain_saturated);
    // Compressed 50 dB point (offset jumps +2.0 -> +7.0 dB = 5 dB compression / 50% slope loss) sets ceiling=40
    const auto sat = check_and_upsert_cal_gain_point(pts, ceilings, {5.18e9, 50.0, 7.0, 0});
    CHECK(sat.gain_saturated && sat.max_linear_gain_db.has_value() &&
          std::abs(*sat.max_linear_gain_db - 40.0) < 1e-9);
    CHECK(lookup_linear_max_gain_db(ceilings, 5.18e9, 0).has_value());
    const auto ceil_idx = IndexedGainCeilingTable::build(ceilings);
    CHECK(ceil_idx.lookup(5.18e9, 0).has_value() &&
          std::abs(*ceil_idx.lookup(5.18e9, 0) - 40.0) < 1e-9);

    // Operator lowers external SG power -> 50 dB & 60 dB now measure linear (+2.1, +2.2 dB)!
    const auto inc50 = check_and_upsert_cal_gain_point(pts, ceilings, {5.18e9, 50.0, 2.1, 0});
    const auto inc60 = check_and_upsert_cal_gain_point(pts, ceilings, {5.18e9, 60.0, 2.2, 0});
    CHECK(!inc50.gain_saturated && !inc60.gain_saturated);
    CHECK(!lookup_linear_max_gain_db(ceilings, 5.18e9, 0).has_value());
    CHECK(pts.size() == 4);
}

void test_phase1_core_dsp_edge_cases() {
    // 1. SPSC full-queue retry must NOT move from caller's item on failure.
    {
        astrolabe::SpscRingBuffer<std::string> q(2);
        std::size_t pushed = 0;
        while (q.try_push(std::string("fill_" + std::to_string(pushed)))) {
            ++pushed;
            if (pushed > 16) break;
        }
        CHECK(pushed >= 1);
        std::string overflow = "must_survive_full_push";
        CHECK(!q.try_push(std::move(overflow)));
        CHECK(overflow == "must_survive_full_push");
        auto popped = q.try_pop();
        CHECK(popped.has_value() && *popped == "fill_0");
        CHECK(q.try_push(std::move(overflow)));
        std::string last;
        while (auto p = q.try_pop()) last = std::move(*p);
        CHECK(last == "must_survive_full_push");
    }

    // 2. AtomicSnapshot must support >128 simultaneous/nested ReadGuards without livelock.
    {
        astrolabe::AtomicSnapshot<int> snap(std::make_unique<const int>(1));
        std::vector<astrolabe::AtomicSnapshot<int>::ReadGuard> guards;
        guards.reserve(160);
        for (int i = 0; i < 160; ++i) {
            guards.push_back(snap.acquire());
            CHECK(guards.back().get() && *guards.back() == 1);
        }
        snap.publish(std::make_unique<const int>(2));
        auto g2 = snap.acquire();
        CHECK(*g2 == 2);
        guards.clear();
        snap.publish(std::make_unique<const int>(3));
        CHECK(snap.retired_count() <= 1);
    }

    // 3. parse_int rejects double sign "+-5", and asymmetric FIR computes true convolution.
    CHECK(!astrolabe::parse_int("+-5").has_value());
    CHECK(!astrolabe::parse_int("-+5").has_value());
    {
        // Impulse at index 2 convolved with h = [1, 2, 3] (half = 1):
        // y[1]=1, y[2]=2, y[3]=3 (whereas correlation would give y[1]=3, y[3]=1).
        std::vector<astrolabe::ComplexF> impulse(5, {0.0f, 0.0f});
        impulse[2] = {1.0f, 0.0f};
        std::vector<float> h = {1.0f, 2.0f, 3.0f};
        auto y = astrolabe::dsp::convolve_same_real_fir(impulse, h);
        CHECK(y.size() == 5);
        CHECK(std::abs(y[1].real() - 1.0f) < 1e-6f);
        CHECK(std::abs(y[2].real() - 2.0f) < 1e-6f);
        CHECK(std::abs(y[3].real() - 3.0f) < 1e-6f);
    }

    // 4. Spectrum stitcher rejects NaN / non-positive bin spacing and NaN IQ/PSD bins cleanly.
    {
        astrolabe::dsp::SpectrumSegmentPlan bad_plan;
        bad_plan.bin_spacing_hz = 0.0;
        bad_plan.total_span_hz = 10e6;
        bad_plan.segments.push_back({});
        std::vector<astrolabe::dsp::SegmentPsd> segs(1);
        CHECK(!astrolabe::dsp::SegmentedSpectrumStitcher::stitch(bad_plan, segs).has_value());

        auto fft = astrolabe::dsp::create_default_fft_backend();
        std::vector<astrolabe::ComplexF> nan_iq(64, {0.1f, 0.0f});
        nan_iq[10] = {std::numeric_limits<float>::quiet_NaN(), 0.0f};
        CHECK(!astrolabe::dsp::SegmentedSpectrumStitcher::compute_segment_psd_dbm(
                   nan_iq, 5.18e9, 20e6, 64, *fft)
                   .has_value());

        auto plan = astrolabe::dsp::SegmentedSpectrumStitcher::plan_segments(
            5.18e9, 20e6, 20e6, 40e6, 200e3);
        CHECK(plan.has_value());
        if (plan) {
            std::vector<astrolabe::dsp::SegmentPsd> nan_segs(plan->segments.size());
            for (std::size_t i = 0; i < plan->segments.size(); ++i) {
                nan_segs[i].center_freq_hz = plan->segments[i].center_freq_hz;
                nan_segs[i].sample_rate_hz = plan->segments[i].sample_rate_hz;
                nan_segs[i].bin_spacing_hz = plan->bin_spacing_hz;
                nan_segs[i].power_dbm.assign(plan->fft_size, -50.0f);
                nan_segs[i].power_dbm[plan->fft_size / 2] =
                    std::numeric_limits<float>::quiet_NaN();
            }
            CHECK(!astrolabe::dsp::SegmentedSpectrumStitcher::stitch(*plan, nan_segs).has_value());
        }
    }

    // 5. parse_u64 accepts leading '+' and rejects "+-"; SQLite rejects bad fixture points/mismatches.
    {
        auto u_ok = astrolabe::parse_u64("+42");
        CHECK(u_ok.has_value() && *u_ok == 42u);
        CHECK(!astrolabe::parse_u64("+-42").has_value());

        const auto db_path = astrolabe::test::unique_temp_path("astrolabe_cal_valid.db");
        std::error_code ec;
        std::filesystem::remove(db_path, ec);
        astrolabe::SqliteCalibrationStore store(db_path.string());
        CHECK(store.initialize().has_value());
        CHECK(!store.upsert_fixture_loss(
                   {"DEFAULT", "PORT1", -1.0, 1.0}).has_value());
        CHECK(!store.upsert_fixture_loss(
                   {"DEFAULT", "PORT1", 2.4e9, std::numeric_limits<double>::quiet_NaN()})
                   .has_value());
        const std::vector<astrolabe::FixturePathLossPoint> mismatch = {
            {"DEFAULT", "PORT2", 2.4e9, 1.0}};
        CHECK(!store.replace_fixture_losses("DEFAULT", "PORT1", mismatch).has_value());
        std::filesystem::remove(db_path, ec);
    }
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
    test_ragged_2d_cal_table_bisection_and_incremental_ceiling();
    test_phase1_core_dsp_edge_cases();

    if (g_failures == 0) {
        std::cout << "[PASS] All unit_core_dsp_cal tests passed! (SIMD="
                  << astrolabe::dsp::simd_backend_name() << ")\n";
        return 0;
    }
    std::cerr << "[FAIL] " << g_failures << " unit test check(s) failed.\n";
    return 1;
}
