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
#include <astrolabe/dsp/rational_resampler.hpp>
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

TEST(CoreDspCalTest, AlignedSlabPool) {
    // Odd element count (13) verifies 64-byte stride rounding across all slabs
    astrolabe::AlignedSlabPool<astrolabe::ComplexF> pool(2, 13);
    EXPECT_EQ(pool.available(), 2u);
    EXPECT_EQ(pool.slab_capacity(), 13u);
    {
        auto lease1 = pool.acquire();
        auto lease2 = pool.acquire();
        auto exhausted = pool.acquire();
        EXPECT_TRUE(static_cast<bool>(lease1));
        EXPECT_TRUE(static_cast<bool>(lease2));
        EXPECT_FALSE(static_cast<bool>(exhausted));
        EXPECT_EQ(reinterpret_cast<std::uintptr_t>(lease1.data()) % 64u, 0u);
        EXPECT_EQ(reinterpret_cast<std::uintptr_t>(lease2.data()) % 64u, 0u);
        EXPECT_EQ(lease1.span(5).size(), 5u);
        EXPECT_EQ(lease1.span(999).size(), 13u);
        EXPECT_EQ(pool.available(), 0u);

        // Move-assign lease2 -> lease1 must return lease1's slab immediately
        lease1 = std::move(lease2);
        EXPECT_EQ(pool.available(), 1u);
    }
    EXPECT_EQ(pool.available(), 2u);
}

TEST(CoreDspCalTest, SpscQueueAndThreadPool) {
    // Edge checks: empty pop, full push, and move-only element support
    {
        astrolabe::SpscRingBuffer<std::unique_ptr<int>> mq(4);
        EXPECT_GE(mq.capacity(), 4u);
        EXPECT_FALSE(mq.try_pop().has_value());
        std::size_t pushed = 0;
        while (mq.try_push(std::make_unique<int>(static_cast<int>(pushed + 10)))) {
            ++pushed;
        }
        EXPECT_EQ(pushed, mq.capacity());
        EXPECT_FALSE(mq.try_push(std::make_unique<int>(999)));
        for (std::size_t i = 0; i < pushed; ++i) {
            auto p = mq.try_pop();
            ASSERT_TRUE(p.has_value());
            EXPECT_EQ(**p, static_cast<int>(i + 10));
        }
        EXPECT_FALSE(mq.try_pop().has_value());
    }

    // ThreadPool: backlog drain + exception propagation without killing worker threads
    {
        astrolabe::ThreadPool tp(2);
        auto bad = tp.submit([]() -> int { throw std::runtime_error("boom"); });
        EXPECT_THROW((void)bad.get(), std::runtime_error);

        std::vector<std::future<int>> futs;
        for (int i = 0; i < 32; ++i) {
            futs.push_back(tp.submit([i]() { return i * i; }));
        }
        int acc = 0;
        for (int i = 0; i < 32; ++i) {
            acc += futs[static_cast<std::size_t>(i)].get();
        }
        EXPECT_EQ(acc, (31 * 32 * 63) / 6);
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
    EXPECT_EQ(sum, static_cast<std::int64_t>(kCount) * (kCount + 1) / 2);
}

TEST(CoreDspCalTest, EpochRcuSnapshot) {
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
            ASSERT_TRUE(static_cast<bool>(pinned));
            EXPECT_EQ(pinned->id, 1);
            ts.publish(std::make_unique<const Tracked>(2));
            ts.publish(std::make_unique<const Tracked>(3));
            ts.try_reclaim();
            // Pinned reader holds epoch 1 -> v1 cannot be freed yet!
            EXPECT_EQ(pinned->id, 1);
            EXPECT_GE(live_objs.load(), 2);
            pinned.release();
            ts.try_reclaim();
            EXPECT_EQ(ts.retired_count(), 0u);
            EXPECT_EQ(live_objs.load(), 1);
        }
        EXPECT_EQ(live_objs.load(), 0);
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

    EXPECT_TRUE(monotonic_ok.load());
    auto final_g = snap.acquire();
    ASSERT_TRUE(static_cast<bool>(final_g));
    EXPECT_EQ(final_g->version, 300u);
    EXPECT_EQ(snap.retired_count(), 0u);
}

TEST(CoreDspCalTest, SimdAndFftBackends) {
    constexpr std::size_t kN = 1024;
    std::vector<astrolabe::ComplexF> iq(kN);
    // Tone with amplitude 2.0 -> mean power = 4.0 mW
    for (std::size_t i = 0; i < kN; ++i) {
        const double ph = 2.0 * std::numbers::pi * 17.0 * static_cast<double>(i) / kN;
        iq[i] = astrolabe::ComplexF(static_cast<float>(2.0 * std::cos(ph)),
                                    static_cast<float>(2.0 * std::sin(ph)));
    }

    const auto stats = astrolabe::dsp::compute_power_stats_mw(iq);
    EXPECT_NEAR(stats.mean_mw, 4.0, 1e-3);
    EXPECT_NEAR(stats.peak_mw, 4.0, 1e-3);

    // Test fused DC + scale SIMD kernel
    auto copy = iq;
    for (auto& s : copy) s += astrolabe::ComplexF(0.5f, -0.25f);
    astrolabe::dsp::apply_rx_linear_cal_inplace(copy, astrolabe::ComplexF(0.5f, -0.25f),
                                                0.5f, 0.0f, 0.0f, 0.5f);
    const auto stats2 = astrolabe::dsp::compute_power_stats_mw(copy);
    EXPECT_NEAR(stats2.mean_mw, 1.0, 1e-3);

    // Test default FFT backend on power-of-2 AND non-power-of-2 (Bluestein)
    auto fft = astrolabe::dsp::create_default_fft_backend();
#if defined(ASTROLABE_HAS_FFTW3)
    EXPECT_EQ(astrolabe::dsp::default_fft_backend_name(), "FFTW3-Single-SIMD");
    EXPECT_EQ(fft->name(), "FFTW3-Single-SIMD");
#endif
    std::vector<astrolabe::ComplexF> spec(kN);
    std::vector<astrolabe::ComplexF> recon(kN);
    ASSERT_TRUE(fft->forward(iq, spec).has_value());
    EXPECT_GT(std::abs(spec[17]), 2000.0f);
    ASSERT_TRUE(fft->inverse(spec, recon).has_value());
    EXPECT_LT(std::abs(recon[10] - iq[10]), 1e-3f);

    // Non-power-of-2 (120 points)
    std::vector<astrolabe::ComplexF> np2(120, astrolabe::ComplexF(1.0f, 0.0f));
    std::vector<astrolabe::ComplexF> np2_out(120);
    ASSERT_TRUE(fft->forward(np2, np2_out).has_value());
    EXPECT_NEAR(np2_out[0].real(), 120.0f, 1e-2f);

    // Cross-check ALL compiled FFT backends (Native, vDSP, FFTW3) on power-of-2 (256) and prime (73)
    auto native_fft = astrolabe::dsp::create_fft_backend_by_name("native");
    ASSERT_NE(native_fft, nullptr);
    EXPECT_FALSE(native_fft->forward({}, np2_out).has_value());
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
            ASSERT_TRUE(native_fft->forward(x, y_nat).has_value());
            ASSERT_TRUE(cand->forward(x, y_cand).has_value());
            ASSERT_TRUE(cand->inverse(y_cand, inv_cand).has_value());
            for (std::size_t i = 0; i < len; ++i) {
                EXPECT_LT(std::abs(y_nat[i] - y_cand[i]), 2e-3f);
                EXPECT_LT(std::abs(inv_cand[i] - x[i]), 2e-3f);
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
        EXPECT_NEAR(p_simd.mean_mw, p_scal.mean_mw, 1e-4);
        EXPECT_NEAR(p_simd.peak_mw, p_scal.peak_mw, 1e-4);

        std::vector<astrolabe::ComplexF> w_simd(len), w_scal(len);
        astrolabe::dsp::apply_real_window(v_simd, win, w_simd);
        astrolabe::dsp::apply_real_window_scalar(v_scal, win, w_scal);
        astrolabe::dsp::apply_rx_linear_cal_inplace(
            v_simd, astrolabe::ComplexF(0.12f, -0.09f), 1.03f, -0.15f, 0.22f, 0.97f);
        astrolabe::dsp::apply_rx_linear_cal_inplace_scalar(
            v_scal, astrolabe::ComplexF(0.12f, -0.09f), 1.03f, -0.15f, 0.22f, 0.97f);
        for (std::size_t i = 0; i < len; ++i) {
            EXPECT_LT(std::abs(w_simd[i] - w_scal[i]), 1e-5f);
            EXPECT_LT(std::abs(v_simd[i] - v_scal[i]), 1e-5f);
        }
    }

    // Verify RRC edge cases (alpha=0 sinc, 4*alpha*t == 1 singularity, sps=0 guard) & FIR
    const auto rrc0 = astrolabe::dsp::build_rrc_taps(4, 0.0, 6);
    const auto rrc_sing = astrolabe::dsp::build_rrc_taps(4, 0.25, 8);
    const auto rrc_guard = astrolabe::dsp::build_rrc_taps(0, 0.5, 0);
    EXPECT_TRUE(!rrc0.empty() && !rrc_sing.empty() && !rrc_guard.empty());
    for (float t : rrc0) EXPECT_TRUE(std::isfinite(t));
    for (float t : rrc_sing) EXPECT_TRUE(std::isfinite(t));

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
    ASSERT_TRUE(parsed_cal.has_value());
    EXPECT_NEAR(astrolabe::hal::interpolate_cal_table_2d(parsed_cal->rx_table, 2.4e9, 30.0, 0), 2.0, 1e-6);
    EXPECT_NEAR(astrolabe::hal::interpolate_cal_table_2d(parsed_cal->rx_table, 2.4e9, 20.0, 1), 5.0, 1e-6);
    EXPECT_NEAR(parsed_cal->tx_iq_gain, 0.03, 1e-6);
    EXPECT_FALSE(astrolabe::hal::parse_linear_iq_cal_state("rx=corrupt_not_a_number\n").has_value());
}

TEST(CoreDspCalTest, SegmentedSpectrumPlanner) {
    // Case 1: 56 MHz B200 (40 MHz flat) measuring 80 MHz span -> splits into Left + Right 2 halves!
    auto p2 = astrolabe::dsp::SegmentedSpectrumStitcher::plan_segments(
        5.210e9, 80e6, 40e6, 61.44e6, 100e3);
    ASSERT_TRUE(p2.has_value());
    ASSERT_EQ(p2->segments.size(), 2u);
    EXPECT_LT(p2->segments[0].center_freq_hz, 5.210e9);
    EXPECT_GT(p2->segments[1].center_freq_hz, 5.210e9);

    // Case 2: 56 MHz B200 measuring full 240 MHz 3x-BW 80 MHz IEEE SEM -> 6 segments!
    auto p6 = astrolabe::dsp::SegmentedSpectrumStitcher::plan_segments(
        5.210e9, 240e6, 40e6, 61.44e6, 100e3);
    ASSERT_TRUE(p6.has_value());
    EXPECT_EQ(p6->segments.size(), 6u);

    // Case 3: 400 MHz X410 (320 MHz flat) measuring 960 MHz full 320 MHz Wi-Fi 7 SEM -> 3 segments!
    auto p3 = astrolabe::dsp::SegmentedSpectrumStitcher::plan_segments(
        6.265e9, 960e6, 320e6, 491.52e6, 100e3);
    ASSERT_TRUE(p3.has_value());
    EXPECT_EQ(p3->segments.size(), 3u);
}

TEST(CoreDspCalTest, SqliteCalibrationStore) {
    const auto tmp = astrolabe::test::unique_temp_path("astrolabe_unit_cal.db");
    std::error_code ec;
    std::filesystem::remove(tmp, ec);

    astrolabe::SqliteCalibrationStore store(tmp.string());
    ASSERT_TRUE(store.initialize().has_value());

    auto v1 = store.save_and_activate("virtual_x410", "SN001", "model_v1", "kv_v1", "rx=5e9,30,1.5");
    ASSERT_TRUE(v1.has_value());
    EXPECT_EQ(*v1, 1u);
    auto v2 = store.save_and_activate("virtual_x410", "SN001", "model_v1", "kv_v1", "rx=5e9,30,2.5");
    ASSERT_TRUE(v2.has_value());
    EXPECT_EQ(*v2, 2u);

    auto active = store.load_active("virtual_x410", "SN001");
    ASSERT_TRUE(active.has_value() && active->has_value());
    EXPECT_EQ((*active)->version, 2u);

    auto rb = store.activate_version("virtual_x410", "SN001", 1);
    ASSERT_TRUE(rb.has_value());
    EXPECT_EQ(rb->version, 1u);

    ASSERT_TRUE(store.upsert_fixture_loss({"PORT1", "DEFAULT", 5.18e9, 1.75}).has_value());
    auto losses = store.load_fixture_losses("PORT1", "DEFAULT");
    ASSERT_TRUE(losses.has_value());
    ASSERT_EQ(losses->size(), 1u);
    EXPECT_NEAR((*losses)[0].loss_db, 1.75, 1e-6);

    // Batch replace + multi-fixture persistence
    std::vector<astrolabe::FixturePathLossPoint> jig_a_pts = {
        {"PORT1", "JIG_A", 2.4e9, 1.0},
        {"PORT1", "JIG_A", 5.0e9, 2.0},
        {"PORT1", "JIG_A", 6.0e9, 4.0},
    };
    ASSERT_TRUE(store.replace_fixture_losses("PORT1", "JIG_A", jig_a_pts).has_value());
    std::vector<astrolabe::FixturePathLossPoint> vsg_only_pts = {
        {"VSG1", "JIG_B", 5.0e9, 3.5},
    };
    ASSERT_TRUE(store.upsert_fixture_losses(vsg_only_pts).has_value());
    ASSERT_TRUE(store.set_active_fixture("JIG_A").has_value());
    auto af = store.get_active_fixture();
    ASSERT_TRUE(af.has_value());
    EXPECT_EQ(*af, "JIG_A");
    auto fixtures = store.list_fixtures();
    ASSERT_TRUE(fixtures.has_value());
    EXPECT_EQ(fixtures->size(), 3u);

    // Verify directional lookup never cross-contaminates VSG-only into VSA
    auto jig_a_loaded = store.load_fixture_losses("", "JIG_A");
    ASSERT_TRUE(jig_a_loaded.has_value());
    EXPECT_EQ(jig_a_loaded->size(), 3u);
    EXPECT_NEAR(astrolabe::interpolate_channel_fixture_loss_db(
                    *jig_a_loaded, 5.5e9, 0, astrolabe::RfDirection::Rx),
                3.0, 1e-6);
    EXPECT_NEAR(astrolabe::interpolate_channel_fixture_loss_db(
                    *jig_a_loaded, 5.5e9, 0, astrolabe::RfDirection::Tx),
                3.0, 1e-6);

    auto jig_b_loaded = store.load_fixture_losses("", "JIG_B");
    ASSERT_TRUE(jig_b_loaded.has_value());
    EXPECT_EQ(jig_b_loaded->size(), 1u);
    EXPECT_NEAR(astrolabe::interpolate_channel_fixture_loss_db(
                    *jig_b_loaded, 5.0e9, 0, astrolabe::RfDirection::Tx),
                3.5, 1e-6);
    EXPECT_NEAR(astrolabe::interpolate_channel_fixture_loss_db(
                    *jig_b_loaded, 5.0e9, 0, astrolabe::RfDirection::Rx),
                0.0, 1e-6);

    std::filesystem::remove(tmp, ec);
}

TEST(CoreDspCalTest, AsyncLoggerDailyRotationAndRetention) {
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
    EXPECT_FALSE(logger.is_enabled());
    logger.log(astrolabe::LogLevel::Info, "TEST", "should not be written");
    EXPECT_FALSE(fs::exists(log_dir));

    // Turn ON -> writes day 1 file
    ASSERT_TRUE(logger.set_enabled(true).has_value());
    logger.log(astrolabe::LogLevel::Info, "TEST", "day 1 line");
    logger.flush();
    const std::string file_day1 = logger.stats().active_file;
    EXPECT_FALSE(file_day1.empty());
    EXPECT_NE(file_day1.find("2026-11-28"), std::string::npos);

    // Advance clock by 24 hours -> must automatically rotate to new day 2 file!
    {
        std::lock_guard<std::mutex> lock(clk_mu);
        fake_now += std::chrono::hours(24);
    }
    logger.log(astrolabe::LogLevel::Info, "TEST", "day 2 line after 24h");
    logger.flush();
    const auto st = logger.stats();
    EXPECT_NE(st.active_file, file_day1);
    EXPECT_NE(st.active_file.find("2026-11-29"), std::string::npos);
    EXPECT_GE(st.rotation_count, 1u);
    EXPECT_EQ(st.written_count, 2u);

    EXPECT_TRUE(logger.set_enabled(false).has_value());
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
    ASSERT_TRUE(plog.set_enabled(true).has_value());
    plog.log(astrolabe::LogLevel::Info, "TEST", "filtered info");
    plog.flush();
    EXPECT_EQ(plog.stats().written_count, 0u);

    for (int d = 0; d < 4; ++d) {
        plog.log(astrolabe::LogLevel::Error, "TEST", "day error");
        plog.flush();
        std::lock_guard<std::mutex> lock(clk_mu);
        p_now += std::chrono::hours(25);
    }
    EXPECT_EQ(plog.stats().written_count, 4u);
    std::size_t kept_files = 0;
    for (const auto& ent : fs::directory_iterator(prune_dir, ec)) {
        if (ent.is_regular_file()) ++kept_files;
    }
    EXPECT_LE(kept_files, 3u);
    EXPECT_TRUE(plog.set_enabled(false).has_value());
    fs::remove_all(prune_dir, ec);
}

TEST(CoreDspCalTest, ScpiParserBasics) {
    auto cmds = astrolabe::scpi::ScpiParser::parse_line(
        "VSA:FREQ 5.18e9; SRAT 20e6; :FETC:GPRF:POW? ; SYST:LOG:DIR 'a''b'");
    ASSERT_EQ(cmds.size(), 4u);
    EXPECT_FALSE(cmds[0].has_leading_colon);
    EXPECT_FALSE(cmds[1].has_leading_colon);
    EXPECT_TRUE(cmds[2].has_leading_colon);
    EXPECT_TRUE(cmds[2].is_query);
    ASSERT_EQ(cmds[3].args.size(), 1u);
    EXPECT_EQ(cmds[3].args[0], "a'b");

    const std::byte raw[4] = {std::byte{1}, std::byte{2}, std::byte{3}, std::byte{4}};
    const std::string blk = astrolabe::scpi::ScpiParser::format_binary_block(raw);
    EXPECT_EQ(blk.size(), 7u);
    EXPECT_EQ(blk.rfind("#14", 0), 0u);
}

TEST(CoreDspCalTest, Ragged2dCalTableBisectionAndIncrementalCeiling) {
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
    EXPECT_NEAR(interpolate_cal_table_2d(ragged, 5.8e9, 60.0, 0), 4.0, 1e-9);
    EXPECT_NEAR(interpolate_cal_table_2d(ragged, 2.4e9, 60.0, 0), 1.0, 1e-9);
    EXPECT_NEAR(interpolate_cal_table_2d(ragged, 4.1e9, 55.0, 0), 2.5, 1e-9);
    const auto ragged_idx = IndexedCalTable2D::build(ragged);
    EXPECT_NEAR(ragged_idx.interpolate(5.8e9, 60.0, 0), 4.0, 1e-9);
    EXPECT_NEAR(ragged_idx.interpolate(2.4e9, 60.0, 0), 1.0, 1e-9);
    EXPECT_NEAR(ragged_idx.interpolate(4.1e9, 55.0, 0), 2.5, 1e-9);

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
    EXPECT_NEAR(steep_idx.resolve_tx_gain_offset(5.18e9, kBaseGain, 0.0, 89.75, 0), eff_off, 1e-9);
    const double g_star = kBaseGain + eff_off;
    const double residual = g_star - kBaseGain - interpolate_cal_table_2d(steep, 5.18e9, g_star, 0);
    EXPECT_LT(std::abs(residual), 1e-4);

    // 3. S2: Incremental re-calibration above an old ceiling after lowering external SG power.
    std::vector<CalPoint2D> pts;
    std::vector<CalGainCeiling> ceilings;
    EXPECT_FALSE(check_and_upsert_cal_gain_point(pts, ceilings, {5.18e9, 30.0, 2.0, 0}).gain_saturated);
    EXPECT_FALSE(check_and_upsert_cal_gain_point(pts, ceilings, {5.18e9, 40.0, 2.0, 0}).gain_saturated);
    // Compressed 50 dB point (offset jumps +2.0 -> +7.0 dB = 5 dB compression / 50% slope loss) sets ceiling=40
    const auto sat = check_and_upsert_cal_gain_point(pts, ceilings, {5.18e9, 50.0, 7.0, 0});
    ASSERT_TRUE(sat.gain_saturated && sat.max_linear_gain_db.has_value());
    EXPECT_NEAR(*sat.max_linear_gain_db, 40.0, 1e-9);
    EXPECT_TRUE(lookup_linear_max_gain_db(ceilings, 5.18e9, 0).has_value());
    const auto ceil_idx = IndexedGainCeilingTable::build(ceilings);
    ASSERT_TRUE(ceil_idx.lookup(5.18e9, 0).has_value());
    EXPECT_NEAR(*ceil_idx.lookup(5.18e9, 0), 40.0, 1e-9);

    // Operator lowers external SG power -> 50 dB & 60 dB now measure linear (+2.1, +2.2 dB)!
    const auto inc50 = check_and_upsert_cal_gain_point(pts, ceilings, {5.18e9, 50.0, 2.1, 0});
    const auto inc60 = check_and_upsert_cal_gain_point(pts, ceilings, {5.18e9, 60.0, 2.2, 0});
    EXPECT_TRUE(!inc50.gain_saturated && !inc60.gain_saturated);
    EXPECT_FALSE(lookup_linear_max_gain_db(ceilings, 5.18e9, 0).has_value());
    EXPECT_EQ(pts.size(), 4u);
}

TEST(CoreDspCalTest, Phase1CoreDspEdgeCases) {
    // 1. SPSC full-queue retry must NOT move from caller's item on failure.
    {
        astrolabe::SpscRingBuffer<std::string> q(2);
        std::size_t pushed = 0;
        while (q.try_push(std::string("fill_" + std::to_string(pushed)))) {
            ++pushed;
            if (pushed > 16) break;
        }
        EXPECT_GE(pushed, 1u);
        std::string overflow = "must_survive_full_push";
        EXPECT_FALSE(q.try_push(std::move(overflow)));
        EXPECT_EQ(overflow, "must_survive_full_push");
        auto popped = q.try_pop();
        ASSERT_TRUE(popped.has_value());
        EXPECT_EQ(*popped, "fill_0");
        EXPECT_TRUE(q.try_push(std::move(overflow)));
        std::string last;
        while (auto p = q.try_pop()) last = std::move(*p);
        EXPECT_EQ(last, "must_survive_full_push");
    }

    // 2. AtomicSnapshot must support >128 simultaneous/nested ReadGuards without livelock.
    {
        astrolabe::AtomicSnapshot<int> snap(std::make_unique<const int>(1));
        std::vector<astrolabe::AtomicSnapshot<int>::ReadGuard> guards;
        guards.reserve(160);
        for (int i = 0; i < 160; ++i) {
            guards.push_back(snap.acquire());
            ASSERT_NE(guards.back().get(), nullptr);
            EXPECT_EQ(*guards.back(), 1);
        }
        snap.publish(std::make_unique<const int>(2));
        auto g2 = snap.acquire();
        EXPECT_EQ(*g2, 2);
        guards.clear();
        snap.publish(std::make_unique<const int>(3));
        EXPECT_LE(snap.retired_count(), 1u);
    }

    // 3. parse_int rejects double sign "+-5", and asymmetric FIR computes true convolution.
    EXPECT_FALSE(astrolabe::parse_int("+-5").has_value());
    EXPECT_FALSE(astrolabe::parse_int("-+5").has_value());
    {
        // Impulse at index 2 convolved with h = [1, 2, 3] (half = 1):
        // y[1]=1, y[2]=2, y[3]=3 (whereas correlation would give y[1]=3, y[3]=1).
        std::vector<astrolabe::ComplexF> impulse(5, {0.0f, 0.0f});
        impulse[2] = {1.0f, 0.0f};
        std::vector<float> h = {1.0f, 2.0f, 3.0f};
        auto y = astrolabe::dsp::convolve_same_real_fir(impulse, h);
        ASSERT_EQ(y.size(), 5u);
        EXPECT_NEAR(y[1].real(), 1.0f, 1e-6f);
        EXPECT_NEAR(y[2].real(), 2.0f, 1e-6f);
        EXPECT_NEAR(y[3].real(), 3.0f, 1e-6f);
    }

    // 4. Spectrum stitcher rejects NaN / non-positive bin spacing and NaN IQ/PSD bins cleanly.
    {
        astrolabe::dsp::SpectrumSegmentPlan bad_plan;
        bad_plan.bin_spacing_hz = 0.0;
        bad_plan.total_span_hz = 10e6;
        bad_plan.segments.push_back({});
        std::vector<astrolabe::dsp::SegmentPsd> segs(1);
        EXPECT_FALSE(astrolabe::dsp::SegmentedSpectrumStitcher::stitch(bad_plan, segs).has_value());

        auto fft = astrolabe::dsp::create_default_fft_backend();
        std::vector<astrolabe::ComplexF> nan_iq(64, {0.1f, 0.0f});
        nan_iq[10] = {std::numeric_limits<float>::quiet_NaN(), 0.0f};
        EXPECT_FALSE(astrolabe::dsp::SegmentedSpectrumStitcher::compute_segment_psd_dbm(
                         nan_iq, 5.18e9, 20e6, 64, *fft)
                         .has_value());

        auto plan = astrolabe::dsp::SegmentedSpectrumStitcher::plan_segments(
            5.18e9, 20e6, 20e6, 40e6, 200e3);
        ASSERT_TRUE(plan.has_value());
        std::vector<astrolabe::dsp::SegmentPsd> nan_segs(plan->segments.size());
        for (std::size_t i = 0; i < plan->segments.size(); ++i) {
            nan_segs[i].center_freq_hz = plan->segments[i].center_freq_hz;
            nan_segs[i].sample_rate_hz = plan->segments[i].sample_rate_hz;
            nan_segs[i].bin_spacing_hz = plan->bin_spacing_hz;
            nan_segs[i].power_dbm.assign(plan->fft_size, -50.0f);
            nan_segs[i].power_dbm[plan->fft_size / 2] = std::numeric_limits<float>::quiet_NaN();
        }
        EXPECT_FALSE(astrolabe::dsp::SegmentedSpectrumStitcher::stitch(*plan, nan_segs).has_value());
    }

    // 5. parse_u64 accepts leading '+' and rejects "+-"; SQLite rejects bad fixture points/mismatches.
    {
        auto u_ok = astrolabe::parse_u64("+42");
        ASSERT_TRUE(u_ok.has_value());
        EXPECT_EQ(*u_ok, 42u);
        EXPECT_FALSE(astrolabe::parse_u64("+-42").has_value());

        const auto db_path = astrolabe::test::unique_temp_path("astrolabe_cal_valid.db");
        std::error_code ec;
        std::filesystem::remove(db_path, ec);
        astrolabe::SqliteCalibrationStore store(db_path.string());
        ASSERT_TRUE(store.initialize().has_value());
        EXPECT_FALSE(store.upsert_fixture_loss({"DEFAULT", "PORT1", -1.0, 1.0}).has_value());
        EXPECT_FALSE(store.upsert_fixture_loss(
                         {"DEFAULT", "PORT1", 2.4e9, std::numeric_limits<double>::quiet_NaN()})
                         .has_value());
        const std::vector<astrolabe::FixturePathLossPoint> mismatch = {
            {"DEFAULT", "PORT2", 2.4e9, 1.0}};
        EXPECT_FALSE(store.replace_fixture_losses("DEFAULT", "PORT1", mismatch).has_value());
        std::filesystem::remove(db_path, ec);
    }

    // 6. Deep-audit regressions: AsyncLogger active-file retention safety, exact bin-center stitcher,
    //    and 32x RationalResampler passband flatness.
    {
        namespace fs = std::filesystem;
        const auto dir = astrolabe::test::unique_temp_path("astrolabe_audit_log_keep");
        std::error_code ec;
        fs::remove_all(dir, ec);
        auto fixed_now = std::chrono::system_clock::time_point{std::chrono::hours(24 * 20000)};
        astrolabe::AsyncLogger logger(
            dir.string(), std::chrono::hours(24), 64, 2, [&]() { return fixed_now; });
        for (int k = 0; k < 4; ++k) {
            ASSERT_TRUE(logger.set_enabled(true).has_value());
            logger.log(astrolabe::LogLevel::Info, "AUDIT", "toggle_" + std::to_string(k));
            logger.flush();
            const std::string active = logger.stats().active_file;
            EXPECT_FALSE(active.empty());
            EXPECT_TRUE(fs::exists(active, ec)) << "Active log file must never be pruned: " << active;
            ASSERT_TRUE(logger.set_enabled(false).has_value());
        }
        std::size_t file_cnt = 0;
        for (const auto& ent : fs::directory_iterator(dir, ec)) {
            if (ent.is_regular_file()) ++file_cnt;
        }
        EXPECT_LE(file_cnt, 2u);
        fs::remove_all(dir, ec);
    }
    {
        auto fft = astrolabe::dsp::create_default_fft_backend();
        constexpr double kFcHz = 5.18e9;
        constexpr double kFsHz = 20.0e6;
        constexpr std::size_t kN = 1024;
        const double df_hz = kFsHz / static_cast<double>(kN);
        const double tone_off_hz = 100.0 * df_hz;
        std::vector<astrolabe::ComplexF> tone(kN);
        for (std::size_t i = 0; i < kN; ++i) {
            const double ph = 2.0 * std::numbers::pi * tone_off_hz * static_cast<double>(i) / kFsHz;
            tone[i] = {static_cast<float>(std::cos(ph)), static_cast<float>(std::sin(ph))};
        }
        auto plan = astrolabe::dsp::SegmentedSpectrumStitcher::plan_segments(
            kFcHz, kFsHz, kFsHz, kFsHz, 1.5 * df_hz);
        ASSERT_TRUE(plan.has_value());
        ASSERT_EQ(plan->segments.size(), 1u);
        auto psd = astrolabe::dsp::SegmentedSpectrumStitcher::compute_segment_psd_dbm(
            tone, kFcHz, kFsHz, plan->fft_size, *fft);
        ASSERT_TRUE(psd.has_value());
        auto stitched = astrolabe::dsp::SegmentedSpectrumStitcher::stitch(*plan, {*psd});
        ASSERT_TRUE(stitched.has_value());
        auto max_it = std::max_element(stitched->power_dbm.begin(), stitched->power_dbm.end());
        const auto pk_idx = static_cast<std::size_t>(max_it - stitched->power_dbm.begin());
        const double pk_freq_hz =
            stitched->start_freq_hz + static_cast<double>(pk_idx) * stitched->bin_spacing_hz;
        EXPECT_NEAR(pk_freq_hz, kFcHz + tone_off_hz, 0.25 * stitched->bin_spacing_hz);
    }
    {
        constexpr double kInFs = 61.44e6;
        constexpr double kOutFs = 1.92e6; // 32x decimation
        constexpr std::size_t kInN = 32768;
        std::vector<astrolabe::ComplexF> in(kInN);
        for (std::size_t i = 0; i < kInN; ++i) {
            const double ph = 2.0 * std::numbers::pi * 300.0e3 * static_cast<double>(i) / kInFs;
            in[i] = {static_cast<float>(std::cos(ph)), static_cast<float>(std::sin(ph))};
        }
        auto out = astrolabe::dsp::resample_iq(in, kInFs, kOutFs);
        ASSERT_TRUE(out.has_value());
        ASSERT_GT(out->size(), 512u);
        const auto mid = std::span<const astrolabe::ComplexF>(*out).subspan(128, out->size() - 256);
        const double mean_db = 10.0 * std::log10(astrolabe::dsp::compute_power_stats_mw(mid).mean_mw);
        EXPECT_NEAR(mean_db, 0.0, 0.10);
    }
}

} // namespace
