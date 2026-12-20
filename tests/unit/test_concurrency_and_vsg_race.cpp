#include "../test_utils.hpp"

#include <astrolabe/cal/calibration_store.hpp>
#include <astrolabe/core/async_logger.hpp>
#include <astrolabe/core/string_utils.hpp>
#include <astrolabe/dsp/fft.hpp>
#include <astrolabe/engine/host_engine.hpp>
#include <astrolabe/hal/virtual/virtual_rf_device.hpp>
#include <astrolabe/scpi/scpi_router.hpp>
#include <astrolabe/standards/bluetooth/bt_module.hpp>
#include <astrolabe/standards/gprf/gprf_module.hpp>
#include <astrolabe/standards/lte/lte_module.hpp>
#include <astrolabe/standards/nr/nr_module.hpp>
#include <astrolabe/standards/wifi/wifi_module.hpp>

#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <memory>
#include <string>
#include <thread>
#include <vector>

namespace {

void verify_urgent_vsg_stop_during_vsa(astrolabe::HostEngine& engine,
                                       astrolabe::scpi::ScpiRouter& router) {
    (void)router.execute_line("VSG:PLAY:STAT ON");
    EXPECT_EQ(router.execute_line("VSG:PLAY:STAT?"), std::optional<std::string>("1"));
    (void)router.execute_line("VSA:CAPT:COUN 6");
    std::atomic<bool> vsa_started{false};
    std::thread vsa_worker([&]() {
        vsa_started.store(true, std::memory_order_release);
        (void)router.execute_line("GPRF:INIT");
    });
    while (!vsa_started.load(std::memory_order_acquire)) {
        std::this_thread::yield();
    }
    const auto t0 = std::chrono::steady_clock::now();
    (void)router.execute_line("VSG:PLAY:STAT OFF");
    const auto stop_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                             std::chrono::steady_clock::now() - t0).count();
    EXPECT_LT(stop_ms, 250);
    EXPECT_FALSE(engine.device().is_tx_active());
    EXPECT_FALSE(engine.vsg_config().playing);
    vsa_worker.join();
    (void)router.execute_line("VSA:CAPT:COUN 1");
}

void run_six_thread_engine_hammer(astrolabe::scpi::ScpiRouter& router, const std::string& wf_stem) {
    std::atomic<bool> keep_running{true};
    std::vector<std::thread> hammer_threads;
    for (int t = 0; t < 2; ++t) {
        hammer_threads.emplace_back([&, t]() {
            for (int iter = 0; iter < 40 && keep_running.load(std::memory_order_relaxed); ++iter) {
                const std::string cmd = ((iter + t) % 3 == 0)
                    ? "VSG:PLAY:STAT ON,GPRF"
                    : ("VSG:WAVE:LOAD \"" + wf_stem + "\"; :VSG:PLAY:STAT ON");
                (void)router.execute_line(cmd);
                std::this_thread::yield();
                (void)router.execute_line("VSG:PLAY:STAT OFF");
            }
        });
    }
    hammer_threads.emplace_back([&]() {
        for (int iter = 0; iter < 30 && keep_running.load(std::memory_order_relaxed); ++iter) {
            (void)router.execute_line("VSA:FREQ 5.18e9; :VSA:REFL -5.0; :GPRF:INIT; :FETC:GPRF:POW?");
            if (iter % 6 == 0) (void)router.execute_line("VSA:SPEC:STIT? 40e6,200e3; :FETC:SPEC:BIN?");
        }
    });
    hammer_threads.emplace_back([&]() {
        for (int iter = 0; iter < 20 && keep_running.load(std::memory_order_relaxed); ++iter) {
            const double off = 0.1 * static_cast<double>(iter % 5);
            (void)router.execute_line("CAL:VSA:POIN 5.18e9,35.0," + std::to_string(-10.0 + off) + ",-10.0; :CAL:COMM?");
            (void)router.execute_line("ROUT:PORT1:LOSS:ADD 5.18e9," + std::to_string(0.5 + off) + "; :CAL:STAT?");
        }
    });
    hammer_threads.emplace_back([&]() {
        for (int iter = 0; iter < 20 && keep_running.load(std::memory_order_relaxed); ++iter) {
            (void)router.execute_line("SYST:LOG:STAT ON");
            astrolabe::AsyncLogger::global().log(astrolabe::LogLevel::Info, "RACE", "concurrent log entry");
            if (iter % 4 == 0) (void)router.execute_line("SYST:LOG:ROT");
            (void)router.execute_line("SYST:LOG:STAT OFF");
        }
    });
    hammer_threads.emplace_back([&]() {
        for (int iter = 0; iter < 15 && keep_running.load(std::memory_order_relaxed); ++iter) {
            (void)router.execute_line("ROUT:INST1:BIND 0; :ROUT:INST1:CONF GPRF,5.18e9; :ROUT:INST:LIST?");
            if (iter % 5 == 4) {
                (void)router.execute_line("*RST; :VSA:FREQ 5.18e9; :VSA:SRAT 20e6; :VSA:BW 20e6; :VSA:REFL -5.0; :VSA:TIME 0.0005");
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
        }
    });
    for (auto& th : hammer_threads) th.join();
    keep_running.store(false);
}

TEST(ConcurrencyAndVsgRaceTest, VsgLoopStopAndEngineConcurrency) {
    namespace fs = std::filesystem;
    const auto tmp_dir = astrolabe::test::unique_temp_path("astrolabe_race_test");
    std::error_code ec;
    fs::remove_all(tmp_dir, ec);
    fs::create_directories(tmp_dir, ec);

    const auto wf_stem = (tmp_dir / "loop_wifi").string();
    auto vdev = std::make_unique<astrolabe::hal::VirtualRfDevice>(
        astrolabe::hal::VirtualUsrpProfile::X410, "SIM-X410-RACE");
    vdev->set_tx_loopback(true);
    auto cal_store = std::make_shared<astrolabe::SqliteCalibrationStore>((tmp_dir / "race_cal.db").string());
    EXPECT_TRUE(cal_store->initialize().has_value());

    astrolabe::HostEngine engine(std::move(vdev), cal_store, 4);
    EXPECT_TRUE(engine.standards().register_module(astrolabe::standards::create_gprf_module()).has_value());
    EXPECT_TRUE(engine.standards().register_module(astrolabe::standards::create_bluetooth_module()).has_value());
    EXPECT_TRUE(engine.standards().register_module(astrolabe::standards::create_wifi_module()).has_value());
    EXPECT_TRUE(engine.initialize().has_value());

    astrolabe::scpi::ScpiRouter router(engine);
    EXPECT_FALSE(router.execute_line("SYST:LOG:DIR \"" + (tmp_dir / "logs").string() + "\"").has_value());
    (void)router.execute_line("VSG:FREQ 5.18e9; :VSG:POW -10.0; :VSG:PLAY:COUN 0");
    const auto gen_resp = router.execute_line("VSG:WAVE:GEN? \"" + wf_stem + "\",WIFI,\"std=11ax;bw=20;mcs=7\"");
    EXPECT_TRUE(gen_resp.has_value() && *gen_resp != "ERROR");
    (void)router.execute_line("VSA:FREQ 5.18e9; :VSA:SRAT 20e6; :VSA:BW 20e6; :VSA:REFL -5.0; :VSA:TIME 0.0005");

    verify_urgent_vsg_stop_during_vsa(engine, router);
    run_six_thread_engine_hammer(router, wf_stem);

    (void)router.execute_line("VSG:PLAY:STAT OFF");
    EXPECT_FALSE(engine.device().is_tx_active());
    EXPECT_FALSE(engine.vsg_config().playing);
    EXPECT_EQ(router.execute_line("VSG:PLAY:STAT?"), std::optional<std::string>("0"));
    (void)astrolabe::AsyncLogger::global().set_enabled(false);
    fs::remove_all(tmp_dir, ec);
}

void verify_scpi_read_only_and_strict_bools(astrolabe::HostEngine& engine,
                                            astrolabe::scpi::ScpiRouter& router) {
    (void)router.execute_line("NR5G:CC0:PUSCh:RB 0,106; :LTE:CC0:PUSCh:MCS 16");
    EXPECT_EQ(router.execute_read_only_line("NR5G:CC0:PUSCh:RB?", "GLOBAL"), std::optional<std::string>("0,106"));
    EXPECT_EQ(router.execute_read_only_line("LTE:CC0:PUSCh:MCS?", "GLOBAL"), std::optional<std::string>("16"));
    EXPECT_FALSE(router.execute_read_only_line("NR5G:CC0:PUSCh:RB 0,273", "GLOBAL").has_value());
    EXPECT_FALSE(router.execute_read_only_line("LTE:MASK:STIT? 40,20", "GLOBAL").has_value());
    EXPECT_FALSE(router.execute_read_only_line("NR5G:MASK:STIT? 100,100", "GLOBAL").has_value());

    for (const char* bad_bool : {"VSG:PLAY:STAT MAYBE", "CAL:VSG:CW BOGUS"}) {
        (void)router.execute_line(bad_bool);
        EXPECT_FALSE(engine.device().is_tx_active());
        const auto err = router.execute_line("SYST:ERR?");
        EXPECT_TRUE(err.has_value() && err->find("-224") != std::string::npos);
    }
    const bool log_before = astrolabe::AsyncLogger::global().is_enabled();
    (void)router.execute_line("SYST:LOG:STAT GARBAGE");
    EXPECT_EQ(astrolabe::AsyncLogger::global().is_enabled(), log_before);
    EXPECT_NE(router.execute_line("SYST:ERR?")->find("-224"), std::string::npos);

    EXPECT_FALSE(router.execute_read_only_line("VSG:PLAY:STAT ON,GPRF", "GLOBAL").has_value());
    EXPECT_FALSE(engine.device().is_tx_active());
    EXPECT_FALSE(router.execute_read_only_line("SYST:ERR?", "GLOBAL").has_value());
    EXPECT_TRUE(router.execute_read_only_line("*IDN?", "GLOBAL").has_value());
}

TEST(ConcurrencyAndVsgRaceTest, ScpiSafetyAndAtomicPatch) {
    namespace fs = std::filesystem;
    const auto db_path = astrolabe::test::unique_temp_path("astrolabe_phase1_scpi_safety.db");
    std::error_code ec;
    fs::remove(db_path, ec);

    auto dev = std::make_unique<astrolabe::hal::VirtualRfDevice>(
        astrolabe::hal::VirtualUsrpProfile::X410, "SIM-X410-P1");
    auto store = std::make_shared<astrolabe::SqliteCalibrationStore>(db_path.string());
    EXPECT_TRUE(store->initialize().has_value());

    astrolabe::HostEngine engine(std::move(dev), store, 2);
    EXPECT_TRUE(engine.initialize().has_value());
    EXPECT_TRUE(engine.standards().register_module(astrolabe::standards::create_gprf_module()).has_value());
    EXPECT_TRUE(engine.standards().register_module(astrolabe::standards::create_lte_module()).has_value());
    EXPECT_TRUE(engine.standards().register_module(astrolabe::standards::create_nr_module()).has_value());

    astrolabe::scpi::ScpiRouter router(engine);
    EXPECT_TRUE(router.register_inst({"INST2", {1}, 0}).has_value());
    verify_scpi_read_only_and_strict_bools(engine, router);

    (void)router.execute_line("ROUT:VSG2:LOSS:TABL 2.412e9,6.0; :VSG:FREQ 2.412e9; :VSG:POW -20.0", "INST2");
    const auto g_eff = router.execute_line("VSG:GAIN:EFF?", "INST2");
    ASSERT_TRUE(g_eff.has_value());
    const double expected = engine.device().nominal_tx_gain_db(-20.0 + 6.0);
    const auto parsed = astrolabe::parse_double(*g_eff);
    EXPECT_TRUE(parsed.has_value() && std::abs(*parsed - expected) < 0.05);

    std::thread t1([&]() {
        for (int i = 0; i < 200; ++i) {
            astrolabe::VsaConfigPatch p;
            p.center_freq_hz = 5.18e9;
            EXPECT_TRUE(router.patch_inst_vsa("GLOBAL", p).has_value());
        }
    });
    std::thread t2([&]() {
        for (int i = 0; i < 200; ++i) {
            astrolabe::VsaConfigPatch p;
            p.ref_level_dbm = -12.5;
            EXPECT_TRUE(router.patch_inst_vsa("GLOBAL", p).has_value());
        }
    });
    t1.join();
    t2.join();
    const auto final_cfg = engine.vsa_config();
    EXPECT_LT(std::abs(final_cfg.center_freq_hz - 5.18e9), 1.0);
    EXPECT_LT(std::abs(final_cfg.ref_level_dbm - (-12.5)), 1e-6);
    fs::remove(db_path, ec);
}

TEST(ConcurrencyAndVsgRaceTest, MultithreadedFftBackendStress) {
    constexpr std::array<std::size_t, 6> kSizes = {64, 128, 256, 1024, 2048, 4096};
    std::vector<std::thread> threads;
    threads.reserve(8);
    for (int t = 0; t < 8; ++t) {
        threads.emplace_back([t, &kSizes]() {
            auto fft = astrolabe::dsp::create_default_fft_backend();
            ASSERT_NE(fft, nullptr);
            for (int iter = 0; iter < 40; ++iter) {
                const std::size_t n = kSizes[static_cast<std::size_t>(t + iter) % kSizes.size()];
                std::vector<astrolabe::ComplexF> x(n, {0.0f, 0.0f});
                const std::size_t bin = (static_cast<std::size_t>(t + 3) % (n / 2 - 1)) + 1;
                const float w = 6.2831853071795864769f * static_cast<float>(bin) / static_cast<float>(n);
                for (std::size_t i = 0; i < n; ++i) {
                    x[i] = {std::cos(w * static_cast<float>(i)), std::sin(w * static_cast<float>(i))};
                }
                std::vector<astrolabe::ComplexF> freq(n), back(n);
                EXPECT_TRUE(fft->forward(x, freq).has_value());
                EXPECT_GT(std::abs(freq[bin]), 0.9f * static_cast<float>(n));
                EXPECT_TRUE(fft->inverse(freq, back).has_value());
                EXPECT_LT(std::abs(back[0] - x[0]), 1e-3f);
                EXPECT_LT(std::abs(back[n / 2] - x[n / 2]), 1e-3f);
            }
        });
    }
    for (auto& th : threads) th.join();
}

TEST(ConcurrencyAndVsgRaceTest, AsyncLoggerClockCallbackNoDeadlock) {
    namespace fs = std::filesystem;
    const auto log_dir = astrolabe::test::unique_temp_path("astrolabe_clock_reentry");
    std::error_code ec;
    fs::remove_all(log_dir, ec);

    astrolabe::AsyncLogger* logger_ptr = nullptr;
    std::atomic<int> clock_calls{0};
    astrolabe::AsyncLogger logger(
        log_dir.string(), std::chrono::hours(24), 64, 2,
        [&]() {
            clock_calls.fetch_add(1, std::memory_order_relaxed);
            if (logger_ptr != nullptr) (void)logger_ptr->stats();
            return std::chrono::system_clock::now();
        });
    logger_ptr = &logger;
    EXPECT_TRUE(logger.set_enabled(true).has_value());
    logger.log(astrolabe::LogLevel::Info, "TEST", "before forced rotation");
    logger.flush();
    logger.force_rotate();
    logger.log(astrolabe::LogLevel::Info, "TEST", "after forced rotation");
    logger.flush();
    EXPECT_GE(clock_calls.load(), 2);
    EXPECT_EQ(logger.stats().written_count, 2u);
    EXPECT_TRUE(logger.set_enabled(false).has_value());
    fs::remove_all(log_dir, ec);
}

} // namespace
