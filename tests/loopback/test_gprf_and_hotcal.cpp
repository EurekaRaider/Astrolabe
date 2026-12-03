#include "../test_utils.hpp"

#include <astrolabe/cal/calibration_store.hpp>
#include <astrolabe/core/async_logger.hpp>
#include <astrolabe/engine/host_engine.hpp>
#include <astrolabe/hal/virtual/virtual_rf_device.hpp>
#include <astrolabe/scpi/scpi_router.hpp>
#include <astrolabe/standards/gprf/gprf_module.hpp>

#include <chrono>
#include <cmath>
#include <filesystem>
#include <iostream>
#include <thread>

namespace {


// 1. Verify GPRF CW Power + Sub-Hz Frequency Error + Zero-Restart Atomic Calibration Hot-Reload
TEST(GprfAndHotCalLoopbackTest, ZeroRestartHotCalibration) {
    const auto db_path = astrolabe::test::unique_temp_path("astrolabe_loopback_cal.db");
    std::error_code ec;
    std::filesystem::remove(db_path, ec);

    // Virtual X410 with realistic uncalibrated impairments:
    //   -3.25 dB RX gain error, +2.0 ppm LO drift, non-zero DC offset, IQ imbalance
    astrolabe::hal::VirtualHwImpairments imp;
    imp.rx_gain_error_db = -3.25;
    imp.lo_freq_error_ppm = 2.0; // At 5.18 GHz, +2.0 ppm shifts apparent tone by -10,360 Hz!
    imp.rx_dc_offset = astrolabe::ComplexF(0.02f, -0.015f);
    imp.rx_iq_gain_imbal = 0.03;
    imp.rx_iq_phase_imbal_rad = 0.02;
    imp.noise_floor_dbm_hz = -165.0;

    auto dev = std::make_unique<astrolabe::hal::VirtualRfDevice>(
        astrolabe::hal::VirtualUsrpProfile::X410, "SIM-X410-CAL", imp);
    // True DUT signal: -10.0 dBm CW at 5180 MHz + 1250.0 Hz
    dev->set_virtual_dut_tones({astrolabe::hal::VirtualRfTone{5.18000125e9, -10.0, 0.4}});
    auto* dev_raw = dev.get();

    auto store = std::make_shared<astrolabe::SqliteCalibrationStore>(db_path.string());
    EXPECT_TRUE(store->initialize().has_value());

    astrolabe::HostEngine engine(std::move(dev), store);
    EXPECT_TRUE(engine.standards().register_module(astrolabe::standards::create_gprf_module()).has_value());
    EXPECT_TRUE(engine.initialize().has_value());

    astrolabe::scpi::ScpiRouter scpi(engine);
    EXPECT_TRUE(scpi.execute_line("VSA:FREQ 5.18e9; :VSA:SRAT 10e6; :VSA:BW 10e6; :VSA:REFL 0; :VSA:TIME 0.002") == std::nullopt);

    // Before calibration: errors must reflect uncalibrated hardware
    (void)scpi.execute_line("GPRF:INIT");
    const auto pre_pow = ASTROLABE_EXPECT_METRIC(engine.last_result("GPRF"), "POWER_RMS");
    const auto pre_ferr = ASTROLABE_EXPECT_METRIC(engine.last_result("GPRF"), "FREQ_ERROR");
    EXPECT_TRUE(std::abs(pre_pow - (-10.0)) > 2.5);   // ~-13.25 dBm before cal
    EXPECT_TRUE(std::abs(pre_ferr - 1250.0) > 9000.0); // ~-9110 Hz due to +2 ppm LO error

    // Perform live calibration via SCPI + CAL:COMMIT (NO HOST RESTART!)
    (void)scpi.execute_line("CAL:VSA:OFFS 5.18e9,30.0,3.25");
    (void)scpi.execute_line("CAL:FREQ:PPM 2.0");
    (void)scpi.execute_line("CAL:IQDC 0.02,-0.015,0.02,0.03");
    const auto commit_ver = scpi.execute_line("CAL:COMM?");
    EXPECT_TRUE(commit_ver.has_value() && *commit_ver == "1");
    EXPECT_TRUE(dev_raw->active_calibration_version() == 1);

    // Immediately re-measure WITHOUT restarting HostEngine!
    (void)scpi.execute_line("GPRF:INIT");
    const auto post_pow = ASTROLABE_EXPECT_METRIC(engine.last_result("GPRF"), "POWER_RMS");
    const auto post_ferr = ASTROLABE_EXPECT_METRIC(engine.last_result("GPRF"), "FREQ_ERROR");
    std::cout << "[Loopback] Post-Hot-Cal GPRF Power=" << post_pow
              << " dBm (true -10.0), FreqErr=" << post_ferr << " Hz (true 1250.0)\n";
    EXPECT_TRUE(std::abs(post_pow - (-10.0)) < 0.05);
    EXPECT_TRUE(std::abs(post_ferr - 1250.0) < 0.25);

    // Add 2.5 dB external fixture cable loss live -> immediate +2.5 dB effect without restart!
    (void)scpi.execute_line("ROUT:PORT1:LOSS:ADD 5.18e9,2.5");
    (void)scpi.execute_line("GPRF:INIT");
    const auto loss_pow = ASTROLABE_EXPECT_METRIC(engine.last_result("GPRF"), "POWER_RMS");
    EXPECT_TRUE(std::abs(loss_pow - (-7.5)) < 0.05);

    // Verify dynamic range guardrails report IEEE 488.2 -222 errors via SYST:ERR?
    // A) Overload (DUT blasts +15 dBm when REFL=0 dBm -> ADC saturates!)
    dev_raw->set_virtual_dut_tones({astrolabe::hal::VirtualRfTone{5.18000125e9, 15.0, 0.0}});
    (void)scpi.execute_line("GPRF:INIT");
    const auto err_overload = scpi.execute_line("SYST:ERR?");
    EXPECT_TRUE(err_overload.has_value() && err_overload->find("-222") != std::string::npos &&
          err_overload->find("overload") != std::string::npos);

    // B) Underload (DUT whispers -98 dBm -> buried below noise/ADC dynamic floor!)
    dev_raw->set_virtual_dut_tones({astrolabe::hal::VirtualRfTone{5.18000125e9, -98.0, 0.0}});
    (void)scpi.execute_line("GPRF:INIT");
    const auto err_underload = scpi.execute_line("SYST:ERR?");
    EXPECT_TRUE(err_underload.has_value() && err_underload->find("-222") != std::string::npos &&
          err_underload->find("underload") != std::string::npos);

    // C) Pre-capture signal-vs-hardware EVM floor mismatch (requesting -55 dB floor on -50 dB X410)
    dev_raw->set_virtual_dut_tones({astrolabe::hal::VirtualRfTone{5.18000125e9, -10.0, 0.0}});
    (void)scpi.execute_line("GPRF:INIT req_evm_db=-55.0");
    const auto err_evm = scpi.execute_line("SYST:ERR?");
    EXPECT_TRUE(err_evm.has_value() && err_evm->find("-222") != std::string::npos &&
          err_evm->find("EVM") != std::string::npos);

    std::filesystem::remove(db_path, ec);
}

// 2. Verify Virtual B200 (56 MHz) automatically splits an 80 MHz spectrum into
//    Left 40 MHz + Right 40 MHz and stitches them seamlessly!
TEST(GprfAndHotCalLoopbackTest, B200SegmentedSpectrumStitching) {
    const auto db_path = astrolabe::test::unique_temp_path("astrolabe_b200_stitch.db");
    std::error_code ec;
    std::filesystem::remove(db_path, ec);

    astrolabe::hal::VirtualHwImpairments clean_imp;
    clean_imp.rx_gain_error_db = 0.0;
    clean_imp.lo_freq_error_ppm = 0.0;
    clean_imp.noise_floor_dbm_hz = -165.0;
    clean_imp.simulate_edge_rolloff = true; // Verify edge roll-off gets cropped cleanly!

    auto b200 = std::make_unique<astrolabe::hal::VirtualRfDevice>(
        astrolabe::hal::VirtualUsrpProfile::B200, "SIM-B200-STITCH", clean_imp);
    // Inject TWO tones across an 80 MHz span centered at 5210 MHz:
    //   Left half  (-30 MHz): 5180 MHz at -12.0 dBm
    //   Right half (+30 MHz): 5240 MHz at -18.0 dBm
    // A single 56 MHz B200 capture CANNOT see both tones at once!
    b200->set_virtual_dut_tones({
        astrolabe::hal::VirtualRfTone{5.180e9, -12.0, 0.1},
        astrolabe::hal::VirtualRfTone{5.240e9, -18.0, 0.7},
    });

    auto store = std::make_shared<astrolabe::SqliteCalibrationStore>(db_path.string());
    EXPECT_TRUE(store->initialize().has_value());

    astrolabe::HostEngine engine(std::move(b200), store);
    EXPECT_TRUE(engine.standards().register_module(astrolabe::standards::create_gprf_module()).has_value());
    EXPECT_TRUE(engine.initialize().has_value());

    // Ensure B200 rejects single-shot 80 MHz EVM capture!
    auto cfg = engine.vsa_config();
    cfg.center_freq_hz = 5.210e9;
    cfg.bandwidth_hz = 80e6;
    cfg.sample_rate_hz = 50e6;
    cfg.ref_level_dbm = -10.0;
    cfg.capture_time_s = 0.001;
    cfg.stitch_mode = astrolabe::StitchMode::Off;
    engine.set_vsa_config(cfg);
    EXPECT_FALSE(engine.capture_stitched_spectrum(5.210e9, 80e6, 100e3).has_value());

    // Now enable StitchMode::Auto -> B200 splits into Left 40 MHz + Right 40 MHz and stitches!
    cfg.stitch_mode = astrolabe::StitchMode::Auto;
    engine.set_vsa_config(cfg);
    auto spec_res = engine.capture_stitched_spectrum(5.210e9, 80e6, 100e3);
    EXPECT_TRUE(spec_res.has_value());
    EXPECT_TRUE(spec_res->stitched_segments == 2); // Exactly Left half + Right half!

    // Helper to find peak power near a given RF frequency inside the stitched spectrum
    auto peak_near = [&](double target_hz) -> float {
        float best = -200.0f;
        for (std::size_t i = 0; i < spec_res->power_dbm.size(); ++i) {
            const double f = spec_res->start_freq_hz + (static_cast<double>(i) + 0.5) * spec_res->bin_spacing_hz;
            if (std::abs(f - target_hz) <= 300e3) {
                best = std::max(best, spec_res->power_dbm[i]);
            }
        }
        return best;
    };

    const float left_peak = peak_near(5.180e9);
    const float right_peak = peak_near(5.240e9);
    std::cout << "[Loopback] B200 Stitched 80MHz (" << spec_res->stitched_segments
              << " segments): Left 5180MHz=" << left_peak
              << " dBm (true -12.0), Right 5240MHz=" << right_peak << " dBm (true -18.0)\n";
    EXPECT_TRUE(std::abs(left_peak - (-12.0f)) < 1.0f);
    EXPECT_TRUE(std::abs(right_peak - (-18.0f)) < 1.0f);

    std::filesystem::remove(db_path, ec);
}

// 3. Verify SCPI Log toggle (OFF by default, ON/OFF dynamically via SCPI)
TEST(GprfAndHotCalLoopbackTest, ScpiLogControl) {
    namespace fs = std::filesystem;
    const auto db_path = astrolabe::test::unique_temp_path("astrolabe_log_test.db");
    const auto log_dir = astrolabe::test::unique_temp_path("astrolabe_scpi_logs");
    std::error_code ec;
    fs::remove(db_path, ec);
    fs::remove_all(log_dir, ec);

    auto dev = std::make_unique<astrolabe::hal::VirtualRfDevice>(
        astrolabe::hal::VirtualUsrpProfile::X410, "SIM-LOG");
    auto store = std::make_shared<astrolabe::SqliteCalibrationStore>(db_path.string());
    EXPECT_TRUE(store->initialize().has_value());
    astrolabe::HostEngine engine(std::move(dev), store);
    EXPECT_TRUE(engine.initialize().has_value());

    astrolabe::scpi::ScpiRouter scpi(engine);
    EXPECT_TRUE(scpi.execute_line("SYST:LOG:STAT?") == std::optional<std::string>{"0"});
    (void)scpi.execute_line("SYST:LOG:DIR \"" + log_dir.string() + "\"");
    (void)scpi.execute_line("SYST:LOG:STAT ON");
    EXPECT_TRUE(scpi.execute_line("SYST:LOG:STAT?") == std::optional<std::string>{"1"});
    (void)scpi.execute_line("*IDN?");
    astrolabe::AsyncLogger::global().flush();
    const auto st = astrolabe::AsyncLogger::global().stats();
    EXPECT_TRUE(st.written_count >= 2);
    EXPECT_TRUE(!st.active_file.empty() && fs::exists(st.active_file));

    (void)scpi.execute_line("SYST:LOG:STAT OFF");
    EXPECT_TRUE(scpi.execute_line("SYST:LOG:STAT?") == std::optional<std::string>{"0"});

    fs::remove(db_path, ec);
    fs::remove_all(log_dir, ec);
}

// 4. Verify batch one-command loss tables, multi-fixture switching, per-test RX/TX overrides,
//    and directional VSG/TX loss compensation.
TEST(GprfAndHotCalLoopbackTest, BatchLossMultiFixtureAndOverrides) {
    namespace fs = std::filesystem;
    const auto db_path = astrolabe::test::unique_temp_path("astrolabe_loss_features.db");
    std::error_code ec;
    fs::remove(db_path, ec);

    astrolabe::hal::VirtualHwImpairments clean_imp;
    clean_imp.rx_gain_error_db = 0.0;
    clean_imp.lo_freq_error_ppm = 0.0;
    clean_imp.noise_floor_dbm_hz = -165.0;

    {
        auto dev = std::make_unique<astrolabe::hal::VirtualRfDevice>(
            astrolabe::hal::VirtualUsrpProfile::X410, "SIM-X410-LOSS", clean_imp);
        dev->set_virtual_dut_tones({astrolabe::hal::VirtualRfTone{5.180001e9, -10.0, 0.2}});
        auto* dev_raw = dev.get();

        auto store = std::make_shared<astrolabe::SqliteCalibrationStore>(db_path.string());
        EXPECT_TRUE(store->initialize().has_value());
        astrolabe::HostEngine engine(std::move(dev), store);
        EXPECT_TRUE(engine.standards().register_module(astrolabe::standards::create_gprf_module()).has_value());
        EXPECT_TRUE(engine.initialize().has_value());

        astrolabe::scpi::ScpiRouter scpi(engine);
        (void)scpi.execute_line("VSA:FREQ 5.18e9; :VSA:SRAT 10e6; :VSA:BW 10e6; :VSA:REFL 0; :VSA:TIME 0.001");

        // A) One-command batch Loss Table write, query, interpolation, and batch ADD
        EXPECT_TRUE(scpi.execute_line("ROUT:FIXT?") == std::optional<std::string>{"DEFAULT"});
        (void)scpi.execute_line("ROUT:PORT1:LOSS:TABL 2.4e9,1.0,5.0e9,2.0,6.0e9,4.0");
        const auto tbl = scpi.execute_line("ROUT:PORT1:LOSS:TABL?");
        EXPECT_TRUE(tbl.has_value() && tbl->find("2400000000.00,1.0000") != std::string::npos &&
              tbl->find("6000000000.00,4.0000") != std::string::npos);
        const auto interp = scpi.execute_line("ROUT:PORT1:LOSS? 5.5e9");
        EXPECT_TRUE(interp.has_value() && std::abs(std::stod(*interp) - 3.0) < 1e-3);

        // Batch ADD updates/inserts multiple points in a single command
        (void)scpi.execute_line("ROUT:PORT1:LOSS:ADD 5.18e9,2.5,7.0e9,5.5");
        EXPECT_TRUE(std::abs(std::stod(*scpi.execute_line("ROUT:PORT1:LOSS? 5.18e9")) - 2.5) < 1e-3);
        EXPECT_TRUE(std::abs(std::stod(*scpi.execute_line("ROUT:PORT1:LOSS? 7.0e9")) - 5.5) < 1e-3);

        // B) Multi-fixture switching (JIG_A vs JIG_B) with zero restart & isolation
        (void)scpi.execute_line("ROUT:FIXT JIG_A; :ROUT:PORT1:LOSS:TABL 5.18e9,2.0");
        (void)scpi.execute_line("ROUT:FIXT JIG_B; :ROUT:PORT1:LOSS:TABL 5.18e9,6.0");
        const auto flist = scpi.execute_line("ROUT:FIXT:LIST?");
        EXPECT_TRUE(flist.has_value() && flist->find("DEFAULT") != std::string::npos &&
              flist->find("JIG_A") != std::string::npos &&
              flist->find("JIG_B") != std::string::npos);

        // Active fixture is JIG_B (+6.0 dB -> -10 + 6 = -4 dBm)
        (void)scpi.execute_line("GPRF:INIT");
        EXPECT_TRUE(std::abs(ASTROLABE_EXPECT_METRIC(engine.last_result("GPRF"), "POWER_RMS") - (-4.0)) < 0.05);

        // Switch live to JIG_A (+2.0 dB -> -10 + 2 = -8 dBm)
        (void)scpi.execute_line("ROUT:FIXT JIG_A");
        EXPECT_TRUE(scpi.execute_line("CAL:STAT?")->find("fixture=JIG_A") != std::string::npos);
        (void)scpi.execute_line("GPRF:INIT");
        EXPECT_TRUE(std::abs(ASTROLABE_EXPECT_METRIC(engine.last_result("GPRF"), "POWER_RMS") - (-8.0)) < 0.05);

        // C) Per-test RX loss override: inline one-shot AND VSA:LOSS mode
        (void)scpi.execute_line("GPRF:INIT loss_db=5.5");
        EXPECT_TRUE(std::abs(ASTROLABE_EXPECT_METRIC(engine.last_result("GPRF"), "POWER_RMS") - (-4.5)) < 0.05);
        // Next test without loss_db automatically returns to JIG_A table (+2.0 dB -> -8.0 dBm)
        (void)scpi.execute_line("GPRF:INIT");
        EXPECT_TRUE(std::abs(ASTROLABE_EXPECT_METRIC(engine.last_result("GPRF"), "POWER_RMS") - (-8.0)) < 0.05);

        // Persistent VSA:LOSS override + one-shot AUTO fallback + VSA:LOSS AUTO reset
        (void)scpi.execute_line("VSA:LOSS 4.25");
        EXPECT_TRUE(scpi.execute_line("VSA:LOSS?") == std::optional<std::string>{"4.2500"});
        EXPECT_TRUE(scpi.execute_line("VSA:LOSS:EFF?") == std::optional<std::string>{"4.2500"});
        (void)scpi.execute_line("GPRF:INIT");
        EXPECT_TRUE(std::abs(ASTROLABE_EXPECT_METRIC(engine.last_result("GPRF"), "POWER_RMS") - (-5.75)) < 0.05);
        (void)scpi.execute_line("GPRF:INIT loss_db=AUTO");
        EXPECT_TRUE(std::abs(ASTROLABE_EXPECT_METRIC(engine.last_result("GPRF"), "POWER_RMS") - (-8.0)) < 0.05);
        (void)scpi.execute_line("VSA:LOSS AUTO");
        EXPECT_TRUE(scpi.execute_line("VSA:LOSS?") == std::optional<std::string>{"AUTO"});
        EXPECT_TRUE(scpi.execute_line("VSA:LOSS:EFF?") == std::optional<std::string>{"2.0000"});

        // Large external attenuator (25 dB) should NOT falsely trip overload when connector is -10 dBm!
        (void)scpi.execute_line("GPRF:INIT loss_db=25.0");
        EXPECT_TRUE(std::abs(ASTROLABE_EXPECT_METRIC(engine.last_result("GPRF"), "POWER_RMS") - 15.0) < 0.05);
        EXPECT_TRUE(scpi.execute_line("SYST:ERR?")->rfind("0,", 0) == 0);

        // Invalid per-test loss_db reports SCPI error
        (void)scpi.execute_line("GPRF:INIT loss_db=not_a_number");
        EXPECT_TRUE(scpi.execute_line("SYST:ERR?")->rfind("0,", 0) != 0);

        // D) VSG Loss Table, separate VSG1 vs VSA1 isolation, and per-test VSG override
        dev_raw->set_tx_loopback(true);
        (void)scpi.execute_line("ROUT:FIXT VSG_FIX; :ROUT:VSG1:LOSS:TABL 2.4e9,1.0,5.18e9,3.5");
        (void)scpi.execute_line("VSG:FREQ 5.18e9; :VSG:POW -20.0");
        EXPECT_TRUE(scpi.execute_line("VSG:LOSS?") == std::optional<std::string>{"AUTO"});
        EXPECT_TRUE(scpi.execute_line("VSG:LOSS:EFF?") == std::optional<std::string>{"3.5000"});
        // VSA1 has no table and must NOT inherit VSG1's 3.5 dB!
        EXPECT_TRUE(scpi.execute_line("VSA:LOSS:EFF?") == std::optional<std::string>{"0.0000"});

        // Misleading legacy RX1/TX1 port names and CAL:RX/CAL:TX must be rejected cleanly
        (void)scpi.execute_line("ROUT:TX1:LOSS:TABL 5.18e9,1.0");
        EXPECT_TRUE(scpi.execute_line("SYST:ERR?")->find("-113") != std::string::npos);
        (void)scpi.execute_line("ROUT:RX1:LOSS:TABL 5.18e9,1.0");
        EXPECT_TRUE(scpi.execute_line("SYST:ERR?")->find("-113") != std::string::npos);
        (void)scpi.execute_line("CAL:RX:OFFS 5.18e9,30.0,1.0");
        EXPECT_TRUE(scpi.execute_line("SYST:ERR?")->find("-113") != std::string::npos);
        (void)scpi.execute_line("CAL:TX:POIN 5.18e9,50.0,-10.0,-11.0");
        EXPECT_TRUE(scpi.execute_line("SYST:ERR?")->find("-113") != std::string::npos);

        (void)scpi.execute_line("VSG:PLAY:STAT ON,GPRF; :GPRF:INIT");
        EXPECT_TRUE(std::abs(dev_raw->effective_tx_power_dbm(0) - (-16.5)) < 1e-4);
        EXPECT_TRUE(std::abs(ASTROLABE_EXPECT_METRIC(engine.last_result("GPRF"), "POWER_RMS") - (-16.5)) < 0.05);

        // Persistent VSG:LOSS override -> -20 + 6 = -14 dBm
        (void)scpi.execute_line("VSG:LOSS 6.0; :VSG:PLAY:STAT ON,GPRF; :GPRF:INIT");
        EXPECT_TRUE(scpi.execute_line("VSG:LOSS?") == std::optional<std::string>{"6.0000"});
        EXPECT_TRUE(scpi.execute_line("VSG:LOSS:EFF?") == std::optional<std::string>{"6.0000"});
        EXPECT_TRUE(std::abs(ASTROLABE_EXPECT_METRIC(engine.last_result("GPRF"), "POWER_RMS") - (-14.0)) < 0.05);

        // One-shot VSG loss override in VSG:PLAY:STAT ON,GPRF,vsg_loss_db=1.5 -> -18.5 dBm without changing VSG:LOSS!
        (void)scpi.execute_line("VSG:PLAY:STAT ON,GPRF,vsg_loss_db=1.5; :GPRF:INIT");
        EXPECT_TRUE(std::abs(ASTROLABE_EXPECT_METRIC(engine.last_result("GPRF"), "POWER_RMS") - (-18.5)) < 0.05);
        EXPECT_TRUE(scpi.execute_line("VSG:LOSS?") == std::optional<std::string>{"6.0000"});

        // Return VSG to Loss Table + shared PORT1 table applies to VSG when VSG1 is cleared
        (void)scpi.execute_line("VSG:LOSS AUTO; :ROUT:VSG1:LOSS:CLE; :ROUT:PORT1:LOSS:TABL 5.18e9,2.2");
        EXPECT_TRUE(scpi.execute_line("VSG:LOSS:EFF?") == std::optional<std::string>{"2.2000"});
        (void)scpi.execute_line("VSG:PLAY:STAT OFF");

        // Clearing PORT1 under VSG_FIX must NOT wipe JIG_A
        (void)scpi.execute_line("ROUT:PORT1:LOSS:CLE; :ROUT:FIXT JIG_A");
        EXPECT_TRUE(std::abs(std::stod(*scpi.execute_line("ROUT:PORT1:LOSS? 5.18e9")) - 2.0) < 1e-3);

        // Leave active fixture on JIG_B to verify persistence across host restart
        (void)scpi.execute_line("ROUT:FIXT JIG_B");
    }

    // E) Restart HostEngine on same SQLite DB -> active fixture JIG_B persists automatically!
    {
        auto dev = std::make_unique<astrolabe::hal::VirtualRfDevice>(
            astrolabe::hal::VirtualUsrpProfile::X410, "SIM-X410-LOSS", clean_imp);
        auto store = std::make_shared<astrolabe::SqliteCalibrationStore>(db_path.string());
        EXPECT_TRUE(store->initialize().has_value());
        astrolabe::HostEngine engine(std::move(dev), store);
        EXPECT_TRUE(engine.initialize().has_value());
        EXPECT_TRUE(engine.active_fixture() == "JIG_B");
        EXPECT_TRUE(std::abs(engine.device().lookup_port_fixture_loss_db(5.18e9, "PORT1") - 6.0) < 1e-3);
    }

    std::cout << "[Loopback] Batch Loss Table, Multi-Fixture, VSG/VSA & Per-Test Loss OK!\n";
    fs::remove(db_path, ec);
}

// 5. Verify Host-driven auto-calibration with external calibration cables:
//    - VSA: external signal generator power + external cable loss -> Host captures raw IQ & computes offset
//    - FREQ: Host captures raw CW -> computes & stages LO PPM error
//    - VSG: Host transmits raw uncalibrated CW -> external spectrum analyzer reading + cable loss -> Host computes offset
//    - Re-calibrating when old cal is already active produces identical offsets (zero double-stacking!)
TEST(GprfAndHotCalLoopbackTest, HostDrivenAutoCalibration) {
    namespace fs = std::filesystem;
    const auto db_path = astrolabe::test::unique_temp_path("astrolabe_host_autocal.db");
    std::error_code ec;
    fs::remove(db_path, ec);

    // Uncalibrated SDR impairments:
    //   VSA gain error = -3.25 dB, VSG gain error = -1.75 dB, LO drift = +2.5 ppm
    astrolabe::hal::VirtualHwImpairments imp;
    imp.rx_gain_error_db = -3.25;
    imp.tx_gain_error_db = -1.75;
    imp.lo_freq_error_ppm = 2.5;
    imp.noise_floor_dbm_hz = -165.0;

    auto dev = std::make_unique<astrolabe::hal::VirtualRfDevice>(
        astrolabe::hal::VirtualUsrpProfile::X410, "SIM-X410-AUTOCAL", imp);
    // Simulate external Signal Generator emitting 0.0 dBm at exact 5.18 GHz + 1000 Hz through a 10.0 dB cable:
    // true power arriving at SDR VSA1 connector = 0.0 - 10.0 = -10.0 dBm.
    constexpr double kSgPowerDbm = 0.0;
    constexpr double kVsaCableLossDb = 10.0;
    constexpr double kVsgCableLossDb = 12.5;
    dev->set_virtual_dut_tones(
        {astrolabe::hal::VirtualRfTone{5.180001e9, kSgPowerDbm - kVsaCableLossDb, 0.2}});
    auto* dev_raw = dev.get();

    auto store = std::make_shared<astrolabe::SqliteCalibrationStore>(db_path.string());
    EXPECT_TRUE(store->initialize().has_value());
    astrolabe::HostEngine engine(std::move(dev), store);
    EXPECT_TRUE(engine.standards().register_module(astrolabe::standards::create_gprf_module()).has_value());
    EXPECT_TRUE(engine.initialize().has_value());

    astrolabe::scpi::ScpiRouter scpi(engine);
    (void)scpi.execute_line("VSA:FREQ 5.18e9; :VSA:SRAT 10e6; :VSA:BW 10e6; :VSA:REFL 0; :VSA:TIME 0.002");
    (void)scpi.execute_line("VSG:FREQ 5.18e9; :VSG:POW -10.0");

    // Step 1: Configure separate external calibration cable losses for VSA1 and VSG1
    (void)scpi.execute_line(
        "ROUT:FIXT CAL_BENCH; :ROUT:VSA1:LOSS:TABL 5.18e9,10.0; :ROUT:VSG1:LOSS:TABL 5.18e9,12.5");
    EXPECT_TRUE(scpi.execute_line("CAL:VSA:LOSS?") == std::optional<std::string>{"AUTO"});
    EXPECT_TRUE(scpi.execute_line("CAL:VSA:LOSS:EFF?") == std::optional<std::string>{"10.0000"});
    EXPECT_TRUE(scpi.execute_line("CAL:VSG:LOSS?") == std::optional<std::string>{"AUTO"});
    EXPECT_TRUE(scpi.execute_line("CAL:VSG:LOSS:EFF?") == std::optional<std::string>{"12.5000"});

    // Step 2: Host auto-measures VSA & Frequency PPM from external Signal Generator
    (void)scpi.execute_line("CAL:CLE");
    const auto vsa_meas = scpi.execute_line("CAL:VSA:MEAS? 0.0");
    EXPECT_TRUE(vsa_meas.has_value());
    // Format: offset_db,raw_meas_dbm,port_ref_dbm,ext_loss_db,gain_db
    const double vsa_off = std::stod(vsa_meas->substr(0, vsa_meas->find(',')));
    EXPECT_TRUE(std::abs(vsa_off - 3.25) < 0.05);

    const auto freq_meas = scpi.execute_line("CAL:FREQ:MEAS? 1000.0");
    EXPECT_TRUE(freq_meas.has_value());
    const double freq_ppm = std::stod(freq_meas->substr(0, freq_meas->find(',')));
    EXPECT_TRUE(std::abs(freq_ppm - 2.5) < 0.01);

    // Step 3: Host transmits raw uncalibrated CW -> simulated external Spectrum Analyzer reads power
    (void)scpi.execute_line("CAL:VSG:CW ON");
    EXPECT_TRUE(scpi.execute_line("CAL:VSG:CW?") == std::optional<std::string>{"1"});
    // Raw uncalibrated connector output must be -10.0 + (-1.75) = -11.75 dBm (NO 12.5 dB cable pre-boost!)
    const double raw_tx_port_dbm = dev_raw->effective_tx_power_dbm(0);
    EXPECT_TRUE(std::abs(raw_tx_port_dbm - (-11.75)) < 1e-4);
    const double sa_reading_dbm = raw_tx_port_dbm - kVsgCableLossDb; // -24.25 dBm on external SA
    const auto vsg_meas = scpi.execute_line("CAL:VSG:MEAS? " + std::to_string(sa_reading_dbm));
    EXPECT_TRUE(vsg_meas.has_value());
    const double vsg_off = std::stod(vsg_meas->substr(0, vsg_meas->find(',')));
    EXPECT_TRUE(std::abs(vsg_off - 1.75) < 1e-3);
    (void)scpi.execute_line("CAL:VSG:CW OFF");
    EXPECT_TRUE(scpi.execute_line("CAL:VSG:CW?") == std::optional<std::string>{"0"});

    // Step 4: Commit & verify both VSA and VSG accuracy at DUT/external instrument plane!
    EXPECT_TRUE(scpi.execute_line("CAL:COMM?") == std::optional<std::string>{"1"});
    EXPECT_TRUE(scpi.execute_line("CAL:STAT?")->find("vsa_pts=1,vsg_pts=1") != std::string::npos);

    // VSA verification: SG is still at 0.0 dBm through 10 dB VSA1 cable -> Host must report 0.0 dBm & +1000 Hz!
    (void)scpi.execute_line("GPRF:INIT");
    const double post_vsa_pwr = ASTROLABE_EXPECT_METRIC(engine.last_result("GPRF"), "POWER_RMS");
    const double post_vsa_ferr = ASTROLABE_EXPECT_METRIC(engine.last_result("GPRF"), "FREQ_ERROR");
    EXPECT_TRUE(std::abs(post_vsa_pwr - kSgPowerDbm) < 0.05);
    EXPECT_TRUE(std::abs(post_vsa_ferr - 1000.0) < 0.5);

    // VSG verification: normal VSG playback at -10.0 dBm with 12.5 dB VSG1 cable ->
    // SDR port outputs +2.5 dBm (canceling -1.75 dB hw err), so after 12.5 dB cable SA sees exact -10.0 dBm!
    (void)scpi.execute_line("VSG:PLAY:STAT ON,GPRF");
    const double post_sa_reading_dbm = dev_raw->effective_tx_power_dbm(0) - kVsgCableLossDb;
    EXPECT_TRUE(std::abs(post_sa_reading_dbm - (-10.0)) < 1e-3);
    (void)scpi.execute_line("VSG:PLAY:STAT OFF");

    // Step 5: Re-calibrating while ver=1 is active MUST NOT stack old calibration!
    // Also verify explicit CAL:VSA:LOSS override & inline CAL:VSG:MEAS ext_loss_db argument!
    (void)scpi.execute_line("CAL:VSA:LOSS 10.0");
    EXPECT_TRUE(scpi.execute_line("CAL:VSA:LOSS?") == std::optional<std::string>{"10.0000"});
    const auto vsa_meas2 = scpi.execute_line("CAL:VSA:MEAS? 0.0");
    EXPECT_TRUE(vsa_meas2.has_value());
    const double vsa_off2 = std::stod(vsa_meas2->substr(0, vsa_meas2->find(',')));
    EXPECT_TRUE(std::abs(vsa_off2 - 3.25) < 0.05);

    (void)scpi.execute_line("CAL:VSG:CW ON");
    const double raw_tx_port_dbm2 = dev_raw->effective_tx_power_dbm(0);
    EXPECT_TRUE(std::abs(raw_tx_port_dbm2 - (-11.75)) < 1e-4);
    const auto vsg_meas2 =
        scpi.execute_line("CAL:VSG:MEAS? " + std::to_string(raw_tx_port_dbm2 - 12.5) + ",12.5");
    EXPECT_TRUE(vsg_meas2.has_value());
    const double vsg_off2 = std::stod(vsg_meas2->substr(0, vsg_meas2->find(',')));
    EXPECT_TRUE(std::abs(vsg_off2 - 1.75) < 1e-3);
    (void)scpi.execute_line("CAL:VSG:CW OFF; :CAL:VSA:LOSS AUTO");
    EXPECT_TRUE(scpi.execute_line("CAL:COMM?") == std::optional<std::string>{"2"});

    std::cout << "[Loopback] Host-driven VSA/VSG/FREQ Auto-Cal (with External Cable Loss) OK! "
              << "(vsa_off=" << vsa_off << " dB, vsg_off=" << vsg_off
              << " dB, ppm=" << freq_ppm << ")\n";
    fs::remove(db_path, ec);
}

// 6. Verify incremental calibration across HostEngine restart (TX cal commit MUST NOT wipe prior RX cal!),
//    CAL:ACTivate rollback, CAL:TXIQdc, GPRF dual/multi-tone + gated/channel power, RF_BURST trigger,
//    finite VSG repeat_count auto-stop, and linear-domain multi-burst averaging.
TEST(GprfAndHotCalLoopbackTest, IncrementalCalPersistenceAndTriggers) {
    namespace fs = std::filesystem;
    const auto db_path = astrolabe::test::unique_temp_path("astrolabe_inc_cal_trig.db");
    std::error_code ec;
    fs::remove(db_path, ec);

    astrolabe::hal::VirtualHwImpairments imp;
    imp.rx_gain_error_db = -2.5;
    imp.tx_gain_error_db = -1.5;
    imp.noise_floor_dbm_hz = -165.0;

    // Session 1: Calibrate ONLY VSA RX (ver 1)
    {
        auto dev = std::make_unique<astrolabe::hal::VirtualRfDevice>(
            astrolabe::hal::VirtualUsrpProfile::X410, "SIM-X410-INC", imp);
        auto store = std::make_shared<astrolabe::SqliteCalibrationStore>(db_path.string());
        EXPECT_TRUE(store->initialize().has_value());
        astrolabe::HostEngine engine(std::move(dev), store);
        EXPECT_TRUE(engine.standards().register_module(astrolabe::standards::create_gprf_module()).has_value());
        EXPECT_TRUE(engine.initialize().has_value());
        astrolabe::scpi::ScpiRouter scpi(engine);
        (void)scpi.execute_line("CAL:VSA:OFFS 5.18e9,20.0,2.5");
        EXPECT_TRUE(scpi.execute_line("CAL:COMM?") == std::optional<std::string>{"1"});
    }

    // Session 2 (fresh restart!): Calibrate ONLY VSG TX + TXIQDC -> commit ver 2 MUST preserve VSA RX!
    {
        auto dev = std::make_unique<astrolabe::hal::VirtualRfDevice>(
            astrolabe::hal::VirtualUsrpProfile::X410, "SIM-X410-INC", imp);
        dev->set_tx_loopback(true);
        auto* dev_raw = dev.get();
        auto store = std::make_shared<astrolabe::SqliteCalibrationStore>(db_path.string());
        EXPECT_TRUE(store->initialize().has_value());
        astrolabe::HostEngine engine(std::move(dev), store);
        EXPECT_TRUE(engine.standards().register_module(astrolabe::standards::create_gprf_module()).has_value());
        EXPECT_TRUE(engine.initialize().has_value());
        astrolabe::scpi::ScpiRouter scpi(engine);

        EXPECT_TRUE(dev_raw->active_calibration_version() == 1);
        (void)scpi.execute_line("CAL:VSG:OFFS 5.18e9,50.0,1.5; :CAL:TXIQ 0.001,-0.002,0.01,0.02");
        EXPECT_TRUE(scpi.execute_line("CAL:COMM?") == std::optional<std::string>{"2"});
        const auto stat2 = scpi.execute_line("CAL:STAT?");
        EXPECT_TRUE(stat2.has_value() && stat2->find("vsa_pts=1,vsg_pts=1") != std::string::npos);

        // Closed-loop loopback at -10 dBm: BOTH VSA (+2.5 dB) and VSG (+1.5 dB) cals must be active!
        (void)scpi.execute_line(
            "VSA:FREQ 5.18e9; SRAT 10e6; BW 10e6; REFL -10; TIME 0.001; CAPT:COUN 4");
        (void)scpi.execute_line("VSG:FREQ 5.18e9; POW -10.0; PLAY:STAT ON,GPRF,\"tones=4;spacing_hz=250e3\"");
        (void)scpi.execute_line("GPRF:INIT chan_bw_hz=2e6,mode=GATED");
        const auto r = engine.last_result("GPRF");
        EXPECT_TRUE(r.has_value());
        EXPECT_TRUE(std::abs(ASTROLABE_EXPECT_METRIC(r, "POWER_RMS") - (-10.0)) < 0.15);
        EXPECT_TRUE(r->find_metric("GATED_POWER_RMS") != nullptr);
        EXPECT_TRUE(r->find_metric("CHANNEL_POWER") != nullptr);
        EXPECT_TRUE(std::abs(ASTROLABE_EXPECT_METRIC(r, "CHANNEL_POWER") - (-10.0)) < 0.25);

        // Verify RF_BURST trigger pass (-25 dBm threshold on -10 dBm signal) & timeout (+5 dBm threshold)
        (void)scpi.execute_line("VSA:CAPT:COUN 1; :VSA:TRIG:SOUR RF_BURST; :VSA:TRIG:LEV -25.0");
        EXPECT_TRUE(scpi.execute_line("VSA:TRIG:SOUR?") == std::optional<std::string>{"RF_BURST"});
        (void)scpi.execute_line("GPRF:INIT");
        EXPECT_TRUE(scpi.execute_line("SYST:ERR?")->rfind("0,", 0) == 0);

        (void)scpi.execute_line("VSA:TRIG:LEV 5.0; :GPRF:INIT");
        EXPECT_TRUE(scpi.execute_line("SYST:ERR?")->find("trigger timeout") != std::string::npos);

        // Verify EXTERNAL trigger is explicitly rejected with an error (not silently ignored!)
        (void)scpi.execute_line("VSA:TRIG:SOUR EXT; :GPRF:INIT");
        EXPECT_TRUE(scpi.execute_line("VSA:TRIG:SOUR?") == std::optional<std::string>{"EXTERNAL"});
        const auto ext_err = scpi.execute_line("SYST:ERR?");
        EXPECT_TRUE(ext_err.has_value() && ext_err->find("EXTERNAL") != std::string::npos);
        (void)scpi.execute_line("VSA:TRIG:SOUR IMM");

        // Verify finite VSG:PLAY:COUN 1 auto-stops after burst completes (loopback mode)
        (void)scpi.execute_line("VSG:PLAY:COUN 1; :VSG:PLAY:STAT ON,GPRF,\"duration_s=0.0002\"");
        (void)scpi.execute_line("VSA:TIME 0.001; :GPRF:INIT");
        EXPECT_FALSE(dev_raw->is_tx_active());

        // Verify finite VSG:PLAY:COUN 2 auto-stops via wall-clock deadline when tx_loopback == false!
        dev_raw->set_tx_loopback(false);
        (void)scpi.execute_line("VSG:PLAY:COUN 2; :VSG:PLAY:STAT ON,GPRF,\"duration_s=0.002\"");
        EXPECT_TRUE(dev_raw->is_tx_active());
        EXPECT_TRUE(astrolabe::test::wait_until([&]() { return !dev_raw->is_tx_active(); }, 500, 2));
        EXPECT_TRUE(scpi.execute_line("VSG:PLAY:STAT?") == std::optional<std::string>{"0"});
        dev_raw->set_tx_loopback(true);

        // Verify per-channel CAL:TXIQDC pre-distortion cancels modulator LO leakage & IQ mirror image!
        {
            astrolabe::hal::VirtualHwImpairments tx_imp{};
            tx_imp.rx_gain_error_db = 0.0;
            tx_imp.lo_freq_error_ppm = 0.0;
            tx_imp.noise_floor_dbm_hz = -170.0;
            tx_imp.tx_dc_offset = astrolabe::ComplexF(0.25f, -0.18f);
            tx_imp.tx_iq_gain_imbal = 0.12;
            tx_imp.tx_iq_phase_imbal_rad = 0.10;
            dev_raw->set_impairments(tx_imp);

            (void)scpi.execute_line("CAL:CLE; :CAL:COMM");
            // Transmit +1.5 MHz single-sideband CW tone on channel 1
            (void)scpi.execute_line(
                "VSA:CHAN 1; :VSA:FREQ 5.18e9; :VSA:SRAT 10e6; :VSA:BW 10e6; :VSA:REFL 0; :VSA:TIME 0.002");
            (void)scpi.execute_line(
                "VSG:CHAN 1; :VSG:FREQ 5.18e9; :VSG:POW -10.0; :VSG:PLAY:COUN 0; "
                ":VSG:PLAY:STAT ON,GPRF,\"offset_hz=1.5e6\"");

            auto bin_peak = [&](const astrolabe::SpectrumTrace& tr, double target_hz) {
                float best = -200.0f;
                for (std::size_t i = 0; i < tr.power_dbm.size(); ++i) {
                    const double f = tr.start_freq_hz +
                                     (static_cast<double>(i) + 0.5) * tr.bin_spacing_hz;
                    if (std::abs(f - target_hz) <= 150e3) best = std::max(best, tr.power_dbm[i]);
                }
                return best;
            };

            const auto pre_sp = engine.capture_stitched_spectrum(5.18e9, 8e6, 50e3);
            EXPECT_TRUE(pre_sp.has_value());
            const float pre_dc = bin_peak(*pre_sp, 5.1800e9);
            const float pre_img = bin_peak(*pre_sp, 5.1785e9);
            // Uncalibrated TX must exhibit strong LO leakage (> -25 dBm) & image spur (> -35 dBm)
            EXPECT_TRUE(pre_dc > -25.0f);
            EXPECT_TRUE(pre_img > -35.0f);

            // Apply per-channel CAL:TXIQDC on channel 1 and commit -> spurs suppressed by > 35 dB!
            (void)scpi.execute_line("CAL:TXIQDC 0.25,-0.18,0.10,0.12,1; :CAL:COMM; :GPRF:INIT");
            const auto post_gprf = engine.last_result("GPRF");
            EXPECT_TRUE(post_gprf.has_value());
            EXPECT_TRUE(std::abs(ASTROLABE_EXPECT_METRIC(post_gprf, "POWER_RMS") - (-10.0)) < 0.1);
            EXPECT_TRUE(std::abs(ASTROLABE_EXPECT_METRIC(post_gprf, "FREQ_ERROR") - 1.5e6) < 1.0);
            const auto post_sp = engine.capture_stitched_spectrum(5.18e9, 8e6, 50e3);
            EXPECT_TRUE(post_sp.has_value());
            const float post_sig = bin_peak(*post_sp, 5.1815e9);
            const float post_dc = bin_peak(*post_sp, 5.1800e9);
            const float post_img = bin_peak(*post_sp, 5.1785e9);
            EXPECT_TRUE(std::abs(post_sig - (-10.0f)) < 2.0f);
            EXPECT_TRUE(post_dc < pre_dc - 35.0f);
            EXPECT_TRUE(post_img < pre_img - 35.0f);
            (void)scpi.execute_line("VSG:PLAY:STAT OFF; :VSA:CHAN 0; :VSG:CHAN 0");
            dev_raw->set_impairments(imp);
        }

        // Rollback via CAL:ACTivate 1 -> restores ver 1 (vsa_pts=1,vsg_pts=0)
        (void)scpi.execute_line("CAL:ACT 1");
        EXPECT_TRUE(dev_raw->active_calibration_version() == 1);
        EXPECT_TRUE(scpi.execute_line("CAL:STAT?")->find("vsa_pts=1,vsg_pts=0") != std::string::npos);
    }

    fs::remove(db_path, ec);
}

// 7. Verify per-board dynamic gain ranges, direct gain-step sweeps, saturation-knee completion
//    (continuing smoothly to subsequent cal items without halting), cross-step iterative TX
//    gain lookup, and runtime "Signal overdriven" / "Signal underdriven" actionable guidance!
TEST(GprfAndHotCalLoopbackTest, GainSweepSaturationAndOverdriveGuidance) {
    namespace fs = std::filesystem;
    const auto db_path = astrolabe::test::unique_temp_path("astrolabe_gain_sat_cal.db");
    std::error_code ec;
    fs::remove(db_path, ec);

    astrolabe::hal::VirtualHwImpairments imp;
    imp.rx_gain_error_db = -2.5;
    imp.rx_gain_nonlinear_db_per_10db = -0.8; // Nonlinear RX gain step slope
    imp.rx_saturation_gain_db = 50.0;         // RX front-end saturates above 50 dB
    imp.tx_gain_error_db = -3.0;
    imp.tx_gain_nonlinear_db_per_10db = -1.2; // Nonlinear TX DSA step slope
    imp.tx_saturation_gain_db = 60.0;         // TX PA saturates above 60 dB
    imp.lo_freq_error_ppm = 1.5;
    imp.noise_floor_dbm_hz = -165.0;

    auto dev = std::make_unique<astrolabe::hal::VirtualRfDevice>(
        astrolabe::hal::VirtualUsrpProfile::B200, "SIM-B200-GAINSAT", imp);
    // Use -30 dBm calibration tone so VSA ADC (full-scale = 36 - gain_db) stays unclipped up to 60 dB,
    // isolating pure analog LNA compression above rx_saturation_gain_db = 50 dB!
    dev->set_virtual_dut_tones({astrolabe::hal::VirtualRfTone{5.180001e9, -30.0, 0.2}});
    auto* dev_raw = dev.get();

    auto store = std::make_shared<astrolabe::SqliteCalibrationStore>(db_path.string());
    EXPECT_TRUE(store->initialize().has_value());
    astrolabe::HostEngine engine(std::move(dev), store);
    EXPECT_TRUE(engine.standards().register_module(astrolabe::standards::create_gprf_module()).has_value());
    EXPECT_TRUE(engine.initialize().has_value());

    astrolabe::scpi::ScpiRouter scpi(engine);
    // Verify B200 board-specific hardware gain ranges (RX 0..76 dB, TX 0..89.75 dB)
    const auto hw_cap = scpi.execute_line("HW:CAP?");
    EXPECT_TRUE(hw_cap.has_value());
    EXPECT_TRUE(hw_cap->find("rx_gain_db=0.00..76.00") != std::string::npos);
    EXPECT_TRUE(hw_cap->find("tx_gain_db=0.00..89.75") != std::string::npos);

    (void)scpi.execute_line(
        "VSA:FREQ 5.18e9; :VSA:SRAT 10e6; :VSA:BW 10e6; :VSA:REFL -20; :VSA:TIME 0.001");
    (void)scpi.execute_line("VSG:FREQ 5.18e9; :VSG:POW -10.0; :CAL:CLE");

    // A) Direct VSA gain sweep: 10..50 dB are LINEAR; 60 dB hits saturation knee -> returns
    //    SATURATED,50.00 with ZERO SCPI error, so the script exits VSA loop & continues!
    int vsa_linear_count = 0;
    bool vsa_saw_saturated = false;
    for (double g : {10.0, 20.0, 30.0, 40.0, 50.0, 60.0, 70.0}) {
        const auto resp = scpi.execute_line("CAL:VSA:MEAS? -30.0,AUTO," + std::to_string(g));
        EXPECT_TRUE(resp.has_value() && *resp != "ERROR");
        if (resp && resp->find(",SATURATED,") != std::string::npos) {
            vsa_saw_saturated = true;
            EXPECT_TRUE(resp->find(",SATURATED,50.00") != std::string::npos);
            break; // Usable VSA gain range finished -> move on to VSG calibration!
        }
        ++vsa_linear_count;
    }
    EXPECT_TRUE(vsa_linear_count == 5);
    EXPECT_TRUE(vsa_saw_saturated);
    EXPECT_TRUE(scpi.execute_line("SYST:ERR?")->rfind("0,", 0) == 0);

    // B) Continue directly to VSG gain sweep: 30..60 dB are LINEAR; 70 dB hits PA saturation ->
    //    returns SATURATED,60.00 with ZERO SCPI error, then continues to FREQ cal & COMMIT!
    int vsg_linear_count = 0;
    bool vsg_saw_saturated = false;
    for (double g : {30.0, 40.0, 50.0, 60.0, 70.0, 80.0}) {
        (void)scpi.execute_line("CAL:VSG:CW ON,0," + std::to_string(g));
        const double sa_dbm = dev_raw->effective_tx_power_dbm(0);
        const auto resp = scpi.execute_line("CAL:VSG:MEAS? " + std::to_string(sa_dbm));
        EXPECT_TRUE(resp.has_value() && *resp != "ERROR");
        if (resp && resp->find(",SATURATED,") != std::string::npos) {
            vsg_saw_saturated = true;
            EXPECT_TRUE(resp->find(",SATURATED,60.00") != std::string::npos);
            break; // Usable VSG gain range finished -> move on to FREQ cal!
        }
        ++vsg_linear_count;
    }
    (void)scpi.execute_line("CAL:VSG:CW OFF");
    EXPECT_TRUE(vsg_linear_count == 4);
    EXPECT_TRUE(vsg_saw_saturated);
    EXPECT_TRUE(scpi.execute_line("SYST:ERR?")->rfind("0,", 0) == 0);

    // C) Continue calibrating FREQ PPM and commit all items atomically!
    const auto fcal = scpi.execute_line("CAL:FREQ:MEAS? 1000.0");
    EXPECT_TRUE(fcal.has_value() && *fcal != "ERROR");
    EXPECT_TRUE(scpi.execute_line("CAL:COMM?") == std::optional<std::string>{"1"});
    // Only the 5 linear VSA points + 4 linear VSG points must be in the active table (saturated skipped!)
    const auto stat = scpi.execute_line("CAL:STAT?");
    EXPECT_TRUE(stat.has_value() && stat->find("vsa_pts=5,vsg_pts=4") != std::string::npos);

    // D) Verify cross-step iterative TX lookup & 2D RX gain interpolation accuracy (< 0.05 dB)!
    //    At VSG:POW -10.0 (base_gain = 50 dB), offset(50)=+3.0 pushes hardware gain to ~53.41 dB,
    //    where TX step slope (-1.2 dB/10 dB) adds another -0.41 dB hardware loss. Fixed-point
    //    iteration solves G* = 50 + offset(G*) = 53.41 dB -> exact -10.00 dBm port output!
    dev_raw->set_tx_loopback(true);
    (void)scpi.execute_line("VSA:REFL -15.0; :VSG:POW -10.0; :VSG:PLAY:STAT ON,GPRF; :GPRF:INIT");
    EXPECT_TRUE(std::abs(dev_raw->effective_tx_power_dbm(0) - (-10.0)) < 0.02);
    EXPECT_TRUE(std::abs(ASTROLABE_EXPECT_METRIC(engine.last_result("GPRF"), "POWER_RMS") - (-10.0)) < 0.05);

    // Also verify explicit VSA:GAIN (including low manual gain 0..15 dB on B200 -> B1!) and VSG:GAIN
    (void)scpi.execute_line("VSA:GAIN 35.0");
    EXPECT_TRUE(scpi.execute_line("VSA:GAIN?") == std::optional<std::string>{"35.00"});
    EXPECT_TRUE(scpi.execute_line("VSA:GAIN:EFF?") == std::optional<std::string>{"35.00"});
    (void)scpi.execute_line("GPRF:INIT");
    EXPECT_TRUE(std::abs(ASTROLABE_EXPECT_METRIC(engine.last_result("GPRF"), "POWER_RMS") - (-10.0)) < 0.05);

    // B1 regression: low manual VSA:GAIN 0 dB & 15 dB on B200 MUST NOT trigger false pre-capture overdrive!
    (void)scpi.execute_line("VSG:POW -5.0; :VSG:PLAY:STAT ON,GPRF");
    (void)scpi.execute_line("VSA:GAIN 15.0; :GPRF:INIT");
    EXPECT_TRUE(scpi.execute_line("SYST:ERR?")->rfind("0,", 0) == 0);
    EXPECT_TRUE(std::abs(ASTROLABE_EXPECT_METRIC(engine.last_result("GPRF"), "POWER_RMS") - (-5.0)) < 0.08);
    (void)scpi.execute_line("VSA:GAIN 0.0; :GPRF:INIT");
    EXPECT_TRUE(scpi.execute_line("SYST:ERR?")->rfind("0,", 0) == 0);
    EXPECT_TRUE(std::abs(ASTROLABE_EXPECT_METRIC(engine.last_result("GPRF"), "POWER_RMS") - (-5.0)) < 1.0);

    // B2/S3 regression: manual VSG:GAIN 45 dB (< 60 dB ceiling) succeeds; VSG:GAIN 65 dB (> 60 dB ceiling)
    // is rejected by tx_gain_ceilings and its "How to fix:" explicitly cites VSG:GAIN!
    (void)scpi.execute_line("VSG:GAIN 45.0; :VSG:PLAY:STAT ON,GPRF");
    EXPECT_TRUE(scpi.execute_line("SYST:ERR?")->rfind("0,", 0) == 0);
    EXPECT_TRUE(scpi.execute_line("VSG:GAIN:EFF?") == std::optional<std::string>{"45.00"});
    (void)scpi.execute_line("VSG:GAIN 65.0; :VSG:PLAY:STAT ON,GPRF");
    const auto err_vsg_gain = scpi.execute_line("SYST:ERR?");
    EXPECT_TRUE(err_vsg_gain.has_value() && err_vsg_gain->find("Signal overdriven") != std::string::npos &&
          err_vsg_gain->find("VSG:GAIN") != std::string::npos);

    // S4 regression: VSA:MASK:AGAI ON clamps outer-shoulder +20 dB boost to rx_gain_ceilings (50 dB)!
    (void)scpi.execute_line("VSG:GAIN AUTO; :VSG:POW -15.0; :VSG:PLAY:STAT ON,GPRF");
    (void)scpi.execute_line("VSA:GAIN AUTO; :VSA:REFL -20.0; :VSA:MASK:AGAI ON");
    const auto stit_agai = scpi.execute_line("VSA:SPEC:STIT? 80e6,100e3");
    EXPECT_TRUE(stit_agai.has_value() && stit_agai->rfind("2,", 0) == 0);
    EXPECT_TRUE(scpi.execute_line("SYST:ERR?")->rfind("0,", 0) == 0);

    (void)scpi.execute_line("VSA:MASK:AGAI OFF; :VSA:GAIN AUTO; :VSG:PLAY:STAT OFF");
    EXPECT_TRUE(scpi.execute_line("VSA:GAIN?") == std::optional<std::string>{"AUTO"});

    // FS-1 regression: VSG:GAIN:EFF? in AUTO mode includes VSG fixture/override path loss!
    (void)scpi.execute_line("VSG:GAIN AUTO; :VSG:POW -20.0; :VSG:LOSS 0.0");
    const double g_loss0 = std::stod(*scpi.execute_line("VSG:GAIN:EFF?"));
    (void)scpi.execute_line("VSG:LOSS 5.0");
    const double g_loss5 = std::stod(*scpi.execute_line("VSG:GAIN:EFF?"));
    EXPECT_TRUE(std::abs((g_loss5 - g_loss0) - 5.0) < 1e-2);
    (void)scpi.execute_line("VSG:LOSS AUTO");

    // E) Verify runtime "Signal overdriven" & "Signal underdriven" diagnostics + "How to fix:"!
    dev_raw->set_tx_loopback(false);
    // 1) VSA Overdriven (exceeding empirically calibrated 50 dB linear ceiling: REFL=-25 -> gain=55 dB)
    (void)scpi.execute_line("VSA:REFL -25.0; :GPRF:INIT");
    const auto err_vsa_over = scpi.execute_line("SYST:ERR?");
    EXPECT_TRUE(err_vsa_over.has_value() && err_vsa_over->rfind("-222,", 0) == 0 &&
          err_vsa_over->find("Signal overdriven") != std::string::npos &&
          err_vsa_over->find("How to fix:") != std::string::npos);

    // 2) VSA Underdriven (weak -98 dBm signal at VSA:REFL -10 dBm)
    dev_raw->set_virtual_dut_tones({astrolabe::hal::VirtualRfTone{5.180001e9, -98.0, 0.0}});
    (void)scpi.execute_line("VSA:REFL -10.0; :GPRF:INIT");
    const auto err_vsa_under = scpi.execute_line("SYST:ERR?");
    EXPECT_TRUE(err_vsa_under.has_value() && err_vsa_under->rfind("-222,", 0) == 0 &&
          err_vsa_under->find("Signal underdriven") != std::string::npos &&
          err_vsa_under->find("How to fix:") != std::string::npos);

    // 3) VSG Overdriven (exceeding empirically calibrated 60 dB PA linear ceiling)
    (void)scpi.execute_line("VSG:POW 0.0; :VSG:PLAY:STAT ON,GPRF");
    const auto err_vsg_over = scpi.execute_line("SYST:ERR?");
    EXPECT_TRUE(err_vsg_over.has_value() && err_vsg_over->rfind("-222,", 0) == 0 &&
          err_vsg_over->find("Signal overdriven") != std::string::npos &&
          err_vsg_over->find("How to fix:") != std::string::npos);

    // 4) VSG Underdriven (excessive digital DAC backoff below minimum TX gain)
    (void)scpi.execute_line("VSG:POW -95.0; :VSG:PLAY:STAT ON,GPRF");
    const auto err_vsg_under = scpi.execute_line("SYST:ERR?");
    EXPECT_TRUE(err_vsg_under.has_value() && err_vsg_under->rfind("-222,", 0) == 0 &&
          err_vsg_under->find("Signal underdriven") != std::string::npos &&
          err_vsg_under->find("How to fix:") != std::string::npos);

    std::cout << "[Loopback] Gain-Step Sweep, Saturation Completion & Over/Underdriven Guidance OK!\n";
    fs::remove(db_path, ec);
}

TEST(GprfAndHotCalLoopbackTest, DualToneUnitRmsContract) {
    auto mod = astrolabe::standards::create_gprf_module();
    auto gen = mod->create_waveform_generator();
    EXPECT_TRUE(gen != nullptr);
    if (!gen) return;

    // Distinct dual-tone: unit-RMS and ~3.01 dB PAPR
    auto wf = gen->generate({
        {"mode", "dual"},
        {"offset_hz", "500000"},
        {"offset2_hz", "1500000"},
        {"srate", "20e6"},
        {"duration_s", "0.0005"},
    });
    EXPECT_TRUE(wf.has_value());
    if (wf) {
        double sum_sq = 0.0;
        double max_sq = 0.0;
        for (const auto& s : wf->samples) {
            const double p = static_cast<double>(s.real()) * s.real() +
                             static_cast<double>(s.imag()) * s.imag();
            sum_sq += p;
            if (p > max_sq) max_sq = p;
        }
        const double mean_sq = sum_sq / static_cast<double>(wf->samples.size());
        EXPECT_TRUE(std::abs(std::sqrt(mean_sq) - 1.0) < 1e-3);
        EXPECT_TRUE(std::abs(wf->papr_db - 3.0103) < 0.05);
        EXPECT_TRUE(std::abs(10.0 * std::log10(max_sq / mean_sq) - 3.0103) < 0.05);
    }

    // Coincident dual-tone: MUST still be unit-RMS (0 dB PAPR), NOT +3 dB hot!
    auto wf_same = gen->generate({
        {"mode", "dual"},
        {"offset_hz", "500000"},
        {"offset2_hz", "500000"},
        {"srate", "20e6"},
        {"duration_s", "0.0005"},
    });
    EXPECT_TRUE(wf_same.has_value());
    if (wf_same) {
        double sum_sq = 0.0;
        for (const auto& s : wf_same->samples) {
            sum_sq += static_cast<double>(s.real()) * s.real() +
                      static_cast<double>(s.imag()) * s.imag();
        }
        const double rms = std::sqrt(sum_sq / static_cast<double>(wf_same->samples.size()));
        EXPECT_TRUE(std::abs(rms - 1.0) < 1e-4);
        EXPECT_TRUE(std::abs(wf_same->papr_db) < 0.05);
    }
}

} // namespace

