#include <astrolabe/cal/calibration_store.hpp>
#include <astrolabe/core/async_logger.hpp>
#include <astrolabe/core/host_engine.hpp>
#include <astrolabe/hal/virtual/virtual_rf_device.hpp>
#include <astrolabe/scpi/scpi_router.hpp>
#include <astrolabe/standards/gprf/gprf_module.hpp>

#include <cmath>
#include <filesystem>
#include <iostream>

namespace {

int g_failures = 0;

void check(bool cond, const char* expr, const char* file, int line) {
    if (!cond) {
        std::cerr << "[FAIL] " << file << ":" << line << " -> " << expr << "\n";
        ++g_failures;
    }
}

#define CHECK(expr) check((expr), #expr, __FILE__, __LINE__)

// 1. Verify GPRF CW Power + Sub-Hz Frequency Error + Zero-Restart Atomic Calibration Hot-Reload
void test_gprf_and_zero_restart_hot_calibration() {
    const auto db_path = std::filesystem::temp_directory_path() / "astrolabe_loopback_cal.db";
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
    CHECK(store->initialize().has_value());

    astrolabe::HostEngine engine(std::move(dev), store);
    CHECK(engine.standards().register_module(astrolabe::standards::create_gprf_module()).has_value());
    CHECK(engine.initialize().has_value());

    astrolabe::scpi::ScpiRouter scpi(engine);
    CHECK(scpi.execute_line("VSA:FREQ 5.18e9; :VSA:SRAT 10e6; :VSA:BW 10e6; :VSA:REFL 0; :VSA:TIME 0.002") == std::nullopt);

    // Before calibration: errors must reflect uncalibrated hardware
    (void)scpi.execute_line("GPRF:INIT");
    const auto pre_pow = engine.last_result("GPRF")->find_metric("POWER_RMS")->value;
    const auto pre_ferr = engine.last_result("GPRF")->find_metric("FREQ_ERROR")->value;
    CHECK(std::abs(pre_pow - (-10.0)) > 2.5);   // ~-13.25 dBm before cal
    CHECK(std::abs(pre_ferr - 1250.0) > 9000.0); // ~-9110 Hz due to +2 ppm LO error

    // Perform live calibration via SCPI + CAL:COMMIT (NO HOST RESTART!)
    (void)scpi.execute_line("CAL:RX:OFFS 5.18e9,30.0,3.25");
    (void)scpi.execute_line("CAL:FREQ:PPM 2.0");
    (void)scpi.execute_line("CAL:IQDC 0.02,-0.015,0.02,0.03");
    const auto commit_ver = scpi.execute_line("CAL:COMM?");
    CHECK(commit_ver.has_value() && *commit_ver == "1");
    CHECK(dev_raw->active_calibration_version() == 1);

    // Immediately re-measure WITHOUT restarting HostEngine!
    (void)scpi.execute_line("GPRF:INIT");
    const auto post_pow = engine.last_result("GPRF")->find_metric("POWER_RMS")->value;
    const auto post_ferr = engine.last_result("GPRF")->find_metric("FREQ_ERROR")->value;
    std::cout << "[Loopback] Post-Hot-Cal GPRF Power=" << post_pow
              << " dBm (true -10.0), FreqErr=" << post_ferr << " Hz (true 1250.0)\n";
    CHECK(std::abs(post_pow - (-10.0)) < 0.05);
    CHECK(std::abs(post_ferr - 1250.0) < 0.25);

    // Add 2.5 dB external fixture cable loss live -> immediate +2.5 dB effect without restart!
    (void)scpi.execute_line("ROUT:PORT1:LOSS:ADD 5.18e9,2.5");
    (void)scpi.execute_line("GPRF:INIT");
    const auto loss_pow = engine.last_result("GPRF")->find_metric("POWER_RMS")->value;
    CHECK(std::abs(loss_pow - (-7.5)) < 0.05);

    // Verify dynamic range guardrails report IEEE 488.2 -222 errors via SYST:ERR?
    // A) Overload (DUT blasts +15 dBm when REFL=0 dBm -> ADC saturates!)
    dev_raw->set_virtual_dut_tones({astrolabe::hal::VirtualRfTone{5.18000125e9, 15.0, 0.0}});
    (void)scpi.execute_line("GPRF:INIT");
    const auto err_overload = scpi.execute_line("SYST:ERR?");
    CHECK(err_overload.has_value() && err_overload->find("-222") != std::string::npos &&
          err_overload->find("overload") != std::string::npos);

    // B) Underload (DUT whispers -98 dBm -> buried below noise/ADC dynamic floor!)
    dev_raw->set_virtual_dut_tones({astrolabe::hal::VirtualRfTone{5.18000125e9, -98.0, 0.0}});
    (void)scpi.execute_line("GPRF:INIT");
    const auto err_underload = scpi.execute_line("SYST:ERR?");
    CHECK(err_underload.has_value() && err_underload->find("-222") != std::string::npos &&
          err_underload->find("underload") != std::string::npos);

    // C) Pre-capture signal-vs-hardware EVM floor mismatch (requesting -55 dB floor on -50 dB X410)
    dev_raw->set_virtual_dut_tones({astrolabe::hal::VirtualRfTone{5.18000125e9, -10.0, 0.0}});
    (void)scpi.execute_line("GPRF:INIT req_evm_db=-55.0");
    const auto err_evm = scpi.execute_line("SYST:ERR?");
    CHECK(err_evm.has_value() && err_evm->find("-222") != std::string::npos &&
          err_evm->find("EVM") != std::string::npos);

    std::filesystem::remove(db_path, ec);
}

// 2. Verify Virtual B200 (56 MHz) automatically splits an 80 MHz spectrum into
//    Left 40 MHz + Right 40 MHz and stitches them seamlessly!
void test_b200_left_right_segmented_spectrum_stitching() {
    const auto db_path = std::filesystem::temp_directory_path() / "astrolabe_b200_stitch.db";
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
    CHECK(store->initialize().has_value());

    astrolabe::HostEngine engine(std::move(b200), store);
    CHECK(engine.standards().register_module(astrolabe::standards::create_gprf_module()).has_value());
    CHECK(engine.initialize().has_value());

    // Ensure B200 rejects single-shot 80 MHz EVM capture!
    auto cfg = engine.vsa_config();
    cfg.center_freq_hz = 5.210e9;
    cfg.bandwidth_hz = 80e6;
    cfg.sample_rate_hz = 50e6;
    cfg.ref_level_dbm = -10.0;
    cfg.capture_time_s = 0.001;
    cfg.stitch_mode = astrolabe::StitchMode::Off;
    engine.set_vsa_config(cfg);
    CHECK(!engine.capture_stitched_spectrum(5.210e9, 80e6, 100e3).has_value());

    // Now enable StitchMode::Auto -> B200 splits into Left 40 MHz + Right 40 MHz and stitches!
    cfg.stitch_mode = astrolabe::StitchMode::Auto;
    engine.set_vsa_config(cfg);
    auto spec_res = engine.capture_stitched_spectrum(5.210e9, 80e6, 100e3);
    CHECK(spec_res.has_value());
    CHECK(spec_res->stitched_segments == 2); // Exactly Left half + Right half!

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
    CHECK(std::abs(left_peak - (-12.0f)) < 1.0f);
    CHECK(std::abs(right_peak - (-18.0f)) < 1.0f);

    std::filesystem::remove(db_path, ec);
}

// 3. Verify SCPI Log toggle (OFF by default, ON/OFF dynamically via SCPI)
void test_scpi_log_control() {
    namespace fs = std::filesystem;
    const auto db_path = fs::temp_directory_path() / "astrolabe_log_test.db";
    const auto log_dir = fs::temp_directory_path() / "astrolabe_scpi_logs";
    std::error_code ec;
    fs::remove(db_path, ec);
    fs::remove_all(log_dir, ec);

    auto dev = std::make_unique<astrolabe::hal::VirtualRfDevice>(
        astrolabe::hal::VirtualUsrpProfile::X410, "SIM-LOG");
    auto store = std::make_shared<astrolabe::SqliteCalibrationStore>(db_path.string());
    CHECK(store->initialize().has_value());
    astrolabe::HostEngine engine(std::move(dev), store);
    CHECK(engine.initialize().has_value());

    astrolabe::scpi::ScpiRouter scpi(engine);
    CHECK(scpi.execute_line("SYST:LOG:STAT?") == std::optional<std::string>{"0"});
    (void)scpi.execute_line("SYST:LOG:DIR \"" + log_dir.string() + "\"");
    (void)scpi.execute_line("SYST:LOG:STAT ON");
    CHECK(scpi.execute_line("SYST:LOG:STAT?") == std::optional<std::string>{"1"});
    (void)scpi.execute_line("*IDN?");
    astrolabe::AsyncLogger::global().flush();
    const auto st = astrolabe::AsyncLogger::global().stats();
    CHECK(st.written_count >= 2);
    CHECK(!st.active_file.empty() && fs::exists(st.active_file));

    (void)scpi.execute_line("SYST:LOG:STAT OFF");
    CHECK(scpi.execute_line("SYST:LOG:STAT?") == std::optional<std::string>{"0"});

    fs::remove(db_path, ec);
    fs::remove_all(log_dir, ec);
}

} // namespace

int main() {
    test_gprf_and_zero_restart_hot_calibration();
    test_b200_left_right_segmented_spectrum_stitching();
    test_scpi_log_control();

    if (g_failures == 0) {
        std::cout << "[PASS] All loopback_gprf_and_hotcal tests passed!\n";
        return 0;
    }
    std::cerr << "[FAIL] " << g_failures << " loopback test check(s) failed.\n";
    return 1;
}
