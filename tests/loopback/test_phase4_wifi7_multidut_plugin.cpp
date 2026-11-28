#include <astrolabe/cal/calibration_store.hpp>
#include <astrolabe/core/host_engine.hpp>
#include <astrolabe/hal/virtual/virtual_rf_device.hpp>
#include <astrolabe/scpi/scpi_router.hpp>
#include <astrolabe/standards/gprf/gprf_module.hpp>
#include <astrolabe/standards/wifi/wifi_module.hpp>

#include <chrono>
#include <cmath>
#include <filesystem>
#include <iostream>
#include <numbers>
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

astrolabe::CalibratedIqBurst apply_siso(const astrolabe::IdealBasebandWaveform& wf,
                                        double power_dbm,
                                        double cfo_hz,
                                        double center_freq_hz) {
    astrolabe::CalibratedIqBurst b;
    b.meta.center_freq_hz = center_freq_hz;
    b.meta.sample_rate_hz = wf.sample_rate_hz;
    b.meta.bandwidth_hz = wf.occupied_bw_hz;
    b.meta.num_channels = 1;
    b.meta.samples_per_channel = wf.samples.size();
    b.meta.calibration_version = 1;
    b.samples.resize(wf.samples.size());

    const float amp = static_cast<float>(std::pow(10.0, power_dbm / 20.0));
    const double dphi = 2.0 * std::numbers::pi * cfo_hz / wf.sample_rate_hz;
    for (std::size_t n = 0; n < wf.samples.size(); ++n) {
        const double ph = dphi * static_cast<double>(n) + 0.2;
        b.samples[n] = wf.samples[n] *
                       astrolabe::ComplexF(static_cast<float>(std::cos(ph)),
                                           static_cast<float>(std::sin(ph))) *
                       amp;
    }
    return b;
}

void test_wifi6_11ax_and_wifi7_11be_320m_4096qam() {
    auto wifi = astrolabe::standards::create_wifi_module();
    auto gen = wifi->create_waveform_generator();
    auto demod = wifi->create_demodulator();

    struct Case {
        std::string label;
        astrolabe::ParameterMap gen_params;
        double cfo_hz;
        std::string expect_std;
        int expect_bw;
        int expect_mcs;
    };

    const std::vector<Case> cases = {
        {"11ax HE 20M MCS11 (1024-QAM)",
         {{"std", "11ax"}, {"bw", "20"}, {"mcs", "11"}, {"gi", "1.6"}, {"len", "1024"}},
         6400.0, "WIFI_11AX", 20, 11},
        {"11ax HE 80M MCS11 (1024-QAM, 0.8us GI)",
         {{"std", "11ax"}, {"bw", "80"}, {"mcs", "11"}, {"gi", "0.8"}, {"len", "2048"}},
         -9200.0, "WIFI_11AX", 80, 11},
        {"11ax HE 20M Partial Single-RU 26-tone TB",
         {{"std", "11ax"}, {"bw", "20"}, {"mcs", "9"}, {"ru", "26"}, {"ru_idx", "3"}, {"len", "256"}},
         2500.0, "WIFI_11AX", 20, 9},
        {"11be EHT 160M MCS13 (4096-QAM)",
         {{"std", "11be"}, {"bw", "160"}, {"mcs", "13"}, {"gi", "1.6"}, {"len", "4096"}},
         14500.0, "WIFI_11BE", 160, 13},
        {"11be EHT 320M MCS13 (4096-QAM, 4096-pt FFT)",
         {{"std", "11be"}, {"bw", "320"}, {"mcs", "13"}, {"gi", "0.8"}, {"len", "8192"}},
         -18500.0, "WIFI_11BE", 320, 13},
    };

    for (const auto& tc : cases) {
        auto wf = gen->generate(tc.gen_params);
        CHECK(wf.has_value());
        if (!wf) {
            std::cerr << "  Gen failed (" << tc.label << "): " << wf.error().message << "\n";
            continue;
        }
        auto burst = apply_siso(*wf, -10.0, tc.cfo_hz, 6.265e9);

        const auto t0 = std::chrono::steady_clock::now();
        auto res = demod->analyze(burst, {{"mode", "auto"}});
        const auto t1 = std::chrono::steady_clock::now();
        const double ms = std::chrono::duration<double, std::milli>(t1 - t0).count();

        CHECK(res.has_value());
        if (!res) {
            std::cerr << "  Demod failed (" << tc.label << "): " << res.error().message << "\n";
            continue;
        }
        const double evm_db = res->find_metric("EVM_RMS_DB")->value;
        const double ferr = res->find_metric("FREQ_ERROR")->value;
        const int det_bw = static_cast<int>(res->find_metric("DETECTED_BW_MHZ")->value);
        const int det_mcs = static_cast<int>(res->find_metric("DETECTED_MCS")->value);
        std::cout << "[" << tc.label << "] std=" << res->standard << ", EVM=" << evm_db
                  << " dB, Ferr=" << ferr << " Hz (true " << tc.cfo_hz << "), detBW=" << det_bw
                  << ", detMCS=" << det_mcs << ", latency=" << ms << " ms, pass=" << res->pass << "\n";
        CHECK(res->standard == tc.expect_std);
        CHECK(det_bw == tc.expect_bw);
        CHECK(det_mcs == tc.expect_mcs);
        CHECK(evm_db < -55.0);
        CHECK(std::abs(ferr - tc.cfo_hz) < 150.0);
        CHECK(res->pass);
    }
}

void test_wifi7_320m_2x2_mimo_and_960m_stitched_mask() {
    namespace fs = std::filesystem;
    const auto tmp = fs::temp_directory_path() / "astrolabe_wifi7_mimo";
    std::error_code ec;
    fs::remove_all(tmp, ec);
    fs::create_directories(tmp, ec);

    astrolabe::hal::VirtualHwImpairments imp;
    imp.rx_gain_error_db = 0.0;
    imp.lo_freq_error_ppm = 0.0;
    imp.noise_floor_dbm_hz = -170.0;

    auto dev = std::make_unique<astrolabe::hal::VirtualRfDevice>(
        astrolabe::hal::VirtualUsrpProfile::X410, "SIM-X410-WIFI7", imp);
    dev->set_tx_loopback(true);
    dev->set_mimo_channel_matrix(2, 2, {
        astrolabe::ComplexF(0.92f,  0.08f), astrolabe::ComplexF(0.28f,  0.18f),
        astrolabe::ComplexF(-0.24f, 0.16f), astrolabe::ComplexF(0.88f, -0.12f),
    });

    auto store = std::make_shared<astrolabe::SqliteCalibrationStore>((tmp / "w7.db").string());
    CHECK(store->initialize().has_value());

    astrolabe::HostEngine engine(std::move(dev), store);
    CHECK(engine.standards().register_module(astrolabe::standards::create_wifi_module()).has_value());
    CHECK(engine.initialize().has_value());

    astrolabe::scpi::ScpiRouter scpi(engine);
    // 1. Wi-Fi 7 11be 320 MHz 2x2 Cross-Coupled MIMO 4096-QAM (MCS13)!
    (void)scpi.execute_line(
        "VSA:FREQ 6.265e9; :VSA:SRAT 320e6; :VSA:BW 320e6; :VSA:REFL 5; :VSA:TIME 0.00025; :VSA:CHAN 0,1");
    (void)scpi.execute_line("VSG:FREQ 6.265008e9; :VSG:POW -10.0");
    (void)scpi.execute_line(
        "VSG:WAVE:GEN \"" + (tmp / "eht320_2x2").string() +
        "\", WIFI, \"std=11be;bw=320;mcs=13;nss=2;gi=0.8;len=8192;srate=320e6;idle_us=30\"");
    (void)scpi.execute_line("VSG:PLAY:STAT ON; :WIFI:MODE AUTO; :WIFI:INIT mcs=13");

    const auto err = scpi.execute_line("SYST:ERR?");
    CHECK(err.has_value() && err->rfind("0,", 0) == 0);
    const auto res = engine.last_result("WIFI");
    CHECK(res.has_value());
    if (res) {
        const double evm = res->find_metric("EVM_RMS_DB")->value;
        const int nss = static_cast<int>(res->find_metric("DETECTED_NSS")->value);
        const int bw = static_cast<int>(res->find_metric("DETECTED_BW_MHZ")->value);
        const int mcs = static_cast<int>(res->find_metric("DETECTED_MCS")->value);
        std::cout << "[Wi-Fi 7 11be 320M 2x2 MIMO 4096-QAM] EVM=" << evm << " dB, BW=" << bw
                  << ", MCS=" << mcs << ", NSS=" << nss << ", pass=" << res->pass << "\n";
        CHECK(bw == 320 && mcs == 13 && nss == 2);
        CHECK(evm < -45.0);
        CHECK(res->pass);
    }

    // 2. X410 3-segment stitched 960 MHz full 3x-BW Spectral Mask for 320 MHz Wi-Fi 7!
    (void)scpi.execute_line("VSA:CHAN 0; :VSA:REFL 0; :VSA:TIME 0.0002; :VSA:MASK:STIT AUTO; :WIFI:MODE 11BE");
    const auto mask_rep = scpi.execute_line("WIFI:MASK:STIT? 320,960");
    CHECK(mask_rep.has_value());
    std::cout << "[X410 3-Segment 960MHz Wi-Fi 7 Mask] " << (mask_rep ? *mask_rep : "null") << "\n";
    CHECK(mask_rep->rfind("3,1,", 0) == 0); // Exactly 3 stitched segments, PASS=1!

    fs::remove_all(tmp, ec);
}

void test_multidut_parallel_and_lo_arbitration() {
    namespace fs = std::filesystem;
    const auto db = fs::temp_directory_path() / "astrolabe_multidut.db";
    std::error_code ec;
    fs::remove(db, ec);

    astrolabe::hal::VirtualHwImpairments imp;
    imp.rx_gain_error_db = 0.0;
    imp.lo_freq_error_ppm = 0.0;
    auto dev = std::make_unique<astrolabe::hal::VirtualRfDevice>(
        astrolabe::hal::VirtualUsrpProfile::X410, "SIM-X410-MDUT", imp);
    dev->set_virtual_dut_tones({
        {5.180001e9, -12.0, 0.0},
        {5.200001e9, -14.0, 0.2},
        {5.220001e9, -16.0, 0.4},
        {5.240001e9, -18.0, 0.6},
        {2.412001e9, -15.0, 0.1},
    });

    auto store = std::make_shared<astrolabe::SqliteCalibrationStore>(db.string());
    CHECK(store->initialize().has_value());
    astrolabe::HostEngine engine(std::move(dev), store);
    CHECK(engine.standards().register_module(astrolabe::standards::create_gprf_module()).has_value());
    CHECK(engine.initialize().has_value());

    astrolabe::scpi::ScpiRouter scpi(engine);
    (void)scpi.execute_line("VSA:SRAT 10e6; :VSA:BW 10e6; :VSA:REFL 0; :VSA:TIME 0.001");

    // Bind 4 independent DUT stations on X410's 4 channels within 60 MHz shared LO span -> TRUE PARALLEL!
    (void)scpi.execute_line("ROUT:INST1:BIND 0; :ROUT:INST1:CONF GPRF,5.18e9");
    (void)scpi.execute_line("ROUT:INST2:BIND 1; :ROUT:INST2:CONF GPRF,5.20e9");
    (void)scpi.execute_line("ROUT:INST3:BIND 2; :ROUT:INST3:CONF GPRF,5.22e9");
    (void)scpi.execute_line("ROUT:INST4:BIND 3; :ROUT:INST4:CONF GPRF,5.24e9");

    const auto par_rep = scpi.execute_line("ROUT:INST:PAR:RUN?");
    std::cout << "[Multi-DUT Parallel  ] " << (par_rep ? *par_rep : "null") << "\n";
    CHECK(par_rep.has_value() && par_rep->rfind("1,4,", 0) == 0);

    // Move INST4 to 2.412 GHz (span = 2.8 GHz > 320 MHz shared LO window) -> AUTO-SERIALIZED!
    (void)scpi.execute_line("ROUT:INST4:CONF GPRF,2.412e9");
    const auto ser_rep = scpi.execute_line("ROUT:INST:PAR:RUN?");
    std::cout << "[Multi-DUT LO Arbiter] " << (ser_rep ? *ser_rep : "null") << "\n";
    CHECK(ser_rep.has_value() && ser_rep->rfind("0,4,", 0) == 0);

    fs::remove(db, ec);
}

void test_external_c_abi_zigbee_plugin() {
    namespace fs = std::filesystem;
    const auto db = fs::temp_directory_path() / "astrolabe_zigbee_plugin.db";
    std::error_code ec;
    fs::remove(db, ec);

    astrolabe::hal::VirtualHwImpairments imp;
    imp.rx_gain_error_db = 0.0;
    imp.lo_freq_error_ppm = 0.0;
    imp.noise_floor_dbm_hz = -165.0;
    auto dev = std::make_unique<astrolabe::hal::VirtualRfDevice>(
        astrolabe::hal::VirtualUsrpProfile::B200, "SIM-B200-ZIGB", imp);
    // Constant-envelope 2.45 GHz + 1500 Hz tone representing clean O-QPSK carrier
    dev->set_virtual_dut_tones({{2.4500015e9, -15.0, 0.3}});

    auto store = std::make_shared<astrolabe::SqliteCalibrationStore>(db.string());
    CHECK(store->initialize().has_value());
    astrolabe::HostEngine engine(std::move(dev), store);
    CHECK(engine.initialize().has_value());

    // Dynamically load external C-ABI Zigbee plugin (.dylib / .so / .dll) at runtime!
    auto loaded = engine.standards().load_external_plugins_from_dir(ASTROLABE_PLUGINS_DIR);
    CHECK(loaded.has_value() && *loaded >= 1);

    astrolabe::scpi::ScpiRouter scpi(engine);
    const auto stds = scpi.execute_line("HW:STAN?");
    CHECK(stds.has_value() && stds->find("ZIGB") != std::string::npos);

    (void)scpi.execute_line("VSA:FREQ 2.45e9; :VSA:SRAT 8e6; :VSA:BW 8e6; :VSA:REFL -10; :VSA:TIME 0.001");
    (void)scpi.execute_line("ZIGB:INIT");
    const auto all_m = scpi.execute_line("FETC:ZIGB:ALL?");
    const auto pass = scpi.execute_line("FETC:ZIGB:PASS?");
    std::cout << "[External C-ABI Zigbee Plugin] " << (all_m ? *all_m : "null")
              << ", pass=" << (pass ? *pass : "null") << "\n";
    CHECK(pass.has_value() && *pass == "1");
    const auto last = engine.last_result("ZIGB");
    CHECK(last.has_value());
    CHECK(std::abs(last->find_metric("POWER_RMS")->value - (-15.0)) < 0.1);
    CHECK(std::abs(last->find_metric("FREQ_ERROR")->value - 1500.0) < 50.0);
    CHECK(last->find_metric("EVM_RMS_PCT")->value < 2.0);

    fs::remove(db, ec);
}

} // namespace

int main() {
    test_wifi6_11ax_and_wifi7_11be_320m_4096qam();
    test_wifi7_320m_2x2_mimo_and_960m_stitched_mask();
    test_multidut_parallel_and_lo_arbitration();
    test_external_c_abi_zigbee_plugin();

    if (g_failures == 0) {
        std::cout << "[PASS] All Phase 4 (Wi-Fi 6/7, Multi-DUT, External C-ABI Plugin) tests passed!\n";
        return 0;
    }
    std::cerr << "[FAIL] " << g_failures << " Phase 4 test check(s) failed.\n";
    return 1;
}
