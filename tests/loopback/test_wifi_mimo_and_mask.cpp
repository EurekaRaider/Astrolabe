#include <astrolabe/cal/calibration_store.hpp>
#include <astrolabe/core/host_engine.hpp>
#include <astrolabe/hal/virtual/virtual_rf_device.hpp>
#include <astrolabe/scpi/scpi_router.hpp>
#include <astrolabe/standards/wifi/wifi_module.hpp>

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

astrolabe::CalibratedIqBurst apply_siso_channel(const astrolabe::IdealBasebandWaveform& wf,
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
        const double ph = dphi * static_cast<double>(n) + 0.35;
        b.samples[n] = wf.samples[n] *
                       astrolabe::ComplexF(static_cast<float>(std::cos(ph)),
                                           static_cast<float>(std::sin(ph))) *
                       amp;
    }
    return b;
}

void test_wifi_11b_dsss_and_cck() {
    auto wifi = astrolabe::standards::create_wifi_module();
    auto gen = wifi->create_waveform_generator();
    auto demod = wifi->create_demodulator();

    for (const std::string rate : {"1", "2", "5.5", "11"}) {
        auto wf = gen->generate({{"std", "11b"}, {"rate", rate}, {"len", "128"}, {"srate", "44e6"}, {"idle_us", "20"}});
        CHECK(wf.has_value());
        auto burst = apply_siso_channel(*wf, -10.0, 3500.0, 2.412e9);
        auto res = demod->analyze(burst, {{"mode", "11b"}});
        CHECK(res.has_value());
        const double pwr = res->find_metric("POWER_RMS")->value;
        const double evm_db = res->find_metric("EVM_RMS_DB")->value;
        const double ferr = res->find_metric("FREQ_ERROR")->value;
        const double ph_rms = res->find_metric("PHASE_ERROR_RMS")->value;
        const double mask_ok = res->find_metric("MASK_PASS")->value;
        std::cout << "[Wi-Fi 11b " << rate << "M] Pwr=" << pwr << " dBm, EVM=" << evm_db
                  << " dB, Ferr=" << ferr << " Hz, PhaseRMS=" << ph_rms << " deg, Mask=" << mask_ok
                  << "\n";
        CHECK(std::abs(pwr - (-10.0)) < 0.25);
        CHECK(evm_db < -30.0);
        CHECK(std::abs(ferr - 3500.0) < 100.0);
        CHECK(ph_rms < 1.5);
        CHECK(mask_ok > 0.5);
        CHECK(res->pass);
    }
}

void test_wifi_ofdm_siso_11ag_11n_11ac() {
    auto wifi = astrolabe::standards::create_wifi_module();
    auto gen = wifi->create_waveform_generator();
    auto demod = wifi->create_demodulator();

    struct Case {
        std::string label;
        astrolabe::ParameterMap gen_params;
        double cfo_hz;
        int expect_bw;
        int expect_mcs;
    };

    const std::vector<Case> cases = {
        {"11a/g 20M MCS7 (64-QAM)",
         {{"std", "11ag"}, {"bw", "20"}, {"mcs", "7"}, {"len", "256"}, {"srate", "40e6"}},
         12300.0, 20, 7},
        {"11n 40M MCS7 LDPC SGI",
         {{"std", "11n"}, {"bw", "40"}, {"mcs", "7"}, {"coding", "ldpc"}, {"gi", "0.4"}, {"len", "512"}, {"srate", "80e6"}},
         -8700.0, 40, 7},
        {"11ac 80M MCS9 (256-QAM)",
         {{"std", "11ac"}, {"bw", "80"}, {"mcs", "9"}, {"coding", "ldpc"}, {"len", "1024"}, {"srate", "160e6"}},
         15400.0, 80, 9},
        {"11ac 160M MCS9 (256-QAM)",
         {{"std", "11ac"}, {"bw", "160"}, {"mcs", "9"}, {"coding", "ldpc"}, {"len", "2048"}, {"srate", "320e6"}},
         -21000.0, 160, 9},
    };

    for (const auto& tc : cases) {
        auto wf = gen->generate(tc.gen_params);
        CHECK(wf.has_value());
        auto burst = apply_siso_channel(*wf, -12.0, tc.cfo_hz, 5.180e9);
        // Auto-detect format, BW, and MCS directly from L-SIG / HT-SIG / VHT-SIG-A!
        auto res = demod->analyze(burst, {{"mode", "auto"}});
        CHECK(res.has_value());
        if (!res) {
            std::cerr << "  Error on " << tc.label << ": " << res.error().message << "\n";
            continue;
        }
        const double pwr = res->find_metric("POWER_RMS")->value;
        const double evm_db = res->find_metric("EVM_RMS_DB")->value;
        const double ferr = res->find_metric("FREQ_ERROR")->value;
        const double ph_rms = res->find_metric("PHASE_ERROR_RMS")->value;
        const int det_bw = static_cast<int>(res->find_metric("DETECTED_BW_MHZ")->value);
        const int det_mcs = static_cast<int>(res->find_metric("DETECTED_MCS")->value);
        const double mask_ok = res->find_metric("MASK_PASS")->value;

        std::cout << "[Wi-Fi " << tc.label << "] Pwr=" << pwr << " dBm, EVM=" << evm_db
                  << " dB, Ferr=" << ferr << " Hz (true " << tc.cfo_hz << "), PhaseRMS=" << ph_rms
                  << " deg, detBW=" << det_bw << ", detMCS=" << det_mcs << ", Mask=" << mask_ok
                  << "\n";
        CHECK(std::abs(pwr - (-12.0)) < 0.25);
        CHECK(evm_db < -50.0);
        CHECK(std::abs(ferr - tc.cfo_hz) < 150.0);
        CHECK(ph_rms < 0.25);
        CHECK(det_bw == tc.expect_bw);
        CHECK(det_mcs == tc.expect_mcs);
        CHECK(mask_ok > 0.5);
        CHECK(res->pass);
    }
}

void test_wifi_coherent_2x2_and_4x4_mimo_via_scpi() {
    namespace fs = std::filesystem;
    const auto tmp = fs::temp_directory_path() / "astrolabe_wifi_mimo";
    std::error_code ec;
    fs::remove_all(tmp, ec);
    fs::create_directories(tmp, ec);

    astrolabe::hal::VirtualHwImpairments imp;
    imp.rx_gain_error_db = 0.0;
    imp.lo_freq_error_ppm = 0.0;
    imp.noise_floor_dbm_hz = -168.0; // Low-noise bench for 256-QAM MIMO verification

    auto dev = std::make_unique<astrolabe::hal::VirtualRfDevice>(
        astrolabe::hal::VirtualUsrpProfile::X410, "SIM-X410-MIMO", imp);
    dev->set_tx_loopback(true);
    auto* dev_raw = dev.get();

    auto store = std::make_shared<astrolabe::SqliteCalibrationStore>((tmp / "mimo.db").string());
    CHECK(store->initialize().has_value());

    astrolabe::HostEngine engine(std::move(dev), store);
    CHECK(engine.standards().register_module(astrolabe::standards::create_wifi_module()).has_value());
    CHECK(engine.initialize().has_value());

    astrolabe::scpi::ScpiRouter scpi(engine);

    // ---- A. 2x2 Cross-Coupled MIMO (11ac 80 MHz MCS9 256-QAM) ----
    dev_raw->set_mimo_channel_matrix(2, 2, {
        astrolabe::ComplexF(0.90f,  0.10f), astrolabe::ComplexF(0.32f,  0.22f),
        astrolabe::ComplexF(-0.28f, 0.18f), astrolabe::ComplexF(0.85f, -0.15f),
    });
    (void)scpi.execute_line(
        "VSA:FREQ 5.210e9; :VSA:SRAT 80e6; :VSA:BW 80e6; :VSA:REFL 5; :VSA:TIME 0.00025; :VSA:CHAN 0,1");
    (void)scpi.execute_line("VSG:FREQ 5.2100075e9; :VSG:POW -10.0");
    (void)scpi.execute_line(
        "VSG:WAVE:GEN \"" + (tmp / "vht_2x2").string() +
        "\", WIFI, \"std=11ac;bw=80;mcs=9;nss=2;coding=ldpc;len=1024;srate=80e6;idle_us=30\"");
    (void)scpi.execute_line("VSG:PLAY:STAT ON; :WIFI:MODE AUTO; :WIFI:INIT");

    const auto err2 = scpi.execute_line("SYST:ERR?");
    CHECK(err2.has_value() && err2->rfind("0,", 0) == 0);
    const auto r2 = engine.last_result("WIFI");
    CHECK(r2.has_value());
    if (!r2) {
        std::cerr << "  2x2 MIMO err: " << (err2 ? *err2 : "none") << "\n";
        return;
    }
    const double evm2 = r2->find_metric("EVM_RMS_DB")->value;
    const double evm2_s0 = r2->find_metric("EVM_STREAM0_DB")->value;
    const double evm2_s1 = r2->find_metric("EVM_STREAM1_DB")->value;
    const int nss2 = static_cast<int>(r2->find_metric("DETECTED_NSS")->value);
    std::cout << "[Wi-Fi 2x2 MIMO 80M 256-QAM] EVM=" << evm2 << " dB (SS0=" << evm2_s0
              << ", SS1=" << evm2_s1 << "), NSS=" << nss2 << ", pass=" << r2->pass << "\n";
    CHECK(nss2 == 2);
    CHECK(evm2 < -42.0 && evm2_s0 < -40.0 && evm2_s1 < -40.0);
    CHECK(r2->pass);

    // ---- B. 4x4 Cross-Coupled MIMO (11ac 40 MHz MCS8 256-QAM) ----
    dev_raw->set_mimo_channel_matrix(4, 4, {
        astrolabe::ComplexF( 0.85f,  0.10f), astrolabe::ComplexF( 0.25f,  0.15f), astrolabe::ComplexF(-0.15f,  0.20f), astrolabe::ComplexF( 0.10f, -0.18f),
        astrolabe::ComplexF(-0.22f,  0.14f), astrolabe::ComplexF( 0.88f, -0.12f), astrolabe::ComplexF( 0.20f, -0.10f), astrolabe::ComplexF(-0.12f,  0.22f),
        astrolabe::ComplexF( 0.18f, -0.20f), astrolabe::ComplexF(-0.16f,  0.24f), astrolabe::ComplexF( 0.82f,  0.18f), astrolabe::ComplexF( 0.28f,  0.12f),
        astrolabe::ComplexF(-0.12f, -0.15f), astrolabe::ComplexF( 0.20f,  0.16f), astrolabe::ComplexF(-0.25f, -0.14f), astrolabe::ComplexF( 0.90f, -0.08f),
    });
    (void)scpi.execute_line(
        "VSA:FREQ 5.190e9; :VSA:SRAT 40e6; :VSA:BW 40e6; :VSA:REFL 5; :VSA:TIME 0.0003; :VSA:CHAN 0,1,2,3");
    (void)scpi.execute_line("VSG:FREQ 5.190005e9; :VSG:POW -10.0");
    (void)scpi.execute_line(
        "VSG:WAVE:GEN \"" + (tmp / "vht_4x4").string() +
        "\", WIFI, \"std=11ac;bw=40;mcs=8;nss=4;coding=ldpc;len=1024;srate=40e6;idle_us=30\"");
    (void)scpi.execute_line("VSG:PLAY:STAT ON; :WIFI:INIT");

    const auto r4 = engine.last_result("WIFI");
    CHECK(r4.has_value());
    if (!r4) {
        std::cerr << "  4x4 MIMO err: " << scpi.execute_line("SYST:ERR?").value_or("none") << "\n";
        return;
    }
    const double evm4 = r4->find_metric("EVM_RMS_DB")->value;
    const int nss4 = static_cast<int>(r4->find_metric("DETECTED_NSS")->value);
    std::cout << "[Wi-Fi 4x4 MIMO 40M 256-QAM] EVM=" << evm4 << " dB, NSS=" << nss4
              << ", pass=" << r4->pass << "\n";
    CHECK(nss4 == 4);
    CHECK(evm4 < -40.0);
    CHECK(r4->pass);

    (void)scpi.execute_line("VSG:PLAY:STAT OFF");
    fs::remove_all(tmp, ec);
}

void test_b200_stitched_80mhz_wifi_spectral_mask() {
    namespace fs = std::filesystem;
    const auto tmp = fs::temp_directory_path() / "astrolabe_b200_wifi_mask";
    std::error_code ec;
    fs::remove_all(tmp, ec);
    fs::create_directories(tmp, ec);

    astrolabe::hal::VirtualHwImpairments imp;
    imp.rx_gain_error_db = 0.0;
    imp.lo_freq_error_ppm = 0.0;
    imp.noise_floor_dbm_hz = -165.0;

    auto b200 = std::make_unique<astrolabe::hal::VirtualRfDevice>(
        astrolabe::hal::VirtualUsrpProfile::B200, "SIM-B200-MASK", imp);
    b200->set_tx_loopback(true);

    auto store = std::make_shared<astrolabe::SqliteCalibrationStore>((tmp / "b200.db").string());
    CHECK(store->initialize().has_value());

    astrolabe::HostEngine engine(std::move(b200), store);
    CHECK(engine.standards().register_module(astrolabe::standards::create_wifi_module()).has_value());
    CHECK(engine.initialize().has_value());

    astrolabe::scpi::ScpiRouter scpi(engine);
    // Generate a real 80 MHz 11ac waveform (oversampled at 160 MSps) and play via VSG
    (void)scpi.execute_line("VSA:FREQ 5.210e9; :VSA:REFL -10; :VSA:TIME 0.0005; :VSA:MASK:STIT AUTO");
    (void)scpi.execute_line("VSG:FREQ 5.210e9; :VSG:POW -15.0");
    (void)scpi.execute_line(
        "VSG:WAVE:GEN \"" + (tmp / "vht80").string() +
        "\", WIFI, \"std=11ac;bw=80;mcs=7;len=512;srate=160e6;idle_us=10\"");
    (void)scpi.execute_line("VSG:PLAY:STAT ON; :WIFI:MODE 11AC");

    // B200 has only 56 MHz max BW (40 MHz flat): WIFI:MASK:STIT? 80,80 splits into
    // Left 40 MHz + Right 40 MHz (2 segments), stitches, and evaluates the IEEE 11ac Mask!
    const auto mask_reply = scpi.execute_line("WIFI:MASK:STIT? 80,80");
    CHECK(mask_reply.has_value());
    std::cout << "[B200 Stitched 80MHz Wi-Fi Mask] reply (segs,pass,margin_dB,worst_df_Hz): "
              << *mask_reply << "\n";
    CHECK(mask_reply->rfind("2,1,", 0) == 0); // 2 stitched halves, PASS=1!

    fs::remove_all(tmp, ec);
}

} // namespace

int main() {
    test_wifi_11b_dsss_and_cck();
    test_wifi_ofdm_siso_11ag_11n_11ac();
    test_wifi_coherent_2x2_and_4x4_mimo_via_scpi();
    test_b200_stitched_80mhz_wifi_spectral_mask();

    if (g_failures == 0) {
        std::cout << "[PASS] All loopback_wifi_mimo_and_mask tests passed!\n";
        return 0;
    }
    std::cerr << "[FAIL] " << g_failures << " Wi-Fi/MIMO test check(s) failed.\n";
    return 1;
}
