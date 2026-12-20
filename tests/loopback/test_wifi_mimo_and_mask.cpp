#include "../test_utils.hpp"

#include <astrolabe/cal/calibration_store.hpp>
#include <astrolabe/engine/host_engine.hpp>
#include <astrolabe/hal/virtual/virtual_rf_device.hpp>
#include <astrolabe/scpi/scpi_router.hpp>
#include <astrolabe/standards/wifi/wifi_module.hpp>

#include <cmath>
#include <filesystem>
#include <iostream>
#include <limits>
#include <numbers>
#include <vector>

namespace {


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

TEST(WifiMimoAndMaskLoopbackTest, Dot11bDsssAndCck) {
    auto wifi = astrolabe::standards::create_wifi_module();
    auto gen = wifi->create_waveform_generator();
    auto demod = wifi->create_demodulator();

    for (const std::string rate : {"1", "2", "5.5", "11"}) {
        auto wf = gen->generate({{"std", "11b"}, {"rate", rate}, {"len", "128"}, {"srate", "44e6"}, {"idle_us", "20"}});
        EXPECT_TRUE(wf.has_value());
        auto burst = apply_siso_channel(*wf, -10.0, 3500.0, 2.412e9);
        auto res = demod->analyze(burst, {{"mode", "11b"}});
        EXPECT_TRUE(res.has_value());
        const double pwr = ASTROLABE_EXPECT_METRIC(res, "POWER_RMS");
        const double evm_db = ASTROLABE_EXPECT_METRIC(res, "EVM_RMS_DB");
        const double ferr = ASTROLABE_EXPECT_METRIC(res, "FREQ_ERROR");
        const double ph_rms = ASTROLABE_EXPECT_METRIC(res, "PHASE_ERROR_RMS");
        const double mask_ok = ASTROLABE_EXPECT_METRIC(res, "MASK_PASS");
        std::cout << "[Wi-Fi 11b " << rate << "M] Pwr=" << pwr << " dBm, EVM=" << evm_db
                  << " dB, Ferr=" << ferr << " Hz, PhaseRMS=" << ph_rms << " deg, Mask=" << mask_ok
                  << "\n";
        EXPECT_TRUE(std::abs(pwr - (-10.0)) < 0.25);
        EXPECT_TRUE(evm_db < -30.0);
        EXPECT_TRUE(std::abs(ferr - 3500.0) < 100.0);
        EXPECT_TRUE(ph_rms < 1.5);
        EXPECT_TRUE(mask_ok > 0.5);
        EXPECT_TRUE(res->pass);

        // Verify mode=auto automatically detects 802.11b DSSS/CCK at 44 MSps!
        auto res_auto = demod->analyze(burst, {{"mode", "auto"}});
        EXPECT_TRUE(res_auto.has_value() && res_auto->standard == "WIFI_11B" && res_auto->pass);
    }
}

TEST(WifiMimoAndMaskLoopbackTest, OfdmSiso11ag11n11ac) {
    auto wifi = astrolabe::standards::create_wifi_module();
    auto gen = wifi->create_waveform_generator();
    auto demod = wifi->create_demodulator();

    struct Case {
        astrolabe::ParameterMap gen_params;
        double cfo_hz;
        int expect_bw;
        int expect_mcs;
    };
    const std::vector<Case> cases = {
        {{{"std", "11ag"}, {"bw", "20"}, {"mcs", "7"}, {"len", "256"}, {"srate", "40e6"}}, 12300.0, 20, 7},
        {{{"std", "11n"}, {"bw", "20"}, {"mcs", "7"}, {"coding", "bcc"}, {"len", "256"}, {"srate", "20e6"}}, 4200.0, 20, 7},
        {{{"std", "11n"}, {"bw", "40"}, {"mcs", "7"}, {"coding", "ldpc"}, {"gi", "0.4"}, {"len", "512"}, {"srate", "80e6"}}, -8700.0, 40, 7},
        {{{"std", "11ac"}, {"bw", "80"}, {"mcs", "9"}, {"coding", "ldpc"}, {"len", "1024"}, {"srate", "160e6"}}, 15400.0, 80, 9},
        {{{"std", "11ac"}, {"bw", "160"}, {"mcs", "9"}, {"coding", "ldpc"}, {"len", "2048"}, {"srate", "320e6"}}, -21000.0, 160, 9},
        {{{"std", "11ac"}, {"bw", "80"}, {"mcs", "7"}, {"gi", "0.4"}, {"coding", "bcc"}, {"paid", "427"}, {"len", "700"}, {"srate", "80e6"}}, 5600.0, 80, 7},
    };

    for (const auto& tc : cases) {
        const auto wf = gen->generate(tc.gen_params);
        ASSERT_TRUE(wf.has_value());
        const auto res = demod->analyze(apply_siso_channel(*wf, -12.0, tc.cfo_hz, 5.180e9), {{"mode", "auto"}});
        ASSERT_TRUE(res && res->pass);
        EXPECT_LT(std::abs(ASTROLABE_EXPECT_METRIC(res, "POWER_RMS") - (-12.0)), 0.25);
        EXPECT_LT(ASTROLABE_EXPECT_METRIC(res, "EVM_RMS_DB"), -50.0);
        EXPECT_LT(std::abs(ASTROLABE_EXPECT_METRIC(res, "FREQ_ERROR") - tc.cfo_hz), 150.0);
        EXPECT_LT(ASTROLABE_EXPECT_METRIC(res, "PHASE_ERROR_RMS"), 0.25);
        EXPECT_EQ(static_cast<int>(ASTROLABE_EXPECT_METRIC(res, "DETECTED_BW_MHZ")), tc.expect_bw);
        EXPECT_EQ(static_cast<int>(ASTROLABE_EXPECT_METRIC(res, "DETECTED_MCS")), tc.expect_mcs);
        EXPECT_GT(ASTROLABE_EXPECT_METRIC(res, "MASK_PASS"), 0.5);
        EXPECT_GT(ASTROLABE_EXPECT_METRIC(res, "SIG_CRC_PASS"), 0.5);
        EXPECT_GT(ASTROLABE_EXPECT_METRIC(res, "PAYLOAD_CRC_PASS"), 0.5);
    }
}

void verify_4x4_mimo_vht(astrolabe::HostEngine& engine,
                         astrolabe::hal::VirtualRfDevice* dev_raw,
                         astrolabe::scpi::ScpiRouter& scpi,
                         const std::filesystem::path& tmp) {
    dev_raw->set_mimo_channel_matrix(4, 4, {
        astrolabe::ComplexF(0.85f, 0.10f), astrolabe::ComplexF(0.25f, 0.15f), astrolabe::ComplexF(-0.15f, 0.20f), astrolabe::ComplexF(0.10f, -0.18f),
        astrolabe::ComplexF(-0.22f, 0.14f), astrolabe::ComplexF(0.88f, -0.12f), astrolabe::ComplexF(0.20f, -0.10f), astrolabe::ComplexF(-0.12f, 0.22f),
        astrolabe::ComplexF(0.18f, -0.20f), astrolabe::ComplexF(-0.16f, 0.24f), astrolabe::ComplexF(0.82f, 0.18f), astrolabe::ComplexF(0.28f, 0.12f),
        astrolabe::ComplexF(-0.12f, -0.15f), astrolabe::ComplexF(0.20f, 0.16f), astrolabe::ComplexF(-0.25f, -0.14f), astrolabe::ComplexF(0.90f, -0.08f),
    });
    (void)scpi.execute_line("VSA:FREQ 5.190e9; :VSA:SRAT 40e6; :VSA:BW 40e6; :VSA:REFL 5; :VSA:TIME 0.0003; :VSA:CHAN 0,1,2,3; :VSG:FREQ 5.190005e9; :VSG:POW -10.0");
    (void)scpi.execute_line("VSG:WAVE:GEN \"" + (tmp / "vht_4x4").string() +
                            "\", WIFI, \"std=11ac;bw=40;mcs=8;nss=4;coding=ldpc;len=1024;srate=40e6;idle_us=30\"; :VSG:PLAY:STAT ON; :WIFI:INIT");

    const auto r4 = engine.last_result("WIFI");
    ASSERT_TRUE(r4 && r4->pass);
    EXPECT_EQ(static_cast<int>(ASTROLABE_EXPECT_METRIC(r4, "DETECTED_NSS")), 4);
    EXPECT_LT(ASTROLABE_EXPECT_METRIC(r4, "EVM_RMS_DB"), -40.0);
}

TEST(WifiMimoAndMaskLoopbackTest, Coherent2x2And4x4MimoViaScpi) {
    namespace fs = std::filesystem;
    const auto tmp = astrolabe::test::unique_temp_path("astrolabe_wifi_mimo");
    std::error_code ec;
    fs::remove_all(tmp, ec);
    fs::create_directories(tmp, ec);

    astrolabe::hal::VirtualHwImpairments imp;
    imp.rx_gain_error_db = 0.0;
    imp.lo_freq_error_ppm = 0.0;
    imp.noise_floor_dbm_hz = -168.0;

    auto dev = std::make_unique<astrolabe::hal::VirtualRfDevice>(
        astrolabe::hal::VirtualUsrpProfile::X410, "SIM-X410-MIMO", imp);
    dev->set_tx_loopback(true);
    auto* dev_raw = dev.get();
    auto store = std::make_shared<astrolabe::SqliteCalibrationStore>((tmp / "mimo.db").string());
    EXPECT_TRUE(store->initialize().has_value());

    astrolabe::HostEngine engine(std::move(dev), store);
    EXPECT_TRUE(engine.standards().register_module(astrolabe::standards::create_wifi_module()).has_value());
    EXPECT_TRUE(engine.initialize().has_value());
    astrolabe::scpi::ScpiRouter scpi(engine);

    dev_raw->set_mimo_channel_matrix(2, 2, {
        astrolabe::ComplexF(0.90f, 0.10f), astrolabe::ComplexF(0.32f, 0.22f),
        astrolabe::ComplexF(-0.28f, 0.18f), astrolabe::ComplexF(0.85f, -0.15f),
    });
    (void)scpi.execute_line("VSA:FREQ 5.210e9; :VSA:SRAT 80e6; :VSA:BW 80e6; :VSA:REFL 5; :VSA:TIME 0.00025; :VSA:CHAN 0,1; :VSG:FREQ 5.2100075e9; :VSG:POW -10.0");
    (void)scpi.execute_line("VSG:WAVE:GEN \"" + (tmp / "vht_2x2").string() +
                            "\", WIFI, \"std=11ac;bw=80;mcs=9;nss=2;coding=ldpc;len=1024;srate=80e6;idle_us=30\"; :VSG:PLAY:STAT ON; :WIFI:MODE AUTO; :WIFI:INIT");

    EXPECT_EQ(scpi.execute_line("SYST:ERR?")->rfind("0,", 0), 0u);
    const auto r2 = engine.last_result("WIFI");
    ASSERT_TRUE(r2 && r2->pass);
    EXPECT_EQ(static_cast<int>(ASTROLABE_EXPECT_METRIC(r2, "DETECTED_NSS")), 2);
    EXPECT_TRUE(ASTROLABE_EXPECT_METRIC(r2, "EVM_RMS_DB") < -42.0 && ASTROLABE_EXPECT_METRIC(r2, "EVM_STREAM0_DB") < -40.0);
    EXPECT_TRUE(ASTROLABE_EXPECT_METRIC(r2, "EVM_STREAM1_DB") < -40.0 && ASTROLABE_EXPECT_METRIC(r2, "PAYLOAD_CRC_PASS") > 0.5);

    (void)scpi.execute_line("VSA:SRAT 40e6; :VSA:BW 40e6; :VSG:WAVE:GEN \"" + (tmp / "ht_2x2_bcc").string() +
                            "\", WIFI, \"std=11n;bw=40;mcs=15;coding=bcc;len=512;srate=40e6;idle_us=30\"; :VSG:PLAY:STAT ON; :WIFI:MODE AUTO; :WIFI:INIT");
    const auto r_ht2 = engine.last_result("WIFI");
    ASSERT_TRUE(r_ht2 && r_ht2->pass);
    EXPECT_TRUE(static_cast<int>(ASTROLABE_EXPECT_METRIC(r_ht2, "DETECTED_MCS")) == 15 && ASTROLABE_EXPECT_METRIC(r_ht2, "PAYLOAD_CRC_PASS") > 0.5);

    (void)scpi.execute_line("VSA:SRAT 80e6; :VSA:BW 80e6; :VSG:WAVE:GEN \"" + (tmp / "vht_2x2_bcc").string() +
                            "\", WIFI, \"std=11ac;bw=80;mcs=7;nss=2;coding=bcc;len=1024;srate=80e6;idle_us=30\"; :VSG:PLAY:STAT ON; :WIFI:MODE AUTO; :WIFI:INIT");
    const auto r_vht_bcc = engine.last_result("WIFI");
    ASSERT_TRUE(r_vht_bcc && r_vht_bcc->pass);
    EXPECT_TRUE(static_cast<int>(ASTROLABE_EXPECT_METRIC(r_vht_bcc, "DETECTED_NSS")) == 2 && ASTROLABE_EXPECT_METRIC(r_vht_bcc, "PAYLOAD_CRC_PASS") > 0.5);

    verify_4x4_mimo_vht(engine, dev_raw, scpi, tmp);
    (void)scpi.execute_line("VSG:PLAY:STAT OFF");
    fs::remove_all(tmp, ec);
}

void verify_wifi_negative_and_nan_guards() {
    auto wifi_mod = astrolabe::standards::create_wifi_module();
    auto wgen = wifi_mod->create_waveform_generator();
    auto wdemod = wifi_mod->create_demodulator();
    EXPECT_FALSE(wgen->generate({{"std", "11b"}, {"rate", "0"}}).has_value());
    EXPECT_FALSE(wgen->generate({{"std", "11b"}, {"rate", "7.5"}}).has_value());
    EXPECT_FALSE(wgen->generate({{"std", "11n"}, {"bw", "20"}, {"mcs", "7"}, {"len", "65532"}}).has_value());
    EXPECT_FALSE(wgen->generate({{"std", "11n"}, {"bw", "20"}, {"mcs", "15"}, {"nss", "1"}}).has_value());
    EXPECT_FALSE(wgen->generate({{"std", "11ax"}, {"bw", "20"}, {"mcs", "7"}, {"ppdu", "mu"}, {"gi", "0.8"}, {"ltf", "1"}}).has_value());
    EXPECT_FALSE(wgen->generate({{"std", "11ax"}, {"bw", "160"}, {"mcs", "7"}, {"ppdu", "mu"}}).has_value());

    astrolabe::CalibratedIqBurst bad_mimo;
    bad_mimo.meta = {.sample_rate_hz = 20e6, .num_channels = 8, .samples_per_channel = 1024};
    bad_mimo.samples.assign(8 * 1024, {0.1f, 0.0f});
    EXPECT_FALSE(wdemod->analyze(bad_mimo, {{"mode", "11ac"}}).has_value());

    astrolabe::SpectrumTrace nan_trace;
    nan_trace.start_freq_hz = 5.17e9;
    nan_trace.bin_spacing_hz = 100e3;
    nan_trace.power_dbm.assign(200, -40.0f);
    nan_trace.power_dbm[100] = std::numeric_limits<float>::quiet_NaN();
    EXPECT_FALSE(astrolabe::standards::wifi::evaluate_wifi_spectral_mask(
        nan_trace, 5.18e9, astrolabe::standards::wifi::WifiStandard::Dot11ac,
        astrolabe::standards::wifi::WifiBandwidth::Bw20).pass);
    EXPECT_FALSE(wifi_mod->evaluate_stitched_mask(nan_trace, 5.18e9, {{"mode", "INVALID_STD"}}).has_value());

    for (const auto& [sr, mode] : std::vector<std::pair<double, const char*>>{{20e6, "11ac"}, {44e6, "11b"}}) {
        astrolabe::CalibratedIqBurst bad_iq;
        bad_iq.meta = {.sample_rate_hz = sr, .num_channels = 1, .samples_per_channel = 1024};
        bad_iq.samples.assign(1024, {0.1f, 0.0f});
        bad_iq.samples[42] = {std::numeric_limits<float>::quiet_NaN(), 0.0f};
        EXPECT_FALSE(wdemod->analyze(bad_iq, {{"mode", mode}}).has_value());
        bad_iq.samples.assign(1024, {0.0f, 0.0f});
        EXPECT_FALSE(wdemod->analyze(bad_iq, {{"mode", mode}}).has_value());
    }
}

TEST(WifiMimoAndMaskLoopbackTest, B200Stitched80MhzSpectralMask) {
    namespace fs = std::filesystem;
    const auto tmp = astrolabe::test::unique_temp_path("astrolabe_b200_wifi_mask");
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
    EXPECT_TRUE(store->initialize().has_value());

    astrolabe::HostEngine engine(std::move(b200), store);
    EXPECT_TRUE(engine.standards().register_module(astrolabe::standards::create_wifi_module()).has_value());
    EXPECT_TRUE(engine.initialize().has_value());

    astrolabe::scpi::ScpiRouter scpi(engine);
    (void)scpi.execute_line("VSA:FREQ 5.210e9; :VSA:REFL -10; :VSA:TIME 0.0005; :VSA:MASK:STIT AUTO; :VSG:FREQ 5.210e9; :VSG:POW -15.0");
    (void)scpi.execute_line("VSG:WAVE:GEN \"" + (tmp / "vht80").string() +
                            "\", WIFI, \"std=11ac;bw=80;mcs=7;len=512;srate=160e6;idle_us=10\"; :VSG:PLAY:STAT ON; :WIFI:MODE 11AC");
    EXPECT_EQ(scpi.execute_line("WIFI:MASK:STIT? 80,80")->rfind("2,1,", 0), 0u);

    verify_wifi_negative_and_nan_guards();

    auto cfg = engine.vsa_config();
    cfg.path_loss_override_db = 12.0;
    const auto m_auto = engine.run_stitched_mask_with_config(cfg, "WIFI", 80e6, 100e3, {{"mode", "11ac"}, {"bw", "80"}, {"loss_db", "AUTO"}});
    const auto m_man = engine.run_stitched_mask_with_config(cfg, "WIFI", 80e6, 100e3, {{"mode", "11ac"}, {"bw", "80"}});
    ASSERT_TRUE(m_auto && m_man);
    EXPECT_LT(std::abs((ASTROLABE_EXPECT_METRIC(m_man, "MASK_REF_PEAK") - ASTROLABE_EXPECT_METRIC(m_auto, "MASK_REF_PEAK")) - 12.0), 1.0);
    fs::remove_all(tmp, ec);
}

} // namespace

