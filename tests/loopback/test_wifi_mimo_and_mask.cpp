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
        {"11n 20M MCS7 BCC Interleaved",
         {{"std", "11n"}, {"bw", "20"}, {"mcs", "7"}, {"coding", "bcc"}, {"len", "256"}, {"srate", "20e6"}},
         4200.0, 20, 7},
        {"11n 40M MCS7 LDPC SGI",
         {{"std", "11n"}, {"bw", "40"}, {"mcs", "7"}, {"coding", "ldpc"}, {"gi", "0.4"}, {"len", "512"}, {"srate", "80e6"}},
         -8700.0, 40, 7},
        {"11ac 80M MCS9 (256-QAM)",
         {{"std", "11ac"}, {"bw", "80"}, {"mcs", "9"}, {"coding", "ldpc"}, {"len", "1024"}, {"srate", "160e6"}},
         15400.0, 80, 9},
        {"11ac 160M MCS9 (256-QAM)",
         {{"std", "11ac"}, {"bw", "160"}, {"mcs", "9"}, {"coding", "ldpc"}, {"len", "2048"}, {"srate", "320e6"}},
         -21000.0, 160, 9},
        {"11ac 80M MCS7 Short-GI + Non-Zero Partial AID (BCC)",
         {{"std", "11ac"}, {"bw", "80"}, {"mcs", "7"}, {"gi", "0.4"}, {"coding", "bcc"}, {"paid", "427"}, {"len", "700"}, {"srate", "80e6"}},
         5600.0, 80, 7},
    };

    for (const auto& tc : cases) {
        auto wf = gen->generate(tc.gen_params);
        EXPECT_TRUE(wf.has_value());
        auto burst = apply_siso_channel(*wf, -12.0, tc.cfo_hz, 5.180e9);
        // Auto-detect format, BW, and MCS directly from L-SIG / HT-SIG / VHT-SIG-A!
        auto res = demod->analyze(burst, {{"mode", "auto"}});
        EXPECT_TRUE(res.has_value());
        if (!res) {
            std::cerr << "  Error on " << tc.label << ": " << res.error().message << "\n";
            continue;
        }
        const double pwr = ASTROLABE_EXPECT_METRIC(res, "POWER_RMS");
        const double evm_db = ASTROLABE_EXPECT_METRIC(res, "EVM_RMS_DB");
        const double ferr = ASTROLABE_EXPECT_METRIC(res, "FREQ_ERROR");
        const double ph_rms = ASTROLABE_EXPECT_METRIC(res, "PHASE_ERROR_RMS");
        const int det_bw = static_cast<int>(ASTROLABE_EXPECT_METRIC(res, "DETECTED_BW_MHZ"));
        const int det_mcs = static_cast<int>(ASTROLABE_EXPECT_METRIC(res, "DETECTED_MCS"));
        const double mask_ok = ASTROLABE_EXPECT_METRIC(res, "MASK_PASS");

        std::cout << "[Wi-Fi " << tc.label << "] Pwr=" << pwr << " dBm, EVM=" << evm_db
                  << " dB, Ferr=" << ferr << " Hz (true " << tc.cfo_hz << "), PhaseRMS=" << ph_rms
                  << " deg, detBW=" << det_bw << ", detMCS=" << det_mcs << ", Mask=" << mask_ok
                  << "\n";
        EXPECT_TRUE(std::abs(pwr - (-12.0)) < 0.25);
        EXPECT_TRUE(evm_db < -50.0);
        EXPECT_TRUE(std::abs(ferr - tc.cfo_hz) < 150.0);
        EXPECT_TRUE(ph_rms < 0.25);
        EXPECT_TRUE(det_bw == tc.expect_bw);
        EXPECT_TRUE(det_mcs == tc.expect_mcs);
        EXPECT_TRUE(mask_ok > 0.5);
        EXPECT_TRUE(ASTROLABE_EXPECT_METRIC(res, "SIG_CRC_PASS") > 0.5);
        EXPECT_TRUE(ASTROLABE_EXPECT_METRIC(res, "PAYLOAD_CRC_PASS") > 0.5);
        EXPECT_TRUE(res->pass);
    }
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
    imp.noise_floor_dbm_hz = -168.0; // Low-noise bench for 256-QAM MIMO verification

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
    EXPECT_TRUE(err2.has_value() && err2->rfind("0,", 0) == 0);
    const auto r2 = engine.last_result("WIFI");
    EXPECT_TRUE(r2.has_value());
    if (!r2) {
        std::cerr << "  2x2 MIMO err: " << (err2 ? *err2 : "none") << "\n";
        return;
    }
    const double evm2 = ASTROLABE_EXPECT_METRIC(r2, "EVM_RMS_DB");
    const double evm2_s0 = ASTROLABE_EXPECT_METRIC(r2, "EVM_STREAM0_DB");
    const double evm2_s1 = ASTROLABE_EXPECT_METRIC(r2, "EVM_STREAM1_DB");
    const int nss2 = static_cast<int>(ASTROLABE_EXPECT_METRIC(r2, "DETECTED_NSS"));
    std::cout << "[Wi-Fi 2x2 MIMO 80M 256-QAM] EVM=" << evm2 << " dB (SS0=" << evm2_s0
              << ", SS1=" << evm2_s1 << "), NSS=" << nss2 << ", pass=" << r2->pass << "\n";
    EXPECT_TRUE(nss2 == 2);
    EXPECT_TRUE(evm2 < -42.0 && evm2_s0 < -40.0 && evm2_s1 < -40.0);
    EXPECT_TRUE(ASTROLABE_EXPECT_METRIC(r2, "PAYLOAD_CRC_PASS") > 0.5);
    EXPECT_TRUE(r2->pass);

    // ---- A2. 2x2 MIMO 11n HT40 MCS15 & 11ac VHT80 MCS7 BCC (Round-Robin Stream Parser + FCS-32) ----
    (void)scpi.execute_line(
        "VSA:SRAT 40e6; :VSA:BW 40e6; :VSG:WAVE:GEN \"" + (tmp / "ht_2x2_bcc").string() +
        "\", WIFI, \"std=11n;bw=40;mcs=15;coding=bcc;len=512;srate=40e6;idle_us=30\"");
    (void)scpi.execute_line("VSG:PLAY:STAT ON; :WIFI:MODE AUTO; :WIFI:INIT");
    const auto r_ht2 = engine.last_result("WIFI");
    EXPECT_TRUE(r_ht2.has_value() && r_ht2->pass);
    if (r_ht2) {
        EXPECT_TRUE(static_cast<int>(ASTROLABE_EXPECT_METRIC(r_ht2, "DETECTED_MCS")) == 15);
        EXPECT_TRUE(static_cast<int>(ASTROLABE_EXPECT_METRIC(r_ht2, "DETECTED_NSS")) == 2);
        EXPECT_TRUE(ASTROLABE_EXPECT_METRIC(r_ht2, "PAYLOAD_CRC_PASS") > 0.5);
    }

    (void)scpi.execute_line(
        "VSA:SRAT 80e6; :VSA:BW 80e6; :VSG:WAVE:GEN \"" + (tmp / "vht_2x2_bcc").string() +
        "\", WIFI, \"std=11ac;bw=80;mcs=7;nss=2;coding=bcc;len=1024;srate=80e6;idle_us=30\"");
    (void)scpi.execute_line("VSG:PLAY:STAT ON; :WIFI:MODE AUTO; :WIFI:INIT");
    const auto r_vht_bcc = engine.last_result("WIFI");
    EXPECT_TRUE(r_vht_bcc.has_value() && r_vht_bcc->pass);
    if (r_vht_bcc) {
        EXPECT_TRUE(static_cast<int>(ASTROLABE_EXPECT_METRIC(r_vht_bcc, "DETECTED_MCS")) == 7);
        EXPECT_TRUE(static_cast<int>(ASTROLABE_EXPECT_METRIC(r_vht_bcc, "DETECTED_NSS")) == 2);
        EXPECT_TRUE(ASTROLABE_EXPECT_METRIC(r_vht_bcc, "PAYLOAD_CRC_PASS") > 0.5);
    }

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
    EXPECT_TRUE(r4.has_value());
    if (!r4) {
        std::cerr << "  4x4 MIMO err: " << scpi.execute_line("SYST:ERR?").value_or("none") << "\n";
        return;
    }
    const double evm4 = ASTROLABE_EXPECT_METRIC(r4, "EVM_RMS_DB");
    const int nss4 = static_cast<int>(ASTROLABE_EXPECT_METRIC(r4, "DETECTED_NSS"));
    std::cout << "[Wi-Fi 4x4 MIMO 40M 256-QAM] EVM=" << evm4 << " dB, NSS=" << nss4
              << ", pass=" << r4->pass << "\n";
    EXPECT_TRUE(nss4 == 4);
    EXPECT_TRUE(evm4 < -40.0);
    EXPECT_TRUE(r4->pass);

    (void)scpi.execute_line("VSG:PLAY:STAT OFF");
    fs::remove_all(tmp, ec);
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
    EXPECT_TRUE(mask_reply.has_value());
    std::cout << "[B200 Stitched 80MHz Wi-Fi Mask] reply (segs,pass,margin_dB,worst_df_Hz): "
              << *mask_reply << "\n";
    EXPECT_TRUE(mask_reply->rfind("2,1,", 0) == 0); // 2 stitched halves, PASS=1!

    // Phase 1 regressions: invalid 11b rate, n_rx > 4, invalid mask mode, NaN mask trace.
    auto wifi_mod = astrolabe::standards::create_wifi_module();
    auto wgen = wifi_mod->create_waveform_generator();
    auto wdemod = wifi_mod->create_demodulator();
    EXPECT_FALSE(wgen->generate({{"std", "11b"}, {"rate", "0"}}).has_value());
    EXPECT_FALSE(wgen->generate({{"std", "11b"}, {"rate", "7.5"}}).has_value());
    {
        astrolabe::CalibratedIqBurst bad_mimo;
        bad_mimo.meta.num_channels = 8;
        bad_mimo.meta.samples_per_channel = 1024;
        bad_mimo.meta.sample_rate_hz = 20e6;
        bad_mimo.samples.assign(8 * 1024, {0.1f, 0.0f});
        EXPECT_FALSE(wdemod->analyze(bad_mimo, {{"mode", "11ac"}}).has_value());
    }
    {
        astrolabe::SpectrumTrace nan_trace;
        nan_trace.start_freq_hz = 5.17e9;
        nan_trace.bin_spacing_hz = 100e3;
        nan_trace.power_dbm.assign(200, -40.0f);
        nan_trace.power_dbm[100] = std::numeric_limits<float>::quiet_NaN();
        const auto ev = astrolabe::standards::wifi::evaluate_wifi_spectral_mask(
            nan_trace, 5.18e9, astrolabe::standards::wifi::WifiStandard::Dot11ac,
            astrolabe::standards::wifi::WifiBandwidth::Bw20);
        EXPECT_FALSE(ev.pass);
        EXPECT_FALSE(wifi_mod->evaluate_stitched_mask(nan_trace, 5.18e9, {{"mode", "INVALID_STD"}}).has_value());
    }

    // Audit regressions: Dot11n len overflow/nss mismatch, HE-MU ltf=1/160M, NaN/zero IQ, mask loss=AUTO
    EXPECT_FALSE(wgen->generate({{"std", "11n"}, {"bw", "20"}, {"mcs", "7"}, {"len", "65532"}}).has_value());
    EXPECT_FALSE(wgen->generate({{"std", "11n"}, {"bw", "20"}, {"mcs", "15"}, {"nss", "1"}}).has_value());
    EXPECT_FALSE(wgen->generate({{"std", "11ax"}, {"bw", "20"}, {"mcs", "7"}, {"ppdu", "mu"}, {"gi", "0.8"}, {"ltf", "1"}}).has_value());
    EXPECT_FALSE(wgen->generate({{"std", "11ax"}, {"bw", "160"}, {"mcs", "7"}, {"ppdu", "mu"}}).has_value());
    {
        astrolabe::CalibratedIqBurst bad_iq;
        bad_iq.meta.num_channels = 1;
        bad_iq.meta.samples_per_channel = 1024;
        bad_iq.meta.sample_rate_hz = 20e6;
        bad_iq.samples.assign(1024, {0.1f, 0.0f});
        bad_iq.samples[42] = {std::numeric_limits<float>::quiet_NaN(), 0.0f};
        EXPECT_FALSE(wdemod->analyze(bad_iq, {{"mode", "11ac"}}).has_value());
        bad_iq.samples.assign(1024, {0.0f, 0.0f});
        EXPECT_FALSE(wdemod->analyze(bad_iq, {{"mode", "11ac"}}).has_value());

        bad_iq.meta.sample_rate_hz = 44e6;
        bad_iq.samples.assign(1024, {0.1f, 0.0f});
        bad_iq.samples[42] = {std::numeric_limits<float>::quiet_NaN(), 0.0f};
        EXPECT_FALSE(wdemod->analyze(bad_iq, {{"mode", "11b"}}).has_value());
        bad_iq.samples.assign(1024, {0.0f, 0.0f});
        EXPECT_FALSE(wdemod->analyze(bad_iq, {{"mode", "11b"}}).has_value());
    }
    {
        // VSA:LOSS manual override + WIFI:MASK:STIT with loss_db=AUTO must clear the override
        auto cfg = engine.vsa_config();
        cfg.path_loss_override_db = 12.0;
        auto m_auto = engine.run_stitched_mask_with_config(
            cfg, "WIFI", 80e6, 100e3, {{"mode", "11ac"}, {"bw", "80"}, {"loss_db", "AUTO"}});
        EXPECT_TRUE(m_auto.has_value());
        auto m_man = engine.run_stitched_mask_with_config(
            cfg, "WIFI", 80e6, 100e3, {{"mode", "11ac"}, {"bw", "80"}});
        EXPECT_TRUE(m_man.has_value());
        if (m_auto && m_man) {
            const double p_auto = ASTROLABE_EXPECT_METRIC(m_auto, "MASK_REF_PEAK");
            const double p_man = ASTROLABE_EXPECT_METRIC(m_man, "MASK_REF_PEAK");
            EXPECT_TRUE(std::abs((p_man - p_auto) - 12.0) < 1.0);
        }
    }

    fs::remove_all(tmp, ec);
}

} // namespace

