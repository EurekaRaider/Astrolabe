#include "../test_utils.hpp"

#include <astrolabe/cal/calibration_store.hpp>
#include <astrolabe/engine/host_engine.hpp>
#include <astrolabe/hal/virtual/virtual_rf_device.hpp>
#include <astrolabe/scpi/scpi_router.hpp>
#include <astrolabe/standards/gprf/gprf_module.hpp>
#include <astrolabe/standards/wifi/wifi_ldpc.hpp>
#include <astrolabe/standards/wifi/wifi_module.hpp>

#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <numbers>
#include <vector>

namespace {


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

TEST(Phase4Wifi7MultiDutPluginTest, Wifi6HeAndWifi7Eht320Mhz4096Qam) {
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
        {"11ax HE 40M Partial RU52 3.2us GI",
         {{"std", "11ax"}, {"bw", "40"}, {"mcs", "9"}, {"gi", "3.2"}, {"ru", "52"}, {"ru_idx", "2"}, {"len", "256"}},
         -3100.0, "WIFI_11AX", 40, 9},
        {"11be EHT 80M Partial RU106 3.2us GI",
         {{"std", "11be"}, {"bw", "80"}, {"mcs", "11"}, {"gi", "3.2"}, {"ru", "106"}, {"ru_idx", "1"}, {"len", "512"}},
         5200.0, "WIFI_11BE", 80, 11},
        {"11be EHT 160M MCS13 (4096-QAM)",
         {{"std", "11be"}, {"bw", "160"}, {"mcs", "13"}, {"gi", "1.6"}, {"len", "4096"}},
         14500.0, "WIFI_11BE", 160, 13},
        {"11be EHT 320M MCS13 (4096-QAM, 4096-pt FFT)",
         {{"std", "11be"}, {"bw", "320"}, {"mcs", "13"}, {"gi", "0.8"}, {"len", "8192"}},
         -18500.0, "WIFI_11BE", 320, 13},
    };

    for (const auto& tc : cases) {
        auto wf = gen->generate(tc.gen_params);
        EXPECT_TRUE(wf.has_value());
        if (!wf) {
            std::cerr << "  Gen failed (" << tc.label << "): " << wf.error().message << "\n";
            continue;
        }
        auto burst = apply_siso(*wf, -10.0, tc.cfo_hz, 6.265e9);

        const auto t0 = std::chrono::steady_clock::now();
        auto res = demod->analyze(burst, {{"mode", "auto"}});
        const auto t1 = std::chrono::steady_clock::now();
        const double ms = std::chrono::duration<double, std::milli>(t1 - t0).count();

        EXPECT_TRUE(res.has_value());
        if (!res) {
            std::cerr << "  Demod failed (" << tc.label << "): " << res.error().message << "\n";
            continue;
        }
        const double evm_db = ASTROLABE_EXPECT_METRIC(res, "EVM_RMS_DB");
        const double evm_pct = ASTROLABE_EXPECT_METRIC(res, "EVM_RMS_PCT");
        const double ph_deg = ASTROLABE_EXPECT_METRIC(res, "PHASE_ERROR_RMS");
        const double ferr = ASTROLABE_EXPECT_METRIC(res, "FREQ_ERROR");
        const int det_bw = static_cast<int>(ASTROLABE_EXPECT_METRIC(res, "DETECTED_BW_MHZ"));
        const int det_mcs = static_cast<int>(ASTROLABE_EXPECT_METRIC(res, "DETECTED_MCS"));
        std::cout << "[" << tc.label << "] std=" << res->standard << ", EVM=" << evm_db
                  << " dB (" << evm_pct << "%), Ferr=" << ferr << " Hz (true " << tc.cfo_hz
                  << "), detBW=" << det_bw << ", detMCS=" << det_mcs << ", latency=" << ms
                  << " ms, pass=" << res->pass << "\n";
        EXPECT_TRUE(res->standard == tc.expect_std);
        EXPECT_TRUE(det_bw == tc.expect_bw);
        EXPECT_TRUE(det_mcs == tc.expect_mcs);
        EXPECT_TRUE(std::isfinite(evm_pct) && evm_pct > 0.0 && evm_pct < 0.2);
        EXPECT_TRUE(std::isfinite(ph_deg) && ph_deg < 0.2);
        EXPECT_TRUE(std::isfinite(evm_db) && evm_db < -55.0);
        EXPECT_TRUE(std::abs(ferr - tc.cfo_hz) < 150.0);
        EXPECT_TRUE(ASTROLABE_EXPECT_METRIC(res, "SIG_CRC_PASS") > 0.5);
        EXPECT_TRUE(ASTROLABE_EXPECT_METRIC(res, "PAYLOAD_CRC_PASS") > 0.5);
        EXPECT_TRUE(res->pass);
    }
}

TEST(Phase4Wifi7MultiDutPluginTest, Wifi7Mimo2x2And960MhzStitchedMask) {
    namespace fs = std::filesystem;
    const auto tmp = astrolabe::test::unique_temp_path("astrolabe_wifi7_mimo");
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
    EXPECT_TRUE(store->initialize().has_value());

    astrolabe::HostEngine engine(std::move(dev), store);
    EXPECT_TRUE(engine.standards().register_module(astrolabe::standards::create_wifi_module()).has_value());
    EXPECT_TRUE(engine.initialize().has_value());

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
    EXPECT_TRUE(err.has_value() && err->rfind("0,", 0) == 0);
    const auto res = engine.last_result("WIFI");
    EXPECT_TRUE(res.has_value());
    if (res) {
        const double evm = ASTROLABE_EXPECT_METRIC(res, "EVM_RMS_DB");
        const int nss = static_cast<int>(ASTROLABE_EXPECT_METRIC(res, "DETECTED_NSS"));
        const int bw = static_cast<int>(ASTROLABE_EXPECT_METRIC(res, "DETECTED_BW_MHZ"));
        const int mcs = static_cast<int>(ASTROLABE_EXPECT_METRIC(res, "DETECTED_MCS"));
        std::cout << "[Wi-Fi 7 11be 320M 2x2 MIMO 4096-QAM] EVM=" << evm << " dB, BW=" << bw
                  << ", MCS=" << mcs << ", NSS=" << nss << ", pass=" << res->pass << "\n";
        EXPECT_TRUE(bw == 320 && mcs == 13 && nss == 2);
        EXPECT_TRUE(evm < -45.0);
        EXPECT_TRUE(ASTROLABE_EXPECT_METRIC(res, "SIG_CRC_PASS") > 0.5);
        EXPECT_TRUE(ASTROLABE_EXPECT_METRIC(res, "PAYLOAD_CRC_PASS") > 0.5);
        EXPECT_TRUE(res->pass);
    }

    // 2. X410 3-segment stitched 960 MHz full 3x-BW Spectral Mask for 320 MHz Wi-Fi 7!
    (void)scpi.execute_line("VSA:CHAN 0; :VSA:REFL 0; :VSA:TIME 0.0002; :VSA:MASK:STIT AUTO; :WIFI:MODE 11BE");
    const auto mask_rep = scpi.execute_line("WIFI:MASK:STIT? 320,960");
    EXPECT_TRUE(mask_rep.has_value());
    std::cout << "[X410 3-Segment 960MHz Wi-Fi 7 Mask] " << (mask_rep ? *mask_rep : "null") << "\n";
    EXPECT_TRUE(mask_rep->rfind("3,1,", 0) == 0); // Exactly 3 stitched segments, PASS=1!

    // Verify VSA:MASK:AGAIn auto-gain setting & stitched mask with auto-gain ON
    (void)scpi.execute_line("VSA:MASK:AGAI ON");
    EXPECT_TRUE(scpi.execute_line("VSA:MASK:AGAI?") == std::optional<std::string>{"1"});
    const auto mask_again = scpi.execute_line("WIFI:MASK:STIT? 320,960");
    EXPECT_TRUE(mask_again.has_value() && mask_again->rfind("3,1,", 0) == 0);
    (void)scpi.execute_line("VSG:PLAY:STAT OFF");

    fs::remove_all(tmp, ec);
}

TEST(Phase4Wifi7MultiDutPluginTest, MultiDutParallelAndLoArbitration) {
    namespace fs = std::filesystem;
    const auto db = astrolabe::test::unique_temp_path("astrolabe_multidut.db");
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
    EXPECT_TRUE(store->initialize().has_value());
    astrolabe::HostEngine engine(std::move(dev), store);
    EXPECT_TRUE(engine.standards().register_module(astrolabe::standards::create_gprf_module()).has_value());
    EXPECT_TRUE(engine.initialize().has_value());

    astrolabe::scpi::ScpiRouter scpi(engine);
    (void)scpi.execute_line("VSA:SRAT 10e6; :VSA:BW 10e6; :VSA:REFL 0; :VSA:TIME 0.001");

    // Bind 4 independent DUT stations on X410's 4 channels within 60 MHz shared LO span -> TRUE PARALLEL!
    // Also verify independent per-station loss_db overrides work accurately inside a parallel capture!
    (void)scpi.execute_line("ROUT:INST1:BIND 0; :ROUT:INST1:CONF GPRF,5.18e9,\"loss_db=3.0\"");
    (void)scpi.execute_line("ROUT:INST2:BIND 1; :ROUT:INST2:CONF GPRF,5.20e9,\"loss_db=5.0\"");
    (void)scpi.execute_line("ROUT:INST3:BIND 2; :ROUT:INST3:CONF GPRF,5.22e9");
    (void)scpi.execute_line("ROUT:INST4:BIND 3; :ROUT:INST4:CONF GPRF,5.24e9");

    const auto par_rep = scpi.execute_line("ROUT:INST:PAR:RUN?");
    std::cout << "[Multi-DUT Parallel  ] " << (par_rep ? *par_rep : "null") << "\n";
    EXPECT_TRUE(par_rep.has_value() && par_rep->rfind("1,4,", 0) == 0);
    // Verify per-station measurement results are saved and queryable via FETCh:INST<n>:*!
    EXPECT_TRUE(scpi.execute_line("FETC:INST1:PASS?") == std::optional<std::string>("1"));
    EXPECT_TRUE(scpi.execute_line("FETC:INST4:PASS?") == std::optional<std::string>("1"));
    EXPECT_TRUE(engine.last_result("INST2").has_value());
    // INST1: -12 dBm + 3 dB loss = -9 dBm; INST2: -14 dBm + 5 dB loss = -9 dBm; INST3: -16 dBm
    EXPECT_TRUE(std::abs(ASTROLABE_EXPECT_METRIC(engine.last_result("INST1"), "POWER_RMS") - (-9.0)) < 0.25);
    EXPECT_TRUE(std::abs(ASTROLABE_EXPECT_METRIC(engine.last_result("INST2"), "POWER_RMS") - (-9.0)) < 0.25);
    EXPECT_TRUE(std::abs(ASTROLABE_EXPECT_METRIC(engine.last_result("INST3"), "POWER_RMS") - (-16.0)) < 0.25);

    // Move INST4 to 2.412 GHz (span = 2.8 GHz > 320 MHz shared LO window) -> AUTO-SERIALIZED!
    (void)scpi.execute_line("ROUT:INST4:CONF GPRF,2.412e9");
    const auto ser_rep = scpi.execute_line("ROUT:INST:PAR:RUN?");
    std::cout << "[Multi-DUT LO Arbiter] " << (ser_rep ? *ser_rep : "null") << "\n";
    EXPECT_TRUE(ser_rep.has_value() && ser_rep->rfind("0,4,", 0) == 0);

    // Verify per-INST independent fixture_id, applied_fixture_loss_db, VsaConfig, and high-decim
    // DDC anti-aliasing (decim >= 16 with strong out-of-band interferer)!
    {
        auto dev2 = std::make_unique<astrolabe::hal::VirtualRfDevice>(
            astrolabe::hal::VirtualUsrpProfile::X410, "SIM-X410-MDUT2", imp);
        // INST1 target at 5.18 GHz (-20 dBm), INST2 target at 5.34 GHz (-20 dBm),
        // plus a strong +0 dBm adjacent-channel blocker at 5.205 GHz (+25 MHz from INST1)!
        dev2->set_virtual_dut_tones({
            {5.180001e9, -20.0, 0.0},
            {5.205000e9, 0.0, 0.5},
            {5.340001e9, -20.0, 0.3},
        });
        astrolabe::HostEngine eng2(std::move(dev2), store);
        EXPECT_TRUE(eng2.standards().register_module(astrolabe::standards::create_gprf_module()).has_value());
        EXPECT_TRUE(eng2.initialize().has_value());
        astrolabe::scpi::ScpiRouter scpi2(eng2);

        (void)scpi2.execute_line(
            "ROUT:FIXT JIG_S1; :ROUT:PORT1:LOSS:TABL 5.18e9,2.0; :ROUT:PORT2:LOSS:TABL 5.34e9,9.0");
        (void)scpi2.execute_line(
            "ROUT:FIXT JIG_S2; :ROUT:PORT1:LOSS:TABL 5.18e9,8.0; :ROUT:PORT2:LOSS:TABL 5.34e9,7.0");
        (void)scpi2.execute_line("ROUT:INST1:BIND 0; :ROUT:INST1:CONF GPRF,5.18e9");
        (void)scpi2.execute_line("ROUT:INST2:BIND 1; :ROUT:INST2:CONF GPRF,5.34e9");
        // Configure distinct per-INST fixtures + 10 MSps (span=160 MHz -> wideband Fs >= 160 MSps, decim >= 16)
        (void)scpi2.execute_line("ROUT:FIXT JIG_S1; :VSA:SRAT 10e6; :VSA:BW 10e6; :VSA:REFL 5; :VSA:TIME 0.0005",
                                 "INST1");
        (void)scpi2.execute_line("ROUT:FIXT JIG_S2; :VSA:SRAT 10e6; :VSA:BW 10e6; :VSA:REFL 5; :VSA:TIME 0.0005",
                                 "INST2");

        const auto rep2 = scpi2.execute_line("ROUT:INST:PAR:RUN?");
        EXPECT_TRUE(rep2.has_value() && rep2->rfind("1,2,", 0) == 0);
        const auto r1 = eng2.last_result("INST1");
        const auto r2 = eng2.last_result("INST2");
        EXPECT_TRUE(r1.has_value() && r2.has_value());
        if (r1 && r2) {
            // INST1 uses JIG_S1 PORT1 (2.0 dB) -> -20 + 2 = -18 dBm (0 dBm blocker at +25 MHz rejected!)
            // INST2 uses JIG_S2 PORT2 (7.0 dB) -> -20 + 7 = -13 dBm (NOT JIG_S1's 9.0 dB!)
            EXPECT_TRUE(std::abs(r1->applied_fixture_loss_db - 2.0) < 1e-3);
            EXPECT_TRUE(std::abs(r2->applied_fixture_loss_db - 7.0) < 1e-3);
            EXPECT_TRUE(std::abs(ASTROLABE_EXPECT_METRIC(r1, "POWER_RMS") - (-18.0)) < 0.35);
            EXPECT_TRUE(std::abs(ASTROLABE_EXPECT_METRIC(r2, "POWER_RMS") - (-13.0)) < 0.35);
        }
        // S5: Heterogeneous VSA:GAIN on INST1 (manual 20 dB) vs INST2 (AUTO) falls back cleanly to serialized!
        (void)scpi2.execute_line("VSA:GAIN 20.0", "INST1");
        const auto rep_hetero = scpi2.execute_line("ROUT:INST:PAR:RUN?");
        EXPECT_TRUE(rep_hetero.has_value() && rep_hetero->rfind("0,2,", 0) == 0);
        const auto rh1 = eng2.last_result("INST1");
        const auto rh2 = eng2.last_result("INST2");
        EXPECT_TRUE(rh1.has_value() && rh2.has_value());
        if (rh1 && rh2) {
            EXPECT_TRUE(std::abs(ASTROLABE_EXPECT_METRIC(rh1, "POWER_RMS") - (-18.0)) < 0.35);
            EXPECT_TRUE(std::abs(ASTROLABE_EXPECT_METRIC(rh2, "POWER_RMS") - (-13.0)) < 0.35);
        }
    }

    fs::remove(db, ec);
}

TEST(Phase4Wifi7MultiDutPluginTest, IeeeLdpc12MatricesHeTbAndWideRus) {
    using namespace astrolabe::standards::wifi;

    // 1. Verify all 12 IEEE 802.11 Annex F QC-LDPC matrices (648/1296/1944 x R1/2..R5/6),
    //    rate-matched shortening/puncturing/repetition, and D_TM tone mapper!
    for (std::size_t blk : {std::size_t{648}, std::size_t{1296}, std::size_t{1944}}) {
        for (WifiCodeRate rate :
             {WifiCodeRate::R1_2, WifiCodeRate::R2_3, WifiCodeRate::R3_4, WifiCodeRate::R5_6}) {
            const std::size_t k_bits = ldpc_info_bits_per_block(rate, blk);
            std::vector<std::uint8_t> msg(k_bits);
            for (std::size_t i = 0; i < k_bits; ++i) {
                msg[i] = static_cast<std::uint8_t>(((i * 7 + 3) ^ (i >> 2)) & 1u);
            }
            auto cw = ldpc_encode_block(msg, rate, blk);
            EXPECT_TRUE(cw.size() == blk);
            EXPECT_TRUE(ldpc_verify_syndrome(cw, rate, blk));
            // Flip 2 bits across systematic + parity -> Min-Sum BP must correct back to exact msg!
            cw[5] ^= 1u;
            cw[blk - 7] ^= 1u;
            const auto dec = ldpc_decode_block(cw, rate, blk, 15);
            EXPECT_TRUE(dec == msg);
        }
    }
    // Rate-matching across shortening + puncturing + D_TM tone mapping (n_sd=980 -> D_TM=20)
    {
        const auto rm = compute_ieee_ldpc_params(1100, 1960, WifiCodeRate::R3_4);
        EXPECT_TRUE(rm.l_ldpc == 1944);
        std::vector<std::uint8_t> pld(rm.n_pld);
        for (std::size_t i = 0; i < pld.size(); ++i) pld[i] = static_cast<std::uint8_t>((i * 5 + 1) & 1u);
        const auto coded = ldpc_encode_rate_matched(pld, rm, WifiCodeRate::R3_4);
        EXPECT_TRUE(coded.size() == rm.n_avbits);
        const auto mapped = ldpc_tone_map_symbol(coded, 980, 2, false);
        EXPECT_TRUE(mapped != coded);
        const auto demapped = ldpc_tone_map_symbol(mapped, 980, 2, true);
        EXPECT_TRUE(demapped == coded);
        EXPECT_TRUE(ldpc_decode_rate_matched(demapped, rm, WifiCodeRate::R3_4) == pld);
    }

    // 2. Standard IEEE Table 27-22 HE TB PPDU (center split-DC 26-tone RU #4!) + wide RU242 / RU484
    auto wifi = astrolabe::standards::create_wifi_module();
    auto gen = wifi->create_waveform_generator();
    auto demod = wifi->create_demodulator();

    // HE TB PPDU (L_LENGTH % 3 == 1, Format=0, B33..B41=1s, 8.0 us HE-STF, Trigger params via WIFI:CONF)
    auto tb_wf = gen->generate({{"std", "11ax"}, {"ppdu", "tb"}, {"bw", "20"}, {"mcs", "7"},
                                {"ru", "26"}, {"ru_idx", "4"}, {"len", "256"}});
    EXPECT_TRUE(tb_wf.has_value());
    if (tb_wf) {
        auto tb_burst = apply_siso(*tb_wf, -10.0, -2400.0, 5.18e9);
        auto tb_res = demod->analyze(
            tb_burst, {{"mode", "auto"}, {"ru", "26"}, {"ru_idx", "4"}, {"mcs", "7"}, {"gi", "1.6"}});
        EXPECT_TRUE(tb_res.has_value() && tb_res->pass);
        if (tb_res) {
            EXPECT_TRUE(ASTROLABE_EXPECT_METRIC(tb_res, "SIG_CRC_PASS") > 0.5);
            EXPECT_TRUE(ASTROLABE_EXPECT_METRIC(tb_res, "PAYLOAD_CRC_PASS") > 0.5);
            EXPECT_TRUE(ASTROLABE_EXPECT_METRIC(tb_res, "EVM_RMS_DB") < -55.0);
        }
    }

    // 11ax 80 MHz Partial RU242 & Center RU26 #18 + 11be 160 MHz Partial RU484 + 1x/2x/4x LTF timing!
    {
        // Open-loop IEEE Table 27-7/27-8/27-9 & Table 27-39 subcarrier/pilot/D_TM invariants:
        const auto l160 = get_ofdm_layout(WifiStandard::Dot11be, WifiBandwidth::Bw160);
        const auto l320 = get_ofdm_layout(WifiStandard::Dot11be, WifiBandwidth::Bw320);
        const auto l484 = get_ofdm_layout(WifiStandard::Dot11be, WifiBandwidth::Bw160, 484, 3);
        EXPECT_TRUE(l160 && l160->active_indices.size() == 1992 && l160->data_indices.size() == 1960 &&
              l160->pilot_indices.size() == 32 && ldpc_tone_mapping_distance(1960) == 20);
        EXPECT_TRUE(l320 && l320->active_indices.size() == 3984 && l320->data_indices.size() == 3920 &&
              l320->pilot_indices.size() == 64 && ldpc_tone_mapping_distance(3920) == 20);
        EXPECT_TRUE(l484 && l484->active_indices.size() == 484 && l484->data_indices.size() == 468 &&
              l484->pilot_indices.size() == 16 && ldpc_tone_mapping_distance(468) == 12);
        // Every pilot across all 37 80-MHz RU26 indices (including center #18) must sit on an even tone!
        for (int idx = 0; idx < 37; ++idx) {
            const auto l26 = get_ofdm_layout(WifiStandard::Dot11ax, WifiBandwidth::Bw80, 26, idx);
            EXPECT_TRUE(l26 && l26->active_indices.size() == 26 && l26->data_indices.size() == 24 &&
                  l26->pilot_indices.size() == 2);
            if (l26) {
                for (int pk : l26->pilot_indices) EXPECT_TRUE((pk % 2) == 0);
            }
        }
    }

    // Verify 1x / 2x / 4x HE-LTF distinct PPDU sample durations & accurate channel interpolation
    {
        auto wf_1x = gen->generate({{"std", "11ax"}, {"bw", "20"}, {"mcs", "7"}, {"gi", "0.8"},
                                    {"ltf", "1"}, {"len", "512"}, {"idle_us", "0"}});
        auto wf_4x = gen->generate({{"std", "11ax"}, {"bw", "20"}, {"mcs", "7"}, {"gi", "0.8"},
                                    {"ltf", "4"}, {"len", "512"}, {"idle_us", "0"}});
        EXPECT_TRUE(wf_1x.has_value() && wf_4x.has_value());
        if (wf_1x && wf_4x) {
            // 4x LTF + 0.8us (13.6 us) vs 1x LTF + 0.8us (4.0 us) = exact +9.6 us = +192 samples at 20 MSps!
            EXPECT_TRUE(wf_4x->packet_samples == wf_1x->packet_samples + 192);
            auto r1 = demod->analyze(apply_siso(*wf_1x, -10.0, 2100.0, 5.18e9), {{"mode", "auto"}});
            auto r4 = demod->analyze(apply_siso(*wf_4x, -10.0, -2100.0, 5.18e9), {{"mode", "auto"}});
            EXPECT_TRUE(r1 && r1->pass && ASTROLABE_EXPECT_METRIC(r1, "PAYLOAD_CRC_PASS") > 0.5);
            EXPECT_TRUE(r4 && r4->pass && ASTROLABE_EXPECT_METRIC(r4, "PAYLOAD_CRC_PASS") > 0.5);
        }
    }

    for (const auto& p : std::vector<astrolabe::ParameterMap>{
             {{"std", "11ax"}, {"bw", "80"}, {"mcs", "9"}, {"ru", "242"}, {"ru_idx", "2"}, {"len", "1024"}},
             {{"std", "11ax"}, {"bw", "80"}, {"mcs", "7"}, {"ru", "26"}, {"ru_idx", "18"}, {"len", "256"}},
             {{"std", "11be"}, {"bw", "80"}, {"mcs", "9"}, {"ru", "26"}, {"ru_idx", "18"}, {"len", "256"}},
             {{"std", "11be"}, {"bw", "160"}, {"mcs", "11"}, {"ru", "484"}, {"ru_idx", "3"}, {"len", "2048"}},
         }) {
        auto wf = gen->generate(p);
        EXPECT_TRUE(wf.has_value());
        if (wf) {
            auto r = demod->analyze(apply_siso(*wf, -10.0, 3800.0, 6.105e9), {{"mode", "auto"}});
            EXPECT_TRUE(r.has_value() && r->pass);
            if (r) {
                EXPECT_TRUE(ASTROLABE_EXPECT_METRIC(r, "SIG_CRC_PASS") > 0.5);
                EXPECT_TRUE(ASTROLABE_EXPECT_METRIC(r, "PAYLOAD_CRC_PASS") > 0.5);
            }
        }
    }
}

TEST(Phase4Wifi7MultiDutPluginTest, ExternalCAbiZigbeePlugin) {
    namespace fs = std::filesystem;
    const auto db = astrolabe::test::unique_temp_path("astrolabe_zigbee_plugin.db");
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
    EXPECT_TRUE(store->initialize().has_value());
    astrolabe::HostEngine engine(std::move(dev), store);
    EXPECT_TRUE(engine.initialize().has_value());

    // Dynamically load external C-ABI Zigbee plugin (.dylib / .so / .dll) at runtime!
    auto loaded = engine.standards().load_external_plugins_from_dir(ASTROLABE_PLUGINS_DIR);
    EXPECT_TRUE(loaded.has_value() && *loaded >= 1);

    astrolabe::scpi::ScpiRouter scpi(engine);
    const auto stds = scpi.execute_line("HW:STAN?");
    EXPECT_TRUE(stds.has_value() && stds->find("ZIGB") != std::string::npos);

    (void)scpi.execute_line("VSA:FREQ 2.45e9; :VSA:SRAT 8e6; :VSA:BW 8e6; :VSA:REFL -10; :VSA:TIME 0.001");
    (void)scpi.execute_line("ZIGB:INIT");
    const auto all_m = scpi.execute_line("FETC:ZIGB:ALL?");
    const auto pass = scpi.execute_line("FETC:ZIGB:PASS?");
    std::cout << "[External C-ABI Zigbee Plugin] " << (all_m ? *all_m : "null")
              << ", pass=" << (pass ? *pass : "null") << "\n";
    EXPECT_TRUE(pass.has_value() && *pass == "1");
    const auto last = engine.last_result("ZIGB");
    EXPECT_TRUE(last.has_value());
    EXPECT_TRUE(std::abs(ASTROLABE_EXPECT_METRIC(last, "POWER_RMS") - (-15.0)) < 0.1);
    EXPECT_TRUE(std::abs(ASTROLABE_EXPECT_METRIC(last, "FREQ_ERROR") - 1500.0) < 50.0);
    EXPECT_TRUE(ASTROLABE_EXPECT_METRIC(last, "EVM_RMS_PCT") < 2.0);

    // Verify Zigbee params_kv wiring: require_mod=1 rejects pure unmodulated CW!
    (void)scpi.execute_line("ZIGB:INIT require_mod=1");
    EXPECT_TRUE(scpi.execute_line("FETC:ZIGB:PASS?") == std::optional<std::string>{"0"});

    // Negative plugin loader test: corrupt shared library returns PluginLoadError
    const auto bad_pdir = astrolabe::test::unique_temp_path("astrolabe_bad_plugin_dir");
    fs::remove_all(bad_pdir, ec);
    fs::create_directories(bad_pdir, ec);
#if defined(_WIN32)
    const auto bad_ext = ".dll";
#elif defined(__APPLE__)
    const auto bad_ext = ".dylib";
#else
    const auto bad_ext = ".so";
#endif
    {
        std::ofstream bf(bad_pdir / (std::string("corrupt") + bad_ext), std::ios::binary);
        bf << "NOT_A_VALID_SHARED_LIB";
    }
    EXPECT_FALSE(engine.standards().load_external_plugins_from_dir(bad_pdir.string()).has_value());
    EXPECT_FALSE(engine.standards().register_module(nullptr).has_value());
    fs::remove_all(bad_pdir, ec);

    fs::remove(db, ec);
}

} // namespace

