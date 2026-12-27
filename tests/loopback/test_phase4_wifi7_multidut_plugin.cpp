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
#include <random>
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
        astrolabe::ParameterMap gen_params;
        double cfo_hz;
        std::string expect_std;
        int expect_bw;
        int expect_mcs;
    };
    const std::vector<Case> cases = {
        {{{"std", "11ax"}, {"bw", "20"}, {"mcs", "11"}, {"gi", "1.6"}, {"len", "1024"}}, 6400.0, "WIFI_11AX", 20, 11},
        {{{"std", "11ax"}, {"bw", "80"}, {"mcs", "11"}, {"gi", "0.8"}, {"len", "2048"}}, -9200.0, "WIFI_11AX", 80, 11},
        {{{"std", "11ax"}, {"bw", "20"}, {"mcs", "9"}, {"ru", "26"}, {"ru_idx", "3"}, {"len", "256"}}, 2500.0, "WIFI_11AX", 20, 9},
        {{{"std", "11ax"}, {"bw", "40"}, {"mcs", "9"}, {"gi", "3.2"}, {"ru", "52"}, {"ru_idx", "2"}, {"len", "256"}}, -3100.0, "WIFI_11AX", 40, 9},
        {{{"std", "11be"}, {"bw", "80"}, {"mcs", "11"}, {"gi", "3.2"}, {"ru", "106"}, {"ru_idx", "1"}, {"len", "512"}}, 5200.0, "WIFI_11BE", 80, 11},
        {{{"std", "11be"}, {"bw", "160"}, {"mcs", "13"}, {"gi", "1.6"}, {"len", "4096"}}, 14500.0, "WIFI_11BE", 160, 13},
        {{{"std", "11be"}, {"bw", "320"}, {"mcs", "13"}, {"gi", "0.8"}, {"len", "8192"}}, -18500.0, "WIFI_11BE", 320, 13},
    };

    for (const auto& tc : cases) {
        const auto wf = gen->generate(tc.gen_params);
        ASSERT_TRUE(wf.has_value());
        const auto res = demod->analyze(apply_siso(*wf, -10.0, tc.cfo_hz, 6.265e9), {{"mode", "auto"}});
        ASSERT_TRUE(res && res->pass);
        EXPECT_EQ(res->standard, tc.expect_std);
        EXPECT_EQ(static_cast<int>(ASTROLABE_EXPECT_METRIC(res, "DETECTED_BW_MHZ")), tc.expect_bw);
        EXPECT_EQ(static_cast<int>(ASTROLABE_EXPECT_METRIC(res, "DETECTED_MCS")), tc.expect_mcs);
        const double evm_pct = ASTROLABE_EXPECT_METRIC(res, "EVM_RMS_PCT");
        const double ph_deg = ASTROLABE_EXPECT_METRIC(res, "PHASE_ERROR_RMS");
        EXPECT_TRUE(std::isfinite(evm_pct) && evm_pct > 0.0 && evm_pct < 0.2);
        EXPECT_TRUE(std::isfinite(ph_deg) && ph_deg < 0.2);
        EXPECT_LT(ASTROLABE_EXPECT_METRIC(res, "EVM_RMS_DB"), -55.0);
        EXPECT_LT(std::abs(ASTROLABE_EXPECT_METRIC(res, "FREQ_ERROR") - tc.cfo_hz), 150.0);
        EXPECT_GT(ASTROLABE_EXPECT_METRIC(res, "SIG_CRC_PASS"), 0.5);
        EXPECT_GT(ASTROLABE_EXPECT_METRIC(res, "PAYLOAD_CRC_PASS"), 0.5);
    }
}

TEST(Phase4Wifi7MultiDutPluginTest, Wifi7Mimo2x2And960MhzStitchedMask) {
    namespace fs = std::filesystem;
    const astrolabe::test::ScopedTempPath tmp_guard("astrolabe_wifi7_mimo");
    const auto& tmp = tmp_guard.path();
    std::error_code ec;
    fs::create_directories(tmp, ec);

    astrolabe::hal::VirtualHwImpairments imp;
    imp.rx_gain_error_db = 0.0;
    imp.lo_freq_error_ppm = 0.0;
    imp.noise_floor_dbm_hz = -170.0;

    auto dev = std::make_unique<astrolabe::hal::VirtualRfDevice>(
        astrolabe::hal::VirtualUsrpProfile::X410, "SIM-X410-WIFI7", imp);
    dev->set_tx_loopback(true);
    dev->set_mimo_channel_matrix(2, 2, {
        astrolabe::ComplexF(0.92f, 0.08f), astrolabe::ComplexF(0.28f, 0.18f),
        astrolabe::ComplexF(-0.24f, 0.16f), astrolabe::ComplexF(0.88f, -0.12f),
    });

    auto store = std::make_shared<astrolabe::SqliteCalibrationStore>((tmp / "w7.db").string());
    EXPECT_TRUE(store->initialize().has_value());
    astrolabe::HostEngine engine(std::move(dev), store);
    EXPECT_TRUE(engine.standards().register_module(astrolabe::standards::create_wifi_module()).has_value());
    EXPECT_TRUE(engine.initialize().has_value());

    astrolabe::scpi::ScpiRouter scpi(engine);
    (void)scpi.execute_line("VSA:FREQ 6.265e9; :VSA:SRAT 320e6; :VSA:BW 320e6; :VSA:REFL 5; :VSA:TIME 0.00025; :VSA:CHAN 0,1; :VSG:FREQ 6.265008e9; :VSG:POW -10.0");
    (void)scpi.execute_line("VSG:WAVE:GEN \"" + (tmp / "eht320_2x2").string() +
                            "\", WIFI, \"std=11be;bw=320;mcs=13;nss=2;gi=0.8;len=8192;srate=320e6;idle_us=30\"; :VSG:PLAY:STAT ON; :WIFI:MODE AUTO; :WIFI:INIT mcs=13");

    EXPECT_EQ(scpi.execute_line("SYST:ERR?")->rfind("0,", 0), 0u);
    const auto res = engine.last_result("WIFI");
    ASSERT_TRUE(res && res->pass);
    EXPECT_EQ(static_cast<int>(ASTROLABE_EXPECT_METRIC(res, "DETECTED_BW_MHZ")), 320);
    EXPECT_EQ(static_cast<int>(ASTROLABE_EXPECT_METRIC(res, "DETECTED_MCS")), 13);
    EXPECT_EQ(static_cast<int>(ASTROLABE_EXPECT_METRIC(res, "DETECTED_NSS")), 2);
    EXPECT_LT(ASTROLABE_EXPECT_METRIC(res, "EVM_RMS_DB"), -45.0);
    EXPECT_GT(ASTROLABE_EXPECT_METRIC(res, "SIG_CRC_PASS"), 0.5);
    EXPECT_GT(ASTROLABE_EXPECT_METRIC(res, "PAYLOAD_CRC_PASS"), 0.5);

    (void)scpi.execute_line("VSA:CHAN 0; :VSA:REFL 0; :VSA:TIME 0.0002; :VSA:MASK:STIT AUTO; :WIFI:MODE 11BE");
    EXPECT_EQ(scpi.execute_line("WIFI:MASK:STIT? 320,960")->rfind("3,1,", 0), 0u);
    (void)scpi.execute_line("VSA:MASK:AGAI ON");
    EXPECT_EQ(scpi.execute_line("VSA:MASK:AGAI?"), std::optional<std::string>{"1"});
    EXPECT_EQ(scpi.execute_line("WIFI:MASK:STIT? 320,960")->rfind("3,1,", 0), 0u);
    (void)scpi.execute_line("VSG:PLAY:STAT OFF");
}

void verify_per_inst_ddc_and_hetero_gain(const std::shared_ptr<astrolabe::SqliteCalibrationStore>& store,
                                         const astrolabe::hal::VirtualHwImpairments& imp) {
    auto dev2 = std::make_unique<astrolabe::hal::VirtualRfDevice>(
        astrolabe::hal::VirtualUsrpProfile::X410, "SIM-X410-MDUT2", imp);
    dev2->set_virtual_dut_tones({
        {5.180001e9, -20.0, 0.0}, {5.205000e9, 0.0, 0.5}, {5.340001e9, -20.0, 0.3},
    });
    astrolabe::HostEngine eng2(std::move(dev2), store);
    EXPECT_TRUE(eng2.standards().register_module(astrolabe::standards::create_gprf_module()).has_value());
    EXPECT_TRUE(eng2.initialize().has_value());
    astrolabe::scpi::ScpiRouter scpi2(eng2);

    (void)scpi2.execute_line("ROUT:FIXT JIG_S1; :ROUT:PORT1:LOSS:TABL 5.18e9,2.0; :ROUT:PORT2:LOSS:TABL 5.34e9,9.0");
    (void)scpi2.execute_line("ROUT:FIXT JIG_S2; :ROUT:PORT1:LOSS:TABL 5.18e9,8.0; :ROUT:PORT2:LOSS:TABL 5.34e9,7.0");
    (void)scpi2.execute_line("ROUT:INST1:BIND 0; :ROUT:INST1:CONF GPRF,5.18e9; :ROUT:INST2:BIND 1; :ROUT:INST2:CONF GPRF,5.34e9");
    (void)scpi2.execute_line("ROUT:FIXT JIG_S1; :VSA:SRAT 10e6; :VSA:BW 10e6; :VSA:REFL 5; :VSA:TIME 0.0005", "INST1");
    (void)scpi2.execute_line("ROUT:FIXT JIG_S2; :VSA:SRAT 10e6; :VSA:BW 10e6; :VSA:REFL 5; :VSA:TIME 0.0005", "INST2");

    EXPECT_EQ(scpi2.execute_line("ROUT:INST:PAR:RUN?")->rfind("1,2,", 0), 0u);
    const auto r1 = eng2.last_result("INST1"), r2 = eng2.last_result("INST2");
    ASSERT_TRUE(r1 && r2);
    EXPECT_LT(std::abs(r1->applied_fixture_loss_db - 2.0), 1e-3);
    EXPECT_LT(std::abs(r2->applied_fixture_loss_db - 7.0), 1e-3);
    EXPECT_LT(std::abs(ASTROLABE_EXPECT_METRIC(r1, "POWER_RMS") - (-18.0)), 0.35);
    EXPECT_LT(std::abs(ASTROLABE_EXPECT_METRIC(r2, "POWER_RMS") - (-13.0)), 0.35);

    (void)scpi2.execute_line("VSA:GAIN 20.0", "INST1");
    EXPECT_EQ(scpi2.execute_line("ROUT:INST:PAR:RUN?")->rfind("0,2,", 0), 0u);
    EXPECT_LT(std::abs(ASTROLABE_EXPECT_METRIC(eng2.last_result("INST1"), "POWER_RMS") - (-18.0)), 0.35);
    EXPECT_LT(std::abs(ASTROLABE_EXPECT_METRIC(eng2.last_result("INST2"), "POWER_RMS") - (-13.0)), 0.35);
}

TEST(Phase4Wifi7MultiDutPluginTest, MultiDutParallelAndLoArbitration) {
    const astrolabe::test::ScopedTempPath db_guard("astrolabe_multidut.db");
    const auto& db = db_guard.path();

    astrolabe::hal::VirtualHwImpairments imp;
    imp.rx_gain_error_db = 0.0;
    imp.lo_freq_error_ppm = 0.0;
    auto dev = std::make_unique<astrolabe::hal::VirtualRfDevice>(
        astrolabe::hal::VirtualUsrpProfile::X410, "SIM-X410-MDUT", imp);
    dev->set_virtual_dut_tones({
        {5.180001e9, -12.0, 0.0}, {5.200001e9, -14.0, 0.2}, {5.220001e9, -16.0, 0.4},
        {5.240001e9, -18.0, 0.6}, {2.412001e9, -15.0, 0.1},
    });

    auto store = std::make_shared<astrolabe::SqliteCalibrationStore>(db.string());
    EXPECT_TRUE(store->initialize().has_value());
    astrolabe::HostEngine engine(std::move(dev), store);
    EXPECT_TRUE(engine.standards().register_module(astrolabe::standards::create_gprf_module()).has_value());
    EXPECT_TRUE(engine.initialize().has_value());

    astrolabe::scpi::ScpiRouter scpi(engine);
    (void)scpi.execute_line("VSA:SRAT 10e6; :VSA:BW 10e6; :VSA:REFL 0; :VSA:TIME 0.001");
    (void)scpi.execute_line("ROUT:INST1:BIND 0; :ROUT:INST1:CONF GPRF,5.18e9,\"loss_db=3.0\"");
    (void)scpi.execute_line("ROUT:INST2:BIND 1; :ROUT:INST2:CONF GPRF,5.20e9,\"loss_db=5.0\"");
    (void)scpi.execute_line("ROUT:INST3:BIND 2; :ROUT:INST3:CONF GPRF,5.22e9");
    (void)scpi.execute_line("ROUT:INST4:BIND 3; :ROUT:INST4:CONF GPRF,5.24e9");

    EXPECT_EQ(scpi.execute_line("ROUT:INST:PAR:RUN?")->rfind("1,4,", 0), 0u);
    EXPECT_EQ(scpi.execute_line("FETC:INST1:PASS?"), std::optional<std::string>("1"));
    EXPECT_EQ(scpi.execute_line("FETC:INST4:PASS?"), std::optional<std::string>("1"));
    EXPECT_LT(std::abs(ASTROLABE_EXPECT_METRIC(engine.last_result("INST1"), "POWER_RMS") - (-9.0)), 0.25);
    EXPECT_LT(std::abs(ASTROLABE_EXPECT_METRIC(engine.last_result("INST2"), "POWER_RMS") - (-9.0)), 0.25);
    EXPECT_LT(std::abs(ASTROLABE_EXPECT_METRIC(engine.last_result("INST3"), "POWER_RMS") - (-16.0)), 0.25);

    (void)scpi.execute_line("ROUT:INST4:CONF GPRF,2.412e9");
    EXPECT_EQ(scpi.execute_line("ROUT:INST:PAR:RUN?")->rfind("0,4,", 0), 0u);

    verify_per_inst_ddc_and_hetero_gain(store, imp);
}

TEST(Phase4Wifi7MultiDutPluginTest, IeeeLdpc12MatricesAndToneMapper) {
    using namespace astrolabe::standards::wifi;
    for (std::size_t blk : {std::size_t{648}, std::size_t{1296}, std::size_t{1944}}) {
        for (WifiCodeRate rate : {WifiCodeRate::R1_2, WifiCodeRate::R2_3, WifiCodeRate::R3_4, WifiCodeRate::R5_6}) {
            const std::size_t k_bits = ldpc_info_bits_per_block(rate, blk);
            std::vector<std::uint8_t> msg(k_bits);
            for (std::size_t i = 0; i < k_bits; ++i) msg[i] = static_cast<std::uint8_t>(((i * 7 + 3) ^ (i >> 2)) & 1u);
            auto cw = ldpc_encode_block(msg, rate, blk);
            EXPECT_TRUE(cw.size() == blk && ldpc_verify_syndrome(cw, rate, blk));
            cw[5] ^= 1u;
            cw[blk - 7] ^= 1u;
            EXPECT_EQ(ldpc_decode_block(cw, rate, blk, 15), msg);
        }
    }
    const auto rm = compute_ieee_ldpc_params(1100, 1960, WifiCodeRate::R3_4);
    EXPECT_EQ(rm.l_ldpc, 1944u);
    std::vector<std::uint8_t> pld(rm.n_pld);
    for (std::size_t i = 0; i < pld.size(); ++i) pld[i] = static_cast<std::uint8_t>((i * 5 + 1) & 1u);
    const auto coded = ldpc_encode_rate_matched(pld, rm, WifiCodeRate::R3_4);
    EXPECT_EQ(coded.size(), rm.n_avbits);
    const auto mapped = ldpc_tone_map_symbol(coded, 980, 2, false);
    EXPECT_NE(mapped, coded);
    const auto demapped = ldpc_tone_map_symbol(mapped, 980, 2, true);
    EXPECT_EQ(demapped, coded);
    EXPECT_EQ(ldpc_decode_rate_matched(demapped, rm, WifiCodeRate::R3_4), pld);
}

TEST(Phase4Wifi7MultiDutPluginTest, HeTbWideRusAndLtfTiming) {
    using namespace astrolabe::standards::wifi;
    auto wifi = astrolabe::standards::create_wifi_module();
    auto gen = wifi->create_waveform_generator();
    auto demod = wifi->create_demodulator();

    const auto tb_wf = gen->generate({{"std", "11ax"}, {"ppdu", "tb"}, {"bw", "20"}, {"mcs", "7"}, {"ru", "26"}, {"ru_idx", "4"}, {"len", "256"}});
    ASSERT_TRUE(tb_wf.has_value());
    const auto tb_res = demod->analyze(apply_siso(*tb_wf, -10.0, -2400.0, 5.18e9),
                                       {{"mode", "auto"}, {"ru", "26"}, {"ru_idx", "4"}, {"mcs", "7"}, {"gi", "1.6"}});
    ASSERT_TRUE(tb_res && tb_res->pass);
    EXPECT_TRUE(ASTROLABE_EXPECT_METRIC(tb_res, "SIG_CRC_PASS") > 0.5 && ASTROLABE_EXPECT_METRIC(tb_res, "PAYLOAD_CRC_PASS") > 0.5);

    const auto l160 = get_ofdm_layout(WifiStandard::Dot11be, WifiBandwidth::Bw160);
    const auto l320 = get_ofdm_layout(WifiStandard::Dot11be, WifiBandwidth::Bw320);
    const auto l484 = get_ofdm_layout(WifiStandard::Dot11be, WifiBandwidth::Bw160, 484, 3);
    EXPECT_TRUE(l160 && l160->active_indices.size() == 1992 && l160->data_indices.size() == 1960 && ldpc_tone_mapping_distance(1960) == 20);
    EXPECT_TRUE(l320 && l320->active_indices.size() == 3984 && l320->data_indices.size() == 3920 && ldpc_tone_mapping_distance(3920) == 20);
    EXPECT_TRUE(l484 && l484->active_indices.size() == 484 && l484->data_indices.size() == 468 && ldpc_tone_mapping_distance(468) == 12);
    for (int idx = 0; idx < 37; ++idx) {
        const auto l26 = get_ofdm_layout(WifiStandard::Dot11ax, WifiBandwidth::Bw80, 26, idx);
        ASSERT_TRUE(l26 && l26->active_indices.size() == 26 && l26->pilot_indices.size() == 2);
        for (int pk : l26->pilot_indices) EXPECT_EQ(pk % 2, 0);
    }

    // IEEE 802.11ax Table 27-18: HE-SU forbids 4x+0.8 us without DCM+STBC; HE-MU Table 27-20 allows it!
    EXPECT_FALSE(gen->generate({{"std", "11ax"}, {"bw", "20"}, {"mcs", "7"}, {"gi", "0.8"}, {"ltf", "4"}, {"len", "512"}, {"idle_us", "0"}}).has_value());
    const auto wf_1x = gen->generate({{"std", "11ax"}, {"bw", "20"}, {"mcs", "7"}, {"gi", "0.8"}, {"ltf", "1"}, {"len", "512"}, {"idle_us", "0"}});
    const auto wf_2x = gen->generate({{"std", "11ax"}, {"bw", "20"}, {"mcs", "7"}, {"gi", "0.8"}, {"ltf", "2"}, {"len", "512"}, {"idle_us", "0"}});
    const auto wf_4x_su = gen->generate({{"std", "11ax"}, {"bw", "20"}, {"mcs", "7"}, {"gi", "3.2"}, {"ltf", "4"}, {"len", "512"}, {"idle_us", "0"}});
    const auto wf_4x_mu = gen->generate({{"std", "11ax"}, {"ppdu", "mu"}, {"bw", "20"}, {"mcs", "7"}, {"gi", "0.8"}, {"ltf", "4"}, {"len", "512"}, {"idle_us", "0"}});
    ASSERT_TRUE(wf_1x && wf_2x && wf_4x_su && wf_4x_mu && wf_2x->packet_samples == wf_1x->packet_samples + 64);
    EXPECT_TRUE(demod->analyze(apply_siso(*wf_1x, -10.0, 2100.0, 5.18e9), {{"mode", "auto"}})->pass);
    EXPECT_TRUE(demod->analyze(apply_siso(*wf_2x, -10.0, -1800.0, 5.18e9), {{"mode", "auto"}})->pass);
    EXPECT_TRUE(demod->analyze(apply_siso(*wf_4x_su, -10.0, -2100.0, 5.18e9), {{"mode", "auto"}})->pass);
    EXPECT_TRUE(demod->analyze(apply_siso(*wf_4x_mu, -10.0, 1400.0, 5.18e9), {{"mode", "auto"}})->pass);

    // EHT 320 MHz 2x996 (1992-tone) partial RU layout, IEEE 802.11be center-26 rejection, & EHT OFDMA round-trip
    const auto l1992 = get_ofdm_layout(WifiStandard::Dot11be, WifiBandwidth::Bw320, 1992, 1);
    ASSERT_TRUE(l1992 && l1992->active_indices.size() == 1992 && l1992->pilot_indices.size() == 32);
    EXPECT_FALSE(gen->generate({{"std", "11be"}, {"bw", "80"}, {"mcs", "9"}, {"ru", "26"}, {"ru_idx", "18"}, {"len", "256"}}).has_value());
    for (const auto& p : std::vector<astrolabe::ParameterMap>{
             {{"std", "11ax"}, {"bw", "80"}, {"mcs", "9"}, {"ru", "242"}, {"ru_idx", "2"}, {"len", "1024"}},
             {{"std", "11ax"}, {"bw", "80"}, {"mcs", "7"}, {"ru", "52"}, {"ru_idx", "7"}, {"len", "256"}},
             {{"std", "11ax"}, {"bw", "80"}, {"mcs", "7"}, {"ru", "106"}, {"ru_idx", "5"}, {"len", "512"}},
             {{"std", "11ax"}, {"bw", "80"}, {"mcs", "7"}, {"ru", "26"}, {"ru_idx", "18"}, {"len", "256"}},
             {{"std", "11be"}, {"bw", "80"}, {"mcs", "9"}, {"ru", "106"}, {"ru_idx", "3"}, {"len", "512"}},
             {{"std", "11be"}, {"bw", "80"}, {"mcs", "9"}, {"ru", "26"}, {"ru_idx", "17"}, {"len", "256"}},
             {{"std", "11be"}, {"bw", "160"}, {"mcs", "11"}, {"ru", "484"}, {"ru_idx", "3"}, {"len", "2048"}},
             {{"std", "11be"}, {"bw", "320"}, {"mcs", "9"}, {"ru", "1992"}, {"ru_idx", "1"}, {"len", "2048"}}}) {
        const auto wf = gen->generate(p);
        ASSERT_TRUE(wf.has_value());
        const auto r = demod->analyze(apply_siso(*wf, -10.0, 3800.0, 6.105e9), {{"mode", "auto"}});
        EXPECT_TRUE(r && r->pass && ASTROLABE_EXPECT_METRIC(r, "PAYLOAD_CRC_PASS") > 0.5);
    }
}

TEST(Phase4Wifi7MultiDutPluginTest, ExternalCAbiZigbeePlugin) {
    namespace fs = std::filesystem;
    const astrolabe::test::ScopedTempPath db_guard("astrolabe_zigbee_plugin.db");
    const astrolabe::test::ScopedTempPath bad_pdir_guard("astrolabe_bad_plugin_dir");
    const auto& db = db_guard.path();
    const auto& bad_pdir = bad_pdir_guard.path();
    std::error_code ec;

    astrolabe::hal::VirtualHwImpairments imp;
    imp.rx_gain_error_db = 0.0;
    imp.lo_freq_error_ppm = 0.0;
    imp.noise_floor_dbm_hz = -165.0;
    auto dev = std::make_unique<astrolabe::hal::VirtualRfDevice>(
        astrolabe::hal::VirtualUsrpProfile::B200, "SIM-B200-ZIGB", imp);
    dev->set_virtual_dut_tones({{2.4500015e9, -15.0, 0.3}});

    auto store = std::make_shared<astrolabe::SqliteCalibrationStore>(db.string());
    EXPECT_TRUE(store->initialize().has_value());
    astrolabe::HostEngine engine(std::move(dev), store);
    EXPECT_TRUE(engine.initialize().has_value());
    const auto loaded = engine.standards().load_external_plugins_from_dir(ASTROLABE_PLUGINS_DIR);
    EXPECT_TRUE(loaded && *loaded >= 1);

    astrolabe::scpi::ScpiRouter scpi(engine);
    EXPECT_NE(scpi.execute_line("HW:STAN?")->find("ZIGB"), std::string::npos);
    (void)scpi.execute_line("VSA:FREQ 2.45e9; :VSA:SRAT 8e6; :VSA:BW 8e6; :VSA:REFL -10; :VSA:TIME 0.001; :ZIGB:INIT");
    EXPECT_EQ(scpi.execute_line("FETC:ZIGB:PASS?"), std::optional<std::string>("1"));
    const auto last = engine.last_result("ZIGB");
    ASSERT_TRUE(last.has_value());
    EXPECT_LT(std::abs(ASTROLABE_EXPECT_METRIC(last, "POWER_RMS") - (-15.0)), 0.1);
    EXPECT_LT(std::abs(ASTROLABE_EXPECT_METRIC(last, "FREQ_ERROR") - 1500.0), 50.0);
    EXPECT_LT(ASTROLABE_EXPECT_METRIC(last, "EVM_RMS_PCT"), 2.0);

    (void)scpi.execute_line("ZIGB:INIT require_mod=1");
    EXPECT_EQ(scpi.execute_line("FETC:ZIGB:PASS?"), std::optional<std::string>{"0"});

    fs::create_directories(bad_pdir, ec);
#if defined(_WIN32)
    const char* bad_ext = ".dll";
#elif defined(__APPLE__)
    const char* bad_ext = ".dylib";
#else
    const char* bad_ext = ".so";
#endif
    std::ofstream(bad_pdir / (std::string("corrupt") + bad_ext), std::ios::binary) << "NOT_A_VALID_SHARED_LIB";
    EXPECT_FALSE(engine.standards().load_external_plugins_from_dir(bad_pdir.string()).has_value());
    EXPECT_FALSE(engine.standards().register_module(nullptr).has_value());
}

TEST(Phase4Wifi7MultiDutPluginTest, ZigbeeHighRateCwPassesBoxcarLagVarianceCheck) {
    const astrolabe::test::ScopedTempPath db_guard("astrolabe_zigbee_hi_fs.db");
    auto dev = std::make_unique<astrolabe::hal::VirtualRfDevice>(
        astrolabe::hal::VirtualUsrpProfile::X410, "SIM-X410-ZIGB");
    auto store = std::make_shared<astrolabe::SqliteCalibrationStore>(db_guard.string());
    ASSERT_TRUE(store->initialize().has_value());
    astrolabe::HostEngine engine(std::move(dev), store);
    ASSERT_TRUE(engine.initialize().has_value());
    ASSERT_TRUE(engine.standards().load_external_plugins_from_dir(ASTROLABE_PLUGINS_DIR).has_value());
    const auto z_mod = engine.standards().find_by_prefix("ZIGB");
    ASSERT_NE(z_mod, nullptr);
    auto z_demod = z_mod->create_demodulator();
    ASSERT_NE(z_demod, nullptr);

    std::mt19937 rng(20261226u);
    std::normal_distribution<float> gauss(0.0f, 0.007f); // ~40 dB SNR
    for (double fs_hz : {30.72e6, 122.88e6}) {
        const std::size_t n = static_cast<std::size_t>(std::llround(fs_hz * 0.0004));
        astrolabe::CalibratedIqBurst cw;
        cw.meta = {.center_freq_hz = 2.45e9, .sample_rate_hz = fs_hz, .bandwidth_hz = 4e6,
                   .num_channels = 1, .samples_per_channel = n};
        cw.samples.resize(n);
        const double w = 2.0 * std::numbers::pi * 1200.0 / fs_hz;
        for (std::size_t i = 0; i < n; ++i) {
            cw.samples[i] = {static_cast<float>(std::cos(w * i)) + gauss(rng),
                             static_cast<float>(std::sin(w * i)) + gauss(rng)};
        }
        const auto cr = z_demod->analyze(cw, {});
        ASSERT_TRUE(cr.has_value()) << fs_hz;
        EXPECT_TRUE(cr->pass) << fs_hz;
        EXPECT_LT(std::abs(ASTROLABE_EXPECT_METRIC(cr, "FREQ_ERROR") - 1200.0), 150.0) << fs_hz;
    }
}

} // namespace

