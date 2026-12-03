#include "../test_utils.hpp"

#include <astrolabe/cal/calibration_store.hpp>
#include <astrolabe/engine/host_engine.hpp>
#include <astrolabe/hal/virtual/virtual_rf_device.hpp>
#include <astrolabe/scpi/scpi_router.hpp>
#include <astrolabe/standards/gprf/gprf_module.hpp>
#include <astrolabe/standards/lte/lte_module.hpp>

#include <chrono>
#include <cmath>
#include <filesystem>
#include <iostream>
#include <memory>
#include <string>

namespace {


using namespace astrolabe;

class LteLoopbackTest : public ::testing::Test {
protected:
    std::filesystem::path db_path;
    hal::VirtualRfDevice* raw_dev{nullptr};
    std::unique_ptr<HostEngine> engine;
    std::unique_ptr<scpi::ScpiRouter> router;

    void SetUp() override {
        db_path = test::unique_temp_path("LteLoopbackTest.db");
        hal::VirtualHwImpairments imp;
        imp.rx_gain_error_db = 0.0;
        imp.lo_freq_error_ppm = 0.05;
        imp.noise_floor_dbm_hz = -168.0;

        auto vdev = std::make_unique<hal::VirtualRfDevice>(
            hal::VirtualUsrpProfile::X410, "SIM-X410-LTE", imp);
        vdev->set_tx_loopback(true);
        raw_dev = vdev.get();

        auto store = std::make_shared<SqliteCalibrationStore>(db_path.string());
        EXPECT_TRUE(store->initialize().has_value());
        engine = std::make_unique<HostEngine>(std::move(vdev), std::move(store));
        EXPECT_TRUE(engine->standards().register_module(standards::create_gprf_module()).has_value());
        EXPECT_TRUE(engine->standards().register_module(standards::create_lte_module()).has_value());
        EXPECT_TRUE(engine->initialize().has_value());
        router = std::make_unique<scpi::ScpiRouter>(*engine);
        (void)router->execute_line("VSG:FREQ 1950e6; :VSG:POW -10.0; :VSA:FREQ 1950e6; :VSA:SRAT 30.72e6; :VSA:BW 20e6; :VSA:REFL 0.0; :VSA:CAPT:TIME 0.002");
    }

    void TearDown() override {
        (void)engine->stop_tx();
        std::error_code ec;
        std::filesystem::remove(db_path, ec);
        std::filesystem::remove(db_path.string() + "-wal", ec);
        std::filesystem::remove(db_path.string() + "-shm", ec);
    }
};

TEST_F(LteLoopbackTest, PuschAndHierarchicalScpi) {
    // Configure LTE 20 MHz 256-QAM PUSCH with multiplexed UCI via hierarchical SCPI rules!
    (void)router->execute_line(
        "VSG:FREQ 1950e6; :VSG:POW -10.0; :VSA:FREQ 1950e6; :VSA:SRAT 30.72e6; "
        ":VSA:BW 20e6; :VSA:REFL 0.0; :VSA:CAPT:TIME 0.002");
    (void)router->execute_line(
        "LTE:PRES RMC_A7-7; :LTE:PUSC:RB 0,100; :LTE:PUSC:MOD 256QAM; :LTE:CONF mux_uci=1,uci_bits=8");
    const auto q_rb = router->execute_read_only_line("LTE:PUSCh:RB?", "GLOBAL");
    EXPECT_TRUE(q_rb.has_value() && *q_rb == "0,100");

    (void)router->execute_line(
        "VSG:PLAY:STAT ON,LTE,\"preset=RMC_A7-7;mod=256QAM;mux_uci=1;uci_bits=8\"");
    (void)router->execute_line("LTE:INIT");
    EXPECT_TRUE(router->execute_line("SYST:ERR?") == "0,\"No error\"");

    auto res = engine->last_result("LTE");
    EXPECT_TRUE(res.has_value() && res->pass);
    EXPECT_TRUE(std::abs(ASTROLABE_EXPECT_METRIC(res, "POWER_RMS") - (-10.0)) < 0.6);
    EXPECT_TRUE(ASTROLABE_EXPECT_METRIC(res, "EVM_RMS_PCT") < 1.0);
    EXPECT_TRUE(ASTROLABE_EXPECT_METRIC(res, "CRC_PASS") == 1.0);
    EXPECT_TRUE(ASTROLABE_EXPECT_METRIC(res, "UCI_PASS") == 1.0);
    EXPECT_TRUE(ASTROLABE_EXPECT_METRIC(res, "BLER_PCT") == 0.0);

    // Partial-RB (10 RBs) TDD burst + 100 MSps non-30.72M resampler verification!
    (void)router->execute_line(
        "VSG:PLAY:STAT ON,LTE,\"duplex=tdd;bw=10;rb_start=4;rb_num=10;mod=64QAM;idle_us=1000;srate=100e6\"");
    (void)router->execute_line(
        "VSA:SRAT 100e6; :VSA:BW 20e6; :VSA:CAPT:TIME 0.003; "
        ":LTE:CONF preset=NONE,mux_uci=0,duplex=tdd,bw=10,rb_start=4,rb_num=10,mod=64QAM; :LTE:INIT");
    auto res_part = engine->last_result("LTE");
    EXPECT_TRUE(res_part.has_value() && res_part->pass);
    EXPECT_TRUE(ASTROLABE_EXPECT_METRIC(res_part, "CRC_PASS") == 1.0);
    EXPECT_TRUE(ASTROLABE_EXPECT_METRIC(res_part, "INBAND_MARGIN_DB") > 5.0);
    EXPECT_TRUE(ASTROLABE_EXPECT_METRIC(res_part, "ON_OFF_MASK_PASS") == 1.0);
}

TEST_F(LteLoopbackTest, PucchPrachSrsDownlinkAnd2cc) {
    (void)router->execute_line("VSA:SRAT 30.72e6; :VSA:BW 20e6; :VSA:CAPT:TIME 0.002");

    // PUCCH Formats 1a, 2, 3, and 4
    for (const char* fmt : {"1A", "2", "3", "4"}) {
        const std::string uci_b = (std::string(fmt) == "3" || std::string(fmt) == "4") ? "16" : "4";
        const std::string play_cmd =
            std::string("VSG:PLAY:STAT ON,LTE,\"ch=pucch;bw=20;rb_start=0;rb_num=1;pucch_fmt=") +
            fmt + ";uci_bits=" + uci_b + "\"";
        (void)router->execute_line(play_cmd);
        (void)router->execute_line(
            std::string("LTE:CONF preset=NONE,duplex=fdd,ch=pucch,bw=20,rb_start=0,rb_num=1,pucch_fmt=") +
            fmt + ",uci_bits=" + uci_b + "; :LTE:INIT");
        auto pr = engine->last_result("LTE");
        EXPECT_TRUE(pr.has_value() && pr->pass);
        EXPECT_TRUE(ASTROLABE_EXPECT_METRIC(pr, "UCI_PASS") == 1.0);
    }

    // PRACH Format 0 (839 ZC @ 1.25 kHz) and Format 4 (139 ZC @ 7.5 kHz)
    for (int pfmt : {0, 4}) {
        (void)router->execute_line(
            "VSG:PLAY:STAT ON,LTE,\"ch=prach;bw=20;prach_fmt=" + std::to_string(pfmt) +
            ";prach_idx=17\"");
        (void)router->execute_line(
            "LTE:CONF ch=prach,bw=20,prach_fmt=" + std::to_string(pfmt) +
            ",prach_idx=17; :LTE:INIT");
        auto rr = engine->last_result("LTE");
        EXPECT_TRUE(rr.has_value() && rr->pass);
        EXPECT_TRUE(ASTROLABE_EXPECT_METRIC(rr, "DETECTED_PREAMBLE_IDX") == 17.0);
        EXPECT_TRUE(std::abs(ASTROLABE_EXPECT_METRIC(rr, "PRACH_TA_US")) < 2.0);
    }

    // SRS Comb-2
    (void)router->execute_line("VSG:PLAY:STAT ON,LTE,\"ch=srs;bw=20;rb_start=0;rb_num=100\"");
    (void)router->execute_line("LTE:CONF ch=srs,bw=20,rb_start=0,rb_num=100; :LTE:INIT");
    auto sr = engine->last_result("LTE");
    EXPECT_TRUE(sr.has_value() && sr->pass);
    EXPECT_TRUE(ASTROLABE_EXPECT_METRIC(sr, "EVM_RMS_PCT") < 1.0);

    // Downlink RMC & E-TM 3.1 waveform generation + stitched SEM
    auto gen = standards::create_lte_module()->create_waveform_generator();
    auto dl_rmc = gen->generate({{"preset", "DL_RMC_20M"}, {"subframes", "2"}});
    auto dl_etm = gen->generate({{"preset", "ETM_3.1"}, {"subframes", "1"}});
    EXPECT_TRUE(dl_rmc.has_value() && dl_rmc->samples.size() == 2 * 30720);
    EXPECT_TRUE(dl_etm.has_value() && dl_etm->samples.size() == 30720);

    (void)router->execute_line("VSG:PLAY:STAT ON,LTE,\"preset=ETM_3.1\"");
    const auto st_out = router->execute_line("LTE:MASK:STIT? 20,70,100e3");
    EXPECT_TRUE(st_out.has_value() && st_out->find(",1,") != std::string::npos);

    // 0-arg & preset-configured LTE:MASK:STIT? + extreme BW overflow rejection
    (void)router->execute_line("LTE:PRES RMC_A5-7");
    const auto st_zero_arg = router->execute_line("LTE:MASK:STIT?");
    EXPECT_TRUE(st_zero_arg.has_value() && st_zero_arg->find(",1,") != std::string::npos);
    const auto st_bad_bw = router->execute_line("LTE:MASK:STIT? 1e20");
    EXPECT_TRUE(st_bad_bw.has_value() && *st_bad_bw == "ERROR");
    (void)router->execute_line("*CLS");

    // Intra-band Contiguous 2CC Carrier Aggregation (20 MHz + 20 MHz = ~40 MHz)
    (void)router->execute_line("VSG:POW -5.0; :VSA:REFL 5.0");
    (void)router->execute_line(
        "VSG:PLAY:STAT ON,LTE,\"ca=2cc;cc0.bw=20;cc0.mod=64QAM;cc1.bw=20;cc1.mod=16QAM\"");
    (void)router->execute_line(
        "VSA:SRAT 61.44e6; :VSA:BW 50e6; :VSA:CAPT:TIME 0.002; "
        ":LTE:CA 2CC; :LTE:CC0:BW 20; :LTE:CC0:PUSCh:MOD 64QAM; "
        ":LTE:CC1:BW 20; :LTE:CC1:PUSCh:MOD 16QAM; :LTE:INIT");
    auto ca_res = engine->last_result("LTE");
    EXPECT_TRUE(ca_res.has_value() && ca_res->pass);
    EXPECT_TRUE(ASTROLABE_EXPECT_METRIC(ca_res, "MASK_PASS") == 1.0);
    EXPECT_TRUE(ASTROLABE_EXPECT_METRIC(ca_res, "CC0_CRC_PASS") == 1.0);
    EXPECT_TRUE(ASTROLABE_EXPECT_METRIC(ca_res, "CC1_CRC_PASS") == 1.0);
    EXPECT_TRUE(ASTROLABE_EXPECT_METRIC(ca_res, "EVM_RMS_PCT") < 2.5);
    EXPECT_TRUE(ASTROLABE_EXPECT_METRIC(ca_res, "OBW_HZ") > 35.0e6);
    EXPECT_TRUE(ca_res->find_metric("ACP_ADJ1") != nullptr);

    // High-power +23 dBm (3GPP UE PC3 max output) 2CC CalibratedIqBurst SEM & CRC check
    {
        const ParameterMap ca_pm{
            {"ca", "2CC"}, {"cc0.bw", "20"}, {"cc0.mod", "64QAM"}, {"cc1.bw", "20"}, {"cc1.mod", "16QAM"}};
        auto ca_wf = gen->generate(ca_pm);
        EXPECT_TRUE(ca_wf.has_value());
        if (ca_wf) {
            CalibratedIqBurst hi_burst;
            hi_burst.meta.center_freq_hz = 1950e6;
            hi_burst.meta.sample_rate_hz = ca_wf->sample_rate_hz;
            hi_burst.meta.num_channels = 1;
            hi_burst.meta.samples_per_channel = ca_wf->samples.size();
            const float scale_23dbm = std::pow(10.0f, 23.0f / 20.0f);
            hi_burst.samples.resize(ca_wf->samples.size());
            for (std::size_t i = 0; i < ca_wf->samples.size(); ++i) {
                hi_burst.samples[i] = ca_wf->samples[i] * scale_23dbm;
            }
            auto hi_res = standards::create_lte_module()->create_demodulator()->analyze(hi_burst, ca_pm);
            EXPECT_TRUE(hi_res.has_value() && hi_res->pass);
            EXPECT_TRUE(ASTROLABE_EXPECT_METRIC(hi_res, "MASK_PASS") == 1.0);
        }
    }

    // 2CC -> 1CC switch WITHOUT *RST, plus DL preset (ETM_3.1) -> UL PUSCH transition WITHOUT *RST
    (void)router->execute_line("VSG:POW -10.0; :VSA:REFL 0.0");
    (void)router->execute_line("LTE:PRES ETM_3.1");
    (void)router->execute_line("VSG:PLAY:STAT ON,LTE,\"preset=RMC_A3-4\"");
    (void)router->execute_line(
        "VSA:SRAT 30.72e6; :VSA:BW 20e6; :LTE:CA 1CC; "
        ":LTE:BW 5; :LTE:PUSCh:MCS 4; :LTE:PUSCh:MOD QPSK; :LTE:PUSCh:RB 0,25; :LTE:INIT");
    auto back_1cc = engine->last_result("LTE");
    EXPECT_TRUE(back_1cc.has_value() && back_1cc->pass);
    EXPECT_TRUE(ASTROLABE_EXPECT_METRIC(back_1cc, "CRC_PASS") == 1.0);

    // 1CC PUCCH (rb_num=1) -> 2CC (20+20 MHz, no explicit cc#.rb_num) -> 2CC -> Preset WITHOUT *RST
    (void)router->execute_line("LTE:CONF ch=pucch,bw=20,rb_start=0,rb_num=1");
    (void)router->execute_line(
        "VSG:PLAY:STAT ON,LTE,\"ca=2cc;cc0.bw=20;cc0.mod=64QAM;cc1.bw=20;cc1.mod=64QAM\"");
    (void)router->execute_line(
        "VSA:SRAT 61.44e6; :VSA:BW 50e6; :LTE:CA 2CC; :LTE:CC0:BW 20; :LTE:CC0:PUSCh:MOD 64QAM; "
        ":LTE:CC1:BW 20; :LTE:CC1:PUSCh:MOD 64QAM; :LTE:INIT");
    auto ca_after_pucch = engine->last_result("LTE");
    EXPECT_TRUE(ca_after_pucch.has_value() && ca_after_pucch->pass);
    EXPECT_TRUE(ASTROLABE_EXPECT_METRIC(ca_after_pucch, "CC0_CRC_PASS") == 1.0);

    (void)router->execute_line("VSG:PLAY:STAT ON,LTE,\"preset=RMC_A5-7\"");
    (void)router->execute_line("VSA:SRAT 30.72e6; :VSA:BW 20e6; :LTE:PRES RMC_A5-7; :LTE:INIT");
    auto preset_after_2cc = engine->last_result("LTE");
    EXPECT_TRUE(preset_after_2cc.has_value() && preset_after_2cc->pass);
    EXPECT_TRUE(ASTROLABE_EXPECT_METRIC(preset_after_2cc, "CRC_PASS") == 1.0);

    // Negative / boundary validation checks (NaN/Inf, RB overflow, short capture)
    EXPECT_FALSE(gen->generate({{"srate", "nan"}}).has_value());
    EXPECT_FALSE(gen->generate({{"idle_us", "inf"}}).has_value());
    EXPECT_FALSE(gen->generate({{"bw", "1.4"}, {"rb_start", "4"}, {"rb_num", "4"}}).has_value());
    auto short_demod = standards::create_lte_module()->create_demodulator();
    CalibratedIqBurst tiny;
    tiny.meta.sample_rate_hz = 30.72e6;
    tiny.meta.num_channels = 1;
    tiny.meta.samples_per_channel = 64;
    tiny.samples.assign(64, ComplexF{0.1f, 0.0f});
    EXPECT_FALSE(short_demod->analyze(tiny, {{"bw", "20"}}).has_value());

    // Direct single-capture demodulator latency benchmark (1.4 MHz & 20 MHz 256-QAM)
    auto lte_mod = standards::create_lte_module();
    auto demod = lte_mod->create_demodulator();
    for (const char* preset : {"RMC_A3-2", "RMC_A7-7"}) {
        auto wf = gen->generate({{"preset", preset}, {"subframes", "1"}});
        EXPECT_TRUE(wf.has_value());
        if (!wf) continue;
        CalibratedIqBurst burst;
        burst.meta.center_freq_hz = 1950e6;
        burst.meta.sample_rate_hz = wf->sample_rate_hz;
        burst.meta.num_channels = 1;
        burst.meta.samples_per_channel = wf->samples.size();
        const float scale = std::pow(10.0f, -10.0f / 20.0f);
        burst.samples.resize(wf->samples.size());
        for (std::size_t i = 0; i < burst.samples.size(); ++i) {
            burst.samples[i] = wf->samples[i] * scale;
        }
        const ParameterMap rx_p{{"preset", preset}};
        (void)demod->analyze(burst, rx_p);
        const auto t0 = std::chrono::steady_clock::now();
        for (int k = 0; k < 5; ++k) {
            auto r = demod->analyze(burst, rx_p);
            EXPECT_TRUE(r.has_value() && r->pass);
        }
        const double avg_ms =
            std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0)
                .count() /
            5.0;
        std::cout << "[Benchmark] LTE " << preset << " PUSCH + Turbo: " << avg_ms << " ms\n";
    }
}

} // namespace

