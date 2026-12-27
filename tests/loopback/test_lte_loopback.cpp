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
        if (engine) (void)engine->stop_tx();
        router.reset();
        engine.reset();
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

TEST_F(LteLoopbackTest, PucchPrachSrsAndDownlinkStitchedMask) {
    (void)router->execute_line("VSA:SRAT 30.72e6; :VSA:BW 20e6; :VSA:CAPT:TIME 0.002");
    for (const char* fmt : {"1A", "2", "3", "4"}) {
        const std::string uci_b = (std::string(fmt) == "3" || std::string(fmt) == "4") ? "16" : "4";
        (void)router->execute_line(
            std::string("VSG:PLAY:STAT ON,LTE,\"ch=pucch;bw=20;rb_start=0;rb_num=1;pucch_fmt=") +
            fmt + ";uci_bits=" + uci_b + "\"");
        (void)router->execute_line(
            std::string("LTE:CONF preset=NONE,duplex=fdd,ch=pucch,bw=20,rb_start=0,rb_num=1,pucch_fmt=") +
            fmt + ",uci_bits=" + uci_b + "; :LTE:INIT");
        const auto pr = engine->last_result("LTE");
        EXPECT_TRUE(pr && pr->pass && ASTROLABE_EXPECT_METRIC(pr, "UCI_PASS") == 1.0);
    }

    for (int pfmt : {0, 4}) {
        (void)router->execute_line("VSG:PLAY:STAT ON,LTE,\"ch=prach;bw=20;prach_fmt=" +
                                   std::to_string(pfmt) + ";prach_idx=17\"");
        (void)router->execute_line("LTE:CONF ch=prach,bw=20,prach_fmt=" + std::to_string(pfmt) +
                                   ",prach_idx=17; :LTE:INIT");
        const auto rr = engine->last_result("LTE");
        ASSERT_TRUE(rr && rr->pass);
        EXPECT_EQ(ASTROLABE_EXPECT_METRIC(rr, "DETECTED_PREAMBLE_IDX"), 17.0);
        EXPECT_LT(std::abs(ASTROLABE_EXPECT_METRIC(rr, "PRACH_TA_US")), 2.0);
    }

    (void)router->execute_line("VSG:PLAY:STAT ON,LTE,\"ch=srs;bw=20;rb_start=0;rb_num=100\"");
    (void)router->execute_line("LTE:CONF ch=srs,bw=20,rb_start=0,rb_num=100; :LTE:INIT");
    const auto sr = engine->last_result("LTE");
    EXPECT_TRUE(sr && sr->pass && ASTROLABE_EXPECT_METRIC(sr, "EVM_RMS_PCT") < 1.0);

    auto gen = standards::create_lte_module()->create_waveform_generator();
    const auto dl_rmc = gen->generate({{"preset", "DL_RMC_20M"}, {"subframes", "2"}});
    const auto dl_etm = gen->generate({{"preset", "ETM_3.1"}, {"subframes", "1"}});
    EXPECT_TRUE(dl_rmc && dl_rmc->samples.size() == 2 * 30720);
    EXPECT_TRUE(dl_etm && dl_etm->samples.size() == 30720);

    (void)router->execute_line("VSG:PLAY:STAT ON,LTE,\"preset=ETM_3.1\"");
    EXPECT_NE(router->execute_line("LTE:MASK:STIT? 20,70,100e3")->find(",1,"), std::string::npos);
    (void)router->execute_line("LTE:PRES RMC_A5-7");
    EXPECT_NE(router->execute_line("LTE:MASK:STIT?")->find(",1,"), std::string::npos);
    EXPECT_EQ(router->execute_line("LTE:MASK:STIT? 1e20"), std::optional<std::string>("ERROR"));
    (void)router->execute_line("*CLS");
}

TEST_F(LteLoopbackTest, CarrierAggregation2ccTransitionsAndBounds) {
    (void)router->execute_line("VSG:POW -5.0; :VSA:REFL 5.0");
    (void)router->execute_line("VSG:PLAY:STAT ON,LTE,\"ca=2cc;cc0.bw=20;cc0.mod=64QAM;cc1.bw=20;cc1.mod=16QAM\"");
    (void)router->execute_line(
        "VSA:SRAT 61.44e6; :VSA:BW 50e6; :VSA:CAPT:TIME 0.002; :LTE:CA 2CC; :LTE:CC0:BW 20; "
        ":LTE:CC0:PUSCh:MOD 64QAM; :LTE:CC1:BW 20; :LTE:CC1:PUSCh:MOD 16QAM; :LTE:INIT");
    const auto ca_res = engine->last_result("LTE");
    ASSERT_TRUE(ca_res && ca_res->pass && ca_res->find_metric("ACP_ADJ1") != nullptr);
    EXPECT_TRUE(ASTROLABE_EXPECT_METRIC(ca_res, "MASK_PASS") == 1.0 && ASTROLABE_EXPECT_METRIC(ca_res, "CC0_CRC_PASS") == 1.0);
    EXPECT_TRUE(ASTROLABE_EXPECT_METRIC(ca_res, "CC1_CRC_PASS") == 1.0 && ASTROLABE_EXPECT_METRIC(ca_res, "EVM_RMS_PCT") < 2.5);
    EXPECT_GT(ASTROLABE_EXPECT_METRIC(ca_res, "OBW_HZ"), 35.0e6);

    auto lte_mod = standards::create_lte_module();
    auto gen = lte_mod->create_waveform_generator();
    auto demod = lte_mod->create_demodulator();
    const ParameterMap ca_pm{{"ca", "2CC"}, {"cc0.bw", "20"}, {"cc0.mod", "64QAM"}, {"cc1.bw", "20"}, {"cc1.mod", "16QAM"}};
    const auto ca_wf = gen->generate(ca_pm);
    ASSERT_TRUE(ca_wf.has_value());
    CalibratedIqBurst hi_burst;
    hi_burst.meta = {.center_freq_hz = 1950e6, .sample_rate_hz = ca_wf->sample_rate_hz, .num_channels = 1, .samples_per_channel = ca_wf->samples.size()};
    hi_burst.samples.resize(ca_wf->samples.size());
    const float scale_23dbm = std::pow(10.0f, 23.0f / 20.0f);
    for (std::size_t i = 0; i < ca_wf->samples.size(); ++i) hi_burst.samples[i] = ca_wf->samples[i] * scale_23dbm;
    const auto hi_res = demod->analyze(hi_burst, ca_pm);
    EXPECT_TRUE(hi_res && hi_res->pass && ASTROLABE_EXPECT_METRIC(hi_res, "MASK_PASS") == 1.0);

    (void)router->execute_line("VSG:POW -10.0; :VSA:REFL 0.0; :LTE:PRES ETM_3.1; :VSG:PLAY:STAT ON,LTE,\"preset=RMC_A3-4\"");
    (void)router->execute_line("VSA:SRAT 30.72e6; :VSA:BW 20e6; :LTE:CA 1CC; :LTE:BW 5; :LTE:PUSCh:MCS 4; :LTE:PUSCh:MOD QPSK; :LTE:PUSCh:RB 0,25; :LTE:INIT");
    EXPECT_TRUE(engine->last_result("LTE")->pass && ASTROLABE_EXPECT_METRIC(engine->last_result("LTE"), "CRC_PASS") == 1.0);

    (void)router->execute_line("LTE:CONF ch=pucch,bw=20,rb_start=0,rb_num=1; :VSG:PLAY:STAT ON,LTE,\"ca=2cc;cc0.bw=20;cc0.mod=64QAM;cc1.bw=20;cc1.mod=64QAM\"");
    (void)router->execute_line("VSA:SRAT 61.44e6; :VSA:BW 50e6; :LTE:CA 2CC; :LTE:CC0:BW 20; :LTE:CC0:PUSCh:MOD 64QAM; :LTE:CC1:BW 20; :LTE:CC1:PUSCh:MOD 64QAM; :LTE:INIT");
    EXPECT_TRUE(engine->last_result("LTE")->pass && ASTROLABE_EXPECT_METRIC(engine->last_result("LTE"), "CC0_CRC_PASS") == 1.0);

    (void)router->execute_line("VSG:PLAY:STAT ON,LTE,\"preset=RMC_A5-7\"; :VSA:SRAT 30.72e6; :VSA:BW 20e6; :LTE:PRES RMC_A5-7; :LTE:INIT");
    EXPECT_TRUE(engine->last_result("LTE")->pass && ASTROLABE_EXPECT_METRIC(engine->last_result("LTE"), "CRC_PASS") == 1.0);
}

TEST_F(LteLoopbackTest, ValidationGuardsAndTurboBenchmark) {
    auto lte_mod = standards::create_lte_module();
    auto gen = lte_mod->create_waveform_generator();
    auto demod = lte_mod->create_demodulator();
    EXPECT_FALSE(gen->generate({{"srate", "nan"}}).has_value());
    EXPECT_FALSE(gen->generate({{"idle_us", "inf"}}).has_value());
    EXPECT_FALSE(gen->generate({{"bw", "1.4"}, {"rb_start", "4"}, {"rb_num", "4"}}).has_value());
    CalibratedIqBurst tiny;
    tiny.meta = {.sample_rate_hz = 30.72e6, .num_channels = 1, .samples_per_channel = 64};
    tiny.samples.assign(64, ComplexF{0.1f, 0.0f});
    EXPECT_FALSE(demod->analyze(tiny, {{"bw", "20"}}).has_value());

    for (const char* preset : {"RMC_A3-2", "RMC_A7-7"}) {
        const auto wf = gen->generate({{"preset", preset}, {"subframes", "1"}});
        ASSERT_TRUE(wf.has_value());
        CalibratedIqBurst burst;
        burst.meta = {.center_freq_hz = 1950e6, .sample_rate_hz = wf->sample_rate_hz, .num_channels = 1, .samples_per_channel = wf->samples.size()};
        burst.samples.resize(wf->samples.size());
        const float scale = std::pow(10.0f, -10.0f / 20.0f);
        for (std::size_t i = 0; i < burst.samples.size(); ++i) burst.samples[i] = wf->samples[i] * scale;
        const ParameterMap rx_p{{"preset", preset}};
        (void)demod->analyze(burst, rx_p);
        for (int k = 0; k < 5; ++k) {
            const auto r = demod->analyze(burst, rx_p);
            EXPECT_TRUE(r && r->pass);
        }
    }
}

TEST_F(LteLoopbackTest, MultiBurstTddActivePowerAndMultiRootPrach) {
    (void)router->execute_line(
        "VSG:FREQ 1950e6; :VSG:POW -10.0; :VSA:FREQ 1950e6; :VSA:SRAT 30.72e6; "
        ":VSA:BW 20e6; :VSA:REFL 0.0; :VSA:CAPT:TIME 0.004");
    (void)router->execute_line(
        "VSG:PLAY:STAT ON,LTE,\"duplex=tdd;bw=10;rb_start=0;rb_num=50;mod=64QAM;idle_us=1000\"");
    (void)router->execute_line(
        "LTE:CONF preset=NONE,duplex=tdd,ch=pusch,bw=10,rb_start=0,rb_num=50,mod=64QAM; :LTE:INIT");
    const auto tdd_res = engine->last_result("LTE");
    ASSERT_TRUE(tdd_res && tdd_res->pass);
    EXPECT_NEAR(ASTROLABE_EXPECT_METRIC(tdd_res, "POWER_RMS"), -10.0, 0.6);
    EXPECT_EQ(ASTROLABE_EXPECT_METRIC(tdd_res, "CRC_PASS"), 1.0);

    (void)router->execute_line("VSA:CAPT:TIME 0.002");
    (void)router->execute_line(
        "VSG:PLAY:STAT ON,LTE,\"ch=prach;bw=20;prach_fmt=0;prach_ncs=26;prach_idx=35\"");
    (void)router->execute_line(
        "LTE:CONF preset=NONE,ch=prach,bw=20,prach_fmt=0,prach_ncs=26,prach_idx=35; :LTE:INIT");
    const auto pr_res = engine->last_result("LTE");
    ASSERT_TRUE(pr_res && pr_res->pass);
    EXPECT_EQ(ASTROLABE_EXPECT_METRIC(pr_res, "DETECTED_PREAMBLE_IDX"), 35.0);
}

} // namespace

