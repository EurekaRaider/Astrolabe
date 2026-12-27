#include "../test_utils.hpp"

#include <astrolabe/cal/calibration_store.hpp>
#include <astrolabe/engine/host_engine.hpp>
#include <astrolabe/hal/virtual/virtual_rf_device.hpp>
#include <astrolabe/scpi/scpi_router.hpp>
#include <astrolabe/standards/gprf/gprf_module.hpp>
#include <astrolabe/standards/nr/nr_module.hpp>

#include <chrono>
#include <cmath>
#include <filesystem>
#include <iostream>
#include <memory>
#include <string>

namespace {


using namespace astrolabe;

class Nr5gLoopbackTest : public ::testing::Test {
protected:
    std::filesystem::path db_path;
    std::unique_ptr<HostEngine> engine;
    std::unique_ptr<scpi::ScpiRouter> router;

    void SetUp() override {
        db_path = test::unique_temp_path("Nr5gLoopbackTest.db");
        hal::VirtualHwImpairments imp;
        imp.rx_gain_error_db = 0.0;
        imp.lo_freq_error_ppm = 0.04;
        imp.noise_floor_dbm_hz = -168.0;

        auto vdev = std::make_unique<hal::VirtualRfDevice>(
            hal::VirtualUsrpProfile::X410, "SIM-X410-NR5G", imp);
        vdev->set_tx_loopback(true);

        auto store = std::make_shared<SqliteCalibrationStore>(db_path.string());
        EXPECT_TRUE(store->initialize().has_value());
        engine = std::make_unique<HostEngine>(std::move(vdev), std::move(store));
        EXPECT_TRUE(engine->standards().register_module(standards::create_gprf_module()).has_value());
        EXPECT_TRUE(engine->standards().register_module(standards::create_nr_module()).has_value());
        EXPECT_TRUE(engine->initialize().has_value());
        router = std::make_unique<scpi::ScpiRouter>(*engine);
        (void)router->execute_line("VSG:FREQ 3500e6; :VSG:POW -10.0; :VSA:FREQ 3500e6; :VSA:SRAT 122.88e6; :VSA:BW 100e6; :VSA:REFL 0.0; :VSA:CAPT:TIME 0.0012");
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

TEST_F(Nr5gLoopbackTest, PuschNumerologiesAndWaveforms) {
    // 1. 100 MHz @ 30 kHz SCS (273 RBs, 122.88 MSps) CP-OFDM 256-QAM + Polar-coded MUX UCI
    (void)router->execute_line(
        "VSG:FREQ 3500e6; :VSG:POW -10.0; :VSA:FREQ 3500e6; :VSA:SRAT 122.88e6; "
        ":VSA:BW 100e6; :VSA:REFL 0.0; :VSA:CAPT:TIME 0.0012");
    (void)router->execute_line(
        "NR5G:PRES UL_CP_256QAM; :NR5G:PUSCh:RB 0,273; :NR5G:CONF mux_uci=1,uci_bits=20");
    const auto q_rb = router->execute_read_only_line("NR5G:PUSCh:RB?", "GLOBAL");
    EXPECT_TRUE(q_rb.has_value() && *q_rb == "0,273");

    (void)router->execute_line(
        "VSG:PLAY:STAT ON,NR5G,\"preset=UL_CP_256QAM;mux_uci=1;uci_bits=20\"");
    (void)router->execute_line("NR5G:INIT");
    EXPECT_TRUE(router->execute_line("SYST:ERR?") == "0,\"No error\"");

    auto res100 = engine->last_result("NR5G");
    EXPECT_TRUE(res100.has_value() && res100->pass);
    EXPECT_TRUE(std::abs(ASTROLABE_EXPECT_METRIC(res100, "POWER_RMS") - (-10.0)) < 0.6);
    EXPECT_TRUE(ASTROLABE_EXPECT_METRIC(res100, "EVM_RMS_PCT") < 1.2);
    EXPECT_TRUE(ASTROLABE_EXPECT_METRIC(res100, "CRC_PASS") == 1.0);
    EXPECT_TRUE(ASTROLABE_EXPECT_METRIC(res100, "UCI_PASS") == 1.0);
    EXPECT_TRUE(ASTROLABE_EXPECT_METRIC(res100, "BLER_PCT") == 0.0);

    // 2. DFT-s-OFDM pi/2-BPSK partial-RB + TDD ON/OFF mask + 100 MSps non-30.72M resampler
    (void)router->execute_line(
        "VSG:PLAY:STAT ON,NR5G,\"preset=UL_DFT_PI2BPSK;rb_start=5;rb_num=12;idle_us=600;srate=100e6\"");
    (void)router->execute_line(
        "VSA:SRAT 100e6; :VSA:BW 20e6; :VSA:CAPT:TIME 0.002; "
        ":NR5G:CONF preset=UL_DFT_PI2BPSK,mux_uci=0,rb_start=5,rb_num=12; :NR5G:INIT");
    auto res_dft = engine->last_result("NR5G");
    EXPECT_TRUE(res_dft.has_value() && res_dft->pass);
    EXPECT_TRUE(ASTROLABE_EXPECT_METRIC(res_dft, "CRC_PASS") == 1.0);
    EXPECT_TRUE(ASTROLABE_EXPECT_METRIC(res_dft, "INBAND_MARGIN_DB") > 5.0);
    EXPECT_TRUE(ASTROLABE_EXPECT_METRIC(res_dft, "ON_OFF_MASK_PASS") == 1.0);

    // 3. SCS = 15 kHz (20 MHz, 106 RBs) & SCS = 60 kHz (40 MHz, 51 RBs, Mapping Type B)
    (void)router->execute_line("VSG:PLAY:STAT ON,NR5G,\"bw=20;scs=15;mod=64QAM\"");
    (void)router->execute_line(
        "VSA:SRAT 30.72e6; :VSA:BW 20e6; :VSA:CAPT:TIME 0.002; "
        ":NR5G:CONF preset=NONE,bw=20,scs=15,rb_start=0,rb_num=106,tp=0,mod=64QAM; :NR5G:INIT");
    auto res15 = engine->last_result("NR5G");
    EXPECT_TRUE(res15.has_value() && res15->pass &&
          ASTROLABE_EXPECT_METRIC(res15, "CRC_PASS") == 1.0);

    (void)router->execute_line(
        "VSG:PLAY:STAT ON,NR5G,\"bw=40;scs=60;mod=64QAM;dmrs_type_map=B\"");
    (void)router->execute_line(
        "VSA:SRAT 61.44e6; :VSA:BW 40e6; :VSA:CAPT:TIME 0.001; "
        ":NR5G:CONF preset=NONE,bw=40,scs=60,rb_start=0,rb_num=51,mod=64QAM,dmrs_type_map=B; "
        ":NR5G:INIT");
    auto res60 = engine->last_result("NR5G");
    EXPECT_TRUE(res60.has_value() && res60->pass &&
          ASTROLABE_EXPECT_METRIC(res60, "CRC_PASS") == 1.0);
}

TEST_F(Nr5gLoopbackTest, PucchPrachSrsAnd360MhzStitchedMask) {
    (void)router->execute_line("VSA:SRAT 30.72e6; :VSA:BW 20e6; :VSA:CAPT:TIME 0.0012");
    for (int fmt : {0, 1, 2, 3, 4}) {
        const std::size_t rb_n = (fmt == 2 || fmt == 3) ? 4 : 1, uci_b = (fmt <= 1) ? 2 : 16;
        const std::string p_str = "ch=pucch;bw=20;scs=30;rb_start=0;rb_num=" + std::to_string(rb_n) +
                                  ";pucch_fmt=" + std::to_string(fmt) + ";uci_bits=" + std::to_string(uci_b);
        (void)router->execute_line("VSG:PLAY:STAT ON,NR5G,\"" + p_str + "\"");
        (void)router->execute_line("NR5G:CONF preset=NONE,ch=pucch,bw=20,scs=30,rb_start=0,rb_num=" +
                                   std::to_string(rb_n) + ",pucch_fmt=" + std::to_string(fmt) +
                                   ",uci_bits=" + std::to_string(uci_b) + "; :NR5G:INIT");
        const auto pr = engine->last_result("NR5G");
        EXPECT_TRUE(pr && pr->pass && ASTROLABE_EXPECT_METRIC(pr, "UCI_PASS") == 1.0);
    }

    (void)router->execute_line("VSA:CAPT:TIME 0.002");
    for (const char* pfmt : {"0", "A1"}) {
        (void)router->execute_line(std::string("VSG:PLAY:STAT ON,NR5G,\"ch=prach;bw=20;scs=30;prach_fmt=") + pfmt + ";prach_idx=29\"");
        (void)router->execute_line(std::string("NR5G:CONF preset=NONE,ch=prach,bw=20,scs=30,prach_fmt=") + pfmt + ",prach_idx=29; :NR5G:INIT");
        const auto rr = engine->last_result("NR5G");
        EXPECT_TRUE(rr && rr->pass && ASTROLABE_EXPECT_METRIC(rr, "DETECTED_PREAMBLE_IDX") == 29.0);
    }

    for (int ktc : {2, 4}) {
        (void)router->execute_line("VSG:PLAY:STAT ON,NR5G,\"ch=srs;bw=20;scs=30;rb_start=0;rb_num=51;srs_comb=" + std::to_string(ktc) + "\"");
        (void)router->execute_line("NR5G:CONF preset=NONE,ch=srs,bw=20,scs=30,rb_start=0,rb_num=51,srs_comb=" + std::to_string(ktc) + "; :NR5G:INIT");
        const auto sr = engine->last_result("NR5G");
        EXPECT_TRUE(sr && sr->pass && ASTROLABE_EXPECT_METRIC(sr, "EVM_RMS_PCT") < 1.0);
    }

    auto gen = standards::create_nr_module()->create_waveform_generator();
    const auto dl_rmc = gen->generate({{"preset", "DL_RMC_100M"}, {"slots", "1"}});
    EXPECT_TRUE(dl_rmc && !dl_rmc->samples.empty());

    (void)router->execute_line("VSG:PLAY:STAT ON,NR5G,\"preset=NR-FR1-TM3.1A\"");
    const auto st_out = router->execute_line("NR5G:MASK:STIT? 100,360,100e3");
    ASSERT_TRUE(st_out.has_value());
    EXPECT_TRUE(st_out->find(",1,") != std::string::npos && st_out->front() >= '2');
}

TEST_F(Nr5gLoopbackTest, CarrierAggregation200MhzRntiAndTransitions) {
    (void)router->execute_line("VSG:POW -5.0; :VSA:REFL 5.0");
    (void)router->execute_line("VSG:PLAY:STAT ON,NR5G,\"ca=2cc;cc0.bw=100;cc0.scs=30;cc0.mod=64QAM;cc1.bw=100;cc1.scs=30;cc1.mod=64QAM\"");
    (void)router->execute_line(
        "VSA:SRAT 245.76e6; :VSA:BW 220e6; :VSA:CAPT:TIME 0.0012; :NR5G:CA 2CC; :NR5G:CC0:BW 100; "
        ":NR5G:CC0:SCS 30; :NR5G:CC0:PUSCh:RB 0,273; :NR5G:CC0:PUSCh:MOD 64QAM; :NR5G:CC1:BW 100; "
        ":NR5G:CC1:SCS 30; :NR5G:CC1:PUSCh:RB 0,273; :NR5G:CC1:PUSCh:MOD 64QAM; :NR5G:INIT");
    const auto ca200 = engine->last_result("NR5G");
    ASSERT_TRUE(ca200 && ca200->pass && ca200->find_metric("ACP_ADJ1") != nullptr);
    EXPECT_TRUE(ASTROLABE_EXPECT_METRIC(ca200, "MASK_PASS") == 1.0 && ASTROLABE_EXPECT_METRIC(ca200, "CC0_CRC_PASS") == 1.0);
    EXPECT_TRUE(ASTROLABE_EXPECT_METRIC(ca200, "CC1_CRC_PASS") == 1.0 && ASTROLABE_EXPECT_METRIC(ca200, "EVM_RMS_PCT") < 2.5);
    EXPECT_GT(ASTROLABE_EXPECT_METRIC(ca200, "OBW_HZ"), 190.0e6);

    auto nr_mod = standards::create_nr_module();
    auto gen = nr_mod->create_waveform_generator();
    const ParameterMap ca_pm{{"ca", "2CC"}, {"cc0.bw", "20"}, {"cc0.scs", "30"}, {"cc0.mod", "64QAM"},
                             {"cc1.bw", "20"}, {"cc1.scs", "30"}, {"cc1.mod", "64QAM"}};
    const auto ca_wf = gen->generate(ca_pm);
    ASSERT_TRUE(ca_wf.has_value());
    CalibratedIqBurst hi_burst;
    hi_burst.meta = {.center_freq_hz = 3500e6, .sample_rate_hz = ca_wf->sample_rate_hz, .num_channels = 1, .samples_per_channel = ca_wf->samples.size()};
    hi_burst.samples.resize(ca_wf->samples.size());
    const float scale_23dbm = std::pow(10.0f, 23.0f / 20.0f);
    for (std::size_t i = 0; i < ca_wf->samples.size(); ++i) hi_burst.samples[i] = ca_wf->samples[i] * scale_23dbm;
    const auto hi_res = nr_mod->create_demodulator()->analyze(hi_burst, ca_pm);
    EXPECT_TRUE(hi_res && hi_res->pass && ASTROLABE_EXPECT_METRIC(hi_res, "MASK_PASS") == 1.0);

    (void)router->execute_line("VSG:POW -10.0; :VSA:REFL 0.0; :VSG:PLAY:STAT ON,NR5G,\"preset=G-FR1-A1-2;rnti=12345\"");
    (void)router->execute_line("VSA:SRAT 30.72e6; :VSA:BW 25e6; :NR5G:PRES G-FR1-A1-2; :NR5G:RNTI 12345; :NR5G:INIT");
    EXPECT_TRUE(engine->last_result("NR5G")->pass && ASTROLABE_EXPECT_METRIC(engine->last_result("NR5G"), "CRC_PASS") == 1.0);
    (void)router->execute_line(":NR5G:RNTI 54321; :NR5G:INIT");
    EXPECT_EQ(ASTROLABE_EXPECT_METRIC(engine->last_result("NR5G"), "CRC_PASS"), 0.0);
    (void)router->execute_line(":NR5G:RNTI 17921");

    (void)router->execute_line("NR5G:BW 100; :NR5G:PUSCh:RB 0,273; :VSG:PLAY:STAT ON,NR5G,\"ca=2cc;cc0.bw=20;cc0.scs=30;cc0.mod=64QAM;cc1.bw=20;cc1.scs=30;cc1.mod=64QAM\"");
    (void)router->execute_line("VSA:SRAT 61.44e6; :VSA:BW 45e6; :NR5G:CA 2CC; :NR5G:CC0:BW 20; :NR5G:CC0:SCS 30; :NR5G:CC0:PUSCh:MOD 64QAM; :NR5G:CC1:BW 20; :NR5G:CC1:SCS 30; :NR5G:CC1:PUSCh:MOD 64QAM; :NR5G:INIT");
    EXPECT_TRUE(engine->last_result("NR5G")->pass && ASTROLABE_EXPECT_METRIC(engine->last_result("NR5G"), "CC0_CRC_PASS") == 1.0);
}

TEST_F(Nr5gLoopbackTest, ValidationGuardsAndLdpcBenchmark) {
    auto nr_mod = standards::create_nr_module();
    auto gen = nr_mod->create_waveform_generator();
    auto demod = nr_mod->create_demodulator();
    EXPECT_FALSE(gen->generate({{"srate", "nan"}}).has_value());
    EXPECT_FALSE(gen->generate({{"bw", "100"}, {"scs", "15"}}).has_value());
    EXPECT_FALSE(gen->generate({{"bw", "20"}, {"scs", "30"}, {"rb_start", "50"}, {"rb_num", "5"}}).has_value());
    EXPECT_FALSE(gen->generate({{"ch", "SRS"}, {"bw", "20"}, {"scs", "30"}, {"rb_num", "2"}}).has_value());
    CalibratedIqBurst tiny;
    tiny.meta = {.sample_rate_hz = 30.72e6, .num_channels = 1, .samples_per_channel = 64};
    tiny.samples.assign(64, ComplexF{0.1f, 0.0f});
    EXPECT_FALSE(demod->analyze(tiny, {{"bw", "20"}, {"scs", "30"}}).has_value());

    for (const auto& p : std::vector<ParameterMap>{
             {{"preset", "REDCAP_20M"}, {"slots", "2"}},
             {{"preset", "UL_CP_256QAM"}, {"slots", "2"}}}) {
        const auto wf = gen->generate(p);
        ASSERT_TRUE(wf.has_value());
        CalibratedIqBurst burst;
        burst.meta = {.center_freq_hz = 3500e6, .sample_rate_hz = wf->sample_rate_hz, .num_channels = 1, .samples_per_channel = wf->samples.size()};
        burst.samples.resize(wf->samples.size());
        const float scale = std::pow(10.0f, -10.0f / 20.0f);
        for (std::size_t i = 0; i < burst.samples.size(); ++i) burst.samples[i] = wf->samples[i] * scale;
        (void)demod->analyze(burst, p);
        for (int k = 0; k < 5; ++k) {
            const auto r = demod->analyze(burst, p);
            EXPECT_TRUE(r && r->pass);
        }
    }
}

TEST_F(Nr5gLoopbackTest, PucchPi2BpskSingleDmrsAndMultiRootPrach) {
    (void)router->execute_line(
        "VSG:FREQ 3500e6; :VSG:POW -10.0; :VSA:FREQ 3500e6; :VSA:SRAT 30.72e6; "
        ":VSA:BW 20e6; :VSA:REFL 0.0; :VSA:CAPT:TIME 0.0015");
    (void)router->execute_line(
        "VSG:PLAY:STAT ON,NR5G,\"ch=pucch;bw=20;scs=30;pucch_fmt=4;mod=PI2BPSK;"
        "dual_dmrs=0;pucch_occ_len=4;pucch_occ_idx=2;uci_bits=8\"");
    (void)router->execute_line(
        "NR5G:PRES NONE; :NR5G:BW 20; :NR5G:SCS 30; :NR5G:PUCCh:FORM 4; :NR5G:PUCCh:MOD PI2BPSK; "
        ":NR5G:PUCCh:DMRS:DUAL 0; :NR5G:PUCCh:OCC:LEN 4; :NR5G:PUCCh:OCC:IND 2; "
        ":NR5G:PUCCh:BITS 8; :NR5G:INIT");
    const auto pucch_res = engine->last_result("NR5G");
    ASSERT_TRUE(pucch_res && pucch_res->pass);
    EXPECT_EQ(ASTROLABE_EXPECT_METRIC(pucch_res, "UCI_PASS"), 1.0);
    EXPECT_LT(ASTROLABE_EXPECT_METRIC(pucch_res, "EVM_RMS_PCT"), 1.5);

    (void)router->execute_line("VSA:CAPT:TIME 0.002");
    (void)router->execute_line(
        "VSG:PLAY:STAT ON,NR5G,\"ch=prach;bw=20;scs=30;prach_fmt=A1;prach_ncs=13;prach_idx=17\"");
    (void)router->execute_line(
        "NR5G:PRACh:FORM A1; :NR5G:PRACh:NCS 13; :NR5G:PRACh:IND 17; :NR5G:INIT");
    const auto prach_res = engine->last_result("NR5G");
    ASSERT_TRUE(prach_res && prach_res->pass);
    EXPECT_EQ(ASTROLABE_EXPECT_METRIC(prach_res, "DETECTED_PREAMBLE_IDX"), 17.0);
}

} // namespace

