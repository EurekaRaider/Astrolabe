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
        (void)engine->stop_tx();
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

TEST_F(Nr5gLoopbackTest, PucchPrachSrsDownlinkAnd200MhzCa) {
    (void)router->execute_line("VSA:SRAT 30.72e6; :VSA:BW 20e6; :VSA:CAPT:TIME 0.0012");

    // PUCCH Formats 0, 1, 2, 3, 4 (Formats 2/3/4 test CA-SCL Polar UCI decoding!)
    for (int fmt : {0, 1, 2, 3, 4}) {
        const std::size_t rb_n = (fmt == 2 || fmt == 3) ? 4 : 1;
        const std::size_t uci_b = (fmt <= 1) ? 2 : 16;
        const std::string p_str =
            "ch=pucch;bw=20;scs=30;rb_start=0;rb_num=" + std::to_string(rb_n) +
            ";pucch_fmt=" + std::to_string(fmt) + ";uci_bits=" + std::to_string(uci_b);
        (void)router->execute_line("VSG:PLAY:STAT ON,NR5G,\"" + p_str + "\"");
        (void)router->execute_line(
            "NR5G:CONF preset=NONE,ch=pucch,bw=20,scs=30,rb_start=0,rb_num=" +
            std::to_string(rb_n) + ",pucch_fmt=" + std::to_string(fmt) +
            ",uci_bits=" + std::to_string(uci_b) + "; :NR5G:INIT");
        auto pr = engine->last_result("NR5G");
        EXPECT_TRUE(pr.has_value() && pr->pass);
        EXPECT_TRUE(ASTROLABE_EXPECT_METRIC(pr, "UCI_PASS") == 1.0);
    }

    // PRACH Long Format 0 (839 ZC @ 1.25 kHz) and Short Format A1 (139 ZC @ 30 kHz)
    (void)router->execute_line("VSA:CAPT:TIME 0.002");
    for (const char* pfmt : {"0", "A1"}) {
        (void)router->execute_line(
            std::string("VSG:PLAY:STAT ON,NR5G,\"ch=prach;bw=20;scs=30;prach_fmt=") + pfmt +
            ";prach_idx=29\"");
        (void)router->execute_line(
            std::string("NR5G:CONF preset=NONE,ch=prach,bw=20,scs=30,prach_fmt=") + pfmt +
            ",prach_idx=29; :NR5G:INIT");
        auto rr = engine->last_result("NR5G");
        EXPECT_TRUE(rr.has_value() && rr->pass);
        EXPECT_TRUE(ASTROLABE_EXPECT_METRIC(rr, "DETECTED_PREAMBLE_IDX") == 29.0);
    }

    // SRS Comb-2 and Comb-4
    for (int ktc : {2, 4}) {
        (void)router->execute_line(
            "VSG:PLAY:STAT ON,NR5G,\"ch=srs;bw=20;scs=30;rb_start=0;rb_num=51;srs_comb=" +
            std::to_string(ktc) + "\"");
        (void)router->execute_line(
            "NR5G:CONF preset=NONE,ch=srs,bw=20,scs=30,rb_start=0,rb_num=51,srs_comb=" +
            std::to_string(ktc) + "; :NR5G:INIT");
        auto sr = engine->last_result("NR5G");
        EXPECT_TRUE(sr.has_value() && sr->pass);
        EXPECT_TRUE(ASTROLABE_EXPECT_METRIC(sr, "EVM_RMS_PCT") < 1.0);
    }

    // Downlink DL_RMC_100M & NR-FR1-TM3.1A + Multi-segment 360 MHz Stitched SEM on X410!
    auto gen = standards::create_nr_module()->create_waveform_generator();
    auto dl_rmc = gen->generate({{"preset", "DL_RMC_100M"}, {"slots", "1"}});
    EXPECT_TRUE(dl_rmc.has_value() && !dl_rmc->samples.empty());

    (void)router->execute_line("VSG:PLAY:STAT ON,NR5G,\"preset=NR-FR1-TM3.1A\"");
    const auto st_out = router->execute_line("NR5G:MASK:STIT? 100,360,100e3");
    // 360 MHz exceeds X410's 320 MHz usable_flat_bw_hz -> stitched across >= 2 segments!
    EXPECT_TRUE(st_out.has_value() && st_out->find(",1,") != std::string::npos);
    EXPECT_TRUE(st_out.has_value() && st_out->front() >= '2');

    // 200 MHz Intra-band Contiguous 2CC Carrier Aggregation (100 MHz + 100 MHz @ 245.76 MSps)
    (void)router->execute_line("VSG:POW -5.0; :VSA:REFL 5.0");
    (void)router->execute_line(
        "VSG:PLAY:STAT ON,NR5G,\"ca=2cc;cc0.bw=100;cc0.scs=30;cc0.mod=64QAM;"
        "cc1.bw=100;cc1.scs=30;cc1.mod=64QAM\"");
    (void)router->execute_line(
        "VSA:SRAT 245.76e6; :VSA:BW 220e6; :VSA:CAPT:TIME 0.0012; "
        ":NR5G:CA 2CC; :NR5G:CC0:BW 100; :NR5G:CC0:SCS 30; :NR5G:CC0:PUSCh:RB 0,273; "
        ":NR5G:CC0:PUSCh:MOD 64QAM; :NR5G:CC1:BW 100; :NR5G:CC1:SCS 30; "
        ":NR5G:CC1:PUSCh:RB 0,273; :NR5G:CC1:PUSCh:MOD 64QAM; :NR5G:INIT");
    auto ca200 = engine->last_result("NR5G");
    EXPECT_TRUE(ca200.has_value() && ca200->pass);
    EXPECT_TRUE(ASTROLABE_EXPECT_METRIC(ca200, "MASK_PASS") == 1.0);
    EXPECT_TRUE(ASTROLABE_EXPECT_METRIC(ca200, "CC0_CRC_PASS") == 1.0);
    EXPECT_TRUE(ASTROLABE_EXPECT_METRIC(ca200, "CC1_CRC_PASS") == 1.0);
    EXPECT_TRUE(ASTROLABE_EXPECT_METRIC(ca200, "EVM_RMS_PCT") < 2.5);
    EXPECT_TRUE(ASTROLABE_EXPECT_METRIC(ca200, "OBW_HZ") > 190.0e6);
    EXPECT_TRUE(ca200->find_metric("ACP_ADJ1") != nullptr);

    // Also verify +23 dBm (PC3 UE max power) 2CC CalibratedIqBurst directly via demodulator
    {
        const ParameterMap ca_pm{{"ca", "2CC"},    {"cc0.bw", "20"}, {"cc0.scs", "30"},
                                 {"cc0.mod", "64QAM"}, {"cc1.bw", "20"}, {"cc1.scs", "30"},
                                 {"cc1.mod", "64QAM"}};
        auto ca_wf = gen->generate(ca_pm);
        EXPECT_TRUE(ca_wf.has_value());
        if (ca_wf) {
            CalibratedIqBurst hi_burst;
            hi_burst.meta.center_freq_hz = 3500e6;
            hi_burst.meta.sample_rate_hz = ca_wf->sample_rate_hz;
            hi_burst.meta.num_channels = 1;
            hi_burst.meta.samples_per_channel = ca_wf->samples.size();
            const float scale_23dbm = std::pow(10.0f, 23.0f / 20.0f);
            hi_burst.samples.resize(ca_wf->samples.size());
            for (std::size_t i = 0; i < ca_wf->samples.size(); ++i) {
                hi_burst.samples[i] = ca_wf->samples[i] * scale_23dbm;
            }
            auto hi_res = standards::create_nr_module()->create_demodulator()->analyze(hi_burst, ca_pm);
            EXPECT_TRUE(hi_res.has_value() && hi_res->pass);
            EXPECT_TRUE(ASTROLABE_EXPECT_METRIC(hi_res, "MASK_PASS") == 1.0);
        }
    }

    // 2CC -> direct Preset (WITHOUT :NR5G:CA 1CC or *RST) + custom NR5G:RNTI scrambling verification
    (void)router->execute_line("VSG:POW -10.0; :VSA:REFL 0.0");
    (void)router->execute_line("VSG:PLAY:STAT ON,NR5G,\"preset=G-FR1-A1-2;rnti=12345\"");
    (void)router->execute_line(
        "VSA:SRAT 30.72e6; :VSA:BW 25e6; :NR5G:PRES G-FR1-A1-2; "
        ":NR5G:RNTI 12345; :NR5G:INIT");
    auto rnti_ok = engine->last_result("NR5G");
    EXPECT_TRUE(rnti_ok.has_value() && rnti_ok->pass);
    EXPECT_TRUE(ASTROLABE_EXPECT_METRIC(rnti_ok, "CRC_PASS") == 1.0);

    (void)router->execute_line(":NR5G:RNTI 54321; :NR5G:INIT");
    auto rnti_bad = engine->last_result("NR5G");
    EXPECT_TRUE(rnti_bad.has_value() && ASTROLABE_EXPECT_METRIC(rnti_bad, "CRC_PASS") == 0.0);
    (void)router->execute_line(":NR5G:RNTI 17921");

    // 1CC 100 MHz (rb_num=273) -> 2CC 20+20 MHz (no explicit cc#.rb_num) WITHOUT *RST
    (void)router->execute_line("NR5G:BW 100; :NR5G:PUSCh:RB 0,273");
    (void)router->execute_line(
        "VSG:PLAY:STAT ON,NR5G,\"ca=2cc;cc0.bw=20;cc0.scs=30;cc0.mod=64QAM;"
        "cc1.bw=20;cc1.scs=30;cc1.mod=64QAM\"");
    (void)router->execute_line(
        "VSA:SRAT 61.44e6; :VSA:BW 45e6; :NR5G:CA 2CC; :NR5G:CC0:BW 20; :NR5G:CC0:SCS 30; "
        ":NR5G:CC0:PUSCh:MOD 64QAM; :NR5G:CC1:BW 20; :NR5G:CC1:SCS 30; "
        ":NR5G:CC1:PUSCh:MOD 64QAM; :NR5G:INIT");
    auto ca40 = engine->last_result("NR5G");
    EXPECT_TRUE(ca40.has_value() && ca40->pass);
    EXPECT_TRUE(ASTROLABE_EXPECT_METRIC(ca40, "CC0_CRC_PASS") == 1.0);
    EXPECT_TRUE(ASTROLABE_EXPECT_METRIC(ca40, "CC1_CRC_PASS") == 1.0);

    // Negative / boundary validation checks (NaN/Inf, invalid numerology, RB overflow, SRS < 4 RB, short capture)
    EXPECT_FALSE(gen->generate({{"srate", "nan"}}).has_value());
    EXPECT_FALSE(gen->generate({{"bw", "100"}, {"scs", "15"}}).has_value());
    EXPECT_FALSE(gen->generate({{"bw", "20"}, {"scs", "30"}, {"rb_start", "50"}, {"rb_num", "5"}}).has_value());
    EXPECT_FALSE(gen->generate({{"ch", "SRS"}, {"bw", "20"}, {"scs", "30"}, {"rb_num", "2"}}).has_value());
    auto short_demod = standards::create_nr_module()->create_demodulator();
    CalibratedIqBurst tiny;
    tiny.meta.sample_rate_hz = 30.72e6;
    tiny.meta.num_channels = 1;
    tiny.meta.samples_per_channel = 64;
    tiny.samples.assign(64, ComplexF{0.1f, 0.0f});
    EXPECT_FALSE(short_demod->analyze(tiny, {{"bw", "20"}, {"scs", "30"}}).has_value());

    // Direct single-capture demodulator latency benchmark (20 MHz & 100 MHz FR1 PUSCH + QC-LDPC)
    auto nr_mod = standards::create_nr_module();
    auto demod = nr_mod->create_demodulator();
    const auto bench_case = [&](const char* label, const ParameterMap& p) {
        auto wf = gen->generate(p);
        EXPECT_TRUE(wf.has_value());
        if (!wf) return;
        CalibratedIqBurst burst;
        burst.meta.center_freq_hz = 3500e6;
        burst.meta.sample_rate_hz = wf->sample_rate_hz;
        burst.meta.num_channels = 1;
        burst.meta.samples_per_channel = wf->samples.size();
        const float scale = std::pow(10.0f, -10.0f / 20.0f);
        burst.samples.resize(wf->samples.size());
        for (std::size_t i = 0; i < burst.samples.size(); ++i) {
            burst.samples[i] = wf->samples[i] * scale;
        }
        (void)demod->analyze(burst, p);
        const auto t0 = std::chrono::steady_clock::now();
        for (int k = 0; k < 5; ++k) {
            auto r = demod->analyze(burst, p);
            EXPECT_TRUE(r.has_value() && r->pass);
        }
        const double avg_ms =
            std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0)
                .count() /
            5.0;
        std::cout << "[Benchmark] " << label << ": " << avg_ms << " ms\n";
    };
    bench_case("NR5G FR1 20MHz 30kSCS 64-QAM PUSCH + LDPC",
               {{"preset", "REDCAP_20M"}, {"slots", "2"}});
    bench_case("NR5G FR1 100MHz 30kSCS 256-QAM PUSCH + LDPC",
               {{"preset", "UL_CP_256QAM"}, {"slots", "2"}});
}

} // namespace

