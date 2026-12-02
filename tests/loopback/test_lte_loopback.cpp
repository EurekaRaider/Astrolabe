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

int g_failures = 0;

void check(bool cond, const char* expr, const char* file, int line) {
    if (!cond) {
        std::cerr << "[FAIL] " << file << ":" << line << " -> " << expr << "\n";
        ++g_failures;
    }
}

#define CHECK(expr) check((expr), #expr, __FILE__, __LINE__)

using namespace astrolabe;

struct LteTestRig {
    std::filesystem::path db_path;
    hal::VirtualRfDevice* raw_dev{nullptr};
    std::unique_ptr<HostEngine> engine;
    std::unique_ptr<scpi::ScpiRouter> router;

    LteTestRig() : db_path(test::unique_temp_path("lte_loopback.db")) {
        hal::VirtualHwImpairments imp;
        imp.rx_gain_error_db = 0.0;
        imp.lo_freq_error_ppm = 0.05;
        imp.noise_floor_dbm_hz = -168.0;

        auto vdev = std::make_unique<hal::VirtualRfDevice>(
            hal::VirtualUsrpProfile::X410, "SIM-X410-LTE", imp);
        vdev->set_tx_loopback(true);
        raw_dev = vdev.get();

        auto store = std::make_shared<SqliteCalibrationStore>(db_path.string());
        CHECK(store->initialize().has_value());
        engine = std::make_unique<HostEngine>(std::move(vdev), std::move(store));
        CHECK(engine->standards().register_module(standards::create_gprf_module()).has_value());
        CHECK(engine->standards().register_module(standards::create_lte_module()).has_value());
        CHECK(engine->initialize().has_value());
        router = std::make_unique<scpi::ScpiRouter>(*engine);
    }

    ~LteTestRig() {
        (void)engine->stop_tx();
        std::error_code ec;
        std::filesystem::remove(db_path, ec);
        std::filesystem::remove(db_path.string() + "-wal", ec);
        std::filesystem::remove(db_path.string() + "-shm", ec);
    }
};

void test_lte_pusch_and_hierarchical_scpi(LteTestRig& rig) {
    // Configure LTE 20 MHz 256-QAM PUSCH with multiplexed UCI via hierarchical SCPI rules!
    (void)rig.router->execute_line(
        "VSG:FREQ 1950e6; :VSG:POW -10.0; :VSA:FREQ 1950e6; :VSA:SRAT 30.72e6; "
        ":VSA:BW 20e6; :VSA:REFL 0.0; :VSA:CAPT:TIME 0.002");
    (void)rig.router->execute_line(
        "LTE:PRES RMC_A7-7; :LTE:PUSC:RB 0,100; :LTE:PUSC:MOD 256QAM; :LTE:CONF mux_uci=1,uci_bits=8");
    const auto q_rb = rig.router->execute_read_only_line("LTE:PUSCh:RB?", "GLOBAL");
    CHECK(q_rb.has_value() && *q_rb == "0,100");

    (void)rig.router->execute_line(
        "VSG:PLAY:STAT ON,LTE,\"preset=RMC_A7-7;mod=256QAM;mux_uci=1;uci_bits=8\"");
    (void)rig.router->execute_line("LTE:INIT");
    CHECK(rig.router->execute_line("SYST:ERR?") == "0,\"No error\"");

    auto res = rig.engine->last_result("LTE");
    CHECK(res.has_value() && res->pass);
    CHECK(std::abs(ASTROLABE_METRIC(res, "POWER_RMS", g_failures) - (-10.0)) < 0.6);
    CHECK(ASTROLABE_METRIC(res, "EVM_RMS_PCT", g_failures) < 1.0);
    CHECK(ASTROLABE_METRIC(res, "CRC_PASS", g_failures) == 1.0);
    CHECK(ASTROLABE_METRIC(res, "UCI_PASS", g_failures) == 1.0);
    CHECK(ASTROLABE_METRIC(res, "BLER_PCT", g_failures) == 0.0);

    // Partial-RB (10 RBs) TDD burst + 100 MSps non-30.72M resampler verification!
    (void)rig.router->execute_line(
        "VSG:PLAY:STAT ON,LTE,\"duplex=tdd;bw=10;rb_start=4;rb_num=10;mod=64QAM;idle_us=1000;srate=100e6\"");
    (void)rig.router->execute_line(
        "VSA:SRAT 100e6; :VSA:BW 20e6; :VSA:CAPT:TIME 0.003; "
        ":LTE:CONF preset=NONE,mux_uci=0,duplex=tdd,bw=10,rb_start=4,rb_num=10,mod=64QAM; :LTE:INIT");
    auto res_part = rig.engine->last_result("LTE");
    CHECK(res_part.has_value() && res_part->pass);
    CHECK(ASTROLABE_METRIC(res_part, "CRC_PASS", g_failures) == 1.0);
    CHECK(ASTROLABE_METRIC(res_part, "INBAND_MARGIN_DB", g_failures) > 5.0);
    CHECK(ASTROLABE_METRIC(res_part, "ON_OFF_MASK_PASS", g_failures) == 1.0);
}

void test_lte_pucch_prach_srs_dl_and_2cc(LteTestRig& rig) {
    (void)rig.router->execute_line("VSA:SRAT 30.72e6; :VSA:BW 20e6; :VSA:CAPT:TIME 0.002");

    // PUCCH Formats 1a, 2, 3, and 4
    for (const char* fmt : {"1A", "2", "3", "4"}) {
        const std::string uci_b = (std::string(fmt) == "3" || std::string(fmt) == "4") ? "16" : "4";
        const std::string play_cmd =
            std::string("VSG:PLAY:STAT ON,LTE,\"ch=pucch;bw=20;rb_start=0;rb_num=1;pucch_fmt=") +
            fmt + ";uci_bits=" + uci_b + "\"";
        (void)rig.router->execute_line(play_cmd);
        (void)rig.router->execute_line(
            std::string("LTE:CONF preset=NONE,duplex=fdd,ch=pucch,bw=20,rb_start=0,rb_num=1,pucch_fmt=") +
            fmt + ",uci_bits=" + uci_b + "; :LTE:INIT");
        auto pr = rig.engine->last_result("LTE");
        CHECK(pr.has_value() && pr->pass);
        CHECK(ASTROLABE_METRIC(pr, "UCI_PASS", g_failures) == 1.0);
    }

    // PRACH Format 0 (839 ZC @ 1.25 kHz) and Format 4 (139 ZC @ 7.5 kHz)
    for (int pfmt : {0, 4}) {
        (void)rig.router->execute_line(
            "VSG:PLAY:STAT ON,LTE,\"ch=prach;bw=20;prach_fmt=" + std::to_string(pfmt) +
            ";prach_idx=17\"");
        (void)rig.router->execute_line(
            "LTE:CONF ch=prach,bw=20,prach_fmt=" + std::to_string(pfmt) +
            ",prach_idx=17; :LTE:INIT");
        auto rr = rig.engine->last_result("LTE");
        CHECK(rr.has_value() && rr->pass);
        CHECK(ASTROLABE_METRIC(rr, "DETECTED_PREAMBLE_IDX", g_failures) == 17.0);
        CHECK(std::abs(ASTROLABE_METRIC(rr, "PRACH_TA_US", g_failures)) < 2.0);
    }

    // SRS Comb-2
    (void)rig.router->execute_line("VSG:PLAY:STAT ON,LTE,\"ch=srs;bw=20;rb_start=0;rb_num=100\"");
    (void)rig.router->execute_line("LTE:CONF ch=srs,bw=20,rb_start=0,rb_num=100; :LTE:INIT");
    auto sr = rig.engine->last_result("LTE");
    CHECK(sr.has_value() && sr->pass);
    CHECK(ASTROLABE_METRIC(sr, "EVM_RMS_PCT", g_failures) < 1.0);

    // Downlink RMC & E-TM 3.1 waveform generation + stitched SEM
    auto gen = standards::create_lte_module()->create_waveform_generator();
    auto dl_rmc = gen->generate({{"preset", "DL_RMC_20M"}, {"subframes", "2"}});
    auto dl_etm = gen->generate({{"preset", "ETM_3.1"}, {"subframes", "1"}});
    CHECK(dl_rmc.has_value() && dl_rmc->samples.size() == 2 * 30720);
    CHECK(dl_etm.has_value() && dl_etm->samples.size() == 30720);

    (void)rig.router->execute_line("VSG:PLAY:STAT ON,LTE,\"preset=ETM_3.1\"");
    const auto st_out = rig.router->execute_line("LTE:MASK:STIT? 20,70,100e3");
    CHECK(st_out.has_value() && st_out->find(",1,") != std::string::npos);

    // 0-arg & preset-configured LTE:MASK:STIT? + extreme BW overflow rejection
    (void)rig.router->execute_line("LTE:PRES RMC_A5-7");
    const auto st_zero_arg = rig.router->execute_line("LTE:MASK:STIT?");
    CHECK(st_zero_arg.has_value() && st_zero_arg->find(",1,") != std::string::npos);
    const auto st_bad_bw = rig.router->execute_line("LTE:MASK:STIT? 1e20");
    CHECK(st_bad_bw.has_value() && *st_bad_bw == "ERROR");
    (void)rig.router->execute_line("*CLS");

    // Intra-band Contiguous 2CC Carrier Aggregation (20 MHz + 20 MHz = ~40 MHz)
    (void)rig.router->execute_line("VSG:POW -5.0; :VSA:REFL 5.0");
    (void)rig.router->execute_line(
        "VSG:PLAY:STAT ON,LTE,\"ca=2cc;cc0.bw=20;cc0.mod=64QAM;cc1.bw=20;cc1.mod=16QAM\"");
    (void)rig.router->execute_line(
        "VSA:SRAT 61.44e6; :VSA:BW 50e6; :VSA:CAPT:TIME 0.002; "
        ":LTE:CA 2CC; :LTE:CC0:BW 20; :LTE:CC0:PUSCh:MOD 64QAM; "
        ":LTE:CC1:BW 20; :LTE:CC1:PUSCh:MOD 16QAM; :LTE:INIT");
    auto ca_res = rig.engine->last_result("LTE");
    CHECK(ca_res.has_value() && ca_res->pass);
    CHECK(ASTROLABE_METRIC(ca_res, "MASK_PASS", g_failures) == 1.0);
    CHECK(ASTROLABE_METRIC(ca_res, "CC0_CRC_PASS", g_failures) == 1.0);
    CHECK(ASTROLABE_METRIC(ca_res, "CC1_CRC_PASS", g_failures) == 1.0);
    CHECK(ASTROLABE_METRIC(ca_res, "EVM_RMS_PCT", g_failures) < 2.5);
    CHECK(ASTROLABE_METRIC(ca_res, "OBW_HZ", g_failures) > 35.0e6);
    CHECK(ca_res->find_metric("ACP_ADJ1") != nullptr);

    // High-power +23 dBm (3GPP UE PC3 max output) 2CC CalibratedIqBurst SEM & CRC check
    {
        const ParameterMap ca_pm{
            {"ca", "2CC"}, {"cc0.bw", "20"}, {"cc0.mod", "64QAM"}, {"cc1.bw", "20"}, {"cc1.mod", "16QAM"}};
        auto ca_wf = gen->generate(ca_pm);
        CHECK(ca_wf.has_value());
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
            CHECK(hi_res.has_value() && hi_res->pass);
            CHECK(ASTROLABE_METRIC(hi_res, "MASK_PASS", g_failures) == 1.0);
        }
    }

    // 2CC -> 1CC switch WITHOUT *RST, plus DL preset (ETM_3.1) -> UL PUSCH transition WITHOUT *RST
    (void)rig.router->execute_line("VSG:POW -10.0; :VSA:REFL 0.0");
    (void)rig.router->execute_line("LTE:PRES ETM_3.1");
    (void)rig.router->execute_line("VSG:PLAY:STAT ON,LTE,\"preset=RMC_A3-4\"");
    (void)rig.router->execute_line(
        "VSA:SRAT 30.72e6; :VSA:BW 20e6; :LTE:CA 1CC; "
        ":LTE:BW 5; :LTE:PUSCh:MCS 4; :LTE:PUSCh:MOD QPSK; :LTE:PUSCh:RB 0,25; :LTE:INIT");
    auto back_1cc = rig.engine->last_result("LTE");
    CHECK(back_1cc.has_value() && back_1cc->pass);
    CHECK(ASTROLABE_METRIC(back_1cc, "CRC_PASS", g_failures) == 1.0);

    // 1CC PUCCH (rb_num=1) -> 2CC (20+20 MHz, no explicit cc#.rb_num) -> 2CC -> Preset WITHOUT *RST
    (void)rig.router->execute_line("LTE:CONF ch=pucch,bw=20,rb_start=0,rb_num=1");
    (void)rig.router->execute_line(
        "VSG:PLAY:STAT ON,LTE,\"ca=2cc;cc0.bw=20;cc0.mod=64QAM;cc1.bw=20;cc1.mod=64QAM\"");
    (void)rig.router->execute_line(
        "VSA:SRAT 61.44e6; :VSA:BW 50e6; :LTE:CA 2CC; :LTE:CC0:BW 20; :LTE:CC0:PUSCh:MOD 64QAM; "
        ":LTE:CC1:BW 20; :LTE:CC1:PUSCh:MOD 64QAM; :LTE:INIT");
    auto ca_after_pucch = rig.engine->last_result("LTE");
    CHECK(ca_after_pucch.has_value() && ca_after_pucch->pass);
    CHECK(ASTROLABE_METRIC(ca_after_pucch, "CC0_CRC_PASS", g_failures) == 1.0);

    (void)rig.router->execute_line("VSG:PLAY:STAT ON,LTE,\"preset=RMC_A5-7\"");
    (void)rig.router->execute_line("VSA:SRAT 30.72e6; :VSA:BW 20e6; :LTE:PRES RMC_A5-7; :LTE:INIT");
    auto preset_after_2cc = rig.engine->last_result("LTE");
    CHECK(preset_after_2cc.has_value() && preset_after_2cc->pass);
    CHECK(ASTROLABE_METRIC(preset_after_2cc, "CRC_PASS", g_failures) == 1.0);

    // Negative / boundary validation checks (NaN/Inf, RB overflow, short capture)
    CHECK(!gen->generate({{"srate", "nan"}}).has_value());
    CHECK(!gen->generate({{"idle_us", "inf"}}).has_value());
    CHECK(!gen->generate({{"bw", "1.4"}, {"rb_start", "4"}, {"rb_num", "4"}}).has_value());
    auto short_demod = standards::create_lte_module()->create_demodulator();
    CalibratedIqBurst tiny;
    tiny.meta.sample_rate_hz = 30.72e6;
    tiny.meta.num_channels = 1;
    tiny.meta.samples_per_channel = 64;
    tiny.samples.assign(64, ComplexF{0.1f, 0.0f});
    CHECK(!short_demod->analyze(tiny, {{"bw", "20"}}).has_value());

    // Direct single-capture demodulator latency benchmark (1.4 MHz & 20 MHz 256-QAM)
    auto lte_mod = standards::create_lte_module();
    auto demod = lte_mod->create_demodulator();
    for (const char* preset : {"RMC_A3-2", "RMC_A7-7"}) {
        auto wf = gen->generate({{"preset", preset}, {"subframes", "1"}});
        CHECK(wf.has_value());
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
            CHECK(r.has_value() && r->pass);
        }
        const double avg_ms =
            std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0)
                .count() /
            5.0;
        std::cout << "[Benchmark] LTE " << preset << " PUSCH + Turbo: " << avg_ms << " ms\n";
    }
}

} // namespace

int main() {
    LteTestRig rig;
    test_lte_pusch_and_hierarchical_scpi(rig);
    test_lte_pucch_prach_srs_dl_and_2cc(rig);

    if (g_failures > 0) {
        std::cerr << "[test_lte_loopback] FAILED with " << g_failures << " failure(s)\n";
        return 1;
    }
    std::cout << "[test_lte_loopback] ALL PASSED\n";
    return 0;
}
