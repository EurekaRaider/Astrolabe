#include "../test_utils.hpp"

#include "host_cli_options.hpp"

#include <astrolabe/cal/calibration_store.hpp>
#include <astrolabe/core/async_logger.hpp>
#include <astrolabe/core/fixture_loss.hpp>
#include <astrolabe/core/string_utils.hpp>
#include <astrolabe/engine/host_engine.hpp>
#include <astrolabe/hal/hal_common.hpp>
#include <astrolabe/hal/linear_cal_table.hpp>
#include <astrolabe/hal/virtual/virtual_rf_device.hpp>
#include <astrolabe/scpi/scpi_parser.hpp>
#include <astrolabe/scpi/scpi_router.hpp>
#include <astrolabe/standards/gprf/gprf_module.hpp>
#include <astrolabe/standards/lte/lte_module.hpp>
#include <astrolabe/waveform/sigmf.hpp>

#include <gtest/gtest.h>

#include <cmath>
#include <filesystem>
#include <fstream>
#include <memory>
#include <string>
#include <vector>

namespace astrolabe::test {
namespace {

TEST(AuditCoreScpiHalTest, ParseDoubleRejectsHexFloatsAndFixtureEmptyIdMatchesLegacy) {
    EXPECT_FALSE(parse_double("0x10").has_value());
    EXPECT_FALSE(parse_double("0x1.8p+1").has_value());
    EXPECT_FALSE(parse_double("0X1p0").has_value());
    ASSERT_TRUE(parse_double("1.5e3").has_value());
    EXPECT_NEAR(*parse_double("1.5e3"), 1500.0, 1e-9);
    ASSERT_TRUE(parse_double("-2.5e-4").has_value());
    EXPECT_NEAR(*parse_double("-2.5e-4"), -2.5e-4, 1e-12);

    const std::vector<FixturePathLossPoint> pts{
        {"FIX_A", "VSA1", 1.0e9, 1.0},
        {"FIX_A", "VSA1", 3.0e9, 3.0},
        {"FIX_B", "VSA1", 2.0e9, 5.0},
        {"FIX_B", "VSA1", 3.0e9, 7.0},
    };
    IndexedFixtureLossTable tbl;
    tbl.build(pts);
    for (double f_hz : {1.0e9, 1.5e9, 2.0e9, 2.5e9, 3.0e9}) {
        EXPECT_NEAR(tbl.lookup_port_db(f_hz, "VSA1", ""),
                    interpolate_port_fixture_loss_db(pts, f_hz, "VSA1", ""), 1e-9);
    }
}

TEST(AuditCoreScpiHalTest, AsyncLoggerRejectsControlCharsAndCliValidatesInstPorts) {
    EXPECT_FALSE(AsyncLogger::global().set_directory("logs\nbad").has_value());
    EXPECT_FALSE(AsyncLogger::global().set_directory("logs\rbad").has_value());
    EXPECT_FALSE(AsyncLogger::global().set_directory("logs\x1b[31m").has_value());

    EXPECT_FALSE(host_cli::parse_inst_ports_arg("5026,5026", 4).has_value());
    EXPECT_FALSE(host_cli::parse_inst_ports_arg("notaport", 4).has_value());
    EXPECT_FALSE(host_cli::parse_inst_ports_arg("70000", 4).has_value());

    host_cli::HostCliOptions opts;
    opts.port = 5025;
    opts.hislip_port = 4880;
    opts.web_port = 8080;
    opts.inst_ports_arg = "5025:0";
    opts.inst_ports_explicit = true;
    EXPECT_FALSE(host_cli::resolve_inst_specs(opts, 4).has_value());

    opts.inst_ports_arg = "4880:0";
    EXPECT_FALSE(host_cli::resolve_inst_specs(opts, 4).has_value());

    opts.inst_ports_arg = "8080:0";
    EXPECT_FALSE(host_cli::resolve_inst_specs(opts, 4).has_value());

    opts.inst_ports_arg = "5030:0,5031:1";
    const auto ok_specs = host_cli::resolve_inst_specs(opts, 4);
    ASSERT_TRUE(ok_specs.has_value()) << ok_specs.error().message;
    EXPECT_EQ(ok_specs->size(), 2u);
}

TEST(AuditCoreScpiHalTest, SigMfRejectsDuplicateGlobalAndMixedDuplicateKeys) {
    const ScopedTempPath tmp("astrolabe_audit_sigmf");
    std::filesystem::create_directories(tmp.path());

    const auto write_pair = [&](const std::string& name, const std::string& meta_json) {
        const std::string stem = (tmp.path() / name).string();
        std::ofstream(stem + ".sigmf-meta", std::ios::binary) << meta_json;
        const std::vector<ComplexF> iq(32, ComplexF{0.5f, 0.0f});
        std::ofstream(stem + ".sigmf-data", std::ios::binary)
            .write(reinterpret_cast<const char*>(iq.data()),
                   static_cast<std::streamsize>(iq.size() * sizeof(ComplexF)));
        return stem;
    };

    const std::string dup_global = write_pair(
        "dup_global",
        R"({"global":{"core:datatype":"cf32_le","core:sample_rate":10e6},"global":{"core:datatype":"cf32_le","core:sample_rate":20e6}})");
    EXPECT_FALSE(waveform::SigMfCodec::load(dup_global).has_value());

    const std::string dup_mixed = write_pair(
        "dup_mixed",
        R"({"global":{"core:datatype":"cf32_le","core:sample_rate":10e6,"core:sample_rate":"not_a_num"}})");
    EXPECT_FALSE(waveform::SigMfCodec::load(dup_mixed).has_value());
}

TEST(AuditCoreScpiHalTest, ScpiParserRouterFetchFixtureKvAndNumericRange) {
    const auto parsed = scpi::ScpiParser::parse_line("VSA:FREQ ?2.4e9");
    ASSERT_EQ(parsed.size(), 1u);
    EXPECT_FALSE(parsed[0].is_query);

    const ScopedTempPath db("astrolabe_audit_scpi.db");
    auto store = std::make_shared<SqliteCalibrationStore>(db.string());
    ASSERT_TRUE(store->initialize().has_value());
    auto dev = std::make_unique<hal::VirtualRfDevice>(hal::VirtualUsrpProfile::X410, "AUDIT-SCPI");
    HostEngine engine(std::move(dev), store, 2);
    ASSERT_TRUE(engine.standards().register_module(standards::create_gprf_module()).has_value());
    ASSERT_TRUE(engine.standards().register_module(standards::create_lte_module()).has_value());
    ASSERT_TRUE(engine.initialize().has_value());
    scpi::ScpiRouter router(engine);

    // Empty constellation query must return SCPI definite-length empty block #10, not NAN.
    const auto cons = router.execute_line("FETC:GPRF:TRAC:CONS?");
    ASSERT_TRUE(cons.has_value());
    EXPECT_EQ(*cons, "#10");

    // Fixture ID validation matches Web API (reject whitespace, path traversal, >64 chars).
    for (const std::string& bad_cmd : {
             std::string("ROUT:FIXT \"bad id\""),
             std::string("ROUT:FIXT \"../escape\""),
             std::string("ROUT:FIXT \"") + std::string(65, 'A') + "\"",
         }) {
        (void)router.execute_line("*CLS");
        (void)router.execute_line(bad_cmd);
        const auto err = router.execute_line("SYST:ERR?");
        ASSERT_TRUE(err.has_value());
        EXPECT_NE(err->rfind("0,", 0), 0u) << bad_cmd;
    }

    // Semicolon KV token merge preserves bw=10 even when listed before preset=.
    (void)router.execute_line("*CLS; LTE:CONF bw=10;preset=RMC_A5-7");
    const auto lte_conf = router.execute_line("LTE:CONF?");
    ASSERT_TRUE(lte_conf.has_value());
    EXPECT_NE(lte_conf->find("bw=10"), std::string::npos) << *lte_conf;

    // Lowercase TX loss override key works and *RST resets cleanly.
    (void)router.execute_line("*CLS; :VSG:POW -20; :VSG:PLAY:STAT ON,GPRF,\"loss_db=12\"");
    const auto err_tx = router.execute_line("SYST:ERR?");
    ASSERT_TRUE(err_tx.has_value());
    EXPECT_EQ(err_tx->rfind("0,", 0), 0u) << *err_tx;
    (void)router.execute_line("*RST; *CLS");

    // Exact IEEE-754 exponent boundary handling (1e-308 valid, 2.0e308 -> -222 overflow).
    (void)router.execute_line("CAL:FREQ:PPM 1e-308");
    EXPECT_EQ(router.execute_line("SYST:ERR?")->rfind("0,", 0), 0u);
    (void)router.execute_line("CAL:FREQ:PPM 2.0e308");
    EXPECT_EQ(router.execute_line("SYST:ERR?")->rfind("-222,", 0), 0u);
}

TEST(AuditCoreScpiHalTest, CalOneDbCompressionCeilingLossBoundsAndMultiDutFlatBw) {
    hal::LinearIqCalState st;
    for (double g : {20.0, 21.0, 22.0}) {
        ASSERT_TRUE(hal::apply_cal_point_to_state(
                        st, CalibrationPoint{.type = CalEntryType::RxPower, .channel = 0,
                                             .freq_hz = 2.4e9, .gain_db = g,
                                             .reference_value = -20.0, .measured_value = -20.0})
                        .has_value());
    }
    // 1 dB sweep entering compression (23 dB transitional +0.8 dB, 24 dB +1.6 dB >= 1.0 dB vs 22 dB)
    // must detect compression, prune transitional 23 dB point, and lock ceiling at 22 dB.
    ASSERT_TRUE(hal::apply_cal_point_to_state(
                    st, CalibrationPoint{.type = CalEntryType::RxPower, .channel = 0,
                                         .freq_hz = 2.4e9, .gain_db = 23.0,
                                         .reference_value = -20.0, .measured_value = -20.8})
                    .has_value());
    ASSERT_TRUE(hal::apply_cal_point_to_state(
                    st, CalibrationPoint{.type = CalEntryType::RxPower, .channel = 0,
                                         .freq_hz = 2.4e9, .gain_db = 24.0,
                                         .reference_value = -20.0, .measured_value = -21.6})
                    .has_value());
    ASSERT_EQ(st.rx_gain_ceilings.size(), 1u);
    EXPECT_NEAR(st.rx_gain_ceilings[0].max_linear_gain_db, 22.0, 1e-6);

    // A further compressed point at 25 dB must preserve (not clear/raise) the 22 dB ceiling.
    ASSERT_TRUE(hal::apply_cal_point_to_state(
                    st, CalibrationPoint{.type = CalEntryType::RxPower, .channel = 0,
                                         .freq_hz = 2.4e9, .gain_db = 25.0,
                                         .reference_value = -20.0, .measured_value = -22.5})
                    .has_value());
    ASSERT_EQ(st.rx_gain_ceilings.size(), 1u);
    EXPECT_NEAR(st.rx_gain_ceilings[0].max_linear_gain_db, 22.0, 1e-6);
}

TEST(AuditCoreScpiHalTest, LossBoundsVsgCalCwAndMultiDutFlatBwFallback) {
    const ScopedTempPath db("astrolabe_audit_hal.db");
    auto store = std::make_shared<SqliteCalibrationStore>(db.string());
    ASSERT_TRUE(store->initialize().has_value());
    auto dev = std::make_unique<hal::VirtualRfDevice>(hal::VirtualUsrpProfile::B200, "AUDIT-B200");
    dev->set_virtual_dut_tones({{2.400e9, -25.0, 0}, {2.430e9, -25.0, 0}});
    HostEngine engine(std::move(dev), store, 2);
    ASSERT_TRUE(engine.standards().register_module(standards::create_gprf_module()).has_value());
    ASSERT_TRUE(engine.initialize().has_value());

    // Extreme loss override (> 200 dB) is rejected at HAL and HostEngine boundaries.
    CalibratedIqBurst burst;
    burst.meta = {.center_freq_hz = 2.4e9, .sample_rate_hz = 10e6, .bandwidth_hz = 5e6,
                  .num_channels = 1, .samples_per_channel = 16};
    burst.samples.assign(16, ComplexF{0.1f, 0.0f});
    VsaConfig bad_vsa = engine.vsa_config();
    bad_vsa.path_loss_override_db = 250.0;
    EXPECT_FALSE(engine.device().validate_vsa_config(bad_vsa).has_value());
    bad_vsa.path_loss_override_db = 1000.0;
    EXPECT_FALSE(
        hal::apply_hal_rx_channel_cal(engine.device(), burst, bad_vsa, nullptr, 0, 30.0, 0.0, 0.5)
            .has_value());
    EXPECT_FALSE(engine.upsert_fixture_loss({"DEFAULT", "VSA1", 2.4e9, 250.0}).has_value());
    VsgConfig bad_ch_vsg;
    bad_ch_vsg.channels = {99};
    EXPECT_FALSE(engine.start_vsg_cal_cw_with_config(bad_ch_vsg, 100e3).has_value());

    // Multi-DUT span where lo_span_hz + bw_st_hz > usable_flat_bw_hz (B200 usable_flat_bw=40 MHz)
    // must cleanly fall back to serialized station captures and succeed.
    VsaConfig ok_vsa = engine.vsa_config();
    ok_vsa.ref_level_dbm = -15.0;
    ok_vsa.sample_rate_hz = 25e6;
    ok_vsa.bandwidth_hz = 25e6;
    engine.set_vsa_config(ok_vsa);
    ASSERT_TRUE(engine.bind_station("S1", {0}).has_value());
    ASSERT_TRUE(engine.bind_station("S2", {0}).has_value());
    ASSERT_TRUE(engine.configure_station("S1", "GPRF", 2.400e9, {{"chan_bw_hz", "20e6"}}).has_value());
    ASSERT_TRUE(engine.configure_station("S2", "GPRF", 2.430e9, {{"chan_bw_hz", "20e6"}}).has_value());
    const auto md = engine.run_parallel_stations();
    ASSERT_TRUE(md.has_value()) << md.error().message;
    EXPECT_FALSE(md->executed_in_parallel);
    EXPECT_EQ(md->station_results.size(), 2u);
}

} // namespace
} // namespace astrolabe::test
