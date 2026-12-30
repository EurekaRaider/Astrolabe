#include "web_server_test_helpers.hpp"

#include <astrolabe/core/async_logger.hpp>

#include <atomic>
#include <chrono>
#include <thread>

namespace {

using namespace astrolabe::test_web;

void verify_bt_binary_traces(std::uint16_t port) {
    const auto spec_bin = http_request(port, "GET", "/api/v1/inst/GLOBAL/trace/BT/spectrum.bin?max_bins=512");
    ASSERT_EQ(spec_bin.status, 200);
    ASSERT_GE(spec_bin.body.size(), 40u);
    EXPECT_EQ(spec_bin.body.substr(0, 4), "ASPC");
    const std::uint32_t spec_bins = read_u32_le(spec_bin.body, 8);
    EXPECT_TRUE(spec_bins > 0 && spec_bins <= 512);
    EXPECT_EQ(spec_bin.body.size(), 40u + static_cast<std::size_t>(spec_bins) * 8u);

    const auto td_bin = http_request(port, "GET", "/api/v1/inst/GLOBAL/trace/BT/timedomain.bin?max_buckets=256");
    ASSERT_EQ(td_bin.status, 200);
    ASSERT_GE(td_bin.body.size(), 48u);
    EXPECT_EQ(td_bin.body.substr(0, 4), "ATDM");
    const std::uint32_t td_buckets = read_u32_le(td_bin.body, 8);
    EXPECT_TRUE(td_buckets > 0 && td_buckets <= 256);
    EXPECT_EQ(td_bin.body.size(), 48u + static_cast<std::size_t>(td_buckets) * 12u);

    const auto cons_dens = http_request(port, "GET", "/api/v1/inst/GLOBAL/trace/BT/constellation.bin?mode=density&grid=128");
    ASSERT_EQ(cons_dens.status, 200);
    ASSERT_GE(cons_dens.body.size(), 32u);
    EXPECT_EQ(cons_dens.body.substr(0, 4), "ACNS");
    EXPECT_EQ(read_u32_le(cons_dens.body, 8), 1u);
    EXPECT_GT(read_u32_le(cons_dens.body, 16), 0u);

    const auto cons_scat = http_request(port, "GET", "/api/v1/inst/GLOBAL/trace/BT/constellation.bin?mode=scatter&max_points=512");
    ASSERT_EQ(cons_scat.status, 200);
    ASSERT_GE(cons_scat.body.size(), 32u);
    EXPECT_EQ(cons_scat.body.substr(0, 4), "ACNS");
    EXPECT_EQ(read_u32_le(cons_scat.body, 8), 0u);
}

void run_sse_reader_loop(std::uint16_t port,
                         std::atomic<bool>& sse_connected,
                         std::atomic<bool>& sse_got_update) {
    const TestSock fd = connect_local(port);
    if (fd == kInvalidSock) return;
    const std::string req =
        "GET /api/v1/events HTTP/1.1\r\nHost: 127.0.0.1\r\nAccept: text/event-stream\r\n\r\n";
#ifdef _WIN32
    (void)send(fd, req.data(), static_cast<int>(req.size()), 0);
#else
    (void)::send(fd, req.data(), req.size(), 0);
#endif
    std::string accum;
    char buf[1024];
    while (true) {
#ifdef _WIN32
        const int n = recv(fd, buf, sizeof(buf), 0);
#else
        const ssize_t n = ::recv(fd, buf, sizeof(buf), 0);
#endif
        if (n <= 0) break;
        accum.append(buf, static_cast<std::size_t>(n));
        if (accum.find("\"connected\"") != std::string::npos) {
            sse_connected.store(true, std::memory_order_release);
        }
        if (accum.find("\"measurement\"") != std::string::npos) {
            sse_got_update.store(true, std::memory_order_release);
        }
    }
    close_fd(fd);
}

TEST(WebServerApiTracesTest, UnlockedVsgMeasureBinaryTracesAndSse) {
    WebServerHarness h("astrolabe_web_api_traces.db");
    const auto& uh = unlock_headers();
    EXPECT_EQ(http_request(h.port, "POST", "/api/v1/auth/verify", uh, "{}").status, 200);
    EXPECT_EQ(http_request(h.port, "PATCH", "/api/v1/inst/GLOBAL/vsa", uh,
                           R"({"center_freq_hz":2441000000,"sample_rate_hz":8000000,"bandwidth_hz":8000000,"ref_level_dbm":0,"capture_time_s":0.0012})").status, 200);
    EXPECT_EQ(http_request(h.port, "PATCH", "/api/v1/inst/GLOBAL/vsg", uh,
                           R"({"center_freq_hz":2441000000,"power_dbm":-10,"repeat_count":0})").status, 200);
    EXPECT_EQ(http_request(h.port, "POST", "/api/v1/inst/GLOBAL/vsg/play", uh,
                           R"({"standard":"BT","params":{"mode":"edr3","len":"120","srate":"8e6","idle_us":"100"}})").status, 200);

    std::atomic<bool> sse_connected{false};
    std::atomic<bool> sse_got_update{false};
    std::thread sse_client([&]() { run_sse_reader_loop(h.port, sse_connected, sse_got_update); });

    EXPECT_TRUE(astrolabe::test::wait_until(
        [&]() { return sse_connected.load(std::memory_order_acquire); }, 2000));
    const auto meas = http_request(h.port, "POST", "/api/v1/inst/GLOBAL/measure", uh,
                                   R"({"standard":"BT","params":{"mode":"EDR3"}})");
    EXPECT_EQ(meas.status, 200);
    EXPECT_NE(meas.body.find("\"DEVM_RMS_PCT\""), std::string::npos);

    verify_bt_binary_traces(h.port);

    EXPECT_EQ(http_request(h.port, "POST", "/api/v1/rf/emergency-stop", uh, "{}").status, 200);
    EXPECT_FALSE(h.engine->device().is_tx_active());

    EXPECT_TRUE(astrolabe::test::wait_until(
        [&]() { return sse_got_update.load(std::memory_order_acquire); }, 2000));
    const auto stop_t0 = std::chrono::steady_clock::now();
    h.web->stop();
    const auto stop_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                             std::chrono::steady_clock::now() - stop_t0).count();
    EXPECT_LT(stop_ms, 2000);
    if (sse_client.joinable()) sse_client.join();
}

TEST(WebServerApiTracesTest, MultiDutParallelRunAndStandardParams) {
    WebServerHarness h("astrolabe_web_multidut.db");
    const auto& uh = unlock_headers();
    EXPECT_TRUE(h.router->register_inst(astrolabe::scpi::InstEndpointConfig{"INST1", {0}, 0}).has_value());
    (void)h.router->execute_line("VSG:FREQ 2.441e9; :VSG:POW -10.0; :VSG:PLAY:STAT ON,GPRF", "INST1");
    (void)h.router->execute_line("ROUT:INST1:BIND 0; :ROUT:INST1:CONF GPRF,2.441e9");
    EXPECT_EQ(http_request(h.port, "POST", "/api/v1/stations/parallel-run", uh, "{}").status, 200);
    const auto st_list = http_request(h.port, "GET", "/api/v1/stations");
    EXPECT_TRUE(st_list.status == 200 && st_list.body.find("\"has_result\":true") != std::string::npos);
    const auto inst1_td = http_request(h.port, "GET", "/api/v1/inst/INST1/trace/GPRF/timedomain.bin?max_buckets=128");
    EXPECT_TRUE(inst1_td.status == 200 && inst1_td.body.substr(0, 4) == "ATDM");
    (void)h.router->execute_line("VSG:PLAY:STAT OFF", "INST1");
    EXPECT_EQ(http_request(h.port, "GET", "/api/v1/cal/status").status, 200);
    EXPECT_EQ(http_request(h.port, "GET", "/api/v1/diagnostics/logger").status, 200);

    EXPECT_EQ(http_request(h.port, "PUT", "/api/v1/inst/GLOBAL/standard-params", uh,
                           R"({"standard":"WIFI","params":{"note":"\uD83D\uDE80_OK","mcs":"7"}})").status, 200);
    const auto st_with_sp = http_request(h.port, "GET", "/api/v1/inst/GLOBAL/state");
    EXPECT_EQ(st_with_sp.status, 200);
    EXPECT_NE(st_with_sp.body.find("\xF0\x9F\x9A\x80_OK"), std::string::npos);
    EXPECT_NE(st_with_sp.body.find("\"mcs\":\"7\""), std::string::npos);

    EXPECT_EQ(http_request(h.port, "PUT", "/api/v1/inst/GLOBAL/standard-params", uh,
                           R"({"standard":"WIFI","params":{}})").status, 200);
    const auto st_cleared = http_request(h.port, "GET", "/api/v1/inst/GLOBAL/state");
    EXPECT_EQ(st_cleared.status, 200);
    EXPECT_EQ(st_cleared.body.find("\"mcs\":\"7\""), std::string::npos);
}

TEST(WebServerApiTracesTest, OverdriveBoundsAndCellularMaskGuards) {
    WebServerHarness h("astrolabe_web_bounds.db");
    const auto& uh = unlock_headers();
    EXPECT_EQ(http_request(h.port, "PATCH", "/api/v1/inst/GLOBAL/vsg", uh, R"({"power_dbm":35.0})").status, 200);
    const auto web_over = http_request(h.port, "POST", "/api/v1/inst/GLOBAL/vsg/play", uh, R"({"standard":"GPRF"})");
    EXPECT_EQ(web_over.status, 422);
    EXPECT_NE(web_over.body.find("\"SIGNAL_OVERDRIVEN\""), std::string::npos);
    EXPECT_NE(web_over.body.find("How to fix:"), std::string::npos);

    EXPECT_EQ(http_request(h.port, "PATCH", "/api/v1/inst/GLOBAL/vsg", uh, R"({"power_dbm":-95.0})").status, 200);
    const auto web_under = http_request(h.port, "POST", "/api/v1/inst/GLOBAL/vsg/play", uh, R"({"standard":"GPRF"})");
    EXPECT_EQ(web_under.status, 422);
    EXPECT_NE(web_under.body.find("\"SIGNAL_UNDERDRIVEN\""), std::string::npos);
    EXPECT_NE(web_under.body.find("How to fix:"), std::string::npos);

    EXPECT_EQ(http_request(h.port, "PATCH", "/api/v1/inst/GLOBAL/vsa", uh, R"({"hw_gain_override_db":999.0})").status, 422);
    EXPECT_EQ(http_request(h.port, "PATCH", "/api/v1/inst/GLOBAL/vsa", uh, R"({"capture_time_s":10.0})").status, 422);
    EXPECT_EQ(http_request(h.port, "PATCH", "/api/v1/inst/GLOBAL/vsa", uh, R"({"center_freq_hz":99000000000.0})").status, 422);
    EXPECT_EQ(http_request(h.port, "PATCH", "/api/v1/inst/GLOBAL/vsa", uh, R"({"sample_rate_hz":99000000000.0})").status, 422);
    EXPECT_EQ(http_request(h.port, "PATCH", "/api/v1/inst/GLOBAL/vsg", uh, R"({"center_freq_hz":99000000000.0})").status, 422);
    EXPECT_EQ(http_request(h.port, "PUT", "/api/v1/fixtures/losses", uh, R"({"fixture_id":"DEFAULT","port_id":"FOOBAR","points":[]})").status, 400);
    EXPECT_EQ(http_request(h.port, "PATCH", "/api/v1/inst/GLOBAL/vsg", uh, R"({"hw_gain_override_db":-5.0})").status, 422);
    EXPECT_EQ(http_request(h.port, "PATCH", "/api/v1/inst/GLOBAL/vsa", uh, R"({"hw_gain_override_db":22.5})").status, 200);
    const auto st_eff = http_request(h.port, "GET", "/api/v1/inst/GLOBAL/state");
    EXPECT_TRUE(st_eff.status == 200 && st_eff.body.find("\"effective_rx_gain_db\":22.5") != std::string::npos);

    EXPECT_EQ(http_request(h.port, "PATCH", "/api/v1/diagnostics/logger", uh, R"({"directory":123})").status, 400);
    EXPECT_EQ(http_request(h.port, "PATCH", "/api/v1/diagnostics/logger", uh, R"({"directory":"/tmp/bad\u0000dir"})").status, 400);
    EXPECT_EQ(http_request(h.port, "POST", "/api/v1/inst/GLOBAL/spectrum-stitch", uh, R"({"span_hz":"bad"})").status, 400);

    EXPECT_EQ(http_request(h.port, "POST", "/api/v1/inst/GLOBAL/reset", uh, "{}").status, 200);
    EXPECT_EQ(http_request(h.port, "POST", "/api/v1/inst/GLOBAL/vsg/play", uh, R"({"standard":"LTE","params":{"preset":"RMC_A3-2"}})").status, 200);
    const auto lte_mask_1m4 = http_request(h.port, "POST", "/api/v1/scpi", uh,
                                           R"({"inst_id":"GLOBAL","command":"LTE:MASK:STIT? 1.4,10,30e3"})");
    EXPECT_TRUE(lte_mask_1m4.status == 200 && lte_mask_1m4.body.find(",1,") != std::string::npos);
    EXPECT_EQ(http_request(h.port, "POST", "/api/v1/inst/GLOBAL/measure", uh,
                           R"({"standard":"LTE","params":{"preset":"ETM_3.1"}})").status, 400);
}

TEST(WebServerApiTracesTest, FixtureIdInstIdParamsValidationAndAtomicLoggerPatch) {
    WebServerHarness h("astrolabe_web_validation.db");
    const auto& uh = unlock_headers();

    EXPECT_EQ(http_request(h.port, "GET", "/api/v1/fixtures").status, 200);
    EXPECT_EQ(http_request(h.port, "GET", "/api/v1/fixtures?fixture=").status, 400);
    EXPECT_EQ(http_request(h.port, "GET", "/api/v1/fixtures?fixture=BAD;JIG").status, 400);
    EXPECT_EQ(http_request(h.port, "POST", "/api/v1/fixtures/active", uh, R"({"fixture_id":"BAD,JIG"})").status, 400);
    EXPECT_EQ(http_request(h.port, "PUT", "/api/v1/fixtures/losses", uh, R"({"fixture_id":"BAD JIG","port_id":"PORT1","points":[]})").status, 400);
    EXPECT_EQ(http_request(h.port, "POST", "/api/v1/inst/GLOBAL/fixture", uh, R"({"fixture_id":"BAD;JIG"})").status, 400);

    EXPECT_EQ(http_request(h.port, "POST", "/api/v1/scpi", uh, R"({"inst_id":123,"command":"*IDN?"})").status, 400);
    EXPECT_EQ(http_request(h.port, "POST", "/api/v1/scpi", uh, R"({"inst_id":"","command":"*IDN?"})").status, 400);
    EXPECT_EQ(http_request(h.port, "POST", "/api/v1/scpi", uh, R"({"inst_id":"GLOBAL","command":"*IDN?\n*IDN?"})").status, 400);
    EXPECT_EQ(http_request(h.port, "POST", "/api/v1/scpi", uh, R"({"inst_id":"GLOBAL","command":"*IDN?\u0000"})").status, 400);
    EXPECT_EQ(http_request(h.port, "POST", "/api/v1/cal/freq/measure", uh, R"({"inst_id":42,"expected_offset_hz":0})").status, 400);

    EXPECT_EQ(http_request(h.port, "POST", "/api/v1/inst/GLOBAL/measure", uh, R"({"standard":"GPRF","params":["bad"]})").status, 400);
    EXPECT_EQ(http_request(h.port, "POST", "/api/v1/inst/GLOBAL/vsg/play", uh, R"({"standard":"GPRF","params":"bad"})").status, 400);
    EXPECT_EQ(http_request(h.port, "PUT", "/api/v1/inst/GLOBAL/standard-params", uh, R"({"standard":"GPRF","params":123})").status, 400);

    const auto before = astrolabe::AsyncLogger::global().stats();
    const char* other_lvl = (before.level == astrolabe::LogLevel::Debug) ? "WARN" : "DEBUG";
    EXPECT_EQ(http_request(h.port, "PATCH", "/api/v1/diagnostics/logger", uh,
                           R"({"directory":"/tmp/astrolabe_never_apply","level":"BOGUS_LVL"})").status, 400);
    const auto after_dir = astrolabe::AsyncLogger::global().stats();
    EXPECT_EQ(after_dir.directory, before.directory);
    EXPECT_EQ(after_dir.level, before.level);

    const std::string bad_en = std::string(R"({"level":")") + other_lvl + R"(","enabled":"yes"})";
    EXPECT_EQ(http_request(h.port, "PATCH", "/api/v1/diagnostics/logger", uh, bad_en).status, 400);
    const auto after_lvl = astrolabe::AsyncLogger::global().stats();
    EXPECT_EQ(after_lvl.level, before.level);
    EXPECT_EQ(after_lvl.enabled, before.enabled);
}

TEST(WebServerApiTracesTest, EmergencyStopExactMimeAndFixtureRetuneErrorPropagation) {
    WebServerHarness h("astrolabe_web_csrf_fixture.db");
    const auto& uh = unlock_headers();

    // 1. Emergency stop CSRF check requires exact application/json MIME essence when X-Astrolabe-Control is absent.
    const std::string bad_mime =
        "Content-Type: text/plain; x=application/json\r\n"
        "X-Astrolabe-Token: unit-secret\r\n";
    EXPECT_EQ(http_request(h.port, "POST", "/api/v1/rf/emergency-stop", bad_mime, "{}").status, 403);
    const std::string ok_mime =
        "Content-Type: application/json; charset=utf-8\r\n"
        "X-Astrolabe-Token: unit-secret\r\n";
    EXPECT_EQ(http_request(h.port, "POST", "/api/v1/rf/emergency-stop", ok_mime, "{}").status, 200);

    // 2. PUT /api/v1/fixtures/losses on unrelated fixture must NOT disturb active TX on DEFAULT.
    EXPECT_EQ(http_request(h.port, "PATCH", "/api/v1/inst/GLOBAL/vsg", uh,
                           R"({"center_freq_hz":5180000000,"power_dbm":5.0})").status, 200);
    EXPECT_EQ(http_request(h.port, "POST", "/api/v1/inst/GLOBAL/vsg/play", uh,
                           R"({"standard":"GPRF"})").status, 200);
    const auto other_fix = http_request(
        h.port, "PUT", "/api/v1/fixtures/losses", uh,
        R"({"fixture_id":"OTHER_JIG","port_id":"PORT1","points":[{"freq_hz":5180000000,"loss_db":50.0}]})");
    EXPECT_EQ(other_fix.status, 200);
    EXPECT_TRUE(h.engine->device().is_tx_active());

    // 3. PUT /api/v1/fixtures/losses on active fixture DEFAULT must return 422 SIGNAL_OVERDRIVEN & stop TX.
    const auto over_loss = http_request(
        h.port, "PUT", "/api/v1/fixtures/losses", uh,
        R"({"fixture_id":"DEFAULT","port_id":"PORT1","points":[{"freq_hz":5180000000,"loss_db":50.0}]})");
    EXPECT_EQ(over_loss.status, 422);
    EXPECT_NE(over_loss.body.find("\"SIGNAL_OVERDRIVEN\""), std::string::npos);
    EXPECT_FALSE(h.engine->device().is_tx_active());

    // 4. channel_loss_override_db scalar string populates per-channel override vector (not scalar path loss).
    EXPECT_EQ(http_request(h.port, "PATCH", "/api/v1/inst/GLOBAL/vsa", uh,
                           R"({"channel_loss_override_db":"3.5"})").status, 200);
    const auto st_clo = http_request(h.port, "GET", "/api/v1/inst/GLOBAL/state");
    EXPECT_EQ(st_clo.status, 200);
    EXPECT_NE(st_clo.body.find("\"channel_loss_override_db\":[3.5]"), std::string::npos);
    EXPECT_EQ(http_request(h.port, "POST", "/api/v1/rf/emergency-stop", ok_mime, "{}").status, 200);
}

TEST(WebServerApiTracesTest, FailedActiveTxRetuneStillPublishesStateChange) {
    WebServerHarness h("astrolabe_web_retune_sse.db");
    const auto& uh = unlock_headers();
    ASSERT_EQ(http_request(h.port, "PATCH", "/api/v1/inst/GLOBAL/vsg", uh,
                           R"({"center_freq_hz":2441000000,"power_dbm":-10,"repeat_count":0})").status, 200);
    ASSERT_EQ(http_request(h.port, "POST", "/api/v1/inst/GLOBAL/vsg/play", uh,
                           R"({"standard":"GPRF","params":{"offset_hz":"0"}})").status, 200);
    ASSERT_TRUE(h.engine->device().is_tx_active());

    const std::uint64_t seq_before = h.router->event_seq();
    const auto fail_patch = http_request(h.port, "PATCH", "/api/v1/inst/GLOBAL/vsg", uh,
                                         R"({"power_dbm":90})");
    EXPECT_EQ(fail_patch.status, 422);
    EXPECT_FALSE(h.engine->device().is_tx_active());
    EXPECT_GT(h.router->event_seq(), seq_before);
    const auto st = http_request(h.port, "GET", "/api/v1/inst/GLOBAL/state");
    EXPECT_EQ(st.status, 200);
    EXPECT_NE(st.body.find("\"playing\":false"), std::string::npos);
}

TEST(WebServerApiTracesTest, LoggerDirControlCharRejectedAnd64MiSampleBudgetAligned) {
    WebServerHarness h("astrolabe_web_audit_bounds.db");
    const auto& uh = unlock_headers();

    const auto bad_dir = http_request(h.port, "PATCH", "/api/v1/diagnostics/logger", uh,
                                      R"({"directory":"logs\nbad"})");
    EXPECT_EQ(bad_dir.status, 400);

    // 65,000,000 samples (between 64.0e6 and 67,108,864) must now be accepted matching Engine/HAL.
    const auto ok_budget = http_request(
        h.port, "PATCH", "/api/v1/inst/GLOBAL/vsa", uh,
        R"({"sample_rate_hz":100000000,"capture_time_s":0.65})");
    EXPECT_EQ(ok_budget.status, 200);
    const auto over_budget = http_request(
        h.port, "PATCH", "/api/v1/inst/GLOBAL/vsa", uh,
        R"({"sample_rate_hz":100000000,"capture_time_s":0.70})");
    EXPECT_EQ(over_budget.status, 422);
}

} // namespace
