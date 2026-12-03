#include "../test_utils.hpp"

#include <astrolabe/cal/calibration_store.hpp>
#include <astrolabe/engine/host_engine.hpp>
#include <astrolabe/hal/virtual/virtual_rf_device.hpp>
#include <astrolabe/scpi/scpi_router.hpp>
#include <astrolabe/standards/bluetooth/bt_module.hpp>
#include <astrolabe/standards/gprf/gprf_module.hpp>
#include <astrolabe/standards/lte/lte_module.hpp>
#include <astrolabe/standards/nr/nr_module.hpp>
#include <astrolabe/standards/wifi/wifi_module.hpp>
#include <astrolabe/web/web_server.hpp>

#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#ifdef _WIN32
#define WIN32_LEAN_AND_MEAN
#include <winsock2.h>
#include <ws2tcpip.h>
#else
#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>
#endif

namespace {


struct HttpReply {
    int status{0};
    std::string headers;
    std::string body;
};

#ifdef _WIN32
using TestSock = SOCKET;
constexpr TestSock kInvalidSock = INVALID_SOCKET;
#else
using TestSock = int;
constexpr TestSock kInvalidSock = -1;
#endif

TestSock connect_local(std::uint16_t port) {
#ifdef _WIN32
    TestSock fd = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
    if (fd == INVALID_SOCKET) return kInvalidSock;
#else
    TestSock fd = ::socket(AF_INET, SOCK_STREAM, 0);
    if (fd < 0) return kInvalidSock;
#endif
    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(port);
    inet_pton(AF_INET, "127.0.0.1", &addr.sin_addr);
    if (::connect(fd, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) != 0) {
#ifdef _WIN32
        closesocket(fd);
#else
        ::close(fd);
#endif
        return kInvalidSock;
    }
    return fd;
}

void close_fd(TestSock fd) {
    if (fd == kInvalidSock) return;
#ifdef _WIN32
    closesocket(fd);
#else
    ::close(fd);
#endif
}

HttpReply raw_http(std::uint16_t port, const std::string& req) {
    HttpReply rep;
    const TestSock fd = connect_local(port);
    if (fd == kInvalidSock) return rep;
    std::size_t sent = 0;
    while (sent < req.size()) {
#ifdef _WIN32
        const int n = send(fd, req.data() + sent, static_cast<int>(req.size() - sent), 0);
#else
        const ssize_t n = ::send(fd, req.data() + sent, req.size() - sent, 0);
#endif
        if (n <= 0) break;
        sent += static_cast<std::size_t>(n);
    }
    std::string raw;
    char buf[4096];
    while (true) {
#ifdef _WIN32
        const int n = recv(fd, buf, sizeof(buf), 0);
#else
        const ssize_t n = ::recv(fd, buf, sizeof(buf), 0);
#endif
        if (n <= 0) break;
        raw.append(buf, static_cast<std::size_t>(n));
    }
    close_fd(fd);
    const std::size_t sep = raw.find("\r\n\r\n");
    if (sep == std::string::npos) return rep;
    rep.headers = raw.substr(0, sep);
    rep.body = raw.substr(sep + 4);
    const std::size_t sp1 = rep.headers.find(' ');
    if (sp1 != std::string::npos && sp1 + 4 <= rep.headers.size()) {
        rep.status = std::atoi(rep.headers.substr(sp1 + 1, 3).c_str());
    }
    return rep;
}

HttpReply http_request(std::uint16_t port,
                       const std::string& method,
                       const std::string& path,
                       const std::string& extra_headers = "",
                       const std::string& body = "") {
    const std::string req = method + " " + path + " HTTP/1.1\r\n" +
                            "Host: 127.0.0.1:" + std::to_string(port) + "\r\n" +
                            "Connection: close\r\n" + extra_headers +
                            "Content-Length: " + std::to_string(body.size()) + "\r\n\r\n" + body;
    return raw_http(port, req);
}

std::uint32_t read_u32_le(const std::string& s, std::size_t off) {
    return static_cast<std::uint32_t>(static_cast<std::uint8_t>(s[off])) |
           (static_cast<std::uint32_t>(static_cast<std::uint8_t>(s[off + 1])) << 8) |
           (static_cast<std::uint32_t>(static_cast<std::uint8_t>(s[off + 2])) << 16) |
           (static_cast<std::uint32_t>(static_cast<std::uint8_t>(s[off + 3])) << 24);
}

TEST(WebServerTest, ApiBinaryTracesAndSseConcurrency) {
    const auto db_path = astrolabe::test::unique_temp_path("astrolabe_unit_web_server_cal.db");
    std::error_code ec;
    std::filesystem::remove(db_path, ec);

    auto vdev = std::make_unique<astrolabe::hal::VirtualRfDevice>(
        astrolabe::hal::VirtualUsrpProfile::X410, "SIM-X410-WEB");
    vdev->set_tx_loopback(true);

    auto store = std::make_shared<astrolabe::SqliteCalibrationStore>(db_path.string());
    EXPECT_TRUE(store->initialize().has_value());

    astrolabe::HostEngine engine(std::move(vdev), store, 2);
    EXPECT_TRUE(engine.standards().register_module(astrolabe::standards::create_gprf_module()).has_value());
    EXPECT_TRUE(engine.standards().register_module(astrolabe::standards::create_bluetooth_module()).has_value());
    EXPECT_TRUE(engine.standards().register_module(astrolabe::standards::create_wifi_module()).has_value());
    EXPECT_TRUE(engine.standards().register_module(astrolabe::standards::create_lte_module()).has_value());
    EXPECT_TRUE(engine.standards().register_module(astrolabe::standards::create_nr_module()).has_value());
    EXPECT_TRUE(engine.initialize().has_value());

    astrolabe::scpi::ScpiRouter router(engine);
    EXPECT_TRUE(router.register_inst(astrolabe::scpi::InstEndpointConfig{"GLOBAL", {}, 5025}).has_value());

    astrolabe::web::WebServerOptions opts;
    opts.bind_address = "127.0.0.1";
    opts.port = 0; // Ephemeral port
    opts.control_token = "unit-secret";
    opts.scpi_tcp_port = 5025;

    astrolabe::web::WebServer web(router, opts);
    EXPECT_TRUE(web.start().has_value());
    const std::uint16_t port = web.bound_port();
    EXPECT_TRUE(port > 0);

    // 1. Embedded offline static assets (index.html, app.css, app.js)
    const auto idx = http_request(port, "GET", "/");
    EXPECT_TRUE(idx.status == 200);
    EXPECT_TRUE(idx.body.find("Astrolabe") != std::string::npos);
    EXPECT_TRUE(idx.body.find("/base.css") != std::string::npos);
    EXPECT_TRUE(idx.body.find("/app.css") != std::string::npos);

    const auto base_css = http_request(port, "GET", "/base.css");
    EXPECT_TRUE(base_css.status == 200);
    EXPECT_TRUE(base_css.body.find("--brand:") != std::string::npos);

    const auto css = http_request(port, "GET", "/app.css");
    EXPECT_TRUE(css.status == 200);
    EXPECT_TRUE(css.body.find(".drive-alert") != std::string::npos);

    const auto api_js = http_request(port, "GET", "/api.js");
    EXPECT_TRUE(api_js.status == 200);
    EXPECT_TRUE(api_js.body.find("decodeSpectrumBin") != std::string::npos);

    const auto st_js = http_request(port, "GET", "/std_tables.js");
    EXPECT_TRUE(st_js.status == 200);
    EXPECT_TRUE(st_js.body.find("resolveMaskStitchPlan") != std::string::npos);

    const auto sb_js = http_request(port, "GET", "/std_builder.js");
    EXPECT_TRUE(sb_js.status == 200);
    EXPECT_TRUE(sb_js.body.find("renderStandardBuilder") != std::string::npos);

    const auto cp_js = http_request(port, "GET", "/cellular_plots.js");
    EXPECT_TRUE(cp_js.status == 200);
    EXPECT_TRUE(cp_js.body.find("drawRbProfile") != std::string::npos);

    const auto js = http_request(port, "GET", "/app.js");
    EXPECT_TRUE(js.status == 200);
    EXPECT_TRUE(js.body.find("connectSse") != std::string::npos);

    // 2. Read-only GET /api/v1/info & read-only SCPI query allowed without unlock
    const auto info = http_request(port, "GET", "/api/v1/info");
    EXPECT_TRUE(info.status == 200);
    EXPECT_TRUE(info.body.find("\"token_required\":true") != std::string::npos);
    EXPECT_TRUE(info.body.find("SIM-X410-WEB") != std::string::npos);
    EXPECT_TRUE(info.body.find("\"has_stitched_mask\":true") != std::string::npos);

    const auto scpi_q = http_request(port, "POST", "/api/v1/scpi",
                                     "Content-Type: application/json\r\n",
                                     R"({"inst_id":"GLOBAL","command":"*IDN?"})");
    EXPECT_TRUE(scpi_q.status == 200);
    EXPECT_TRUE(scpi_q.body.find("SIM-X410-WEB") != std::string::npos);

    // 3. Read-only protection blocks write APIs and write SCPI commands
    const auto blocked_vsa = http_request(port, "PATCH", "/api/v1/inst/GLOBAL/vsa",
                                          "Content-Type: application/json\r\n",
                                          R"({"center_freq_hz":5180000000})");
    EXPECT_TRUE(blocked_vsa.status == 403);

    const auto blocked_scpi = http_request(port, "POST", "/api/v1/scpi",
                                           "Content-Type: application/json\r\n",
                                           R"({"inst_id":"GLOBAL","command":"VSA:FREQ 5.18e9"})");
    EXPECT_TRUE(blocked_scpi.status == 403);

    // 3b. Security regression checks: mutating '?' SCPI queries & compound relative-header bypasses
    //     MUST be blocked (403) when locked, and read-only failures MUST NOT pollute SYST:ERR?!
    for (const char* mut_q : {
             "*RST?",
             "SYST:ERR?",
             "CAL:COMM?",
             "CAL:ACT? 1",
             "WIFI:MASK:STIT? 80,80",
             "LTE:MASK:STIT? 40,20",
             "NR5G:MASK:STIT? 100,100",
             "NR5G:CC0:PUSCh:RB 0,106",
             "VSG:WAVE:GEN? \\\"/tmp/astrolabe_evil\\\",GPRF,\\\"\\\"",
             "FETC:GPRF:POW?; VSG:WAVE:GEN? \\\"/tmp/astrolabe_evil\\\",GPRF,\\\"\\\"",
             "FETC:GPRF:POW?; :VSG:WAVE:GEN? \\\"/tmp/astrolabe_evil\\\",GPRF,\\\"\\\"",
             "FETC:GPRF:POW?; CAL:COMM?",
             "FETC:GPRF:POW?; SYST:ERR?",
             "FETC:WIFI?",
         }) {
        const std::string body =
            std::string(R"({"inst_id":"GLOBAL","command":")") + mut_q + R"("})";
        EXPECT_TRUE(http_request(port, "POST", "/api/v1/scpi",
                           "Content-Type: application/json\r\n", body)
                  .status == 403);
    }

    // Read-only /api/v1/scpi queries with missing data or invalid args MUST NOT push into SYST:ERR?!
    (void)router.execute_line("*CLS");
    EXPECT_TRUE(http_request(port, "POST", "/api/v1/scpi",
                       "Content-Type: application/json\r\n",
                       R"({"inst_id":"GLOBAL","command":"FETC:GPRF:POW?"})")
              .status == 200);
    EXPECT_TRUE(http_request(port, "POST", "/api/v1/scpi",
                       "Content-Type: application/json\r\n",
                       R"({"inst_id":"GLOBAL","command":"ROUT:PORT1:LOSS? -5"})")
              .status == 200);
    EXPECT_TRUE(http_request(port, "POST", "/api/v1/scpi",
                       "Content-Type: application/json\r\n",
                       R"({"inst_id":"GLOBAL","command":"NR5G:CC0:PUSCh:RB?"})")
              .status == 200);
    EXPECT_TRUE(router.execute_line("SYST:ERR?")->rfind("0,", 0) == 0);

    // 3c. DNS-rebinding Host, IPv6 [::1] Host, missing Host, duplicate/invalid Content-Length,
    //     cross-origin Origin, Transfer-Encoding, & UTF-16 surrogate checks
    auto send_raw_http = [&](const std::string& raw_req) -> std::string {
        const TestSock fd = connect_local(port);
        EXPECT_TRUE(fd != kInvalidSock);
        if (fd == kInvalidSock) return "";
#ifdef _WIN32
        (void)send(fd, raw_req.data(), static_cast<int>(raw_req.size()), 0);
#else
        (void)::send(fd, raw_req.data(), raw_req.size(), 0);
#endif
        char rbuf[512]{};
#ifdef _WIN32
        const int rn = recv(fd, rbuf, sizeof(rbuf) - 1, 0);
#else
        const ssize_t rn = ::recv(fd, rbuf, sizeof(rbuf) - 1, 0);
#endif
        close_fd(fd);
        return rn > 0 ? std::string(rbuf, static_cast<std::size_t>(rn)) : std::string{};
    };

    EXPECT_TRUE(send_raw_http("GET /api/v1/info HTTP/1.1\r\nHost: evil.attacker.example\r\nConnection: close\r\n\r\n")
              .find("403") != std::string::npos);
    EXPECT_TRUE(send_raw_http("GET /api/v1/info HTTP/1.1\r\nHost: [::1]:" + std::to_string(port) +
                        "\r\nConnection: close\r\n\r\n")
              .find("200") != std::string::npos);
    EXPECT_TRUE(send_raw_http("GET /api/v1/info HTTP/1.1\r\nConnection: close\r\n\r\n")
              .find("400") != std::string::npos);
    EXPECT_TRUE(send_raw_http("POST /api/v1/scpi HTTP/1.1\r\nHost: 127.0.0.1\r\nContent-Length: 2\r\nContent-Length: 2\r\n\r\n{}")
              .find("400") != std::string::npos);
    EXPECT_TRUE(send_raw_http("POST /api/v1/scpi HTTP/1.1\r\nHost: 127.0.0.1\r\nContent-Length: abc\r\n\r\n")
              .find("400") != std::string::npos);
    EXPECT_TRUE(send_raw_http("POST /api/v1/scpi HTTP/1.1\r\nHost: 127.0.0.1\r\nContent-Length: 99999999\r\n\r\n")
              .find("413") != std::string::npos);
    EXPECT_TRUE(http_request(port, "POST", "/api/v1/scpi",
                       "Content-Type: application/json\r\nOrigin: https://evil.example\r\n",
                       R"({"inst_id":"GLOBAL","command":"*IDN?"})")
              .status == 403);
    EXPECT_TRUE(http_request(port, "POST", "/api/v1/scpi",
                       "Content-Type: application/json\r\nTransfer-Encoding: chunked\r\n",
                       "")
              .status == 501);
    // Lone UTF-16 surrogate in JSON must be rejected with 400
    EXPECT_TRUE(http_request(port, "POST", "/api/v1/scpi",
                       "Content-Type: application/json\r\n",
                       R"({"inst_id":"GLOBAL\uD800","command":"*IDN?"})")
              .status == 400);
    EXPECT_TRUE(http_request(port, "POST", "/api/v1/scpi",
                       "Content-Type: application/json\r\n",
                       R"({"inst_id":"GLOBAL\uDC00","command":"*IDN?"})")
              .status == 400);

    // Wrong token also rejected with 403
    const auto wrong_tok = http_request(
        port, "PATCH", "/api/v1/inst/GLOBAL/vsa",
        "Content-Type: application/json\r\nX-Astrolabe-Control: unlock\r\nX-Astrolabe-Token: bad\r\n",
        R"({"center_freq_hz":5180000000})");
    EXPECT_TRUE(wrong_tok.status == 403);

    // 4. Valid unlock + token succeeds for VSA/VSG/Play/Measure/Binary Traces
    const std::string unlock_hdrs =
        "Content-Type: application/json\r\n"
        "X-Astrolabe-Control: unlock\r\n"
        "X-Astrolabe-Token: unit-secret\r\n";

    EXPECT_TRUE(http_request(port, "POST", "/api/v1/auth/verify", unlock_hdrs, "{}").status == 200);
    EXPECT_TRUE(http_request(port, "PATCH", "/api/v1/inst/GLOBAL/vsa", unlock_hdrs,
                       R"({"center_freq_hz":2441000000,"sample_rate_hz":8000000,"bandwidth_hz":8000000,"ref_level_dbm":0,"capture_time_s":0.0012})")
              .status == 200);
    EXPECT_TRUE(http_request(port, "PATCH", "/api/v1/inst/GLOBAL/vsg", unlock_hdrs,
                       R"({"center_freq_hz":2441000000,"power_dbm":-10,"repeat_count":0})")
              .status == 200);
    EXPECT_TRUE(http_request(port, "POST", "/api/v1/inst/GLOBAL/vsg/play", unlock_hdrs,
                       R"({"standard":"BT","params":{"mode":"edr3","len":"120","srate":"8e6","idle_us":"100"}})")
              .status == 200);

    // 5. Open a concurrent SSE stream while triggering measurements + binary trace downloads
    std::atomic<bool> sse_connected{false};
    std::atomic<bool> sse_got_update{false};
    std::thread sse_client([&]() {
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
    });

    EXPECT_TRUE(astrolabe::test::wait_until(
        [&]() { return sse_connected.load(std::memory_order_acquire); }, 2000));
    const auto meas = http_request(port, "POST", "/api/v1/inst/GLOBAL/measure", unlock_hdrs,
                                   R"({"standard":"BT","params":{"mode":"EDR3"}})");
    EXPECT_TRUE(meas.status == 200);
    EXPECT_TRUE(meas.body.find("\"DEVM_RMS_PCT\"") != std::string::npos);

    // Verify all 3 binary trace formats (ASPC, ATDM, ACNS density & scatter)
    const auto spec_bin =
        http_request(port, "GET", "/api/v1/inst/GLOBAL/trace/BT/spectrum.bin?max_bins=512");
    EXPECT_TRUE(spec_bin.status == 200);
    EXPECT_TRUE(spec_bin.body.size() >= 40);
    if (spec_bin.body.size() >= 40) {
        EXPECT_TRUE(spec_bin.body.substr(0, 4) == "ASPC");
        const std::uint32_t spec_bins = read_u32_le(spec_bin.body, 8);
        EXPECT_TRUE(spec_bins > 0 && spec_bins <= 512);
        EXPECT_TRUE(spec_bin.body.size() == 40 + static_cast<std::size_t>(spec_bins) * 8);
    }

    const auto td_bin =
        http_request(port, "GET", "/api/v1/inst/GLOBAL/trace/BT/timedomain.bin?max_buckets=256");
    EXPECT_TRUE(td_bin.status == 200);
    EXPECT_TRUE(td_bin.body.size() >= 48);
    if (td_bin.body.size() >= 48) {
        EXPECT_TRUE(td_bin.body.substr(0, 4) == "ATDM");
        const std::uint32_t td_buckets = read_u32_le(td_bin.body, 8);
        EXPECT_TRUE(td_buckets > 0 && td_buckets <= 256);
        EXPECT_TRUE(td_bin.body.size() == 48 + static_cast<std::size_t>(td_buckets) * 12);
    }

    const auto cons_dens = http_request(
        port, "GET", "/api/v1/inst/GLOBAL/trace/BT/constellation.bin?mode=density&grid=128");
    EXPECT_TRUE(cons_dens.status == 200);
    EXPECT_TRUE(cons_dens.body.size() >= 32);
    if (cons_dens.body.size() >= 32) {
        EXPECT_TRUE(cons_dens.body.substr(0, 4) == "ACNS");
        EXPECT_TRUE(read_u32_le(cons_dens.body, 8) == 1u); // density mode
        EXPECT_TRUE(read_u32_le(cons_dens.body, 16) > 0u); // total symbols
    }

    const auto cons_scat = http_request(
        port, "GET", "/api/v1/inst/GLOBAL/trace/BT/constellation.bin?mode=scatter&max_points=512");
    EXPECT_TRUE(cons_scat.status == 200);
    EXPECT_TRUE(cons_scat.body.size() >= 32);
    if (cons_scat.body.size() >= 32) {
        EXPECT_TRUE(cons_scat.body.substr(0, 4) == "ACNS");
        EXPECT_TRUE(read_u32_le(cons_scat.body, 8) == 0u); // scatter mode
    }

    // Emergency RF OFF
    const auto estop = http_request(port, "POST", "/api/v1/rf/emergency-stop", unlock_hdrs, "{}");
    EXPECT_TRUE(estop.status == 200);
    EXPECT_FALSE(engine.device().is_tx_active());

    // 6. Multi-DUT parallel-run populates /api/v1/stations + binary traces + cal/logger APIs!
    EXPECT_TRUE(router.register_inst(astrolabe::scpi::InstEndpointConfig{"INST1", {0}, 0}).has_value());
    (void)router.execute_line("VSG:FREQ 2.441e9; :VSG:POW -10.0; :VSG:PLAY:STAT ON,GPRF", "INST1");
    (void)router.execute_line("ROUT:INST1:BIND 0; :ROUT:INST1:CONF GPRF,2.441e9");
    const auto prun = http_request(port, "POST", "/api/v1/stations/parallel-run", unlock_hdrs, "{}");
    EXPECT_TRUE(prun.status == 200);
    const auto st_list = http_request(port, "GET", "/api/v1/stations");
    EXPECT_TRUE(st_list.status == 200 && st_list.body.find("\"has_result\":true") != std::string::npos);
    const auto inst1_td =
        http_request(port, "GET", "/api/v1/inst/INST1/trace/GPRF/timedomain.bin?max_buckets=128");
    EXPECT_TRUE(inst1_td.status == 200 && inst1_td.body.substr(0, 4) == "ATDM");
    (void)router.execute_line("VSG:PLAY:STAT OFF", "INST1");
    EXPECT_TRUE(http_request(port, "GET", "/api/v1/cal/status").status == 200);
    EXPECT_TRUE(http_request(port, "GET", "/api/v1/diagnostics/logger").status == 200);

    // Valid UTF-16 surrogate pair (\uD83D\uDE80 = UTF-8 F0 9F 9A 80) + trailing ASCII preserved,
    // AND PUT /api/v1/inst/GLOBAL/standard-params with empty {} replaces/clears prior parameters!
    const auto put_sp = http_request(
        port, "PUT", "/api/v1/inst/GLOBAL/standard-params", unlock_hdrs,
        R"({"standard":"WIFI","params":{"note":"\uD83D\uDE80_OK","mcs":"7"}})");
    EXPECT_TRUE(put_sp.status == 200);
    const auto st_with_sp = http_request(port, "GET", "/api/v1/inst/GLOBAL/state");
    EXPECT_TRUE(st_with_sp.status == 200);
    EXPECT_TRUE(st_with_sp.body.find("\xF0\x9F\x9A\x80_OK") != std::string::npos);
    EXPECT_TRUE(st_with_sp.body.find("\"mcs\":\"7\"") != std::string::npos);

    const auto clear_sp = http_request(
        port, "PUT", "/api/v1/inst/GLOBAL/standard-params", unlock_hdrs,
        R"({"standard":"WIFI","params":{}})");
    EXPECT_TRUE(clear_sp.status == 200);
    const auto st_cleared = http_request(port, "GET", "/api/v1/inst/GLOBAL/state");
    EXPECT_TRUE(st_cleared.status == 200);
    EXPECT_TRUE(st_cleared.body.find("\"mcs\":\"7\"") == std::string::npos);

    // Verify Web API structured SIGNAL_OVERDRIVEN / SIGNAL_UNDERDRIVEN codes + How to fix guidance!
    EXPECT_TRUE(http_request(port, "PATCH", "/api/v1/inst/GLOBAL/vsg", unlock_hdrs,
                       R"({"power_dbm":35.0})")
              .status == 200);
    const auto web_over = http_request(port, "POST", "/api/v1/inst/GLOBAL/vsg/play", unlock_hdrs,
                                       R"({"standard":"GPRF"})");
    EXPECT_TRUE(web_over.status == 422);
    EXPECT_TRUE(web_over.body.find("\"SIGNAL_OVERDRIVEN\"") != std::string::npos);
    EXPECT_TRUE(web_over.body.find("How to fix:") != std::string::npos);

    EXPECT_TRUE(http_request(port, "PATCH", "/api/v1/inst/GLOBAL/vsg", unlock_hdrs,
                       R"({"power_dbm":-95.0})")
              .status == 200);
    const auto web_under = http_request(port, "POST", "/api/v1/inst/GLOBAL/vsg/play", unlock_hdrs,
                                        R"({"standard":"GPRF"})");
    EXPECT_TRUE(web_under.status == 422);
    EXPECT_TRUE(web_under.body.find("\"SIGNAL_UNDERDRIVEN\"") != std::string::npos);
    EXPECT_TRUE(web_under.body.find("How to fix:") != std::string::npos);

    // S3: Immediate bounds validation on PATCH /vsa & PATCH /vsg hw_gain_override_db + effective_rx/tx_gain_db
    EXPECT_TRUE(http_request(port, "PATCH", "/api/v1/inst/GLOBAL/vsa", unlock_hdrs,
                       R"({"hw_gain_override_db":999.0})")
              .status == 422);
    EXPECT_TRUE(http_request(port, "PATCH", "/api/v1/inst/GLOBAL/vsg", unlock_hdrs,
                       R"({"hw_gain_override_db":-5.0})")
              .status == 422);
    EXPECT_TRUE(http_request(port, "PATCH", "/api/v1/inst/GLOBAL/vsa", unlock_hdrs,
                       R"({"hw_gain_override_db":22.5})")
              .status == 200);
    const auto st_eff = http_request(port, "GET", "/api/v1/inst/GLOBAL/state");
    EXPECT_TRUE(st_eff.status == 200 &&
          st_eff.body.find("\"effective_rx_gain_db\":22.5") != std::string::npos &&
          st_eff.body.find("\"effective_tx_gain_db\":") != std::string::npos);

    // N3: HTTP/1.0 mutating request carrying Origin without Host MUST be rejected (400/403)!
    {
        const auto rep10 = raw_http(
            port, "POST /api/v1/rf/emergency-stop HTTP/1.0\r\n"
                  "Origin: https://evil.example\r\n" +
                  unlock_hdrs + "Content-Length: 2\r\n\r\n{}");
        EXPECT_TRUE(rep10.status == 403 || rep10.status == 400);
    }

    // Duplicate security headers & double-slash static path rejection regressions
    EXPECT_TRUE(raw_http(port,
                   "POST /api/v1/auth/verify HTTP/1.1\r\nHost: 127.0.0.1\r\n"
                   "Origin: http://127.0.0.1\r\nOrigin: https://evil.example\r\n"
                   "Connection: close\r\nContent-Length: 2\r\n\r\n{}")
              .status == 400);
    EXPECT_TRUE(raw_http(port,
                   "POST /api/v1/auth/verify HTTP/1.1\r\nHost: 127.0.0.1\r\n"
                   "X-Astrolabe-Control: unlock\r\nX-Astrolabe-Control: unlock\r\n"
                   "X-Astrolabe-Token: unit-secret\r\n"
                   "Connection: close\r\nContent-Length: 2\r\n\r\n{}")
              .status == 400);
    EXPECT_TRUE(raw_http(port,
                   "POST /api/v1/auth/verify HTTP/1.1\r\nHost: 127.0.0.1\r\n"
                   "X-Astrolabe-Control: unlock\r\n"
                   "X-Astrolabe-Token: bad\r\nX-Astrolabe-Token: unit-secret\r\n"
                   "Connection: close\r\nContent-Length: 2\r\n\r\n{}")
              .status == 400);
    EXPECT_TRUE(http_request(port, "GET", "//index.html").status == 400);
    EXPECT_TRUE(http_request(port, "PATCH", "/api/v1/diagnostics/logger", unlock_hdrs,
                       R"({"directory":123})")
              .status == 400);
    EXPECT_TRUE(http_request(port, "PATCH", "/api/v1/diagnostics/logger", unlock_hdrs,
                       R"({"directory":"/tmp/bad\u0000dir"})")
              .status == 400);
    EXPECT_TRUE(http_request(port, "POST", "/api/v1/inst/GLOBAL/spectrum-stitch", unlock_hdrs,
                       R"({"span_hz":"bad"})")
              .status == 400);

    // 3GPP LTE 1.4 MHz fractional-BW SCPI MASK:STITch + Downlink VSA guard regression checks
    EXPECT_TRUE(http_request(port, "POST", "/api/v1/inst/GLOBAL/reset", unlock_hdrs, "{}").status == 200);
    const auto lte_play_1m4 = http_request(
        port, "POST", "/api/v1/inst/GLOBAL/vsg/play", unlock_hdrs,
        R"({"standard":"LTE","params":{"preset":"RMC_A3-2"}})");
    EXPECT_TRUE(lte_play_1m4.status == 200);
    const auto lte_mask_1m4 = http_request(
        port, "POST", "/api/v1/scpi", unlock_hdrs,
        R"({"inst_id":"GLOBAL","command":"LTE:MASK:STIT? 1.4,10,30e3"})");
    EXPECT_TRUE(lte_mask_1m4.status == 200 &&
          lte_mask_1m4.body.find(",1,") != std::string::npos);

    const auto dl_vsa_reject = http_request(
        port, "POST", "/api/v1/inst/GLOBAL/measure", unlock_hdrs,
        R"({"standard":"LTE","params":{"preset":"ETM_3.1"}})");
    EXPECT_TRUE(dl_vsa_reject.status == 400);

    // Wait for SSE update then verify clean deterministic stop with open SSE stream!
    EXPECT_TRUE(astrolabe::test::wait_until(
        [&]() { return sse_got_update.load(std::memory_order_acquire); }, 2000));

    const auto stop_t0 = std::chrono::steady_clock::now();
    web.stop();
    const auto stop_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                             std::chrono::steady_clock::now() - stop_t0)
                             .count();
    EXPECT_TRUE(stop_ms < 2000);
    if (sse_client.joinable()) {
        sse_client.join();
    }

    std::filesystem::remove(db_path, ec);
}

TEST(WebServerTest, WebRootSymlinkBoundaryAndHttpSmuggling) {
#ifndef _WIN32
    namespace fs = std::filesystem;
    const auto base = astrolabe::test::unique_temp_path("astrolabe_webroot_sec");
    const auto root_dir = base / "webroot";
    const auto secret_dir = base / "webroot_secret"; // Sibling prefix collision!
    std::error_code ec;
    fs::remove_all(base, ec);
    fs::create_directories(root_dir, ec);
    fs::create_directories(secret_dir, ec);
    {
        std::ofstream f1(root_dir / "index.html");
        f1 << "<html>ok</html>";
        std::ofstream f2(secret_dir / "leak.txt");
        f2 << "TOP_SECRET_DATA";
    }
    fs::create_symlink(secret_dir / "leak.txt", root_dir / "escape.txt", ec);

    const auto db_path = base / "sec.db";
    auto vdev = std::make_unique<astrolabe::hal::VirtualRfDevice>(
        astrolabe::hal::VirtualUsrpProfile::B200, "SIM-B200-SEC");
    auto store = std::make_shared<astrolabe::SqliteCalibrationStore>(db_path.string());
    EXPECT_TRUE(store->initialize().has_value());
    astrolabe::HostEngine engine(std::move(vdev), store, 1);
    EXPECT_TRUE(engine.initialize().has_value());
    astrolabe::scpi::ScpiRouter router(engine);

    astrolabe::web::WebServerOptions opts;
    opts.bind_address = "127.0.0.1";
    opts.port = 0;
    opts.static_root_override = root_dir.string();
    astrolabe::web::WebServer web(router, opts);
    EXPECT_TRUE(web.start().has_value());
    const std::uint16_t port = web.bound_port();

    EXPECT_TRUE(http_request(port, "GET", "/").status == 200);
    const auto esc = http_request(port, "GET", "/escape.txt");
    EXPECT_TRUE(esc.status == 403 || esc.status == 404);
    EXPECT_TRUE(esc.body.find("TOP_SECRET_DATA") == std::string::npos);

    // Phase 1 HTTP smuggling & JSON float-cast-overflow regression checks
    const auto dup_host = raw_http(
        port, "GET /api/v1/info HTTP/1.1\r\nHost: 127.0.0.1\r\nHost: evil.com\r\nConnection: close\r\n\r\n");
    EXPECT_TRUE(dup_host.status == 400);
    const auto ws_colon = raw_http(
        port, "GET /api/v1/info HTTP/1.1\r\nHost : 127.0.0.1\r\nConnection: close\r\n\r\n");
    EXPECT_TRUE(ws_colon.status == 400);
    const auto bad_ver = raw_http(
        port, "GET /api/v1/info HTTP/2.0\r\nHost: 127.0.0.1\r\nConnection: close\r\n\r\n");
    EXPECT_TRUE(bad_ver.status == 400);

    const std::string unlock_hdrs = "X-Astrolabe-Control: UNLOCK\r\n";
    EXPECT_TRUE(http_request(port, "PATCH", "/api/v1/inst/GLOBAL/vsa", unlock_hdrs,
                       R"({"capture_count":1e30})")
              .status == 400);
    EXPECT_TRUE(http_request(port, "PATCH", "/api/v1/inst/GLOBAL/vsg", unlock_hdrs,
                       R"({"repeat_count":1e30})")
              .status == 400);
    EXPECT_TRUE(http_request(port, "POST", "/api/v1/cal/activate", unlock_hdrs,
                       R"({"version":1e30})")
              .status == 400);
    EXPECT_TRUE(http_request(port, "PUT", "/api/v1/fixtures/losses", unlock_hdrs,
                       R"({"fixture_id":"DEFAULT","port_id":"PORT1","points":[{"freq_hz":-10,"loss_db":1.0}]})")
              .status == 400);

    web.stop();
    fs::remove_all(base, ec);
#endif
}

} // namespace

