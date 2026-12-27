#include "web_server_test_helpers.hpp"

#include <fstream>
#include <vector>

namespace {

using namespace astrolabe::test_web;

std::string send_raw_first_chunk(std::uint16_t port, const std::string& raw_req) {
    const TestSock fd = connect_local(port);
    EXPECT_NE(fd, kInvalidSock);
    if (fd == kInvalidSock) return "";
#ifdef _WIN32
    (void)send(fd, raw_req.data(), static_cast<int>(raw_req.size()), 0);
    char rbuf[512]{};
    const int rn = recv(fd, rbuf, sizeof(rbuf) - 1, 0);
#else
    (void)::send(fd, raw_req.data(), raw_req.size(), 0);
    char rbuf[512]{};
    const ssize_t rn = ::recv(fd, rbuf, sizeof(rbuf) - 1, 0);
#endif
    close_fd(fd);
    return rn > 0 ? std::string(rbuf, static_cast<std::size_t>(rn)) : std::string{};
}

TEST(WebServerTest, StaticAssetsAndReadOnlyLockGuardrails) {
    WebServerHarness h("astrolabe_web_static_cal.db");
    const auto idx = http_request(h.port, "GET", "/");
    EXPECT_EQ(idx.status, 200);
    EXPECT_NE(idx.body.find("Astrolabe"), std::string::npos);
    EXPECT_NE(idx.body.find("/base.css"), std::string::npos);
    EXPECT_NE(http_request(h.port, "GET", "/base.css").body.find("--brand:"), std::string::npos);
    EXPECT_NE(http_request(h.port, "GET", "/app.css").body.find(".drive-alert"), std::string::npos);
    EXPECT_NE(http_request(h.port, "GET", "/api.js").body.find("decodeSpectrumBin"), std::string::npos);
    EXPECT_NE(http_request(h.port, "GET", "/std_tables.js").body.find("resolveMaskStitchPlan"), std::string::npos);
    EXPECT_NE(http_request(h.port, "GET", "/std_builder.js").body.find("renderStandardBuilder"), std::string::npos);
    EXPECT_NE(http_request(h.port, "GET", "/cellular_plots.js").body.find("drawRbProfile"), std::string::npos);
    EXPECT_NE(http_request(h.port, "GET", "/app.js").body.find("connectSse"), std::string::npos);

    const auto info = http_request(h.port, "GET", "/api/v1/info");
    EXPECT_EQ(info.status, 200);
    EXPECT_NE(info.body.find("\"token_required\":true"), std::string::npos);
    EXPECT_NE(info.body.find("\"has_stitched_mask\":true"), std::string::npos);
    const auto scpi_q = http_request(h.port, "POST", "/api/v1/scpi",
                                     "Content-Type: application/json\r\n",
                                     R"({"inst_id":"GLOBAL","command":"*IDN?"})");
    EXPECT_EQ(scpi_q.status, 200);
    EXPECT_NE(scpi_q.body.find("SIM-X410-WEB"), std::string::npos);

    EXPECT_EQ(http_request(h.port, "PATCH", "/api/v1/inst/GLOBAL/vsa",
                           "Content-Type: application/json\r\n",
                           R"({"center_freq_hz":5180000000})").status, 403);
    EXPECT_EQ(http_request(h.port, "POST", "/api/v1/scpi",
                           "Content-Type: application/json\r\n",
                           R"({"inst_id":"GLOBAL","command":"VSA:FREQ 5.18e9"})").status, 403);
}

TEST(WebServerTest, MutatingScpiBlockedWhenLockedWithoutPollutingErrorQueue) {
    WebServerHarness h("astrolabe_web_lock_scpi.db");
    for (const char* mut_q : {
             "*RST?", "SYST:ERR?", "CAL:COMM?", "CAL:ACT? 1",
             "WIFI:MASK:STIT? 80,80", "LTE:MASK:STIT? 40,20", "NR5G:MASK:STIT? 100,100",
             "NR5G:CC0:PUSCh:RB 0,106",
             "VSG:WAVE:GEN? \\\"/tmp/astrolabe_evil\\\",GPRF,\\\"\\\"",
             "FETC:GPRF:POW?; VSG:WAVE:GEN? \\\"/tmp/astrolabe_evil\\\",GPRF,\\\"\\\"",
             "FETC:GPRF:POW?; :VSG:WAVE:GEN? \\\"/tmp/astrolabe_evil\\\",GPRF,\\\"\\\"",
             "FETC:GPRF:POW?; CAL:COMM?", "FETC:GPRF:POW?; SYST:ERR?", "FETC:WIFI?",
         }) {
        const std::string body = std::string(R"({"inst_id":"GLOBAL","command":")") + mut_q + R"("})";
        EXPECT_EQ(http_request(h.port, "POST", "/api/v1/scpi",
                               "Content-Type: application/json\r\n", body).status, 403);
    }

    (void)h.router->execute_line("*CLS");
    EXPECT_EQ(http_request(h.port, "POST", "/api/v1/scpi", "Content-Type: application/json\r\n",
                           R"({"inst_id":"GLOBAL","command":"FETC:GPRF:POW?"})").status, 200);
    EXPECT_EQ(http_request(h.port, "POST", "/api/v1/scpi", "Content-Type: application/json\r\n",
                           R"({"inst_id":"GLOBAL","command":"ROUT:PORT1:LOSS? -5"})").status, 200);
    EXPECT_EQ(http_request(h.port, "POST", "/api/v1/scpi", "Content-Type: application/json\r\n",
                           R"({"inst_id":"GLOBAL","command":"NR5G:CC0:PUSCh:RB?"})").status, 200);
    EXPECT_EQ(h.router->execute_line("SYST:ERR?")->rfind("0,", 0), 0u);
}

TEST(WebServerTest, HttpHeaderHostOriginAndSurrogateGuards) {
    WebServerHarness h("astrolabe_web_hdr_guards.db");
    EXPECT_NE(send_raw_first_chunk(h.port, "GET /api/v1/info HTTP/1.1\r\nHost: evil.attacker.example\r\nConnection: close\r\n\r\n").find("403"), std::string::npos);
    EXPECT_NE(send_raw_first_chunk(h.port, "GET /api/v1/info HTTP/1.1\r\nHost: [::1]:" + std::to_string(h.port) + "\r\nConnection: close\r\n\r\n").find("200"), std::string::npos);
    EXPECT_NE(send_raw_first_chunk(h.port, "GET /api/v1/info HTTP/1.1\r\nConnection: close\r\n\r\n").find("400"), std::string::npos);
    EXPECT_NE(send_raw_first_chunk(h.port, "POST /api/v1/scpi HTTP/1.1\r\nHost: 127.0.0.1\r\nContent-Length: 2\r\nContent-Length: 2\r\n\r\n{}").find("400"), std::string::npos);
    EXPECT_NE(send_raw_first_chunk(h.port, "POST /api/v1/scpi HTTP/1.1\r\nHost: 127.0.0.1\r\nContent-Length: abc\r\n\r\n").find("400"), std::string::npos);
    EXPECT_NE(send_raw_first_chunk(h.port, "POST /api/v1/scpi HTTP/1.1\r\nHost: 127.0.0.1\r\nContent-Length: 99999999\r\n\r\n").find("413"), std::string::npos);
    EXPECT_EQ(http_request(h.port, "POST", "/api/v1/scpi", "Content-Type: application/json\r\nOrigin: https://evil.example\r\n", R"({"inst_id":"GLOBAL","command":"*IDN?"})").status, 403);
    EXPECT_EQ(http_request(h.port, "POST", "/api/v1/scpi", "Content-Type: application/json\r\nTransfer-Encoding: chunked\r\n", "").status, 501);
    EXPECT_EQ(http_request(h.port, "POST", "/api/v1/scpi", "Content-Type: application/json\r\n", R"({"inst_id":"GLOBAL\uD800","command":"*IDN?"})").status, 400);
    EXPECT_EQ(http_request(h.port, "POST", "/api/v1/scpi", "Content-Type: application/json\r\n", R"({"inst_id":"GLOBAL\uDC00","command":"*IDN?"})").status, 400);
    EXPECT_EQ(http_request(h.port, "PATCH", "/api/v1/inst/GLOBAL/vsa",
                           "Content-Type: application/json\r\nX-Astrolabe-Control: unlock\r\nX-Astrolabe-Token: bad\r\n",
                           R"({"center_freq_hz":5180000000})").status, 403);

    const auto rep10 = raw_http(h.port, "POST /api/v1/rf/emergency-stop HTTP/1.0\r\nOrigin: https://evil.example\r\n" +
                                        unlock_headers() + "Content-Length: 2\r\n\r\n{}");
    EXPECT_TRUE(rep10.status == 403 || rep10.status == 400);
    EXPECT_EQ(raw_http(h.port, "POST /api/v1/auth/verify HTTP/1.1\r\nHost: 127.0.0.1\r\nOrigin: http://127.0.0.1\r\nOrigin: https://evil.example\r\nConnection: close\r\nContent-Length: 2\r\n\r\n{}").status, 400);
    EXPECT_EQ(raw_http(h.port, "POST /api/v1/auth/verify HTTP/1.1\r\nHost: 127.0.0.1\r\nX-Astrolabe-Control: unlock\r\nX-Astrolabe-Control: unlock\r\nX-Astrolabe-Token: unit-secret\r\nConnection: close\r\nContent-Length: 2\r\n\r\n{}").status, 400);
    EXPECT_EQ(raw_http(h.port, "POST /api/v1/auth/verify HTTP/1.1\r\nHost: 127.0.0.1\r\nX-Astrolabe-Control: unlock\r\nX-Astrolabe-Token: bad\r\nX-Astrolabe-Token: unit-secret\r\nConnection: close\r\nContent-Length: 2\r\n\r\n{}").status, 400);
    EXPECT_EQ(http_request(h.port, "GET", "//index.html").status, 400);
    EXPECT_EQ(http_request(h.port, "GET", "/%2e%2e/index.html").status, 400);
}

TEST(WebServerTest, UnknownInstAndInvalidStandardErrorCodes) {
    WebServerHarness h("astrolabe_web_err_codes.db");
    for (const char* p : {
             "/api/v1/inst/NOPE/state",
             "/api/v1/inst/NOPE/history",
             "/api/v1/inst/NOPE/results/WIFI",
             "/api/v1/inst/NOPE/trace/WIFI/spectrum.bin",
         }) {
        const auto rep = http_request(h.port, "GET", p);
        EXPECT_EQ(rep.status, 404);
        EXPECT_NE(rep.body.find("UNKNOWN_INST"), std::string::npos);
    }

    const auto& uh = unlock_headers();
    for (const char* bad_std : {R"({"standard":123})", R"({"standard":""})", R"({"standard":false})"}) {
        const auto p1 = http_request(h.port, "POST", "/api/v1/inst/GLOBAL/vsg/play", uh, bad_std);
        EXPECT_EQ(p1.status, 400);
        EXPECT_NE(p1.body.find("INVALID_ARGUMENT"), std::string::npos);
        const auto m1 = http_request(h.port, "POST", "/api/v1/inst/GLOBAL/measure", uh, bad_std);
        EXPECT_EQ(m1.status, 400);
        EXPECT_NE(m1.body.find("INVALID_ARGUMENT"), std::string::npos);
    }
    for (const char* bad_sp : {R"({"standard":true,"params":{}})", R"({"params":{}})"}) {
        const auto sp_bad = http_request(h.port, "PUT", "/api/v1/inst/GLOBAL/standard-params", uh, bad_sp);
        EXPECT_EQ(sp_bad.status, 400);
        EXPECT_NE(sp_bad.body.find("INVALID_ARGUMENT"), std::string::npos);
    }
}

TestSock open_sse_stream(std::uint16_t port, std::string& first_chunk) {
    const TestSock fd = connect_local(port);
    if (fd == kInvalidSock) return kInvalidSock;
    const std::string req =
        "GET /api/v1/events HTTP/1.1\r\nHost: 127.0.0.1\r\nAccept: text/event-stream\r\n\r\n";
#ifdef _WIN32
    (void)send(fd, req.data(), static_cast<int>(req.size()), 0);
    char buf[512]{};
    const int n = recv(fd, buf, sizeof(buf) - 1, 0);
#else
    (void)::send(fd, req.data(), req.size(), 0);
    char buf[512]{};
    const ssize_t n = ::recv(fd, buf, sizeof(buf) - 1, 0);
#endif
    first_chunk = (n > 0) ? std::string(buf, static_cast<std::size_t>(n)) : std::string{};
    return fd;
}

TEST(WebServerTest, SseAbruptDisconnectReleasesSlotPromptly) {
    WebServerHarness h("astrolabe_web_sse_slots.db", 8); // max_sse = max(4, 8 / 2) = 4
    std::vector<TestSock> wave1;
    for (int i = 0; i < 4; ++i) {
        std::string head;
        const TestSock fd = open_sse_stream(h.port, head);
        ASSERT_NE(fd, kInvalidSock);
        EXPECT_NE(head.find("200 OK"), std::string::npos);
        EXPECT_NE(head.find("X-Content-Type-Options: nosniff"), std::string::npos);
        wave1.push_back(fd);
    }
    std::string overflow_head;
    const TestSock over_fd = open_sse_stream(h.port, overflow_head);
    close_fd(over_fd);
    EXPECT_NE(overflow_head.find("503"), std::string::npos);

    for (TestSock fd : wave1) close_fd(fd);
    std::vector<TestSock> wave2;
    const bool reacquired = astrolabe::test::wait_until(
        [&]() {
            while (wave2.size() < 4) {
                std::string head;
                const TestSock fd = open_sse_stream(h.port, head);
                if (fd == kInvalidSock || head.find("200 OK") == std::string::npos) {
                    close_fd(fd);
                    return false;
                }
                wave2.push_back(fd);
            }
            return true;
        },
        3000, 25);
    for (TestSock fd : wave2) close_fd(fd);
    EXPECT_TRUE(reacquired);
    EXPECT_EQ(http_request(h.port, "GET", "/api/v1/info").status, 200);
}

TEST(WebServerTest, CrossSiteApiSseCtlHeadersAndInvalidUtf8InstId) {
    WebServerHarness h("astrolabe_web_cross_site_utf8.db");
    const auto sse_xsite = http_request(
        h.port, "GET", "/api/v1/events", "Sec-Fetch-Site: cross-site\r\n");
    EXPECT_EQ(sse_xsite.status, 403);
    EXPECT_NE(sse_xsite.body.find("ORIGIN_OR_HOST_REJECTED"), std::string::npos);

    EXPECT_EQ(http_request(h.port, "GET", "/api/v1/info", "Sec-Fetch-Site: cross-site\r\n").status, 403);
    EXPECT_EQ(http_request(h.port, "GET", "/api/v1/info", "Origin: https://evil.example\r\n").status, 403);
    EXPECT_EQ(http_request(h.port, "GET", "/", "Sec-Fetch-Site: cross-site\r\n").status, 200);

    EXPECT_EQ(raw_http(h.port, "GET\t/api/v1/info HTTP/1.1\r\nHost: 127.0.0.1\r\nConnection: close\r\n\r\n").status, 400);
    EXPECT_EQ(raw_http(h.port, std::string("GET /api/v1/info HTTP/1.1\r\nHost: 127.0.0.1\r\nX-Ctl: a\x01""b\r\nConnection: close\r\n\r\n")).status, 400);
    EXPECT_EQ(raw_http(h.port, std::string("GET /api/v1/info HTTP/1.1\r\nHost: 127.0.0.1\r\nX-Del: a\x7f""b\r\nConnection: close\r\n\r\n")).status, 400);

    const auto bad_utf8 = http_request(h.port, "GET", "/api/v1/inst/%FF/state");
    EXPECT_EQ(bad_utf8.status, 404);
    EXPECT_EQ(bad_utf8.body.find('\xFF'), std::string::npos);
    EXPECT_NE(bad_utf8.body.find("\\ufffd"), std::string::npos);
}

TEST(WebServerTest, WebRootSymlinkBoundaryAndHttpSmuggling) {
#ifndef _WIN32
    namespace fs = std::filesystem;
    const astrolabe::test::ScopedTempPath base("astrolabe_webroot_sec");
    const auto root_dir = base.path() / "webroot";
    const auto secret_dir = base.path() / "webroot_secret";
    std::error_code ec;
    fs::create_directories(root_dir, ec);
    fs::create_directories(secret_dir, ec);
    std::ofstream(root_dir / "index.html") << "<html>ok</html>";
    std::ofstream(secret_dir / "leak.txt") << "TOP_SECRET_DATA";
    fs::create_symlink(secret_dir / "leak.txt", root_dir / "escape.txt", ec);

    auto vdev = std::make_unique<astrolabe::hal::VirtualRfDevice>(
        astrolabe::hal::VirtualUsrpProfile::B200, "SIM-B200-SEC");
    auto store = std::make_shared<astrolabe::SqliteCalibrationStore>((base.path() / "sec.db").string());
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

    EXPECT_EQ(http_request(port, "GET", "/").status, 200);
    const auto esc = http_request(port, "GET", "/escape.txt");
    EXPECT_TRUE(esc.status == 403 || esc.status == 404);
    EXPECT_EQ(esc.body.find("TOP_SECRET_DATA"), std::string::npos);

    EXPECT_EQ(raw_http(port, "GET /api/v1/info HTTP/1.1\r\nHost: 127.0.0.1\r\nHost: evil.com\r\nConnection: close\r\n\r\n").status, 400);
    EXPECT_EQ(raw_http(port, "GET /api/v1/info HTTP/1.1\r\nHost : 127.0.0.1\r\nConnection: close\r\n\r\n").status, 400);
    EXPECT_EQ(raw_http(port, "GET /api/v1/info HTTP/2.0\r\nHost: 127.0.0.1\r\nConnection: close\r\n\r\n").status, 400);

    const std::string uh = "X-Astrolabe-Control: UNLOCK\r\n";
    EXPECT_EQ(http_request(port, "PATCH", "/api/v1/inst/GLOBAL/vsa", uh, R"({"capture_count":1e30})").status, 400);
    EXPECT_EQ(http_request(port, "PATCH", "/api/v1/inst/GLOBAL/vsg", uh, R"({"repeat_count":1e30})").status, 400);
    EXPECT_EQ(http_request(port, "POST", "/api/v1/cal/activate", uh, R"({"version":1e30})").status, 400);
    EXPECT_EQ(http_request(port, "PUT", "/api/v1/fixtures/losses", uh,
                           R"({"fixture_id":"DEFAULT","port_id":"PORT1","points":[{"freq_hz":-10,"loss_db":1.0}]})").status, 400);
    web.stop();
#endif
}

} // namespace
