#include "../test_utils.hpp"

#include "json_codec.hpp"
#include "trace_encoder.hpp"
#include "web_api_common.hpp"

#include <astrolabe/cal/calibration_store.hpp>
#include <astrolabe/engine/host_engine.hpp>
#include <astrolabe/hal/virtual/virtual_rf_device.hpp>
#include <astrolabe/scpi/managed_tcp_listener.hpp>
#include <astrolabe/scpi/scpi_router.hpp>
#include <astrolabe/standards/gprf/gprf_module.hpp>
#include <astrolabe/web/web_server.hpp>

#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <limits>
#include <string>
#include <vector>

#ifdef _WIN32
#define WIN32_LEAN_AND_MEAN
#include <winsock2.h>
#include <ws2tcpip.h>
#else
#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#endif

namespace astrolabe::test {
namespace {

using namespace astrolabe::web;

std::uint32_t read_u32_le(const std::uint8_t* p) noexcept {
    std::uint32_t v = 0;
    std::memcpy(&v, p, sizeof(v));
    return v;
}

float read_f32_le(const std::uint8_t* p) noexcept {
    float v = 0.0f;
    std::memcpy(&v, p, sizeof(v));
    return v;
}

TEST(JsonCodecUnitTest, ParsesEscapesSurrogatesWriterNaNAndRejectsMalformedJson) {
    JsonWriter jw;
    jw.begin_object();
    jw.field_string("msg", "hello\n\t\"world\"\x01");
    jw.field_bool("flag", true);
    jw.field_int("neg", -42);
    jw.field_uint("pos", 99);
    jw.field_double("nan_val", std::numeric_limits<double>::quiet_NaN());
    jw.field_double("sci", -1.25e-3);
    jw.key("arr");
    jw.begin_array();
    jw.value_null();
    jw.value_bool(false);
    jw.value_string("x");
    jw.end_array();
    jw.end_object();

    const auto parsed = JsonValue::parse(jw.str());
    ASSERT_TRUE(parsed.has_value()) << parsed.error().message;
    ASSERT_TRUE(parsed->is_object());
    EXPECT_EQ(*parsed->find("msg")->as_string(), "hello\n\t\"world\"\x01");
    EXPECT_EQ(*parsed->find("flag")->as_bool(), true);
    EXPECT_NEAR(*parsed->find("neg")->as_number(), -42.0, 1e-9);
    EXPECT_NEAR(*parsed->find("sci")->as_number(), -1.25e-3, 1e-12);
    EXPECT_TRUE(parsed->find("nan_val")->is_null());
    ASSERT_NE(parsed->find("arr"), nullptr);
    EXPECT_EQ(parsed->find("arr")->as_array()->size(), 3u);

    // UTF-16 surrogate pair (\uD83D\uDE80 -> U+1F680 🚀 = F0 9F 9A 80)
    const auto rocket = JsonValue::parse("{\"e\":\"\\uD83D\\uDE80\\u00E9\\u4E2D\"}");
    ASSERT_TRUE(rocket.has_value());
    EXPECT_EQ(*rocket->find("e")->as_string(), "\xF0\x9F\x9A\x80\xC3\xA9\xE4\xB8\xAD");

    // Malformed cases: trailing tokens, >32 depth, bad surrogates, bad numbers, unclosed containers
    EXPECT_FALSE(JsonValue::parse("true false").has_value());
    EXPECT_FALSE(JsonValue::parse(std::string(35, '[') + std::string(35, ']')).has_value());
    EXPECT_FALSE(JsonValue::parse("\"\\uDC00\"").has_value());
    EXPECT_FALSE(JsonValue::parse("\"\\uD800x\"").has_value());
    EXPECT_FALSE(JsonValue::parse("\"\\uD800\\u0041\"").has_value());
    EXPECT_FALSE(JsonValue::parse("\"\\u12G4\"").has_value());
    EXPECT_FALSE(JsonValue::parse("\"\n\"").has_value());
    EXPECT_FALSE(JsonValue::parse("\"\\q\"").has_value());
    EXPECT_FALSE(JsonValue::parse("-").has_value());
    EXPECT_FALSE(JsonValue::parse("1.").has_value());
    EXPECT_FALSE(JsonValue::parse("1e+").has_value());
    EXPECT_FALSE(JsonValue::parse("{\"a\":1").has_value());
    EXPECT_FALSE(JsonValue::parse("[1,2").has_value());

    // detail helpers: parse_trigger & parse_json_u64_bounded
    EXPECT_EQ(detail::parse_trigger("IMM"), TriggerSource::Immediate);
    EXPECT_EQ(detail::parse_trigger("rf_burst"), TriggerSource::RfBurst);
    EXPECT_EQ(detail::parse_trigger("EXT"), TriggerSource::External);
    EXPECT_FALSE(detail::parse_trigger("BOGUS").has_value());

    const JsonValue frac(3.5);
    const JsonValue ok_u64(1024);
    const JsonValue too_big(1025);
    EXPECT_FALSE(detail::parse_json_u64_bounded(&frac, 1, 1024).has_value());
    EXPECT_EQ(detail::parse_json_u64_bounded(&ok_u64, 1, 1024), 1024u);
    EXPECT_FALSE(detail::parse_json_u64_bounded(&too_big, 1, 1024).has_value());
}

TEST(TraceEncoderUnitTest, PreservesSpursHandlesNaNZoomAndEncodesTimeDomainAndConstellations) {
    // 1. Empty / invalid spectrum header
    SpectrumTrace empty_spec;
    empty_spec.start_freq_hz = std::numeric_limits<double>::quiet_NaN();
    const auto emp_bytes = encode_spectrum_binary(empty_spec);
    ASSERT_EQ(emp_bytes.size(), 40u);
    EXPECT_EQ(std::string(reinterpret_cast<const char*>(emp_bytes.data()), 4), "ASPC");
    EXPECT_EQ(read_u32_le(emp_bytes.data() + 8), 0u);

    // 2. Peak-preserving ASPC decimation + zoom window + NaN sanitization
    SpectrumTrace spec;
    spec.start_freq_hz = 2.40e9;
    spec.bin_spacing_hz = 100e3;
    spec.rbw_hz = 100e3;
    spec.stitched_segments = 2;
    spec.power_dbm.assign(1024, -95.0f);
    spec.power_dbm[10] = std::numeric_limits<float>::quiet_NaN();
    spec.power_dbm[512] = 6.5f; // Narrowband +6.5 dBm spur!

    const auto dec = encode_spectrum_binary(spec, 64);
    ASSERT_EQ(dec.size(), 40u + 64u * 8u);
    EXPECT_EQ(read_u32_le(dec.data() + 8), 64u);
    float peak_max = -200.0f;
    for (std::size_t i = 0; i < 64; ++i) {
        peak_max = std::max(peak_max, read_f32_le(dec.data() + 40 + (64 + i) * 4));
    }
    EXPECT_NEAR(peak_max, 6.5f, 1e-5f);

    const auto zoomed = encode_spectrum_binary(spec, 2048, 2.44e9, 2.46e9);
    const std::uint32_t z_bins = read_u32_le(zoomed.data() + 8);
    EXPECT_GT(z_bins, 190u);
    EXPECT_LT(z_bins, 220u);

    // 3. ATDM time-domain decimation + NaN handling
    TimeDomainEnvelope env;
    env.sample_rate_hz = 20e6;
    env.duration_s = 1e-3;
    env.is_saturated = true;
    env.min_dbm.assign(128, -60.0f);
    env.avg_dbm.assign(128, -20.0f);
    env.max_dbm.assign(128, -10.0f);
    env.max_dbm[77] = 4.25f;
    env.avg_dbm[0] = std::numeric_limits<float>::quiet_NaN();

    const auto atdm = encode_timedomain_binary(env, 16);
    ASSERT_EQ(atdm.size(), 48u + 16u * 12u);
    EXPECT_EQ(std::string(reinterpret_cast<const char*>(atdm.data()), 4), "ATDM");
    EXPECT_EQ(read_u32_le(atdm.data() + 8), 16u);
    EXPECT_EQ(read_u32_le(atdm.data() + 12), 1u);
    float tdm_peak = -200.0f;
    for (std::size_t i = 0; i < 16; ++i) {
        tdm_peak = std::max(tdm_peak, read_f32_le(atdm.data() + 48 + (32 + i) * 4));
    }
    EXPECT_NEAR(tdm_peak, 4.25f, 1e-5f);

    // 4. ACNS constellation scatter (mode=0) & sparse 2D density (mode=1)
    std::vector<ComplexF> pts(200, ComplexF{0.707f, -0.707f});
    pts[5] = ComplexF{std::numeric_limits<float>::quiet_NaN(), 0.0f};
    const auto scat = encode_constellation_binary(pts, /*density_mode=*/false, 64, 64);
    EXPECT_EQ(std::string(reinterpret_cast<const char*>(scat.data()), 4), "ACNS");
    EXPECT_EQ(read_u32_le(scat.data() + 8), 0u);
    EXPECT_LE(read_u32_le(scat.data() + 12), 64u);

    const auto dens = encode_constellation_binary(pts, /*density_mode=*/true, 64, 64);
    EXPECT_EQ(read_u32_le(dens.data() + 8), 1u);
    EXPECT_EQ(read_u32_le(dens.data() + 12), 1u);   // All 199 finite points land in 1 cell!
    EXPECT_EQ(read_u32_le(dens.data() + 28), 199u); // max_cell_count == 199
}

TEST(WebApiKeepAliveAndCalRoutesTest, HandlesKeepAliveHistoryCalRoutesAndCaptureCountCap) {
    const auto tmp = std::filesystem::temp_directory_path() / "astrolabe_unit_web_keepalive";
    std::filesystem::create_directories(tmp);
    const auto db_path = (tmp / "cal.db").string();
    std::filesystem::remove(db_path);

    auto store = std::make_shared<SqliteCalibrationStore>(db_path);
    ASSERT_TRUE(store->initialize().has_value());
    auto dev = std::make_unique<hal::VirtualRfDevice>(hal::VirtualUsrpProfile::B200, "VIRT-WEB-KA");
    HostEngine engine(std::move(dev), store, 2);
    ASSERT_TRUE(engine.standards().register_module(standards::create_gprf_module()).has_value());
    ASSERT_TRUE(engine.initialize().has_value());
    scpi::ScpiRouter router(engine);

    WebServerOptions opts;
    opts.bind_address = "127.0.0.1";
    opts.port = 0;
    WebServer server(router, opts);
    ASSERT_TRUE(server.start().has_value());
    const std::uint16_t port = server.bound_port();

#ifdef _WIN32
    const SOCKET s = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
    ASSERT_NE(s, INVALID_SOCKET);
    const auto fd = static_cast<std::intptr_t>(s);
#else
    const int s = ::socket(AF_INET, SOCK_STREAM, 0);
    ASSERT_GE(s, 0);
    const std::intptr_t fd = s;
#endif
    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(port);
    inet_pton(AF_INET, "127.0.0.1", &addr.sin_addr);
    ASSERT_EQ(::connect(s, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)), 0);

    auto send_keepalive = [&](std::string_view method, std::string_view path,
                              std::string_view body = {}) -> std::pair<int, std::string> {
        std::string req = std::string(method) + " " + std::string(path) +
                          " HTTP/1.1\r\nHost: 127.0.0.1\r\nConnection: keep-alive\r\n"
                          "X-Astrolabe-Control: UNLOCK\r\n";
        if (!body.empty()) {
            req += "Content-Type: application/json\r\nContent-Length: " +
                   std::to_string(body.size()) + "\r\n";
        }
        req += "\r\n" + std::string(body);
        EXPECT_TRUE(scpi::detail::send_exact_bytes(fd, req.data(), req.size()));

        std::string buf;
        char ch = 0;
        while (buf.find("\r\n\r\n") == std::string::npos) {
            if (scpi::detail::recv_some_bytes_timeout(fd, &ch, 1, 2000) <= 0) break;
            buf.push_back(ch);
        }
        EXPECT_NE(buf.find("\r\n\r\n"), std::string::npos);
        const int status = std::stoi(buf.substr(9, 3));
        std::size_t clen = 0;
        const auto cl_pos = buf.find("Content-Length: ");
        if (cl_pos != std::string::npos) {
            clen = static_cast<std::size_t>(std::stoul(buf.substr(cl_pos + 16)));
        }
        std::string resp_body(clen, '\0');
        if (clen > 0) {
            EXPECT_TRUE(scpi::detail::recv_exact_bytes_timeout(fd, resp_body.data(), clen, 2000));
        }
        return {status, resp_body};
    };

    // 1. S8 regression: capture_count > 1024 rejected immediately with HTTP 400 on Keep-Alive socket!
    const auto [st_bad_cc, _] =
        send_keepalive("PATCH", "/api/v1/inst/GLOBAL/vsa", R"({"capture_count":1025})");
    EXPECT_EQ(st_bad_cc, 400);

    // 2. Tune VSA to B200 virtual tone (5.18 GHz), run measurement, query /history & /results
    EXPECT_EQ(send_keepalive("PATCH", "/api/v1/inst/GLOBAL/vsa",
                             R"({"center_freq_hz":5.18e9,"sample_rate_hz":10e6,"bandwidth_hz":10e6,"ref_level_dbm":-10.0})")
                  .first,
              200);
    EXPECT_EQ(send_keepalive("POST", "/api/v1/inst/GLOBAL/measure", R"({"standard":"GPRF"})").first,
              200);
    const auto [st_hist, hist_json] = send_keepalive("GET", "/api/v1/inst/GLOBAL/history?limit=5");
    EXPECT_EQ(st_hist, 200);
    EXPECT_NE(hist_json.find("\"GPRF\""), std::string::npos);

    const auto [st_res, res_json] =
        send_keepalive("GET", "/api/v1/inst/GLOBAL/results/GPRF?history_id=1");
    EXPECT_EQ(st_res, 200);
    EXPECT_NE(res_json.find("\"has_result\":true"), std::string::npos);

    // 3. Calibration endpoints over the SAME Keep-Alive socket: /cal/freq/measure, /cal/clear, /cal/commit
    EXPECT_EQ(send_keepalive("POST", "/api/v1/cal/freq/measure", R"({"expected_offset_hz":500.0})")
                  .first,
              200);
    EXPECT_EQ(send_keepalive("POST", "/api/v1/cal/clear", "{}").first, 200);
    EXPECT_EQ(send_keepalive("POST", "/api/v1/cal/freq/measure", R"({"expected_offset_hz":500.0})")
                  .first,
              200);
    EXPECT_EQ(send_keepalive("POST", "/api/v1/cal/commit", "{}").first, 200);
    EXPECT_EQ(send_keepalive("GET", "/api/v1/cal/status").first, 200);

    scpi::detail::close_socket_fd(fd);
    server.stop();
    std::filesystem::remove_all(tmp);
}

} // namespace
} // namespace astrolabe::test
