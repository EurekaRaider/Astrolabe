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
    ASSERT_TRUE(parsed && parsed->is_object());
    EXPECT_EQ(*parsed->find("msg")->as_string(), "hello\n\t\"world\"\x01");
    EXPECT_EQ(*parsed->find("flag")->as_bool(), true);
    EXPECT_NEAR(*parsed->find("neg")->as_number(), -42.0, 1e-9);
    EXPECT_NEAR(*parsed->find("sci")->as_number(), -1.25e-3, 1e-12);
    EXPECT_TRUE(parsed->find("nan_val")->is_null());
    EXPECT_EQ(parsed->find("arr")->as_array()->size(), 3u);

    const auto rocket = JsonValue::parse("{\"e\":\"\\uD83D\\uDE80\\u00E9\\u4E2D\"}");
    ASSERT_TRUE(rocket.has_value());
    EXPECT_EQ(*rocket->find("e")->as_string(), "\xF0\x9F\x9A\x80\xC3\xA9\xE4\xB8\xAD");

    EXPECT_FALSE(JsonValue::parse(std::string(35, '[') + std::string(35, ']')).has_value());
    for (const char* bad : {"true false", "\"\\uDC00\"", "\"\\uD800x\"", "\"\\uD800\\u0041\"",
                            "\"\\u12G4\"", "\"\n\"", "\"\\q\"", "-", "1.", "1e+", "{\"a\":1", "[1,2"}) {
        EXPECT_FALSE(JsonValue::parse(bad).has_value());
    }

    EXPECT_EQ(detail::parse_trigger("IMM"), TriggerSource::Immediate);
    EXPECT_EQ(detail::parse_trigger("rf_burst"), TriggerSource::RfBurst);
    EXPECT_EQ(detail::parse_trigger("EXT"), TriggerSource::External);
    EXPECT_FALSE(detail::parse_trigger("BOGUS").has_value());

    const JsonValue frac(3.5), ok_u64(1024), too_big(1025);
    EXPECT_FALSE(detail::parse_json_u64_bounded(&frac, 1, 1024).has_value());
    EXPECT_EQ(detail::parse_json_u64_bounded(&ok_u64, 1, 1024), 1024u);
    EXPECT_FALSE(detail::parse_json_u64_bounded(&too_big, 1, 1024).has_value());
}

TEST(TraceEncoderUnitTest, PreservesSpursHandlesNaNZoomAndEncodesTimeDomainAndConstellations) {
    SpectrumTrace empty_spec;
    empty_spec.start_freq_hz = std::numeric_limits<double>::quiet_NaN();
    const auto emp_bytes = encode_spectrum_binary(empty_spec);
    ASSERT_EQ(emp_bytes.size(), 40u);
    EXPECT_EQ(std::string(reinterpret_cast<const char*>(emp_bytes.data()), 4), "ASPC");
    EXPECT_EQ(read_u32_le(emp_bytes.data() + 8), 0u);

    SpectrumTrace spec;
    spec.start_freq_hz = 2.40e9;
    spec.bin_spacing_hz = 100e3;
    spec.rbw_hz = 100e3;
    spec.stitched_segments = 2;
    spec.power_dbm.assign(1024, -95.0f);
    spec.power_dbm[10] = std::numeric_limits<float>::quiet_NaN();
    spec.power_dbm[512] = 6.5f;

    const auto dec = encode_spectrum_binary(spec, 64);
    ASSERT_EQ(dec.size(), 40u + 64u * 8u);
    float peak_max = -200.0f;
    for (std::size_t i = 0; i < 64; ++i) peak_max = std::max(peak_max, read_f32_le(dec.data() + 40 + (64 + i) * 4));
    EXPECT_NEAR(peak_max, 6.5f, 1e-5f);
    const std::uint32_t z_bins = read_u32_le(encode_spectrum_binary(spec, 2048, 2.44e9, 2.46e9).data() + 8);
    EXPECT_TRUE(z_bins > 190u && z_bins < 220u);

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
    EXPECT_EQ(read_u32_le(atdm.data() + 12), 1u);
    float tdm_peak = -200.0f;
    for (std::size_t i = 0; i < 16; ++i) tdm_peak = std::max(tdm_peak, read_f32_le(atdm.data() + 48 + (32 + i) * 4));
    EXPECT_NEAR(tdm_peak, 4.25f, 1e-5f);

    std::vector<ComplexF> pts(200, ComplexF{0.707f, -0.707f});
    pts[5] = ComplexF{std::numeric_limits<float>::quiet_NaN(), 0.0f};
    const auto scat = encode_constellation_binary(pts, false, 64, 64);
    EXPECT_TRUE(std::string(reinterpret_cast<const char*>(scat.data()), 4) == "ACNS" && read_u32_le(scat.data() + 8) == 0u);
    const auto dens = encode_constellation_binary(pts, true, 64, 64);
    EXPECT_TRUE(read_u32_le(dens.data() + 8) == 1u && read_u32_le(dens.data() + 12) == 1u && read_u32_le(dens.data() + 28) == 199u);
}

std::pair<int, std::string> send_keepalive_http(std::intptr_t fd,
                                                std::string_view method,
                                                std::string_view path,
                                                std::string_view body = {}) {
    std::string req = std::string(method) + " " + std::string(path) +
                      " HTTP/1.1\r\nHost: 127.0.0.1\r\nConnection: keep-alive\r\nX-Astrolabe-Control: UNLOCK\r\n";
    if (!body.empty()) {
        req += "Content-Type: application/json\r\nContent-Length: " + std::to_string(body.size()) + "\r\n";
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
    const auto cl_pos = buf.find("Content-Length: ");
    const std::size_t clen = (cl_pos != std::string::npos) ? static_cast<std::size_t>(std::stoul(buf.substr(cl_pos + 16))) : 0;
    std::string resp_body(clen, '\0');
    if (clen > 0) EXPECT_TRUE(scpi::detail::recv_exact_bytes_timeout(fd, resp_body.data(), clen, 2000));
    return {status, resp_body};
}

TEST(WebApiKeepAliveAndCalRoutesTest, HandlesKeepAliveHistoryCalRoutesAndCaptureCountCap) {
    const test::ScopedTempPath tmp_guard("astrolabe_unit_web_keepalive");
    const auto& tmp = tmp_guard.path();
    std::filesystem::create_directories(tmp);
    const auto db_path = (tmp / "cal.db").string();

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
    addr.sin_port = htons(server.bound_port());
    inet_pton(AF_INET, "127.0.0.1", &addr.sin_addr);
    ASSERT_EQ(::connect(s, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)), 0);

    EXPECT_EQ(send_keepalive_http(fd, "PATCH", "/api/v1/inst/GLOBAL/vsa", R"({"capture_count":1025})").first, 400);
    EXPECT_EQ(send_keepalive_http(fd, "PATCH", "/api/v1/inst/GLOBAL/vsa",
                                  R"({"center_freq_hz":5.18e9,"sample_rate_hz":10e6,"bandwidth_hz":10e6,"ref_level_dbm":-10.0})").first, 200);
    EXPECT_EQ(send_keepalive_http(fd, "POST", "/api/v1/inst/GLOBAL/measure", R"({"standard":"GPRF"})").first, 200);
    const auto [st_hist, hist_json] = send_keepalive_http(fd, "GET", "/api/v1/inst/GLOBAL/history?limit=5");
    EXPECT_TRUE(st_hist == 200 && hist_json.find("\"GPRF\"") != std::string::npos);
    const auto [st_res, res_json] = send_keepalive_http(fd, "GET", "/api/v1/inst/GLOBAL/results/GPRF?history_id=1");
    EXPECT_TRUE(st_res == 200 && res_json.find("\"has_result\":true") != std::string::npos);

    EXPECT_EQ(send_keepalive_http(fd, "POST", "/api/v1/cal/freq/measure", R"({"expected_offset_hz":500.0})").first, 200);
    EXPECT_EQ(send_keepalive_http(fd, "POST", "/api/v1/cal/clear", "{}").first, 200);
    EXPECT_EQ(send_keepalive_http(fd, "POST", "/api/v1/cal/freq/measure", R"({"expected_offset_hz":500.0})").first, 200);
    EXPECT_EQ(send_keepalive_http(fd, "POST", "/api/v1/cal/commit", "{}").first, 200);
    EXPECT_EQ(send_keepalive_http(fd, "GET", "/api/v1/cal/status").first, 200);

    scpi::detail::close_socket_fd(fd);
    server.stop();
}

TEST(WebCodecsAndHttpTest, InstVsaAndVsgPatchCoversLossOverridesChannelGuardsAndCapabilities) {
    const test::ScopedTempPath tmp_guard("astrolabe_web_patch_cov");
    const auto& tmp = tmp_guard.path();
    std::filesystem::create_directories(tmp);
    auto store = std::make_shared<SqliteCalibrationStore>((tmp / "cal.db").string());
    ASSERT_TRUE(store->initialize().has_value());
    auto dev = std::make_unique<hal::VirtualRfDevice>(hal::VirtualUsrpProfile::X410, "VIRT-PATCH-X4");
    HostEngine engine(std::move(dev), store, 2);
    ASSERT_TRUE(engine.standards().register_module(standards::create_gprf_module()).has_value());
    ASSERT_TRUE(engine.initialize().has_value());
    scpi::ScpiRouter router(engine);
    ASSERT_TRUE(router.register_inst(scpi::InstEndpointConfig{"INST1", {1}, 0}).has_value());

    auto patch_vsa = [&](const std::string& inst, std::string_view js) {
        auto parsed = JsonValue::parse(js);
        EXPECT_TRUE(parsed.has_value());
        return detail::handle_inst_vsa_patch(router, inst, *parsed);
    };
    auto patch_vsg = [&](const std::string& inst, std::string_view js) {
        auto parsed = JsonValue::parse(js);
        EXPECT_TRUE(parsed.has_value());
        return detail::handle_inst_vsg_patch(router, inst, *parsed);
    };

    EXPECT_EQ(patch_vsa("NO_SUCH", "{}").status, 404);
    EXPECT_EQ(patch_vsa("GLOBAL",
                        R"({"center_freq_hz":3.5e9,"sample_rate_hz":20e6,"bandwidth_hz":20e6,)"
                        R"("ref_level_dbm":-8.0,"capture_time_s":0.001,"capture_count":2,)"
                        R"("trigger_source":"RF_BURST","trigger_level_dbm":-25.0,"stitch_mode":"OFF",)"
                        R"("mask_auto_gain":true,"channels":[0,1],"path_loss_override_db":"1.5|AUTO",)"
                        R"("hw_gain_override_db":25.0})").status, 200);
    EXPECT_EQ(patch_vsa("GLOBAL",
                        R"({"stitch_mode":"AUTO","channel_loss_override_db":[1.0,null,"AUTO","2.5"],)"
                        R"("hw_gain_override_db":null})").status, 200);
    EXPECT_EQ(patch_vsa("GLOBAL", R"({"path_loss_override_db":"AUTO|OFF","channel_loss_override_db":[]})").status, 200);
    for (const char* bad400 : {R"({"channels":[0,0]})", R"({"channels":[99]})",
                               R"({"trigger_source":"BAD"})", R"({"stitch_mode":"BAD"})"}) {
        EXPECT_EQ(patch_vsa("GLOBAL", bad400).status, 400);
    }
    EXPECT_EQ(patch_vsa("INST1", R"({"channels":[0]})").status, 400);
    for (const char* bad422 : {R"({"center_freq_hz":99e9})", R"({"sample_rate_hz":200e6,"capture_time_s":0.5})",
                               R"({"hw_gain_override_db":999.0})"}) {
        EXPECT_EQ(patch_vsa("GLOBAL", bad422).status, 422);
    }
    EXPECT_EQ(patch_vsg("GLOBAL",
                        R"({"center_freq_hz":3.5e9,"power_dbm":-12.0,"repeat_count":4,)"
                        R"("channels":[0,1],"channel_loss_override_db":"1.2|2.4","hw_gain_override_db":20.0})").status, 200);
    EXPECT_EQ(patch_vsg("GLOBAL", R"({"path_loss_override_db":null,"hw_gain_override_db":null})").status, 200);
    EXPECT_EQ(patch_vsg("GLOBAL", R"({"center_freq_hz":99e9})").status, 422);
    EXPECT_EQ(patch_vsg("GLOBAL", R"({"hw_gain_override_db":999.0})").status, 422);
}

TEST(WebCodecsAndHttpTest, ScpiCalVsgAndVsgCommandsCoverKvArgsCoherentCwAndErrorBranches) {
    const test::ScopedTempPath tmp_guard("astrolabe_cal_vsg_cov");
    const auto& tmp = tmp_guard.path();
    std::filesystem::create_directories(tmp);
    auto store = std::make_shared<SqliteCalibrationStore>((tmp / "cal.db").string());
    ASSERT_TRUE(store->initialize().has_value());
    auto dev = std::make_unique<hal::VirtualRfDevice>(hal::VirtualUsrpProfile::X410, "VIRT-CAL-X4");
    HostEngine engine(std::move(dev), store, 2);
    ASSERT_TRUE(engine.standards().register_module(standards::create_gprf_module()).has_value());
    ASSERT_TRUE(engine.initialize().has_value());
    scpi::ScpiRouter router(engine);
    ASSERT_TRUE(router.register_inst(scpi::InstEndpointConfig{"INST1", {0, 1}, 0}).has_value());

    (void)router.execute_line("VSG:CHAN 0,1; :VSG:GAIN 30; :VSG:LOSS 1.5,AUTO; :VSG:PLAY:COUN 3", "INST1");
    EXPECT_EQ(router.execute_line("VSG:CHAN?", "INST1").value_or(""), "0,1");
    EXPECT_EQ(router.execute_line("VSG:GAIN?", "INST1").value_or(""), "30.00");
    EXPECT_EQ(router.execute_line("VSG:PLAY:COUN?", "INST1").value_or(""), "3");

    (void)router.execute_line("CAL:VSG:LOSS 1.75", "INST1");
    EXPECT_EQ(router.execute_line("CAL:VSG:LOSS?", "INST1").value_or(""), "1.7500");
    EXPECT_EQ(router.execute_line("CAL:VSG:LOSS:EFF?", "INST1").value_or(""), "1.7500");

    // Exercise 0.01 Hz centi-Hz grid (12.5 Hz) via key=value + irrational 3.333333 Hz snapped fallback
    (void)router.execute_line(R"(CAL:VSG:CW ON,"TONE_OFFSET_HZ=12.5;GAIN_DB=30")", "INST1");
    EXPECT_EQ(router.execute_line("CAL:VSG:CW?", "INST1").value_or(""), "1");
    EXPECT_NE(router.execute_line(R"(CAL:VSG:MEAS? -12.0,"EXT_LOSS_DB=1.5;GAIN_DB=30")", "INST1")
                  .value_or("ERROR"),
              "ERROR");
    (void)router.execute_line("CAL:VSG:CW ON,3.333333; :CAL:VSG:CW OFF", "INST1");
    (void)router.execute_line("CAL:VSG:POIN 3.5e9,30,-10,-11.2,0; :CAL:VSG:OFFS 3.5e9,30,1.2,0", "INST1");
    EXPECT_EQ(router.execute_line("SYST:ERR?", "INST1").value_or(""), "0,\"No error\"");

    // Negative validation paths across CAL:VSG and VSG commands
    for (std::string_view bad : {"CAL:VSG:CW", "CAL:VSG:CW MAYBE", "CAL:VSG:CW ON,\"BAD=1\"",
                                 "CAL:VSG:MEAS", "CAL:VSG:MEAS? abc", "CAL:VSG:MEAS? -10,\"BAD=1\"",
                                 "CAL:VSG:POIN 1,2", "CAL:VSG:OFFS -1,30,0", "VSG:GAIN 999",
                                 "VSG:CHAN -1", "VSG:PLAY:COUN -1"}) {
        (void)router.execute_line(bad, "INST1");
        EXPECT_NE(router.execute_line("SYST:ERR?", "INST1").value_or(""), "0,\"No error\"");
    }
    const auto wf_path = (tmp / "gen_cw.sigmf-meta").string();
    EXPECT_FALSE(router.execute_line("VSG:WAVE:GEN? \"" + wf_path + "\",GPRF,\"mode=CW\"", "INST1")
                     .value_or("")
                     .empty());
}

TEST(WebCodecsAndHttpTest, StitchedSpectrumCoversShoulderAutoGainManualGainAndSpanGuards) {
    const test::ScopedTempPath tmp_guard("astrolabe_stitch_cov");
    const auto& tmp = tmp_guard.path();
    std::filesystem::create_directories(tmp);
    auto store = std::make_shared<SqliteCalibrationStore>((tmp / "cal.db").string());
    ASSERT_TRUE(store->initialize().has_value());
    auto dev = std::make_unique<hal::VirtualRfDevice>(hal::VirtualUsrpProfile::B200, "VIRT-STITCH-B2");
    HostEngine engine(std::move(dev), store, 2);
    ASSERT_TRUE(engine.standards().register_module(standards::create_gprf_module()).has_value());
    ASSERT_TRUE(engine.initialize().has_value());

    VsaConfig cfg = engine.vsa_config();
    cfg.center_freq_hz = 2.44e9;
    cfg.mask_auto_gain = true;
    cfg.stitch_mode = StitchMode::Auto;
    EXPECT_TRUE(engine.capture_stitched_spectrum_with_config(cfg, 2.44e9, 80e6, 200e3, 1.5).has_value());

    cfg.hw_gain_override_db = 25.0;
    EXPECT_TRUE(engine.capture_stitched_spectrum_with_config(cfg, 2.44e9, 80e6, 200e3).has_value());

    cfg.stitch_mode = StitchMode::Off;
    EXPECT_FALSE(engine.capture_stitched_spectrum_with_config(cfg, 2.44e9, 80e6, 200e3).has_value());
    cfg.stitch_mode = StitchMode::Auto;
    EXPECT_FALSE(engine.capture_stitched_spectrum_with_config(cfg, 6.0e9, 200e6, 200e3).has_value());
    EXPECT_FALSE(engine
                     .capture_stitched_spectrum_with_config(
                         cfg, 2.44e9, 20e6, 200e3, std::numeric_limits<double>::quiet_NaN())
                     .has_value());
    EXPECT_FALSE(engine.run_stitched_mask("NO_STD", 20e6, 200e3, {}).has_value());
}

TEST(JsonCodecUnitTest, EscapesAndRejectsIllFormedUtf8) {
    JsonWriter jw;
    jw.begin_object();
    jw.field_string("ok", "caf\xC3\xA9-\xE4\xB8\xAD-\xF0\x9F\x9A\x80");
    jw.field_string("bad", "a\xFF\xC0\xAF\xED\xA0\x80\xF4\x90\x80\x80\xE4\xB8z");
    jw.end_object();
    const std::string encoded = jw.take();
    EXPECT_EQ(encoded.find('\xFF'), std::string::npos);
    EXPECT_NE(encoded.find("\\ufffd"), std::string::npos);
    const auto parsed = JsonValue::parse(encoded);
    ASSERT_TRUE(parsed && parsed->is_object());
    EXPECT_EQ(*parsed->find("ok")->as_string(), "caf\xC3\xA9-\xE4\xB8\xAD-\xF0\x9F\x9A\x80");
    const auto bad_decoded = parsed->find("bad")->as_string();
    ASSERT_TRUE(bad_decoded.has_value());
    EXPECT_TRUE(bad_decoded->front() == 'a' && bad_decoded->back() == 'z');
    EXPECT_NE(bad_decoded->find("\xEF\xBF\xBD"), std::string::npos);

    for (std::string_view bad_json : {
             std::string_view("\"\xFF\"", 3), std::string_view("\"\x80\"", 3),
             std::string_view("\"\xC0\xAF\"", 4), std::string_view("\"\xE0\x9F\xBF\"", 5),
             std::string_view("\"\xED\xA0\x80\"", 5), std::string_view("\"\xF0\x8F\xBF\xBF\"", 6),
             std::string_view("\"\xF4\x90\x80\x80\"", 6), std::string_view("\"\xE4\xB8\"", 4),
         }) {
        EXPECT_FALSE(JsonValue::parse(bad_json).has_value());
    }
}

TEST(JsonCodecUnitTest, ValidatesFixtureIdAndUnicastHostPolicy) {
    EXPECT_EQ(detail::validate_fixture_id(" jig_1.2-a "), "JIG_1.2-A");
    EXPECT_TRUE(detail::validate_fixture_id(std::string(64, 'A')).has_value());
    for (std::string_view bad_fix : {
             std::string_view(""), std::string_view("   "), std::string_view("A B"),
             std::string_view("A,B"), std::string_view("A;B"), std::string_view("\"A\""),
             std::string_view("A\n"), std::string_view("A\0B", 3),
         }) {
        EXPECT_FALSE(detail::validate_fixture_id(bad_fix).has_value());
    }
    EXPECT_FALSE(detail::validate_fixture_id(std::string(65, 'A')).has_value());

    WebServerOptions unicast_opts;
    unicast_opts.bind_address = "192.168.10.5";
    detail::HttpRequest req;
    req.method = "GET";
    req.path = "/api/v1/events";
    req.headers["host"] = "192.168.10.5:8080";
    EXPECT_TRUE(detail::is_allowed_host_and_origin(unicast_opts, req));
    req.headers["sec-fetch-site"] = "cross-site";
    EXPECT_FALSE(detail::is_allowed_host_and_origin(unicast_opts, req));
    req.headers.erase("sec-fetch-site");
    req.headers["host"] = "evil.example:8080";
    EXPECT_FALSE(detail::is_allowed_host_and_origin(unicast_opts, req));
}

} // namespace
} // namespace astrolabe::test
