#include "../test_utils.hpp"

#include "json_codec.hpp"
#include "trace_encoder.hpp"
#include "web_internal.hpp"

#include <astrolabe/cal/calibration_store.hpp>
#include <astrolabe/dsp/simd_ops.hpp>
#include <astrolabe/engine/host_engine.hpp>
#include <astrolabe/hal/linear_cal_codec.hpp>
#include <astrolabe/hal/virtual/virtual_rf_device.hpp>
#include <astrolabe/scpi/scpi_parser.hpp>
#include <astrolabe/scpi/scpi_router.hpp>
#include <astrolabe/standards/bluetooth/bt_module.hpp>
#include <astrolabe/standards/gprf/gprf_module.hpp>
#include <astrolabe/standards/lte/lte_module.hpp>
#include <astrolabe/standards/nr/nr_module.hpp>
#include <astrolabe/standards/wifi/wifi_module.hpp>
#include <astrolabe/waveform/sigmf.hpp>

#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <limits>
#include <random>
#include <string>
#include <string_view>
#include <vector>

namespace astrolabe::test {
namespace {

std::size_t fuzz_iters(std::size_t default_iters) {
    if (const char* env = std::getenv("ASTROLABE_FUZZ_ITERS")) {
        const long v = std::strtol(env, nullptr, 10);
        if (v > 0) return static_cast<std::size_t>(v);
    }
    return default_iters;
}

std::uint64_t fuzz_seed() {
    if (const char* env = std::getenv("ASTROLABE_FUZZ_SEED")) {
        return std::strtoull(env, nullptr, 0);
    }
    return 0xA57201ABE2026ULL;
}

std::string random_bytes(std::mt19937_64& rng, std::size_t max_len) {
    std::uniform_int_distribution<std::size_t> len_dist(0, max_len);
    std::uniform_int_distribution<int> byte_dist(0, 255);
    const std::size_t n = len_dist(rng);
    std::string out(n, '\0');
    for (std::size_t i = 0; i < n; ++i) {
        out[i] = static_cast<char>(byte_dist(rng));
    }
    return out;
}

std::string mutate_string(std::mt19937_64& rng, std::string s) {
    if (s.empty()) return random_bytes(rng, 16);
    std::uniform_int_distribution<int> op_dist(0, 4);
    std::uniform_int_distribution<int> byte_dist(0, 255);
    const int n_ops = 1 + static_cast<int>(rng() % 4);
    for (int k = 0; k < n_ops; ++k) {
        const std::size_t pos = s.empty() ? 0 : (rng() % s.size());
        switch (op_dist(rng)) {
        case 0:
            if (!s.empty()) s[pos] = static_cast<char>(byte_dist(rng));
            break;
        case 1:
            if (!s.empty()) s.erase(pos, std::min<std::size_t>(s.size() - pos, 1 + (rng() % 6)));
            break;
        case 2:
            s.insert(pos, 1 + (rng() % 8), static_cast<char>(byte_dist(rng)));
            break;
        case 3:
            s = s.substr(0, pos);
            break;
        default: {
            static constexpr std::array<std::string_view, 8> kTokens{{
                "#999999999", "#0", "1e309", "-1e309", "NaN", "Inf", "\"\"", "\\uD800",
            }};
            s.insert(pos, kTokens[rng() % kTokens.size()]);
            break;
        }
        }
    }
    return s;
}

std::string build_fuzzed_scpi_line(std::mt19937_64& rng) {
    static constexpr std::array<std::string_view, 29> kHeaders{{
        "*IDN?", "*RST", "*CLS", "*ESE", "*ESE?", "*SRE", "*SRE?", "*STB?", "*OPC?",
        "SYST:ERR?", "SYST:VERS?", "SYST:INST?", "INST:SEL", "VSA:FREQ", "VSA:FREQ?",
        "VSA:SRAT", "VSA:BW", "VSA:TIME", "VSA:REFL", "VSA:TRIG:SOUR", "VSG:FREQ",
        "VSG:POW", "VSG:PLAY:STAT", "CAL:FREQ:PPM", "CAL:VSA:OFFS", "ROUT:FIXT",
        "ROUT:INST1:BIND", "FETC:GPRF:ALL?", "WIFI:MODE",
    }};
    static constexpr std::array<std::string_view, 18> kArgs{{
        "", "0", "-1", "2.412e9", "1e309", "-1e309", "NaN", "Inf", "-0.0",
        "999999999999999999999999", "\"AUTO\"", "\"unterminated", "#14ABCD",
        "#9999999999XYZ", "#0", "IMM", "ON", "OFF,EXTRA,ARGS",
    }};
    const std::size_t n_cmds = 1 + (rng() % 5);
    std::string line;
    for (std::size_t i = 0; i < n_cmds; ++i) {
        if (i > 0) line += "; ";
        if ((rng() & 3u) == 0u) line += ":";
        line += kHeaders[rng() % kHeaders.size()];
        const auto arg = kArgs[rng() % kArgs.size()];
        if (!arg.empty()) {
            line.push_back(' ');
            line += arg;
        }
    }
    if ((rng() % 3u) == 0u) return mutate_string(rng, std::move(line));
    return line;
}

struct FuzzEngineHarness {
    std::filesystem::path tmp_dir;
    std::shared_ptr<SqliteCalibrationStore> store;
    std::unique_ptr<HostEngine> engine;
    std::unique_ptr<scpi::ScpiRouter> router;

    FuzzEngineHarness() : tmp_dir(unique_temp_path("astrolabe_fuzz_parsers")) {
        std::filesystem::create_directories(tmp_dir);
        store = std::make_shared<SqliteCalibrationStore>((tmp_dir / "fuzz_cal.db").string());
        EXPECT_TRUE(store->initialize().has_value());
        auto dev = std::make_unique<hal::VirtualRfDevice>(hal::VirtualUsrpProfile::X410, "FUZZ-X410");
        engine = std::make_unique<HostEngine>(std::move(dev), store, 2);
        EXPECT_TRUE(engine->standards().register_module(standards::create_gprf_module()).has_value());
        EXPECT_TRUE(
            engine->standards().register_module(standards::create_bluetooth_module()).has_value());
        EXPECT_TRUE(engine->standards().register_module(standards::create_wifi_module()).has_value());
        EXPECT_TRUE(engine->standards().register_module(standards::create_lte_module()).has_value());
        EXPECT_TRUE(engine->standards().register_module(standards::create_nr_module()).has_value());
        EXPECT_TRUE(engine->initialize().has_value());
        router = std::make_unique<scpi::ScpiRouter>(*engine);
        const std::string log_dir = (tmp_dir / "logs").generic_string();
        (void)router->execute_line("SYST:LOG:DIR \"" + log_dir + "\"; :SYST:LOG:STAT OFF");
    }

    ~FuzzEngineHarness() {
        if (router) (void)router->execute_line("VSG:PLAY:STAT OFF; :SYST:LOG:STAT OFF");
        router.reset();
        engine.reset();
        store.reset();
        std::error_code ec;
        std::filesystem::remove_all(tmp_dir, ec);
    }
};

TEST(FuzzParsersAndCodecsTest, ScpiParserAndRouterSurviveAdversarialMutations) {
    FuzzEngineHarness h;
    std::mt19937_64 rng(fuzz_seed());
    const std::size_t iters = fuzz_iters(2000);

    // Deterministic extreme edge cases first
    const std::array<std::string, 8> extremes{{
        std::string(4096, ':'),
        std::string(2048, ';'),
        "VSG:WAVE:DATA #9999999999abc",
        "VSG:WAVE:DATA #0",
        std::string("VSA:FREQ\0" "2.4e9\0; *IDN?", 22),
        "\"" + std::string(8192, 'A'),
        "*SRE 99999999999999999999999; *ESE -99999999999; *STB?",
        "INST1:VSA:FREQ 1e309; VSA:SRAT -5; VSA:BW NaN; VSA:TIME Inf",
    }};
    for (const auto& line : extremes) {
        const auto raw = scpi::ScpiParser::parse_line(line);
        (void)scpi::ScpiParser::resolve_compound_commands(raw);
        (void)h.router->execute_line(line);
    }

    for (std::size_t i = 0; i < iters; ++i) {
        const std::string line =
            (i % 4 == 0) ? random_bytes(rng, 256) : build_fuzzed_scpi_line(rng);
        const auto raw = scpi::ScpiParser::parse_line(line);
        const auto resolved = scpi::ScpiParser::resolve_compound_commands(raw);
        EXPECT_EQ(resolved.size(), raw.size());
        (void)h.router->execute_line(line);
    }

    const auto idn = h.router->execute_line("VSG:PLAY:STAT OFF; *CLS; *IDN?");
    ASSERT_TRUE(idn.has_value());
    EXPECT_NE(idn->find("Astrolabe"), std::string::npos);
    const auto err = h.router->execute_line("SYST:ERR?");
    ASSERT_TRUE(err.has_value());
    EXPECT_EQ(err->substr(0, 2), "0,");
}

void verify_json_nesting_and_nonfinite_trace_encoders() {
    EXPECT_FALSE(web::JsonValue::parse(std::string(50000, '[') + std::string(50000, ']')).has_value());
    std::string obj_bomb;
    obj_bomb.reserve(300000);
    for (int i = 0; i < 40000; ++i) obj_bomb += "{\"a\":";
    obj_bomb += "1" + std::string(40000, '}');
    EXPECT_FALSE(web::JsonValue::parse(obj_bomb).has_value());

    const float qnan = std::numeric_limits<float>::quiet_NaN();
    const float pinf = std::numeric_limits<float>::infinity();
    const float fmax = std::numeric_limits<float>::max();
    SpectrumTrace spec;
    spec.start_freq_hz = std::numeric_limits<double>::infinity();
    spec.bin_spacing_hz = -std::numeric_limits<double>::quiet_NaN();
    spec.power_dbm = {qnan, pinf, -pinf, fmax, -fmax, -50.0f};
    spec.mask_segments = {{qnan, pinf, -pinf, 1e308}};
    EXPECT_GE(web::encode_spectrum_binary(spec).size(), 40u);

    TimeDomainEnvelope td;
    td.sample_rate_hz = -pinf;
    td.duration_s = qnan;
    td.min_dbm = {qnan, -fmax};
    td.avg_dbm = {pinf};
    td.max_dbm = {fmax, pinf, -pinf};
    EXPECT_GE(web::encode_timedomain_binary(td).size(), 48u);

    const std::vector<ComplexF> cpts{{qnan, 0.0f}, {pinf, -pinf}, {fmax, -fmax}, {1.0f, -1.0f}};
    EXPECT_GE(web::encode_constellation_binary(cpts, true, 256, 2048).size(), 32u);
    EXPECT_GE(web::encode_constellation_binary(cpts, false, 64, 0).size(), 32u);
}

constexpr std::array<std::string_view, 12> kWebFuzzSeedJson{{
    R"({"center_freq_hz":2.412e9,"sample_rate_hz":20e6,"bandwidth_hz":20e6,"ref_level_dbm":0})",
    R"({"command":"*IDN?","inst_id":"GLOBAL"})",
    R"({"standard":"GPRF","params":{"mode":"CONT","rbw":"1e100"}})",
    R"({"power_dbm":-120.5,"center_freq_hz":1e308,"repeat_count":0})",
    R"({"escape":"\uD83D\uDE80\u0000\n\t\"\\"})",
    R"({"fixture_id":"F1","port_id":"VSA1","points":[{"freq_hz":1e9,"loss_db":1.5}]})",
    R"([1, -2.5e-10, true, false, null, {"nested":[[]]}])",
    R"({"enabled":false,"level":"WARN"})",
    R"({"inst_id":"INST99","fixture_id":"DEFAULT"})",
    R"({"version":9999999999999})",
    R"({"standard":"WIFI","params":{"mode":"AUTO","bw":"20"}})",
    R"({})",
}};

constexpr std::array<std::string_view, 23> kWebFuzzRoutes{{
    "/api/v1/info", "/api/v1/scpi", "/api/v1/rf/emergency-stop",
    "/api/v1/inst/GLOBAL/state", "/api/v1/inst/GLOBAL/vsa", "/api/v1/inst/GLOBAL/vsg",
    "/api/v1/inst/GLOBAL/vsg/play", "/api/v1/inst/GLOBAL/standard-params",
    "/api/v1/inst/GLOBAL/measure", "/api/v1/inst/GLOBAL/trace/GPRF/spectrum.bin",
    "/api/v1/inst/GLOBAL/trace/GPRF/timedomain.bin",
    "/api/v1/inst/GLOBAL/trace/GPRF/constellation.bin",
    "/api/v1/inst/GLOBAL/history", "/api/v1/stations", "/api/v1/cal/status",
    "/api/v1/cal/points", "/api/v1/cal/commit", "/api/v1/cal/versions",
    "/api/v1/fixtures", "/api/v1/fixtures/active", "/api/v1/fixtures/losses",
    "/api/v1/diagnostics/logger", "/%2e%2e/%2e%2e/CMakeLists.txt%00.html",
}};

constexpr std::array<std::string_view, 6> kWebFuzzMethods{{"GET", "POST", "PUT", "PATCH", "DELETE", "OPTIONS"}};

TEST(FuzzParsersAndCodecsTest, JsonHttpWebApiAndBinaryTraceEncodersSurviveNestingAndHavoc) {
    FuzzEngineHarness h;
    std::mt19937_64 rng(fuzz_seed() ^ 0x9E3779B97F4A7C15ULL);
    const std::size_t iters = fuzz_iters(2000);
    verify_json_nesting_and_nonfinite_trace_encoders();

    web::WebServerOptions opts;
    opts.bind_address = "127.0.0.1";
    opts.port = 8080;

    for (std::size_t i = 0; i < iters; ++i) {
        const std::string seed_j = std::string(kWebFuzzSeedJson[i % kWebFuzzSeedJson.size()]);
        const std::string jtxt = (i % 5 == 0) ? seed_j
                                              : ((i % 3 == 0) ? random_bytes(rng, 192)
                                                              : mutate_string(rng, seed_j));
        if (const auto jv = web::JsonValue::parse(jtxt); jv && jv->as_number()) {
            EXPECT_TRUE(std::isfinite(*jv->as_number()));
        }
        const std::string raw_head = mutate_string(
            rng, "POST " + std::string(kWebFuzzRoutes[i % kWebFuzzRoutes.size()]) +
                     "?inst=GLOBAL&max_bins=999999999 HTTP/1.1\r\nHost: 127.0.0.1:8080\r\n"
                     "Content-Length: 12\r\nX-Astrolabe-Control: UNLOCK\r\n\r\n");
        web::detail::HttpRequest parsed_req;
        bool dup_crit = false;
        (void)web::detail::parse_request_head(raw_head, parsed_req, dup_crit);
        (void)web::detail::url_decode(jtxt);
        (void)web::detail::url_decode_path(jtxt);
        (void)web::detail::split_path_segments(jtxt);
        (void)web::detail::extract_host_without_port(jtxt);

        const std::string route = std::string(kWebFuzzRoutes[rng() % kWebFuzzRoutes.size()]);
        if (route.find("..") != std::string::npos || route.find("%2e") != std::string::npos) {
            EXPECT_NE(web::detail::serve_static_asset(opts, route).status, 200);
        }
        web::detail::HttpRequest api_req;
        api_req.method = std::string(kWebFuzzMethods[rng() % kWebFuzzMethods.size()]);
        api_req.raw_target = route;
        api_req.path = route;
        api_req.headers["host"] = "127.0.0.1:8080";
        if ((rng() & 1u) != 0u) api_req.headers["x-astrolabe-control"] = "UNLOCK";
        api_req.body = jtxt;
        const auto resp = web::detail::handle_api_request(*h.router, opts, 8080, api_req);
        EXPECT_TRUE(resp.status >= 200 && resp.status < 600);
    }
}

std::string prepare_sigmf_seed_and_verify_nan_rejection(const std::filesystem::path& tmp) {
    IdealBasebandWaveform seed_wf;
    seed_wf.standard_name = "GPRF";
    seed_wf.sample_rate_hz = 10e6;
    seed_wf.occupied_bw_hz = 5e6;
    seed_wf.papr_db = 3.0;
    seed_wf.num_channels = 1;
    seed_wf.packet_samples = 64;
    seed_wf.idle_samples = 16;
    seed_wf.samples.assign(80, ComplexF{0.70710678f, 0.70710678f});
    const auto seed_stem = (tmp / "seed").string();
    EXPECT_TRUE(waveform::SigMfCodec::save(seed_stem, seed_wf).has_value());

    std::ifstream ifs(seed_stem + ".sigmf-meta");
    std::string seed_meta((std::istreambuf_iterator<char>(ifs)), std::istreambuf_iterator<char>());

    const auto poison_stem = (tmp / "poison").string();
    std::ofstream(poison_stem + ".sigmf-meta", std::ios::binary) << seed_meta;
    std::vector<ComplexF> bad_iq(80, ComplexF{1.0f, 0.0f});
    bad_iq[79] = ComplexF{std::numeric_limits<float>::quiet_NaN(), 0.0f};
    std::ofstream(poison_stem + ".sigmf-data", std::ios::binary)
        .write(reinterpret_cast<const char*>(bad_iq.data()),
               static_cast<std::streamsize>(bad_iq.size() * sizeof(ComplexF)));

    EXPECT_FALSE(waveform::SigMfCodec::load(poison_stem).has_value());
    EXPECT_FALSE(waveform::SigMfCodec::import_raw(poison_stem + ".sigmf-data", 10e6).has_value());
    return seed_meta;
}

TEST(FuzzParsersAndCodecsTest, SigMfAndLinearCalCodecsEnforceFiniteBasebandInvariants) {
    const ScopedTempPath tmp("astrolabe_fuzz_sigmf_cal");
    std::filesystem::create_directories(tmp.path());
    std::mt19937_64 rng(fuzz_seed() ^ 0xD1B54A32D192ED03ULL);
    const std::size_t iters = fuzz_iters(600);
    const std::string seed_meta = prepare_sigmf_seed_and_verify_nan_rejection(tmp.path());

    hal::LinearIqCalState cal_seed;
    cal_seed.freq_ppm = 1.25;
    (void)hal::apply_cal_point_to_state(
        cal_seed, CalibrationPoint{.type = CalEntryType::RxPower, .channel = 0, .freq_hz = 2.4e9,
                                   .gain_db = 30.0, .reference_value = -10.0, .measured_value = -12.5});
    const std::string seed_blob = hal::serialize_linear_iq_cal_state(cal_seed);

    const auto fuzz_stem = (tmp.path() / "fuzz").string();
    for (std::size_t i = 0; i < iters; ++i) {
        const std::string f_meta = (i % 4 == 0) ? random_bytes(rng, 256) : mutate_string(rng, seed_meta);
        const std::string f_data = random_bytes(rng, 320);
        std::ofstream(fuzz_stem + ".sigmf-meta", std::ios::binary | std::ios::trunc)
            .write(f_meta.data(), static_cast<std::streamsize>(f_meta.size()));
        std::ofstream(fuzz_stem + ".sigmf-data", std::ios::binary | std::ios::trunc)
            .write(f_data.data(), static_cast<std::streamsize>(f_data.size()));

        if (const auto wf = waveform::SigMfCodec::load(fuzz_stem); wf.has_value()) {
            EXPECT_GE(wf->num_channels, 1u);
            EXPECT_TRUE(std::isfinite(wf->sample_rate_hz) && wf->sample_rate_hz > 0.0);
            EXPECT_EQ((wf->packet_samples + wf->idle_samples) * wf->num_channels, wf->samples.size());
            EXPECT_TRUE(dsp::all_finite_iq(wf->samples));
        }
        const auto enc = (i & 1u) ? waveform::SampleEncoding::Cf32Le : waveform::SampleEncoding::Ci16Le;
        if (const auto raw_wf = waveform::SigMfCodec::import_raw(fuzz_stem + ".sigmf-data", 10e6, enc); raw_wf.has_value()) {
            EXPECT_TRUE(!raw_wf->samples.empty() && dsp::all_finite_iq(raw_wf->samples));
        }
        const std::string f_blob = (i % 4 == 0) ? random_bytes(rng, 180) : mutate_string(rng, seed_blob);
        if (const auto st = hal::parse_linear_iq_cal_state(f_blob); st.has_value()) {
            EXPECT_TRUE(std::isfinite(st->freq_ppm));
            EXPECT_TRUE(hal::parse_linear_iq_cal_state(hal::serialize_linear_iq_cal_state(*st)).has_value());
        }
    }
}

} // namespace
} // namespace astrolabe::test
