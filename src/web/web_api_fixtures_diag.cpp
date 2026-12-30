#include "web_api_common.hpp"

#include <cstdint>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace astrolabe::web::detail {

namespace {

[[nodiscard]] HttpResponse handle_fixtures_get(scpi::ScpiRouter& router, const HttpRequest& req) {
    const auto& engine = router.engine();
    auto list = engine.list_fixtures();
    if (!list) return map_engine_error(list.error());
    const std::string active = engine.active_fixture();
    std::string req_fix = active;
    if (const auto q_fix = req.query_param("fixture")) {
        const auto canon_fix = validate_fixture_id(*q_fix);
        if (!canon_fix) {
            return HttpResponse::error_json(
                400, "Bad Request", "INVALID_ARGUMENT",
                "Invalid fixture id: use 1..64 chars from [A-Za-z0-9_.-]");
        }
        req_fix = *canon_fix;
    }
    const std::string raw_port = req.query_param("port").value_or("PORT1");
    const auto canon_port = scpi::validate_fixture_port_id(raw_port);
    if (!canon_port) {
        return HttpResponse::error_json(400, "Bad Request", "INVALID_ARGUMENT",
                                        "Invalid fixture port_id: use PORT<n>, VSA<n>, or VSG<n>");
    }
    const std::string& req_port = *canon_port;
    auto pts = engine.load_fixture_losses(req_port, req_fix);
    if (!pts) return map_engine_error(pts.error());

    JsonWriter jw;
    jw.begin_object();
    jw.field_string("active_fixture", active);
    jw.field_string("selected_fixture", req_fix);
    jw.field_string("selected_port", req_port);
    jw.key("fixtures");
    jw.begin_array();
    for (const auto& f : *list) jw.value_string(f);
    jw.end_array();
    jw.key("points");
    jw.begin_array();
    for (const auto& pt : *pts) {
        jw.begin_object();
        jw.field_string("port_id", pt.port_id);
        jw.field_string("fixture_id", pt.fixture_id);
        jw.field_double("freq_hz", pt.freq_hz);
        jw.field_double("loss_db", pt.loss_db);
        jw.end_object();
    }
    jw.end_array();
    jw.end_object();
    return HttpResponse::json(200, "OK", jw.take());
}

[[nodiscard]] HttpResponse handle_fixtures_active_post(scpi::ScpiRouter& router,
                                                       const WebServerOptions& opts,
                                                       const HttpRequest& req) {
    if (auto g = check_control_guard(opts, req)) return *g;
    HttpResponse perr;
    auto body = parse_body_or_error(req, perr);
    if (!body) return perr;
    const auto* f = body->find("fixture_id");
    if (!f || !f->as_string()) {
        return HttpResponse::error_json(400, "Bad Request", "MISSING_ARG", "fixture_id required");
    }
    const auto canon_fix = validate_fixture_id(*f->as_string());
    if (!canon_fix) {
        return HttpResponse::error_json(
            400, "Bad Request", "INVALID_ARGUMENT",
            "Invalid fixture_id: use 1..64 chars from [A-Za-z0-9_.-]");
    }
    auto r = router.set_inst_fixture("GLOBAL", *canon_fix);
    if (!r) return map_engine_error(r.error());
    JsonWriter jw;
    jw.begin_object();
    jw.field_bool("ok", true);
    jw.field_string("active_fixture", router.engine().active_fixture());
    jw.end_object();
    return HttpResponse::json(200, "OK", jw.take());
}

[[nodiscard]] std::optional<HttpResponse> parse_fixture_points_json(
    const JsonValue::Array& arr,
    const std::string& port_id,
    const std::string& fix_id,
    std::vector<FixturePathLossPoint>& pts_out) {
    pts_out.reserve(arr.size());
    for (const auto& item : arr) {
        if (!item.is_object()) {
            return HttpResponse::error_json(400, "Bad Request", "INVALID_POINT",
                                            "Each point must be a JSON object");
        }
        const auto freq_hz = parse_json_finite_double(item.find("freq_hz"));
        const auto loss_db = parse_json_finite_double(item.find("loss_db"));
        if (!freq_hz || !loss_db || *freq_hz < 0.0) {
            return HttpResponse::error_json(
                400, "Bad Request", "INVALID_POINT",
                "Each point needs finite non-negative freq_hz and finite loss_db");
        }
        pts_out.push_back(FixturePathLossPoint{port_id, fix_id, *freq_hz, *loss_db});
    }
    return std::nullopt;
}

[[nodiscard]] HttpResponse handle_fixtures_losses_put(scpi::ScpiRouter& router,
                                                      const WebServerOptions& opts,
                                                      const HttpRequest& req) {
    if (auto g = check_control_guard(opts, req)) return *g;
    HttpResponse perr;
    auto body = parse_body_or_error(req, perr);
    if (!body) return perr;

    auto& engine = router.engine();
    std::string fix_id = engine.active_fixture();
    if (const auto* fv = body->find("fixture_id")) {
        const auto s = fv->as_string();
        const auto canon_fix = s ? validate_fixture_id(*s) : std::nullopt;
        if (!canon_fix) {
            return HttpResponse::error_json(
                400, "Bad Request", "INVALID_ARGUMENT",
                "Invalid fixture_id: use 1..64 chars from [A-Za-z0-9_.-]");
        }
        fix_id = *canon_fix;
    }
    std::string port_id = "PORT1";
    if (const auto* pv = body->find("port_id")) {
        const auto s = pv->as_string();
        if (!s || trim(*s).empty() || has_nul_byte(*s)) {
            return HttpResponse::error_json(400, "Bad Request", "INVALID_ARGUMENT",
                                            "port_id must be a non-empty string");
        }
        const auto canon_port = scpi::validate_fixture_port_id(*s);
        if (!canon_port) {
            return HttpResponse::error_json(
                400, "Bad Request", "INVALID_ARGUMENT",
                "Invalid port_id: expected PORT<n>, VSA<n>, or VSG<n>");
        }
        port_id = *canon_port;
    }
    const auto* pts_val = body->find("points");
    if (!pts_val || !pts_val->as_array()) {
        return HttpResponse::error_json(400, "Bad Request", "MISSING_ARG",
                                        "points array required");
    }

    std::vector<FixturePathLossPoint> pts;
    if (auto err = parse_fixture_points_json(*pts_val->as_array(), port_id, fix_id, pts)) {
        return *err;
    }

    auto r = engine.replace_fixture_losses(port_id, fix_id, pts);
    if (!r) return map_engine_error(r.error());
    if (auto rt = router.notify_global_fixture_loss_changed(fix_id); !rt) {
        return map_engine_error(rt.error());
    }
    JsonWriter jw;
    jw.begin_object();
    jw.field_bool("ok", true);
    jw.field_uint("count", static_cast<std::uint64_t>(pts.size()));
    jw.end_object();
    return HttpResponse::json(200, "OK", jw.take());
}

struct LoggerPatchArgs {
    std::optional<std::string> directory;
    std::optional<LogLevel> level;
    std::optional<bool> enabled;
};

[[nodiscard]] bool parse_logger_patch_args(const JsonValue& body,
                                           LoggerPatchArgs& out,
                                           HttpResponse& err_out) {
    if (const auto* d = body.find("directory")) {
        auto s = d->as_string();
        if (!s || trim_view(*s).empty() || has_ascii_ctl(*s)) {
            err_out = HttpResponse::error_json(400, "Bad Request", "INVALID_ARGUMENT",
                                               "directory must be a valid non-empty path");
            return false;
        }
        out.directory = std::move(*s);
    }
    if (const auto* l = body.find("level")) {
        auto s = l->as_string();
        if (!s) {
            err_out = HttpResponse::error_json(400, "Bad Request", "INVALID_ARGUMENT",
                                               "level must be a string");
            return false;
        }
        auto lvl = AsyncLogger::parse_level(*s);
        if (!lvl) {
            err_out = map_engine_error(lvl.error());
            return false;
        }
        out.level = *lvl;
    }
    if (const auto* en = body.find("enabled")) {
        auto b = en->as_bool();
        if (!b) {
            err_out = HttpResponse::error_json(400, "Bad Request", "INVALID_ARGUMENT",
                                               "enabled must be a boolean");
            return false;
        }
        out.enabled = *b;
    }
    return true;
}

[[nodiscard]] HttpResponse handle_logger_patch(scpi::ScpiRouter& router,
                                               const WebServerOptions& opts,
                                               const HttpRequest& req) {
    if (auto g = check_control_guard(opts, req)) return *g;
    HttpResponse perr;
    auto body = parse_body_or_error(req, perr);
    if (!body) return perr;

    LoggerPatchArgs args;
    if (!parse_logger_patch_args(*body, args, perr)) return perr;

    auto& logger = AsyncLogger::global();
    const auto prev = logger.stats();
    if (args.directory) {
        if (auto r = logger.set_directory(*args.directory); !r) return map_engine_error(r.error());
    }
    if (args.level) logger.set_level(*args.level);
    if (args.enabled) {
        if (auto r = logger.set_enabled(*args.enabled); !r) {
            if (args.level) logger.set_level(prev.level);
            if (args.directory) (void)logger.set_directory(prev.directory);
            return map_engine_error(r.error());
        }
    }
    router.notify_change("logger", "GLOBAL");
    JsonWriter jw;
    write_logger_stats(jw, logger.stats());
    return HttpResponse::json(200, "OK", jw.take());
}

} // namespace

HttpResponse handle_fixtures_routes(scpi::ScpiRouter& router,
                                    const WebServerOptions& opts,
                                    const HttpRequest& req,
                                    const std::vector<std::string>& segs) {
    if (req.method == "GET" && segs.size() == 3) {
        return handle_fixtures_get(router, req);
    }
    if (req.method == "POST" && segs.size() == 4 && segs[3] == "active") {
        return handle_fixtures_active_post(router, opts, req);
    }
    if (req.method == "PUT" && segs.size() == 4 && segs[3] == "losses") {
        return handle_fixtures_losses_put(router, opts, req);
    }
    return HttpResponse::error_json(404, "Not Found", "NOT_FOUND",
                                    "Unknown fixtures endpoint: " + req.path);
}

HttpResponse handle_diagnostics_routes(scpi::ScpiRouter& router,
                                       const WebServerOptions& opts,
                                       const HttpRequest& req,
                                       const std::vector<std::string>& segs) {
    if (segs.size() >= 4 && segs[3] == "logger") {
        auto& logger = AsyncLogger::global();
        if (req.method == "GET" && segs.size() == 4) {
            JsonWriter jw;
            write_logger_stats(jw, logger.stats());
            return HttpResponse::json(200, "OK", jw.take());
        }
        if (req.method == "PATCH" && segs.size() == 4) {
            return handle_logger_patch(router, opts, req);
        }
        if (req.method == "POST" && segs.size() == 5 && segs[4] == "rotate") {
            if (auto g = check_control_guard(opts, req)) return *g;
            logger.force_rotate();
            router.notify_change("logger", "GLOBAL");
            JsonWriter jw;
            write_logger_stats(jw, logger.stats());
            return HttpResponse::json(200, "OK", jw.take());
        }
    }
    return HttpResponse::error_json(404, "Not Found", "NOT_FOUND",
                                    "Unknown diagnostics endpoint: " + req.path);
}

} // namespace astrolabe::web::detail
