#include "web_api_common.hpp"

namespace astrolabe::web::detail {

namespace {

HttpResponse handle_cal_routes(scpi::ScpiRouter& router,
                               const WebServerOptions& opts,
                               const HttpRequest& req,
                               const std::vector<std::string>& segs) {
    auto& engine = router.engine();
    const auto& caps = engine.device().capabilities();

    if (req.method == "GET" && segs.size() == 4 && segs[3] == "status") {
        auto recs = engine.calibration_store().list_records(caps.backend_type, caps.serial);
        if (!recs) return map_engine_error(recs.error());
        JsonWriter jw;
        jw.begin_object();
        jw.field_uint("active_version", engine.device().active_calibration_version());
        jw.field_string("summary", engine.device().active_calibration_summary());
        jw.field_uint("staged_points",
                      static_cast<std::uint64_t>(engine.staged_calibration_point_count()));
        jw.key("records");
        jw.begin_array();
        for (const auto& rec : *recs) {
            jw.begin_object();
            jw.field_uint("version", rec.version);
            jw.field_string("model_type", rec.model_type);
            jw.field_string("created_utc", rec.created_utc);
            jw.field_bool("is_active",
                          rec.version == engine.device().active_calibration_version());
            jw.field_string("payload_format", rec.payload_format);
            jw.end_object();
        }
        jw.end_array();
        jw.end_object();
        return HttpResponse::json(200, "OK", jw.take());
    }

    if (req.method == "POST") {
        if (auto g = check_control_guard(opts, req)) return *g;
        HttpResponse perr;
        auto body = parse_body_or_error(req, perr);
        if (!body) return perr;

        const std::string inst_id = [&]() {
            if (const auto* v = body->find("inst_id")) {
                if (auto s = v->as_string(); s && !s->empty()) return to_upper(*s);
            }
            return std::string("GLOBAL");
        }();

        if (segs.size() == 4 && segs[3] == "commit") {
            auto ver = engine.commit_calibration();
            if (!ver) return map_engine_error(ver.error());
            router.notify_change("calibration", "GLOBAL");
            JsonWriter jw;
            jw.begin_object();
            jw.field_bool("ok", true);
            jw.field_uint("version", *ver);
            jw.field_string("summary", engine.device().active_calibration_summary());
            jw.end_object();
            return HttpResponse::json(200, "OK", jw.take());
        }

        if (segs.size() == 4 && segs[3] == "clear") {
            auto r = engine.clear_staged_calibration();
            if (!r) return map_engine_error(r.error());
            router.notify_change("calibration", "GLOBAL");
            JsonWriter jw;
            jw.begin_object();
            jw.field_bool("ok", true);
            jw.end_object();
            return HttpResponse::json(200, "OK", jw.take());
        }

        if (segs.size() == 4 && segs[3] == "activate") {
            const auto ver = parse_json_u64_bounded(body->find("version"), 1, 1000000000ULL);
            if (!ver) {
                return HttpResponse::error_json(400, "Bad Request", "INVALID_VERSION",
                                                "Positive integer calibration version required");
            }
            auto res = engine.activate_calibration_version(*ver);
            if (!res) return map_engine_error(res.error());
            router.notify_change("calibration", "GLOBAL");
            JsonWriter jw;
            jw.begin_object();
            jw.field_bool("ok", true);
            jw.field_uint("version", *res);
            jw.field_string("summary", engine.device().active_calibration_summary());
            jw.end_object();
            return HttpResponse::json(200, "OK", jw.take());
        }

        if (segs.size() == 5 && segs[3] == "vsa" && segs[4] == "measure") {
            const auto sg = parse_json_finite_double(body->find("sg_power_dbm"));
            if (!sg) {
                return HttpResponse::error_json(400, "Bad Request", "MISSING_ARG",
                                                "Finite sg_power_dbm required");
            }
            auto snap = router.snapshot_inst(inst_id);
            if (!snap) return map_engine_error(snap.error());
            std::optional<double> ext_ov = snap->cal_vsa_loss_override_db;
            if (const auto* el = body->find("ext_loss_db")) {
                if (el->is_null()) {
                    ext_ov.reset();
                } else if (auto n = parse_json_finite_double(el)) {
                    ext_ov = *n;
                } else {
                    return HttpResponse::error_json(400, "Bad Request", "INVALID_ARGUMENT",
                                                    "ext_loss_db must be a finite number or null");
                }
            }
            std::optional<double> gain_ov;
            if (const auto* gd = body->find("gain_db"); gd && !gd->is_null()) {
                if (auto n = parse_json_finite_double(gd)) {
                    gain_ov = *n;
                } else {
                    return HttpResponse::error_json(400, "Bad Request", "INVALID_ARGUMENT",
                                                    "gain_db must be a finite number or null");
                }
            }
            auto rep = engine.calibrate_vsa_measure_with_config(snap->vsa_cfg, *sg, ext_ov, gain_ov);
            if (!rep) return map_engine_error(rep.error());
            router.notify_change("calibration", inst_id);
            JsonWriter jw;
            jw.begin_object();
            jw.field_bool("ok", true);
            jw.field_double("offset_db", rep->offset_db);
            jw.field_double("raw_measured_dbm", rep->raw_measured_dbm);
            jw.field_double("port_ref_dbm", rep->port_ref_dbm);
            jw.field_double("ext_loss_db", rep->ext_loss_db);
            jw.field_double("gain_db", rep->gain_db);
            jw.field_double("freq_hz", rep->freq_hz);
            jw.field_bool("gain_saturated", rep->gain_saturated);
            jw.field_string("status", rep->gain_saturated ? "SATURATED" : "LINEAR");
            if (rep->max_linear_gain_db) {
                jw.field_double("max_linear_gain_db", *rep->max_linear_gain_db);
            } else {
                jw.field_null("max_linear_gain_db");
            }
            jw.field_uint("staged_points",
                          static_cast<std::uint64_t>(engine.staged_calibration_point_count()));
            jw.end_object();
            return HttpResponse::json(200, "OK", jw.take());
        }

        if (segs.size() == 5 && segs[3] == "vsg" && segs[4] == "cw") {
            const auto* en = body->find("enable");
            if (!en || !en->as_bool()) {
                return HttpResponse::error_json(400, "Bad Request", "INVALID_ARGUMENT",
                                                "Boolean enable field required");
            }
            const bool on = *en->as_bool();
            double tone_off = 0.0;
            if (const auto* to = body->find("tone_offset_hz")) {
                if (auto n = parse_json_finite_double(to)) {
                    tone_off = *n;
                } else {
                    return HttpResponse::error_json(400, "Bad Request", "INVALID_ARGUMENT",
                                                    "tone_offset_hz must be a finite number");
                }
            }
            std::optional<double> gain_ov;
            if (const auto* gd = body->find("gain_db"); gd && !gd->is_null()) {
                if (auto n = parse_json_finite_double(gd)) {
                    gain_ov = *n;
                } else {
                    return HttpResponse::error_json(400, "Bad Request", "INVALID_ARGUMENT",
                                                    "gain_db must be a finite number or null");
                }
            }
            auto r = router.set_inst_cal_cw(inst_id, on, tone_off, gain_ov);
            if (!r) return map_engine_error(r.error());
            JsonWriter jw;
            jw.begin_object();
            jw.field_bool("ok", true);
            jw.field_bool("cw_active", on);
            jw.end_object();
            return HttpResponse::json(200, "OK", jw.take());
        }

        if (segs.size() == 5 && segs[3] == "vsg" && segs[4] == "measure") {
            const auto sa = parse_json_finite_double(body->find("sa_measured_dbm"));
            if (!sa) {
                return HttpResponse::error_json(400, "Bad Request", "MISSING_ARG",
                                                "Finite sa_measured_dbm required");
            }
            auto snap = router.snapshot_inst(inst_id);
            if (!snap) return map_engine_error(snap.error());
            std::optional<double> ext_ov = snap->cal_vsg_loss_override_db;
            if (const auto* el = body->find("ext_loss_db")) {
                if (el->is_null()) {
                    ext_ov.reset();
                } else if (auto n = parse_json_finite_double(el)) {
                    ext_ov = *n;
                } else {
                    return HttpResponse::error_json(400, "Bad Request", "INVALID_ARGUMENT",
                                                    "ext_loss_db must be a finite number or null");
                }
            }
            std::optional<double> gain_ov = snap->cal_vsg_cw_gain_override_db;
            if (const auto* gd = body->find("gain_db")) {
                if (gd->is_null()) {
                    gain_ov.reset();
                } else if (auto n = parse_json_finite_double(gd)) {
                    gain_ov = *n;
                } else {
                    return HttpResponse::error_json(400, "Bad Request", "INVALID_ARGUMENT",
                                                    "gain_db must be a finite number or null");
                }
            }
            auto rep = engine.calibrate_vsg_measure_with_config(snap->vsg_cfg, *sa, ext_ov, gain_ov);
            if (!rep) return map_engine_error(rep.error());
            router.notify_change("calibration", inst_id);
            JsonWriter jw;
            jw.begin_object();
            jw.field_bool("ok", true);
            jw.field_double("offset_db", rep->offset_db);
            jw.field_double("port_actual_dbm", rep->port_actual_dbm);
            jw.field_double("target_power_dbm", rep->target_power_dbm);
            jw.field_double("ext_loss_db", rep->ext_loss_db);
            jw.field_double("gain_db", rep->gain_db);
            jw.field_double("freq_hz", rep->freq_hz);
            jw.field_bool("gain_saturated", rep->gain_saturated);
            jw.field_string("status", rep->gain_saturated ? "SATURATED" : "LINEAR");
            if (rep->max_linear_gain_db) {
                jw.field_double("max_linear_gain_db", *rep->max_linear_gain_db);
            } else {
                jw.field_null("max_linear_gain_db");
            }
            jw.field_uint("staged_points",
                          static_cast<std::uint64_t>(engine.staged_calibration_point_count()));
            jw.end_object();
            return HttpResponse::json(200, "OK", jw.take());
        }

        if (segs.size() == 5 && segs[3] == "freq" && segs[4] == "measure") {
            double expected_off = 0.0;
            if (const auto* eo = body->find("expected_offset_hz")) {
                auto n = parse_json_finite_double(eo);
                if (!n) {
                    return HttpResponse::error_json(400, "Bad Request", "INVALID_ARGUMENT",
                                                    "expected_offset_hz must be a finite number");
                }
                expected_off = *n;
            }
            auto snap = router.snapshot_inst(inst_id);
            if (!snap) return map_engine_error(snap.error());
            auto rep = engine.calibrate_freq_ppm_measure_with_config(snap->vsa_cfg, expected_off);
            if (!rep) return map_engine_error(rep.error());
            router.notify_change("calibration", inst_id);
            JsonWriter jw;
            jw.begin_object();
            jw.field_bool("ok", true);
            jw.field_double("freq_ppm", rep->freq_ppm);
            jw.field_double("measured_bb_hz", rep->measured_bb_hz);
            jw.field_double("freq_hz", rep->freq_hz);
            jw.field_uint("staged_points",
                          static_cast<std::uint64_t>(engine.staged_calibration_point_count()));
            jw.end_object();
            return HttpResponse::json(200, "OK", jw.take());
        }
    }

    return HttpResponse::error_json(404, "Not Found", "NOT_FOUND",
                                    "Unknown calibration endpoint: " + req.path);
}

HttpResponse handle_fixtures_routes(scpi::ScpiRouter& router,
                                    const WebServerOptions& opts,
                                    const HttpRequest& req,
                                    const std::vector<std::string>& segs) {
    auto& engine = router.engine();
    if (req.method == "GET" && segs.size() == 3) {
        auto list = engine.list_fixtures();
        if (!list) return map_engine_error(list.error());
        const std::string active = engine.active_fixture();
        const std::string req_fix = to_upper(req.query_param("fixture").value_or(active));
        const std::string req_port = to_upper(req.query_param("port").value_or("PORT1"));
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

    if (req.method == "POST" && segs.size() == 4 && segs[3] == "active") {
        if (auto g = check_control_guard(opts, req)) return *g;
        HttpResponse perr;
        auto body = parse_body_or_error(req, perr);
        if (!body) return perr;
        const auto* f = body->find("fixture_id");
        if (!f || !f->as_string()) {
            return HttpResponse::error_json(400, "Bad Request", "MISSING_ARG",
                                            "fixture_id required");
        }
        auto r = engine.set_active_fixture(*f->as_string());
        if (!r) return map_engine_error(r.error());
        router.notify_change("fixture", "GLOBAL");
        JsonWriter jw;
        jw.begin_object();
        jw.field_bool("ok", true);
        jw.field_string("active_fixture", engine.active_fixture());
        jw.end_object();
        return HttpResponse::json(200, "OK", jw.take());
    }

    if (req.method == "PUT" && segs.size() == 4 && segs[3] == "losses") {
        if (auto g = check_control_guard(opts, req)) return *g;
        HttpResponse perr;
        auto body = parse_body_or_error(req, perr);
        if (!body) return perr;
        std::string fix_id = engine.active_fixture();
        if (const auto* fv = body->find("fixture_id")) {
            const auto s = fv->as_string();
            if (!s || trim(*s).empty() || has_nul_byte(*s)) {
                return HttpResponse::error_json(400, "Bad Request", "INVALID_ARGUMENT",
                                                "fixture_id must be a non-empty string");
            }
            fix_id = to_upper(trim(*s));
        }
        std::string port_id = "PORT1";
        if (const auto* pv = body->find("port_id")) {
            const auto s = pv->as_string();
            if (!s || trim(*s).empty() || has_nul_byte(*s)) {
                return HttpResponse::error_json(400, "Bad Request", "INVALID_ARGUMENT",
                                                "port_id must be a non-empty string");
            }
            port_id = to_upper(trim(*s));
        }
        const auto* pts_val = body->find("points");
        if (!pts_val || !pts_val->as_array()) {
            return HttpResponse::error_json(400, "Bad Request", "MISSING_ARG",
                                            "points array required");
        }
        std::vector<FixturePathLossPoint> pts;
        pts.reserve(pts_val->as_array()->size());
        for (const auto& item : *pts_val->as_array()) {
            if (!item.is_object()) {
                return HttpResponse::error_json(400, "Bad Request", "INVALID_POINT",
                                                "Each point must be a JSON object");
            }
            const auto fh = parse_json_finite_double(item.find("freq_hz"));
            const auto ld = parse_json_finite_double(item.find("loss_db"));
            if (!fh || !ld || *fh < 0.0) {
                return HttpResponse::error_json(
                    400, "Bad Request", "INVALID_POINT",
                    "Each point needs finite non-negative freq_hz and finite loss_db");
            }
            pts.push_back(FixturePathLossPoint{port_id, fix_id, *fh, *ld});
        }
        auto r = engine.replace_fixture_losses(port_id, fix_id, pts);
        if (!r) return map_engine_error(r.error());
        router.notify_change("fixture", "GLOBAL");
        JsonWriter jw;
        jw.begin_object();
        jw.field_bool("ok", true);
        jw.field_uint("count", static_cast<std::uint64_t>(pts.size()));
        jw.end_object();
        return HttpResponse::json(200, "OK", jw.take());
    }

    return HttpResponse::error_json(404, "Not Found", "NOT_FOUND",
                                    "Unknown fixtures endpoint: " + req.path);
}

} // namespace

HttpResponse handle_cal_fixture_diag_routes(scpi::ScpiRouter& router,
                                            const WebServerOptions& opts,
                                            const HttpRequest& req,
                                            const std::vector<std::string>& segs) {
    if (segs[2] == "cal" && segs.size() >= 4) {
        return handle_cal_routes(router, opts, req, segs);
    }
    if (segs[2] == "fixtures") {
        return handle_fixtures_routes(router, opts, req, segs);
    }
    if (segs[2] == "diagnostics" && segs.size() >= 4 && segs[3] == "logger") {
        auto& logger = AsyncLogger::global();
        if (req.method == "GET" && segs.size() == 4) {
            JsonWriter jw;
            write_logger_stats(jw, logger.stats());
            return HttpResponse::json(200, "OK", jw.take());
        }
        if (req.method == "PATCH" && segs.size() == 4) {
            if (auto g = check_control_guard(opts, req)) return *g;
            HttpResponse perr;
            auto body = parse_body_or_error(req, perr);
            if (!body) return perr;
            if (const auto* d = body->find("directory")) {
                auto s = d->as_string();
                if (!s || trim(*s).empty() || has_nul_byte(*s)) {
                    return HttpResponse::error_json(400, "Bad Request", "INVALID_ARGUMENT",
                                                    "directory must be a valid non-empty path");
                }
                if (auto r = logger.set_directory(*s); !r) return map_engine_error(r.error());
            }
            if (const auto* l = body->find("level")) {
                auto s = l->as_string();
                if (!s) {
                    return HttpResponse::error_json(400, "Bad Request", "INVALID_ARGUMENT",
                                                    "level must be a string");
                }
                auto lvl = AsyncLogger::parse_level(*s);
                if (!lvl) return map_engine_error(lvl.error());
                logger.set_level(*lvl);
            }
            if (const auto* en = body->find("enabled")) {
                auto b = en->as_bool();
                if (!b) {
                    return HttpResponse::error_json(400, "Bad Request", "INVALID_ARGUMENT",
                                                    "enabled must be a boolean");
                }
                if (auto r = logger.set_enabled(*b); !r) return map_engine_error(r.error());
            }
            router.notify_change("logger", "GLOBAL");
            JsonWriter jw;
            write_logger_stats(jw, logger.stats());
            return HttpResponse::json(200, "OK", jw.take());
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
                                    "Unknown API endpoint: " + req.path);
}

} // namespace astrolabe::web::detail
