#include "web_api_common.hpp"

#include <cstdint>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace astrolabe::web::detail {

namespace {

[[nodiscard]] HttpResponse handle_cal_status_get(scpi::ScpiRouter& router) {
    const auto& engine = router.engine();
    const auto& caps = engine.device().capabilities();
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
        jw.field_bool("is_active", rec.version == engine.device().active_calibration_version());
        jw.field_string("payload_format", rec.payload_format);
        jw.end_object();
    }
    jw.end_array();
    jw.end_object();
    return HttpResponse::json(200, "OK", jw.take());
}

[[nodiscard]] bool parse_optional_nullable_double(const JsonValue& body,
                                                  std::string_view key,
                                                  std::optional<double>& io_val,
                                                  HttpResponse& err_out) {
    const auto* field = body.find(key);
    if (!field) return true;
    if (field->is_null()) {
        io_val.reset();
        return true;
    }
    if (auto n = parse_json_finite_double(field)) {
        io_val = *n;
        return true;
    }
    err_out = HttpResponse::error_json(400, "Bad Request", "INVALID_ARGUMENT",
                                       std::string(key) + " must be a finite number or null");
    return false;
}

[[nodiscard]] HttpResponse handle_cal_vsa_measure_post(scpi::ScpiRouter& router,
                                                       const std::string& inst_id,
                                                       const JsonValue& body) {
    const auto sg_dbm = parse_json_finite_double(body.find("sg_power_dbm"));
    if (!sg_dbm) {
        return HttpResponse::error_json(400, "Bad Request", "MISSING_ARG",
                                        "Finite sg_power_dbm required");
    }
    auto snap = router.snapshot_inst(inst_id);
    if (!snap) return map_engine_error(snap.error());

    std::optional<double> ext_loss_db = snap->cal_vsa_loss_override_db;
    std::optional<double> gain_ov_db;
    HttpResponse err_resp;
    if (!parse_optional_nullable_double(body, "ext_loss_db", ext_loss_db, err_resp) ||
        !parse_optional_nullable_double(body, "gain_db", gain_ov_db, err_resp)) {
        return err_resp;
    }

    auto& engine = router.engine();
    auto rep = engine.calibrate_vsa_measure_with_config(snap->vsa_cfg, *sg_dbm, ext_loss_db,
                                                        gain_ov_db);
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

[[nodiscard]] HttpResponse handle_cal_vsg_cw_post(scpi::ScpiRouter& router,
                                                  const std::string& inst_id,
                                                  const JsonValue& body) {
    const auto* en = body.find("enable");
    if (!en || !en->as_bool()) {
        return HttpResponse::error_json(400, "Bad Request", "INVALID_ARGUMENT",
                                        "Boolean enable field required");
    }
    const bool on = *en->as_bool();
    double tone_offset_hz = 0.0;
    if (const auto* to = body.find("tone_offset_hz")) {
        auto n_hz = parse_json_finite_double(to);
        if (!n_hz) {
            return HttpResponse::error_json(400, "Bad Request", "INVALID_ARGUMENT",
                                            "tone_offset_hz must be a finite number");
        }
        tone_offset_hz = *n_hz;
    }
    std::optional<double> gain_ov_db;
    HttpResponse err_resp;
    if (!parse_optional_nullable_double(body, "gain_db", gain_ov_db, err_resp)) return err_resp;

    auto r = router.set_inst_cal_cw(inst_id, on, tone_offset_hz, gain_ov_db);
    if (!r) return map_engine_error(r.error());
    JsonWriter jw;
    jw.begin_object();
    jw.field_bool("ok", true);
    jw.field_bool("cw_active", on);
    jw.end_object();
    return HttpResponse::json(200, "OK", jw.take());
}

[[nodiscard]] HttpResponse handle_cal_vsg_measure_post(scpi::ScpiRouter& router,
                                                       const std::string& inst_id,
                                                       const JsonValue& body) {
    const auto sa_dbm = parse_json_finite_double(body.find("sa_measured_dbm"));
    if (!sa_dbm) {
        return HttpResponse::error_json(400, "Bad Request", "MISSING_ARG",
                                        "Finite sa_measured_dbm required");
    }
    auto snap = router.snapshot_inst(inst_id);
    if (!snap) return map_engine_error(snap.error());

    std::optional<double> ext_loss_db = snap->cal_vsg_loss_override_db;
    std::optional<double> gain_ov_db = snap->cal_vsg_cw_gain_override_db;
    HttpResponse err_resp;
    if (!parse_optional_nullable_double(body, "ext_loss_db", ext_loss_db, err_resp) ||
        !parse_optional_nullable_double(body, "gain_db", gain_ov_db, err_resp)) {
        return err_resp;
    }

    auto& engine = router.engine();
    auto rep = engine.calibrate_vsg_measure_with_config(snap->vsg_cfg, *sa_dbm, ext_loss_db,
                                                        gain_ov_db);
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

[[nodiscard]] HttpResponse handle_cal_freq_measure_post(scpi::ScpiRouter& router,
                                                        const std::string& inst_id,
                                                        const JsonValue& body) {
    double expected_offset_hz = 0.0;
    if (const auto* eo = body.find("expected_offset_hz")) {
        auto n_hz = parse_json_finite_double(eo);
        if (!n_hz) {
            return HttpResponse::error_json(400, "Bad Request", "INVALID_ARGUMENT",
                                            "expected_offset_hz must be a finite number");
        }
        expected_offset_hz = *n_hz;
    }
    auto snap = router.snapshot_inst(inst_id);
    if (!snap) return map_engine_error(snap.error());
    auto& engine = router.engine();
    auto rep = engine.calibrate_freq_ppm_measure_with_config(snap->vsa_cfg, expected_offset_hz);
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

[[nodiscard]] HttpResponse handle_cal_routes(scpi::ScpiRouter& router,
                                             const WebServerOptions& opts,
                                             const HttpRequest& req,
                                             const std::vector<std::string>& segs) {
    if (req.method == "GET" && segs.size() == 4 && segs[3] == "status") {
        return handle_cal_status_get(router);
    }
    if (req.method != "POST") {
        return HttpResponse::error_json(404, "Not Found", "NOT_FOUND",
                                        "Unknown calibration endpoint: " + req.path);
    }
    if (auto g = check_control_guard(opts, req)) return *g;
    HttpResponse perr;
    auto body = parse_body_or_error(req, perr);
    if (!body) return perr;

    std::string inst_id = "GLOBAL";
    if (const auto* v = body->find("inst_id")) {
        if (auto s = v->as_string(); s && !s->empty()) inst_id = to_upper(*s);
    }

    auto& engine = router.engine();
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
        return handle_cal_vsa_measure_post(router, inst_id, *body);
    }
    if (segs.size() == 5 && segs[3] == "vsg" && segs[4] == "cw") {
        return handle_cal_vsg_cw_post(router, inst_id, *body);
    }
    if (segs.size() == 5 && segs[3] == "vsg" && segs[4] == "measure") {
        return handle_cal_vsg_measure_post(router, inst_id, *body);
    }
    if (segs.size() == 5 && segs[3] == "freq" && segs[4] == "measure") {
        return handle_cal_freq_measure_post(router, inst_id, *body);
    }
    return HttpResponse::error_json(404, "Not Found", "NOT_FOUND",
                                    "Unknown calibration endpoint: " + req.path);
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
    if (segs[2] == "diagnostics") {
        return handle_diagnostics_routes(router, opts, req, segs);
    }
    return HttpResponse::error_json(404, "Not Found", "NOT_FOUND",
                                    "Unknown API endpoint: " + req.path);
}

} // namespace astrolabe::web::detail
