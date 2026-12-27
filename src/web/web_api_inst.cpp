#include "trace_encoder.hpp"
#include "web_api_common.hpp"

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace astrolabe::web::detail {

namespace {

[[nodiscard]] HttpResponse ok_json() {
    JsonWriter jw;
    jw.begin_object();
    jw.field_bool("ok", true);
    jw.end_object();
    return HttpResponse::json(200, "OK", jw.take());
}

[[nodiscard]] std::shared_ptr<const MeasurementResult> resolve_requested_measurement(
    scpi::ScpiRouter& router,
    const std::string& inst_id,
    const std::string& std_key,
    const HttpRequest& req,
    bool& has_history_query) {
    if (const auto hid = req.query_param("history_id")) {
        has_history_query = true;
        const auto id = parse_u64(*hid);
        if (!id) return nullptr;
        const std::string_view scope_inst =
            (inst_id == "ALL") ? std::string_view{} : std::string_view{inst_id};
        return router.history_result_by_id(*id, scope_inst);
    }
    has_history_query = false;
    if (std_key == "STITCHED") return nullptr;
    return router.last_result_for(inst_id, std_key);
}

[[nodiscard]] HttpResponse handle_spectrum_trace_bin(
    scpi::ScpiRouter& router,
    const std::string& inst_id,
    const std::string& std_key,
    const HttpRequest& req,
    const std::shared_ptr<const MeasurementResult>& res,
    bool has_history_query) {
    std::size_t max_bins = 2048;
    if (auto mb = req.query_param("max_bins")) {
        if (auto v = parse_size(*mb)) max_bins = *v;
    }
    std::optional<double> start_hz_ov;
    std::optional<double> stop_hz_ov;
    if (auto sh = req.query_param("start_hz")) {
        if (auto v = parse_double(*sh)) start_hz_ov = *v;
    }
    if (auto eh = req.query_param("stop_hz")) {
        if (auto v = parse_double(*eh)) stop_hz_ov = *v;
    }
    SpectrumTrace empty_trace;
    if (std_key == "STITCHED" && !has_history_query) {
        auto st = router.last_spectrum_for(inst_id);
        return HttpResponse::binary(
            encode_spectrum_binary(st ? *st : empty_trace, max_bins, start_hz_ov, stop_hz_ov));
    }
    return HttpResponse::binary(encode_spectrum_binary(res ? res->spectrum : empty_trace, max_bins,
                                                       start_hz_ov, stop_hz_ov));
}

[[nodiscard]] bool parse_optional_standard_key(const JsonValue& body,
                                               std::string_view default_std,
                                               std::string& std_out,
                                               HttpResponse& err_out) {
    std_out = std::string(default_std);
    const auto* s = body.find("standard");
    if (!s || s->is_null()) return true;
    const auto sv = s->as_string();
    if (!sv || trim(*sv).empty() || has_nul_byte(*sv)) {
        err_out = HttpResponse::error_json(400, "Bad Request", "INVALID_ARGUMENT",
                                           "standard must be a non-empty string");
        return false;
    }
    std_out = to_upper(trim(*sv));
    return true;
}

[[nodiscard]] HttpResponse unknown_inst_json(const std::string& inst_id) {
    return HttpResponse::error_json(404, "Not Found", "UNKNOWN_INST",
                                    "Unknown INST context: " + inst_id);
}

[[nodiscard]] HttpResponse handle_inst_trace_route(scpi::ScpiRouter& router,
                                                   const std::string& inst_id,
                                                   const HttpRequest& req,
                                                   const std::vector<std::string>& segs) {
    const std::string std_key = to_upper(url_decode_path(segs[5]));
    const std::string& kind = segs[6];

    bool has_history_query = false;
    const auto res =
        resolve_requested_measurement(router, inst_id, std_key, req, has_history_query);
    if (!(inst_id == "ALL" && has_history_query) && !router.has_inst(inst_id)) {
        return unknown_inst_json(inst_id);
    }

    if (kind == "spectrum.bin") {
        return handle_spectrum_trace_bin(router, inst_id, std_key, req, res, has_history_query);
    }
    if (kind == "timedomain.bin") {
        std::size_t max_buckets = 1024;
        if (auto mb = req.query_param("max_buckets")) {
            if (auto v = parse_size(*mb)) max_buckets = *v;
        }
        TimeDomainEnvelope empty_env;
        return HttpResponse::binary(
            encode_timedomain_binary(res ? res->time_domain : empty_env, max_buckets));
    }
    if (kind == "constellation.bin") {
        bool density = true;
        if (auto m = req.query_param("mode")) density = (to_upper(*m) != "SCATTER");
        std::size_t grid = 256;
        if (auto g = req.query_param("grid")) {
            if (auto v = parse_size(*g)) grid = *v;
        }
        std::size_t max_pts = 4096;
        if (auto mp = req.query_param("max_points")) {
            if (auto v = parse_size(*mp)) max_pts = *v;
        }
        std::span<const ComplexF> pts;
        if (res) pts = res->constellation;
        return HttpResponse::binary(encode_constellation_binary(pts, density, grid, max_pts));
    }
    return HttpResponse::error_json(404, "Not Found", "NOT_FOUND",
                                    "Unknown binary trace endpoint: " + req.path);
}

void write_inst_waveform_and_params_json(JsonWriter& jw, const scpi::InstStateSnapshot& snap) {
    jw.key("loaded_waveform");
    if (snap.has_loaded_waveform) {
        jw.begin_object();
        jw.field_string("standard", snap.loaded_waveform_standard);
        jw.field_string("description", snap.loaded_waveform_desc);
        jw.field_double("sample_rate_hz", snap.loaded_waveform_sample_rate_hz);
        jw.field_double("occupied_bw_hz", snap.loaded_waveform_bw_hz);
        jw.field_double("papr_db", snap.loaded_waveform_papr_db);
        jw.end_object();
    } else {
        jw.value_null();
    }

    jw.key("standard_params");
    jw.begin_object();
    for (const auto& [sk, pmap] : snap.standard_params) {
        jw.key(sk);
        jw.begin_object();
        for (const auto& [pk, pv] : pmap) jw.field_string(pk, pv);
        jw.end_object();
    }
    jw.end_object();

    jw.key("available_results");
    jw.begin_array();
    for (const auto& ar : snap.available_results) {
        jw.begin_object();
        jw.field_string("standard", ar.standard);
        jw.field_bool("pass", ar.pass);
        jw.field_uint("timestamp_ms", ar.timestamp_ms);
        jw.field_double("center_freq_hz", ar.center_freq_hz);
        jw.field_string("headline", ar.headline_metric);
        jw.end_object();
    }
    jw.end_array();
}

[[nodiscard]] HttpResponse handle_inst_state_get(scpi::ScpiRouter& router,
                                                 const std::string& inst_id) {
    auto snap = router.snapshot_inst(inst_id);
    if (!snap) return map_engine_error(snap.error());
    JsonWriter jw;
    jw.begin_object();
    jw.field_string("inst_id", snap->inst_id);
    jw.field_bool("is_global", snap->is_global);
    jw.field_uint("bound_port", snap->bound_port);
    jw.key("physical_channels");
    jw.begin_array();
    for (std::size_t ch : snap->physical_channels) jw.value_uint(static_cast<std::uint64_t>(ch));
    jw.end_array();
    jw.field_string("effective_fixture", snap->effective_fixture);
    jw.field_bool("cal_vsg_cw_active", snap->cal_vsg_cw_active);
    jw.field_bool("has_stitched_spectrum", snap->has_stitched_spectrum);

    const auto& dev = router.engine().device();
    const double eff_rx_gain_db = snap->vsa_cfg.hw_gain_override_db
                                      ? *snap->vsa_cfg.hw_gain_override_db
                                      : dev.nominal_rx_gain_db(snap->vsa_cfg.ref_level_dbm);
    const double eff_tx_gain_db =
        snap->vsg_cfg.hw_gain_override_db
            ? *snap->vsg_cfg.hw_gain_override_db
            : dev.nominal_tx_gain_db(snap->vsg_cfg.power_dbm + snap->effective_vsg_loss_db);
    jw.key("vsa");
    write_vsa_config(jw, snap->vsa_cfg, snap->effective_vsa_loss_db, eff_rx_gain_db);
    jw.key("vsg");
    write_vsg_config(jw, snap->vsg_cfg, snap->effective_vsg_loss_db, eff_tx_gain_db,
                     snap->tx_active);

    write_inst_waveform_and_params_json(jw, *snap);

    jw.key("error_queue");
    jw.begin_array();
    for (const auto& e : snap->error_queue) jw.value_string(e);
    jw.end_array();
    jw.end_object();
    return HttpResponse::json(200, "OK", jw.take());
}

[[nodiscard]] HttpResponse handle_inst_history_get(scpi::ScpiRouter& router,
                                                   const std::string& inst_id,
                                                   const HttpRequest& req) {
    if (inst_id != "ALL" && !router.has_inst(inst_id)) return unknown_inst_json(inst_id);
    std::size_t limit = 30;
    if (auto lq = req.query_param("limit")) {
        if (auto p = parse_size(*lq)) limit = std::clamp<std::size_t>(*p, 1, 64);
    }
    const std::string filter_inst = (inst_id == "ALL") ? "" : inst_id;
    const auto items = router.recent_history(filter_inst, limit);
    JsonWriter jw;
    jw.begin_object();
    jw.key("history");
    jw.begin_array();
    for (const auto& h : items) {
        jw.begin_object();
        jw.field_uint("id", h.id);
        jw.field_uint("timestamp_ms", h.timestamp_ms);
        jw.field_string("inst_id", h.inst_id);
        jw.field_string("standard", h.standard);
        jw.field_bool("pass", h.pass);
        jw.field_double("center_freq_hz", h.center_freq_hz);
        jw.field_string("headline", h.headline_metric);
        jw.end_object();
    }
    jw.end_array();
    jw.end_object();
    return HttpResponse::json(200, "OK", jw.take());
}

[[nodiscard]] HttpResponse handle_inst_results_get(scpi::ScpiRouter& router,
                                                   const std::string& inst_id,
                                                   const HttpRequest& req,
                                                   const std::string& raw_std) {
    const std::string std_key = to_upper(url_decode_path(raw_std));
    bool has_history_query = false;
    const auto res =
        resolve_requested_measurement(router, inst_id, std_key, req, has_history_query);
    if (!(inst_id == "ALL" && has_history_query) && !router.has_inst(inst_id)) {
        return unknown_inst_json(inst_id);
    }

    JsonWriter jw;
    jw.begin_object();
    if (!res) {
        jw.field_bool("has_result", false);
        jw.field_string("standard_prefix", std_key);
    } else {
        jw.field_bool("has_result", true);
        jw.key("result");
        write_measurement_json(jw, *res, std_key);
    }
    jw.end_object();
    return HttpResponse::json(200, "OK", jw.take());
}

[[nodiscard]] bool parse_span_and_rbw_hz(const JsonValue& body,
                                         double& span_hz,
                                         double& rbw_hz,
                                         HttpResponse& err_out) {
    if (const auto* sp = body.find("span_hz")) {
        auto v = parse_json_finite_double(sp);
        if (!v || *v <= 0.0) {
            err_out = HttpResponse::error_json(400, "Bad Request", "INVALID_ARGUMENT",
                                               "span_hz must be a positive finite number");
            return false;
        }
        span_hz = *v;
    }
    if (const auto* rb = body.find("rbw_hz")) {
        auto v = parse_json_finite_double(rb);
        if (!v || *v <= 0.0) {
            err_out = HttpResponse::error_json(400, "Bad Request", "INVALID_ARGUMENT",
                                               "rbw_hz must be a positive finite number");
            return false;
        }
        rbw_hz = *v;
    }
    return true;
}

[[nodiscard]] HttpResponse handle_inst_vsg_action(scpi::ScpiRouter& router,
                                                  const std::string& inst_id,
                                                  const std::string& action,
                                                  const JsonValue& body) {
    if (action == "play") {
        std::string std_key;
        ParameterMap params;
        HttpResponse arg_err;
        if (!parse_optional_standard_key(body, "", std_key, arg_err) ||
            !parse_optional_param_map(body, params, arg_err)) {
            return arg_err;
        }
        auto r = router.start_inst_vsg(inst_id, std_key, params);
        if (!r) return map_engine_error(r.error());
        JsonWriter jw;
        jw.begin_object();
        jw.field_bool("ok", true);
        jw.field_bool("playing", true);
        jw.end_object();
        return HttpResponse::json(200, "OK", jw.take());
    }
    if (action == "stop") {
        auto r = router.stop_inst_vsg(inst_id);
        if (!r) return map_engine_error(r.error());
        JsonWriter jw;
        jw.begin_object();
        jw.field_bool("ok", true);
        jw.field_bool("playing", false);
        jw.end_object();
        return HttpResponse::json(200, "OK", jw.take());
    }
    if (action == "load") {
        const auto* p = body.find("path");
        if (!p || !p->as_string() || p->as_string()->empty() || has_nul_byte(*p->as_string())) {
            return HttpResponse::error_json(400, "Bad Request", "MISSING_PATH",
                                            "Valid SigMF waveform path required");
        }
        auto r = router.load_inst_waveform(inst_id, *p->as_string());
        return r ? ok_json() : map_engine_error(r.error());
    }
    return HttpResponse::error_json(404, "Not Found", "NOT_FOUND",
                                    "Unknown VSG action: " + action);
}

[[nodiscard]] HttpResponse json_measurement_ok(const MeasurementResult& res,
                                               const std::string& std_key) {
    JsonWriter jw;
    jw.begin_object();
    jw.field_bool("ok", true);
    jw.key("result");
    write_measurement_json(jw, res, std_key);
    jw.end_object();
    return HttpResponse::json(200, "OK", jw.take());
}

[[nodiscard]] HttpResponse handle_inst_measure_or_stitch_post(scpi::ScpiRouter& router,
                                                              const std::string& inst_id,
                                                              const std::string& sub,
                                                              const JsonValue& body) {
    if (sub == "measure") {
        std::string std_key;
        ParameterMap params;
        HttpResponse arg_err;
        if (!parse_optional_standard_key(body, "GPRF", std_key, arg_err) ||
            !parse_optional_param_map(body, params, arg_err)) {
            return arg_err;
        }
        auto res = router.initiate_inst_measurement(inst_id, std_key, params);
        return res ? json_measurement_ok(*res, std_key) : map_engine_error(res.error());
    }
    if (sub == "mask-stitch") {
        std::string std_key;
        ParameterMap params;
        HttpResponse arg_err;
        double span_hz = 80e6;
        double rbw_hz = 100e3;
        if (!parse_optional_standard_key(body, "WIFI", std_key, arg_err) ||
            !parse_optional_param_map(body, params, arg_err) ||
            !parse_span_and_rbw_hz(body, span_hz, rbw_hz, arg_err)) {
            return arg_err;
        }
        auto res = router.run_inst_stitched_mask(inst_id, std_key, span_hz, rbw_hz, params);
        return res ? json_measurement_ok(*res, std_key) : map_engine_error(res.error());
    }
    double span_hz = 80e6;
    double rbw_hz = 100e3;
    HttpResponse arg_err;
    if (!parse_span_and_rbw_hz(body, span_hz, rbw_hz, arg_err)) return arg_err;
    auto spec = router.capture_inst_stitched_spectrum(inst_id, span_hz, rbw_hz);
    if (!spec) return map_engine_error(spec.error());
    JsonWriter jw;
    jw.begin_object();
    jw.field_bool("ok", true);
    jw.field_uint("segments", static_cast<std::uint64_t>(spec->stitched_segments));
    jw.field_uint("bins", static_cast<std::uint64_t>(spec->power_dbm.size()));
    jw.field_double("start_freq_hz", spec->start_freq_hz);
    jw.field_double("bin_spacing_hz", spec->bin_spacing_hz);
    jw.end_object();
    return HttpResponse::json(200, "OK", jw.take());
}

[[nodiscard]] HttpResponse handle_inst_standard_params_write(scpi::ScpiRouter& router,
                                                           const std::string& inst_id,
                                                           const JsonValue& body,
                                                           bool replace_all) {
    if (const auto* s = body.find("standard"); !s || s->is_null()) {
        return HttpResponse::error_json(400, "Bad Request", "INVALID_ARGUMENT",
                                        "standard must be a non-empty string");
    }
    std::string std_key;
    ParameterMap params;
    HttpResponse arg_err;
    if (!parse_optional_standard_key(body, "", std_key, arg_err) ||
        !parse_optional_param_map(body, params, arg_err)) {
        return arg_err;
    }
    auto r = router.set_inst_standard_params(inst_id, std_key, params, replace_all);
    return r ? ok_json() : map_engine_error(r.error());
}

[[nodiscard]] HttpResponse handle_inst_fixture_post(scpi::ScpiRouter& router,
                                                    const std::string& inst_id,
                                                    const JsonValue& body) {
    const auto* f = body.find("fixture_id");
    if (!f || !f->as_string()) {
        return HttpResponse::error_json(400, "Bad Request", "MISSING_FIXTURE",
                                        "Missing fixture_id");
    }
    const auto canon_fix = validate_fixture_id(*f->as_string());
    if (!canon_fix) {
        return HttpResponse::error_json(
            400, "Bad Request", "INVALID_ARGUMENT",
            "Invalid fixture_id: use 1..64 chars from [A-Za-z0-9_.-]");
    }
    auto r = router.set_inst_fixture(inst_id, *canon_fix);
    return r ? ok_json() : map_engine_error(r.error());
}

} // namespace

HttpResponse handle_inst_api_routes(scpi::ScpiRouter& router,
                                    const WebServerOptions& opts,
                                    const HttpRequest& req,
                                    const std::vector<std::string>& segs) {
    const std::string inst_id = to_upper(url_decode_path(segs[3]));
    const std::string& sub = segs[4];
    if (req.method == "GET") {
        if (segs.size() == 5 && sub == "state") return handle_inst_state_get(router, inst_id);
        if (segs.size() == 5 && sub == "history") return handle_inst_history_get(router, inst_id, req);
        if (segs.size() == 6 && sub == "results") return handle_inst_results_get(router, inst_id, req, segs[5]);
        if (segs.size() == 7 && sub == "trace") return handle_inst_trace_route(router, inst_id, req, segs);
    }
    if (auto g = check_control_guard(opts, req)) return *g;
    HttpResponse perr;
    auto body = parse_body_or_error(req, perr);
    if (!body) return perr;

    if (req.method == "PATCH" && segs.size() == 5 && sub == "vsa") return handle_inst_vsa_patch(router, inst_id, *body);
    if (req.method == "PATCH" && segs.size() == 5 && sub == "vsg") return handle_inst_vsg_patch(router, inst_id, *body);
    if ((req.method == "PUT" || req.method == "PATCH") && segs.size() == 5 && sub == "standard-params") {
        return handle_inst_standard_params_write(router, inst_id, *body, req.method == "PUT");
    }
    if (req.method == "POST" && segs.size() == 5 &&
        (sub == "measure" || sub == "mask-stitch" || sub == "spectrum-stitch")) {
        return handle_inst_measure_or_stitch_post(router, inst_id, sub, *body);
    }
    if (req.method == "POST" && segs.size() == 6 && sub == "vsg") return handle_inst_vsg_action(router, inst_id, segs[5], *body);
    if (req.method == "POST" && segs.size() == 5 && sub == "fixture") return handle_inst_fixture_post(router, inst_id, *body);
    if (req.method == "POST" && segs.size() == 5 && sub == "reset") {
        auto r = router.reset_inst(inst_id);
        return r ? ok_json() : map_engine_error(r.error());
    }
    if (req.method == "POST" && segs.size() == 6 && sub == "errors" && segs[5] == "clear") {
        auto r = router.clear_inst_errors(inst_id);
        return r ? ok_json() : map_engine_error(r.error());
    }
    return HttpResponse::error_json(404, "Not Found", "NOT_FOUND", "Unknown INST endpoint: " + req.path);
}

} // namespace astrolabe::web::detail
