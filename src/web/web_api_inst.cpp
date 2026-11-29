#include "trace_encoder.hpp"
#include "web_api_common.hpp"

#include <algorithm>

namespace astrolabe::web::detail {

namespace {

HttpResponse handle_inst_trace_route(scpi::ScpiRouter& router,
                                     const std::string& inst_id,
                                     const HttpRequest& req,
                                     const std::vector<std::string>& segs) {
    const std::string std_key = to_upper(url_decode_path(segs[5]));
    const std::string& kind = segs[6];

    std::shared_ptr<const MeasurementResult> res;
    if (auto hid = req.query_param("history_id")) {
        if (auto id = parse_u64(*hid)) {
            res = router.history_result_by_id(*id);
        }
    }
    if (!res && std_key != "STITCHED") {
        res = router.last_result_for(inst_id, std_key);
    }

    if (kind == "spectrum.bin") {
        std::size_t max_bins = 2048;
        if (auto mb = req.query_param("max_bins")) {
            if (auto v = parse_size(*mb)) max_bins = *v;
        }
        std::optional<double> start_ov;
        std::optional<double> stop_ov;
        if (auto sh = req.query_param("start_hz")) {
            if (auto v = parse_double(*sh)) start_ov = *v;
        }
        if (auto eh = req.query_param("stop_hz")) {
            if (auto v = parse_double(*eh)) stop_ov = *v;
        }
        SpectrumTrace empty_trace;
        if (std_key == "STITCHED") {
            auto st = router.last_spectrum_for(inst_id);
            return HttpResponse::binary(
                encode_spectrum_binary(st ? *st : empty_trace, max_bins, start_ov, stop_ov));
        }
        return HttpResponse::binary(
            encode_spectrum_binary(res ? res->spectrum : empty_trace, max_bins, start_ov, stop_ov));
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
        if (auto m = req.query_param("mode")) {
            density = (to_upper(*m) != "SCATTER");
        }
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


} // namespace

HttpResponse handle_inst_api_routes(scpi::ScpiRouter& router,
                                    const WebServerOptions& opts,
                                    const HttpRequest& req,
                                    const std::vector<std::string>& segs) {
    const std::string inst_id = to_upper(url_decode_path(segs[3]));
    const std::string& sub = segs[4];

    if (req.method == "GET" && segs.size() == 5 && sub == "state") {
        auto snap = router.snapshot_inst(inst_id);
        if (!snap) return map_engine_error(snap.error());
        JsonWriter jw;
        jw.begin_object();
        jw.field_string("inst_id", snap->inst_id);
        jw.field_bool("is_global", snap->is_global);
        jw.field_uint("bound_port", snap->bound_port);
        jw.key("physical_channels");
        jw.begin_array();
        for (std::size_t ch : snap->physical_channels) {
            jw.value_uint(static_cast<std::uint64_t>(ch));
        }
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

        jw.key("loaded_waveform");
        if (snap->has_loaded_waveform) {
            jw.begin_object();
            jw.field_string("standard", snap->loaded_waveform_standard);
            jw.field_string("description", snap->loaded_waveform_desc);
            jw.field_double("sample_rate_hz", snap->loaded_waveform_sample_rate_hz);
            jw.field_double("occupied_bw_hz", snap->loaded_waveform_bw_hz);
            jw.field_double("papr_db", snap->loaded_waveform_papr_db);
            jw.end_object();
        } else {
            jw.value_null();
        }

        jw.key("standard_params");
        jw.begin_object();
        for (const auto& [sk, pmap] : snap->standard_params) {
            jw.key(sk);
            jw.begin_object();
            for (const auto& [pk, pv] : pmap) jw.field_string(pk, pv);
            jw.end_object();
        }
        jw.end_object();

        jw.key("available_results");
        jw.begin_array();
        for (const auto& ar : snap->available_results) {
            jw.begin_object();
            jw.field_string("standard", ar.standard);
            jw.field_bool("pass", ar.pass);
            jw.field_uint("timestamp_ms", ar.timestamp_ms);
            jw.field_double("center_freq_hz", ar.center_freq_hz);
            jw.field_string("headline", ar.headline_metric);
            jw.end_object();
        }
        jw.end_array();

        jw.key("error_queue");
        jw.begin_array();
        for (const auto& e : snap->error_queue) jw.value_string(e);
        jw.end_array();

        jw.end_object();
        return HttpResponse::json(200, "OK", jw.take());
    }

    if (req.method == "GET" && segs.size() == 5 && sub == "history") {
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

    if (req.method == "GET" && segs.size() == 6 && sub == "results") {
        const std::string std_key = to_upper(url_decode_path(segs[5]));
        std::shared_ptr<const MeasurementResult> res;
        if (auto hid = req.query_param("history_id")) {
            if (auto id = parse_u64(*hid)) res = router.history_result_by_id(*id);
        }
        if (!res) res = router.last_result_for(inst_id, std_key);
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

    if (req.method == "GET" && segs.size() == 7 && sub == "trace") {
        return handle_inst_trace_route(router, inst_id, req, segs);
    }

    if (auto g = check_control_guard(opts, req)) return *g;
    HttpResponse perr;
    auto body = parse_body_or_error(req, perr);
    if (!body) return perr;

    if (req.method == "PATCH" && segs.size() == 5 && sub == "vsa") {
        return handle_inst_vsa_patch(router, inst_id, *body);
    }
    if (req.method == "PATCH" && segs.size() == 5 && sub == "vsg") {
        return handle_inst_vsg_patch(router, inst_id, *body);
    }
    if ((req.method == "PUT" || req.method == "PATCH") && segs.size() == 5 &&
        sub == "standard-params") {
        std::string std_key = "WIFI";
        if (const auto* s = body->find("standard")) {
            if (auto sv = s->as_string(); sv && !sv->empty()) std_key = to_upper(*sv);
        }
        const ParameterMap params = extract_param_map(body->find("params"));
        const bool replace = (req.method == "PUT");
        auto r = router.set_inst_standard_params(inst_id, std_key, params, replace);
        if (!r) return map_engine_error(r.error());
        JsonWriter jw;
        jw.begin_object();
        jw.field_bool("ok", true);
        jw.end_object();
        return HttpResponse::json(200, "OK", jw.take());
    }
    if (req.method == "POST" && segs.size() == 5 && sub == "measure") {
        std::string std_key = "GPRF";
        if (const auto* s = body->find("standard")) {
            if (auto sv = s->as_string(); sv && !sv->empty()) std_key = to_upper(*sv);
        }
        const ParameterMap params = extract_param_map(body->find("params"));
        auto res = router.initiate_inst_measurement(inst_id, std_key, params);
        if (!res) return map_engine_error(res.error());
        JsonWriter jw;
        jw.begin_object();
        jw.field_bool("ok", true);
        jw.key("result");
        write_measurement_json(jw, *res, std_key);
        jw.end_object();
        return HttpResponse::json(200, "OK", jw.take());
    }
    if (req.method == "POST" && segs.size() == 5 && sub == "mask-stitch") {
        std::string std_key = "WIFI";
        if (const auto* s = body->find("standard")) {
            if (auto sv = s->as_string(); sv && !sv->empty()) std_key = to_upper(*sv);
        }
        double span_hz = 80e6;
        double rbw_hz = 100e3;
        if (const auto* sp = body->find("span_hz")) {
            auto v = parse_json_finite_double(sp);
            if (!v || *v <= 0.0) {
                return HttpResponse::error_json(400, "Bad Request", "INVALID_ARGUMENT",
                                                "span_hz must be a positive finite number");
            }
            span_hz = *v;
        }
        if (const auto* rb = body->find("rbw_hz")) {
            auto v = parse_json_finite_double(rb);
            if (!v || *v <= 0.0) {
                return HttpResponse::error_json(400, "Bad Request", "INVALID_ARGUMENT",
                                                "rbw_hz must be a positive finite number");
            }
            rbw_hz = *v;
        }
        const ParameterMap params = extract_param_map(body->find("params"));
        auto res = router.run_inst_stitched_mask(inst_id, std_key, span_hz, rbw_hz, params);
        if (!res) return map_engine_error(res.error());
        JsonWriter jw;
        jw.begin_object();
        jw.field_bool("ok", true);
        jw.key("result");
        write_measurement_json(jw, *res, std_key);
        jw.end_object();
        return HttpResponse::json(200, "OK", jw.take());
    }
    if (req.method == "POST" && segs.size() == 5 && sub == "spectrum-stitch") {
        double span_hz = 80e6;
        double rbw_hz = 100e3;
        if (const auto* sp = body->find("span_hz")) {
            auto v = parse_json_finite_double(sp);
            if (!v || *v <= 0.0) {
                return HttpResponse::error_json(400, "Bad Request", "INVALID_ARGUMENT",
                                                "span_hz must be a positive finite number");
            }
            span_hz = *v;
        }
        if (const auto* rb = body->find("rbw_hz")) {
            auto v = parse_json_finite_double(rb);
            if (!v || *v <= 0.0) {
                return HttpResponse::error_json(400, "Bad Request", "INVALID_ARGUMENT",
                                                "rbw_hz must be a positive finite number");
            }
            rbw_hz = *v;
        }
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
    if (req.method == "POST" && segs.size() == 6 && sub == "vsg") {
        if (segs[5] == "play") {
            std::string std_key;
            if (const auto* s = body->find("standard")) {
                if (auto sv = s->as_string()) std_key = *sv;
            }
            const ParameterMap params = extract_param_map(body->find("params"));
            auto r = router.start_inst_vsg(inst_id, std_key, params);
            if (!r) return map_engine_error(r.error());
            JsonWriter jw;
            jw.begin_object();
            jw.field_bool("ok", true);
            jw.field_bool("playing", true);
            jw.end_object();
            return HttpResponse::json(200, "OK", jw.take());
        }
        if (segs[5] == "stop") {
            auto r = router.stop_inst_vsg(inst_id);
            if (!r) return map_engine_error(r.error());
            JsonWriter jw;
            jw.begin_object();
            jw.field_bool("ok", true);
            jw.field_bool("playing", false);
            jw.end_object();
            return HttpResponse::json(200, "OK", jw.take());
        }
        if (segs[5] == "load") {
            const auto* p = body->find("path");
            if (!p || !p->as_string() || p->as_string()->empty() ||
                has_nul_byte(*p->as_string())) {
                return HttpResponse::error_json(400, "Bad Request", "MISSING_PATH",
                                                "Valid SigMF waveform path required");
            }
            auto r = router.load_inst_waveform(inst_id, *p->as_string());
            if (!r) return map_engine_error(r.error());
            JsonWriter jw;
            jw.begin_object();
            jw.field_bool("ok", true);
            jw.end_object();
            return HttpResponse::json(200, "OK", jw.take());
        }
    }
    if (req.method == "POST" && segs.size() == 5 && sub == "fixture") {
        const auto* f = body->find("fixture_id");
        if (!f || !f->as_string()) {
            return HttpResponse::error_json(400, "Bad Request", "MISSING_FIXTURE",
                                            "Missing fixture_id");
        }
        auto r = router.set_inst_fixture(inst_id, *f->as_string());
        if (!r) return map_engine_error(r.error());
        JsonWriter jw;
        jw.begin_object();
        jw.field_bool("ok", true);
        jw.end_object();
        return HttpResponse::json(200, "OK", jw.take());
    }
    if (req.method == "POST" && segs.size() == 5 && sub == "reset") {
        auto r = router.reset_inst(inst_id);
        if (!r) return map_engine_error(r.error());
        JsonWriter jw;
        jw.begin_object();
        jw.field_bool("ok", true);
        jw.end_object();
        return HttpResponse::json(200, "OK", jw.take());
    }
    if (req.method == "POST" && segs.size() == 6 && sub == "errors" && segs[5] == "clear") {
        auto r = router.clear_inst_errors(inst_id);
        if (!r) return map_engine_error(r.error());
        JsonWriter jw;
        jw.begin_object();
        jw.field_bool("ok", true);
        jw.end_object();
        return HttpResponse::json(200, "OK", jw.take());
    }

    return HttpResponse::error_json(404, "Not Found", "NOT_FOUND",
                                    "Unknown INST endpoint: " + req.path);
}

} // namespace astrolabe::web::detail
