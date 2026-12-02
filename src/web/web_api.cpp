#include "web_api_common.hpp"

#include <astrolabe/dsp/fft.hpp>
#include <astrolabe/dsp/simd_ops.hpp>

#include <algorithm>

namespace astrolabe::web::detail {

namespace {

HttpResponse handle_info_route(scpi::ScpiRouter& router,
                               const WebServerOptions& opts,
                               std::uint16_t bound_web_port) {
    auto& engine = router.engine();
    const auto& caps = engine.device().capabilities();
    JsonWriter jw;
    jw.begin_object();
    jw.field_string("version", "1.0.0");
    jw.field_bool("token_required", !opts.control_token.empty());

    jw.key("capabilities");
    jw.begin_object();
    jw.field_string("backend_type", caps.backend_type);
    jw.field_string("model_name", caps.model_name);
    jw.field_string("serial", caps.serial);
    jw.field_uint("num_rx_channels", static_cast<std::uint64_t>(caps.num_rx_channels));
    jw.field_uint("num_tx_channels", static_cast<std::uint64_t>(caps.num_tx_channels));
    jw.field_double("min_freq_hz", caps.min_freq_hz);
    jw.field_double("max_freq_hz", caps.max_freq_hz);
    jw.field_double("max_instantaneous_bw_hz", caps.max_instantaneous_bw_hz);
    jw.field_double("usable_flat_bw_hz", caps.usable_flat_bw_hz);
    jw.field_double("max_sample_rate_hz", caps.max_sample_rate_hz);
    jw.field_bool("supports_mimo_coherent", caps.supports_mimo_coherent);
    jw.field_bool("supports_multi_dut", caps.supports_multi_dut);
    jw.field_bool("supports_hw_replay", caps.supports_hw_replay);
    jw.field_double("typical_evm_floor_db", caps.typical_evm_floor_db);
    jw.field_double("rx_min_ref_level_dbm", caps.rx_min_ref_level_dbm);
    jw.field_double("rx_max_ref_level_dbm", caps.rx_max_ref_level_dbm);
    jw.field_double("rx_max_peak_input_dbm", caps.rx_max_peak_input_dbm);
    jw.field_double("rx_noise_figure_db", caps.rx_noise_figure_db);
    jw.field_double("rx_instantaneous_dr_db", caps.rx_instantaneous_dr_db);
    jw.field_double("rx_min_gain_db", caps.rx_min_gain_db);
    jw.field_double("rx_max_gain_db", caps.rx_max_gain_db);
    jw.field_double("rx_zero_dbfs_gain_db", caps.rx_zero_dbfs_gain_db);
    jw.field_double("tx_min_gain_db", caps.tx_min_gain_db);
    jw.field_double("tx_max_gain_db", caps.tx_max_gain_db);
    jw.field_double("tx_zero_dbm_gain_db", caps.tx_zero_dbm_gain_db);
    jw.field_string("simd_backend", dsp::simd_backend_name());
    jw.field_string("fft_backend", dsp::default_fft_backend_name());
    jw.end_object();

    jw.key("endpoints");
    jw.begin_object();
    jw.field_string("bind_address", opts.bind_address);
    jw.field_uint("web_port", bound_web_port);
    jw.field_uint("scpi_tcp_port", opts.scpi_tcp_port);
    jw.field_uint("hislip_port", opts.hislip_port);
    jw.end_object();

    jw.key("standards");
    jw.begin_array();
    for (const auto& pfx : engine.standards().list_prefixes()) {
        auto mod = engine.standards().find_by_prefix(pfx);
        if (!mod) continue;
        jw.begin_object();
        jw.field_string("prefix", mod->scpi_prefix());
        jw.field_string("name", mod->name());
        jw.field_string("version", mod->version());
        const bool has_wg = mod->supports_waveform_generation();
        jw.field_bool("has_waveform_gen", has_wg);
        jw.field_bool("has_stitched_mask", mod->supports_stitched_mask());
        jw.field_bool("external_plugin", !has_wg);
        jw.end_object();
    }
    jw.end_array();

    jw.key("instances");
    jw.begin_array();
    for (const auto& ep : router.list_inst_endpoints()) {
        jw.begin_object();
        jw.field_string("inst_id", ep.inst_id);
        jw.field_uint("bound_port", ep.bound_port);
        jw.key("channels");
        jw.begin_array();
        for (std::size_t ch : ep.physical_channels) {
            jw.value_uint(static_cast<std::uint64_t>(ch));
        }
        jw.end_array();
        jw.key("physical_channels");
        jw.begin_array();
        for (std::size_t ch : ep.physical_channels) {
            jw.value_uint(static_cast<std::uint64_t>(ch));
        }
        jw.end_array();
        jw.end_object();
    }
    jw.end_array();

    jw.key("calibration");
    jw.begin_object();
    jw.field_uint("active_version", engine.device().active_calibration_version());
    jw.field_string("summary", engine.device().active_calibration_summary());
    jw.field_uint("staged_points",
                  static_cast<std::uint64_t>(engine.staged_calibration_point_count()));
    jw.field_string("active_fixture", engine.active_fixture());
    jw.end_object();

    jw.field_bool("any_tx_active", engine.device().is_tx_active());
    jw.key("logger");
    write_logger_stats(jw, AsyncLogger::global().stats());

    jw.end_object();
    return HttpResponse::json(200, "OK", jw.take());
}

HttpResponse handle_stations_routes(scpi::ScpiRouter& router,
                                    const WebServerOptions& opts,
                                    const HttpRequest& req,
                                    const std::vector<std::string>& segs) {
    auto& engine = router.engine();
    if (req.method == "GET" && segs.size() == 3) {
        const auto stations = engine.list_stations();
        const auto eps = router.list_inst_endpoints();
        JsonWriter jw;
        jw.begin_object();
        jw.key("stations");
        jw.begin_array();
        for (const auto& st : stations) {
            jw.begin_object();
            jw.field_string("name", st.name);
            jw.field_string("standard", st.standard_prefix);
            jw.field_double("center_freq_hz", st.center_freq_hz);
            jw.key("channels");
            jw.begin_array();
            for (std::size_t ch : st.channels) jw.value_uint(static_cast<std::uint64_t>(ch));
            jw.end_array();
            std::uint16_t bport = 0;
            for (const auto& ep : eps) {
                if (ep.inst_id == st.name) {
                    bport = ep.bound_port;
                    break;
                }
            }
            jw.field_uint("bound_port", bport);
            jw.field_bool("tx_active", engine.device().is_tx_active_on_channels(st.channels));
            if (auto res = router.last_result_for(st.name, st.standard_prefix)) {
                jw.field_bool("has_result", true);
                jw.field_bool("pass", res->pass);
                jw.field_uint("timestamp_ms", res->timestamp_ms);
                if (const auto* evm = res->find_metric("EVM_RMS_DB")) {
                    jw.field_string("headline_key", "EVM");
                    jw.field_double("headline_val", evm->value);
                    jw.field_string("headline_unit", evm->unit);
                } else if (const auto* devm = res->find_metric("DEVM_RMS_PCT")) {
                    jw.field_string("headline_key", "DEVM");
                    jw.field_double("headline_val", devm->value);
                    jw.field_string("headline_unit", devm->unit);
                } else if (const auto* pwr = res->find_metric("POWER_RMS")) {
                    jw.field_string("headline_key", "PWR");
                    jw.field_double("headline_val", pwr->value);
                    jw.field_string("headline_unit", pwr->unit);
                } else if (const auto* pavg = res->find_metric("POWER_AVG")) {
                    jw.field_string("headline_key", "PWR");
                    jw.field_double("headline_val", pavg->value);
                    jw.field_string("headline_unit", pavg->unit);
                }
            } else {
                jw.field_bool("has_result", false);
            }
            jw.end_object();
        }
        jw.end_array();
        jw.end_object();
        return HttpResponse::json(200, "OK", jw.take());
    }

    if (req.method == "POST" && segs.size() == 4 && segs[3] == "parallel-run") {
        if (auto g = check_control_guard(opts, req)) return *g;
        auto rep = router.run_parallel_stations_and_record();
        if (!rep) return map_engine_error(rep.error());
        JsonWriter jw;
        jw.begin_object();
        jw.field_bool("executed_in_parallel", rep->executed_in_parallel);
        jw.field_string("arbitration_note", rep->arbitration_note);
        jw.key("results");
        jw.begin_array();
        for (const auto& [st_name, res] : rep->station_results) {
            jw.begin_object();
            jw.field_string("station", st_name);
            jw.field_string("standard", res.standard);
            jw.field_bool("pass", res.pass);
            jw.key("metrics");
            jw.begin_array();
            for (const auto& m : res.metrics) {
                jw.begin_object();
                jw.field_string("name", m.name);
                jw.field_double("value", m.value);
                jw.field_string("unit", m.unit);
                jw.end_object();
            }
            jw.end_array();
            jw.end_object();
        }
        jw.end_array();
        jw.end_object();
        return HttpResponse::json(200, "OK", jw.take());
    }

    return HttpResponse::error_json(404, "Not Found", "NOT_FOUND",
                                    "Unknown stations API endpoint: " + req.path);
}

} // namespace

void write_vsa_config(JsonWriter& jw,
                      const VsaConfig& c,
                      double eff_loss_db,
                      double eff_rx_gain_db) {
    jw.begin_object();
    jw.field_double("center_freq_hz", c.center_freq_hz);
    jw.field_double("sample_rate_hz", c.sample_rate_hz);
    jw.field_double("bandwidth_hz", c.bandwidth_hz);
    jw.field_double("ref_level_dbm", c.ref_level_dbm);
    jw.field_double("capture_time_s", c.capture_time_s);
    jw.field_uint("capture_count", static_cast<std::uint64_t>(c.capture_count));
    jw.field_string("trigger_source", trigger_to_string(c.trigger_source));
    jw.field_double("trigger_level_dbm", c.trigger_level_dbm);
    jw.field_string("stitch_mode", c.stitch_mode == StitchMode::Auto ? "AUTO" : "OFF");
    jw.field_bool("mask_auto_gain", c.mask_auto_gain);
    jw.key("channels");
    jw.begin_array();
    for (std::size_t ch : c.channels) jw.value_uint(static_cast<std::uint64_t>(ch));
    jw.end_array();
    if (c.path_loss_override_db) {
        jw.field_double("path_loss_override_db", *c.path_loss_override_db);
    } else {
        jw.field_null("path_loss_override_db");
    }
    if (c.hw_gain_override_db) {
        jw.field_double("hw_gain_override_db", *c.hw_gain_override_db);
    } else {
        jw.field_null("hw_gain_override_db");
    }
    jw.field_double("effective_rx_gain_db", eff_rx_gain_db);
    jw.field_double("effective_loss_db", eff_loss_db);
    jw.end_object();
}

void write_vsg_config(JsonWriter& jw,
                      const VsgConfig& c,
                      double eff_loss_db,
                      double eff_tx_gain_db,
                      bool tx_active) {
    jw.begin_object();
    jw.field_double("center_freq_hz", c.center_freq_hz);
    jw.field_double("power_dbm", c.power_dbm);
    jw.field_uint("repeat_count", c.repeat_count);
    jw.field_bool("playing", tx_active);
    jw.field_bool("raw_uncalibrated", c.raw_uncalibrated);
    jw.key("channels");
    jw.begin_array();
    for (std::size_t ch : c.channels) jw.value_uint(static_cast<std::uint64_t>(ch));
    jw.end_array();
    if (c.path_loss_override_db) {
        jw.field_double("path_loss_override_db", *c.path_loss_override_db);
    } else {
        jw.field_null("path_loss_override_db");
    }
    if (c.hw_gain_override_db) {
        jw.field_double("hw_gain_override_db", *c.hw_gain_override_db);
    } else {
        jw.field_null("hw_gain_override_db");
    }
    jw.field_double("effective_tx_gain_db", eff_tx_gain_db);
    jw.field_double("effective_loss_db", eff_loss_db);
    jw.end_object();
}

namespace {

void write_trace_overlays_json(JsonWriter& jw, const MeasurementResult& res) {
    std::vector<SpectrumMaskSegment> valid_segs;
    valid_segs.reserve(res.spectrum.mask_segments.size());
    for (const auto& s : res.spectrum.mask_segments) {
        if (std::isfinite(s.start_freq_hz) && std::isfinite(s.stop_freq_hz) &&
            std::isfinite(s.start_limit_dbm) && std::isfinite(s.stop_limit_dbm)) {
            valid_segs.push_back(s);
        }
    }
    jw.field_bool("has_mask", !valid_segs.empty());
    jw.key("mask_segments");
    jw.begin_array();
    for (const auto& s : valid_segs) {
        jw.begin_object();
        jw.field_double("f0", s.start_freq_hz);
        jw.field_double("f1", s.stop_freq_hz);
        jw.field_double("l0", s.start_limit_dbm);
        jw.field_double("l1", s.stop_limit_dbm);
        jw.end_object();
    }
    jw.end_array();

    const auto& rbp = res.rb_profile;
    const bool has_rbp = rbp.total_rb > 0 && std::isfinite(rbp.scs_khz) && rbp.scs_khz > 0.0 &&
                         rbp.rb_power_dbc.size() == rbp.total_rb &&
                         rbp.rb_allocated.size() == rbp.total_rb;
    jw.field_bool("has_rb_profile", has_rbp);
    if (!has_rbp) return;

    jw.key("rb_profile");
    jw.begin_object();
    jw.field_uint("total_rb", static_cast<std::uint64_t>(rbp.total_rb));
    jw.field_uint("cc_split_rb", static_cast<std::uint64_t>(rbp.cc_split_rb));
    jw.field_double("scs_khz", rbp.scs_khz);
    jw.key("power_dbc");
    jw.begin_array();
    for (float v : rbp.rb_power_dbc) {
        jw.value_double(std::isfinite(v) ? static_cast<double>(v) : -85.0);
    }
    jw.end_array();
    jw.key("allocated");
    jw.begin_array();
    for (std::uint8_t a : rbp.rb_allocated) jw.value_uint(a != 0 ? 1u : 0u);
    jw.end_array();
    jw.end_object();
}

} // namespace

void write_measurement_json(JsonWriter& jw,
                            const MeasurementResult& res,
                            const std::string& std_key) {
    jw.begin_object();
    jw.field_string("standard_prefix", std_key);
    jw.field_string("standard", res.standard);
    jw.field_bool("pass", res.pass);
    jw.field_uint("calibration_version", res.calibration_version);
    jw.field_double("center_freq_hz", res.center_freq_hz);
    jw.field_double("applied_fixture_loss_db", res.applied_fixture_loss_db);
    jw.field_double("hw_gain_db", res.hw_gain_db);
    jw.field_uint("timestamp_ms", res.timestamp_ms);

    jw.key("metrics");
    jw.begin_array();
    for (const auto& m : res.metrics) {
        jw.begin_object();
        jw.field_string("name", m.name);
        jw.field_double("value", m.value);
        jw.field_string("unit", m.unit);
        jw.end_object();
    }
    jw.end_array();

    jw.key("traces");
    jw.begin_object();
    jw.field_bool("has_spectrum", !res.spectrum.power_dbm.empty());
    jw.field_uint("spectrum_bins", static_cast<std::uint64_t>(res.spectrum.power_dbm.size()));
    jw.field_uint("spectrum_segments", static_cast<std::uint64_t>(res.spectrum.stitched_segments));
    jw.field_double("spectrum_start_hz", res.spectrum.start_freq_hz);
    jw.field_double("spectrum_bin_spacing_hz", res.spectrum.bin_spacing_hz);
    jw.field_double("spectrum_rbw_hz", res.spectrum.rbw_hz);

    jw.field_bool("has_constellation", !res.constellation.empty());
    jw.field_uint("constellation_points", static_cast<std::uint64_t>(res.constellation.size()));

    jw.field_bool("has_timedomain", !res.time_domain.avg_dbm.empty());
    jw.field_uint("timedomain_buckets", static_cast<std::uint64_t>(res.time_domain.avg_dbm.size()));
    jw.field_uint("timedomain_total_samples",
                  static_cast<std::uint64_t>(res.time_domain.total_samples));
    jw.field_double("timedomain_duration_s", res.time_domain.duration_s);
    jw.field_bool("is_saturated", res.time_domain.is_saturated);
    write_trace_overlays_json(jw, res);
    jw.end_object();

    jw.end_object();
}

void write_logger_stats(JsonWriter& jw, const LoggerStats& st) {
    jw.begin_object();
    jw.field_bool("enabled", st.enabled);
    jw.field_string("level", AsyncLogger::level_to_string(st.level));
    jw.field_string("directory", st.directory);
    jw.field_string("active_file", st.active_file);
    jw.field_uint("written_count", st.written_count);
    jw.field_uint("dropped_count", st.dropped_count);
    jw.field_uint("rotation_count", st.rotation_count);
    jw.end_object();
}

HttpResponse handle_api_request(scpi::ScpiRouter& router,
                                const WebServerOptions& opts,
                                std::uint16_t bound_web_port,
                                const HttpRequest& req) {
    const auto segs = split_path_segments(req.path);
    if (segs.size() < 3 || segs[0] != "api" || segs[1] != "v1") {
        return HttpResponse::error_json(404, "Not Found", "NOT_FOUND",
                                        "Unknown API endpoint: " + req.path);
    }

    if (req.method == "GET" && segs.size() == 3 && segs[2] == "info") {
        return handle_info_route(router, opts, bound_web_port);
    }

    if (req.method == "POST" && segs.size() == 4 && segs[2] == "auth" && segs[3] == "verify") {
        if (!check_token(opts, req)) {
            return HttpResponse::error_json(403, "Forbidden", "INVALID_TOKEN",
                                            "Invalid control token");
        }
        JsonWriter jw;
        jw.begin_object();
        jw.field_bool("ok", true);
        jw.field_bool("token_required", !opts.control_token.empty());
        jw.end_object();
        return HttpResponse::json(200, "OK", jw.take());
    }

    if (req.method == "POST" && segs.size() == 4 && segs[2] == "rf" &&
        segs[3] == "emergency-stop") {
        const bool has_csrf_proof =
            req.header("x-astrolabe-control").has_value() ||
            (req.header("content-type").has_value() &&
             to_upper(*req.header("content-type")).find("APPLICATION/JSON") != std::string::npos);
        if (!has_csrf_proof) {
            return HttpResponse::error_json(
                403, "Forbidden", "CSRF_HEADER_REQUIRED",
                "Content-Type: application/json or X-Astrolabe-Control required");
        }
        if (!check_token(opts, req)) {
            return HttpResponse::error_json(403, "Forbidden", "INVALID_TOKEN",
                                            "Valid token required for emergency RF stop");
        }
        auto r = router.emergency_stop_all_rf();
        if (!r) return map_engine_error(r.error());
        JsonWriter jw;
        jw.begin_object();
        jw.field_bool("ok", true);
        jw.field_bool("any_tx_active", router.engine().device().is_tx_active());
        jw.end_object();
        return HttpResponse::json(200, "OK", jw.take());
    }

    if (segs[2] == "stations") {
        return handle_stations_routes(router, opts, req, segs);
    }

    if (segs[2] == "inst" && segs.size() >= 5) {
        return handle_inst_api_routes(router, opts, req, segs);
    }

    if (segs[2] == "cal" || segs[2] == "fixtures" || segs[2] == "diagnostics") {
        return handle_cal_fixture_diag_routes(router, opts, req, segs);
    }

    if (req.method == "POST" && segs.size() == 3 && segs[2] == "scpi") {
        HttpResponse perr;
        auto body = parse_body_or_error(req, perr);
        if (!body) return perr;
        const auto* cmd_v = body->find("command");
        if (!cmd_v || !cmd_v->as_string()) {
            return HttpResponse::error_json(400, "Bad Request", "MISSING_CMD",
                                            "command string required");
        }
        const std::string command = trim(*cmd_v->as_string());
        std::string inst_id = "GLOBAL";
        if (const auto* iv = body->find("inst_id")) {
            if (auto s = iv->as_string(); s && !s->empty()) inst_id = to_upper(*s);
        }
        if (!router.has_inst(inst_id)) {
            return HttpResponse::error_json(404, "Not Found", "UNKNOWN_INST",
                                            "Unknown INST context: " + inst_id);
        }

        const bool read_only = router.is_read_only_line(command);
        bool control_authorized = false;
        if (!read_only) {
            if (auto g = check_control_guard(opts, req)) return *g;
            control_authorized = true;
        } else {
            control_authorized = !check_control_guard(opts, req).has_value();
        }

        auto reply = control_authorized ? router.execute_line(command, inst_id)
                                        : router.execute_read_only_line(command, inst_id);
        JsonWriter jw;
        jw.begin_object();
        jw.field_bool("ok", true);
        jw.field_string("inst_id", inst_id);
        if (reply) {
            jw.field_string("response", *reply);
        } else {
            jw.field_null("response");
        }
        jw.end_object();
        return HttpResponse::json(200, "OK", jw.take());
    }

    return HttpResponse::error_json(404, "Not Found", "NOT_FOUND",
                                    "Unknown API endpoint: " + req.path);
}

} // namespace astrolabe::web::detail
