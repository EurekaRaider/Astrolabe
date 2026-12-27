#include "web_api_common.hpp"

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace astrolabe::web::detail {

namespace {

void write_capabilities_json(JsonWriter& jw, const HardwareCapabilities& caps) {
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
    jw.field_string("simd_backend", HostEngine::dsp_simd_arch_name());
    jw.field_string("fft_backend", HostEngine::dsp_fft_backend_name());
    jw.end_object();
}

void write_standards_and_instances_json(JsonWriter& jw, const scpi::ScpiRouter& router) {
    const auto& engine = router.engine();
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
        jw.field_bool("external_plugin", mod->is_external_plugin());
        jw.field_double("default_papr_db", mod->signal_characteristics(VsaConfig{}, {}).papr_db);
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
        for (std::size_t ch : ep.physical_channels) jw.value_uint(static_cast<std::uint64_t>(ch));
        jw.end_array();
        jw.key("physical_channels");
        jw.begin_array();
        for (std::size_t ch : ep.physical_channels) jw.value_uint(static_cast<std::uint64_t>(ch));
        jw.end_array();
        jw.end_object();
    }
    jw.end_array();
}

[[nodiscard]] HttpResponse handle_info_route(scpi::ScpiRouter& router,
                                             const WebServerOptions& opts,
                                             std::uint16_t bound_web_port) {
    const auto& engine = router.engine();
    JsonWriter jw;
    jw.begin_object();
    jw.field_string("version", "1.0.0");
    jw.field_bool("token_required", !opts.control_token.empty());

    write_capabilities_json(jw, engine.device().capabilities());

    jw.key("endpoints");
    jw.begin_object();
    jw.field_string("bind_address", opts.bind_address);
    jw.field_uint("web_port", bound_web_port);
    jw.field_uint("scpi_tcp_port", opts.scpi_tcp_port);
    jw.field_uint("hislip_port", opts.hislip_port);
    jw.end_object();

    write_standards_and_instances_json(jw, router);

    jw.key("calibration");
    jw.begin_object();
    jw.field_uint("active_version", engine.device().active_calibration_version());
    jw.field_string("summary", engine.device().active_calibration_summary());
    jw.field_uint("staged_points",
                  static_cast<std::uint64_t>(engine.staged_calibration_point_count()));
    jw.field_string("active_fixture", engine.active_fixture());
    jw.field_string("db_path", opts.cal_db_path);
    jw.end_object();

    jw.field_bool("any_tx_active", engine.device().is_tx_active());
    jw.key("logger");
    write_logger_stats(jw, AsyncLogger::global().stats());

    jw.end_object();
    return HttpResponse::json(200, "OK", jw.take());
}

void write_station_headline_fields(JsonWriter& jw, const MeasurementResult& res) {
    constexpr std::array<std::pair<std::string_view, std::string_view>, 6> kPriority{{
        {"EVM_RMS_DB", "EVM"},
        {"DEVM_RMS_PCT", "DEVM"},
        {"EVM_RMS_PCT", "EVM"},
        {"MASK_MARGIN", "MASK"},
        {"POWER_RMS", "PWR"},
        {"POWER_AVG", "PWR"},
    }};
    for (const auto& [metric_key, label] : kPriority) {
        if (const auto* m = res.find_metric(metric_key); m && std::isfinite(m->value)) {
            jw.field_string("headline_key", label);
            jw.field_double("headline_val", m->value);
            jw.field_string("headline_unit", m->unit);
            return;
        }
    }
    for (const auto& m : res.metrics) {
        if (std::isfinite(m.value)) {
            jw.field_string("headline_key", m.name);
            jw.field_double("headline_val", m.value);
            jw.field_string("headline_unit", m.unit);
            return;
        }
    }
}

[[nodiscard]] HttpResponse handle_stations_list_get(scpi::ScpiRouter& router) {
    const auto& engine = router.engine();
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

        std::uint16_t bound_port = 0;
        for (const auto& ep : eps) {
            if (ep.inst_id == st.name) {
                bound_port = ep.bound_port;
                break;
            }
        }
        jw.field_uint("bound_port", bound_port);
        jw.field_bool("tx_active", engine.device().is_tx_active_on_channels(st.channels));
        if (auto res = router.last_result_for(st.name, st.standard_prefix)) {
            jw.field_bool("has_result", true);
            jw.field_bool("pass", res->pass);
            jw.field_uint("timestamp_ms", res->timestamp_ms);
            write_station_headline_fields(jw, *res);
        } else {
            jw.field_bool("has_result", false);
        }
        jw.end_object();
    }
    jw.end_array();
    jw.end_object();
    return HttpResponse::json(200, "OK", jw.take());
}

[[nodiscard]] HttpResponse handle_stations_routes(scpi::ScpiRouter& router,
                                                  const WebServerOptions& opts,
                                                  const HttpRequest& req,
                                                  const std::vector<std::string>& segs) {
    if (req.method == "GET" && segs.size() == 3) {
        return handle_stations_list_get(router);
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

[[nodiscard]] bool is_json_content_type(std::string_view raw) noexcept {
    constexpr std::string_view kExpected = "application/json";
    const auto semi = raw.find(';');
    const std::string_view essence =
        trim_view(semi == std::string_view::npos ? raw : raw.substr(0, semi));
    if (essence.size() != kExpected.size()) return false;
    for (std::size_t i = 0; i < kExpected.size(); ++i) {
        if (ascii_to_lower(essence[i]) != kExpected[i]) return false;
    }
    return true;
}

[[nodiscard]] HttpResponse handle_emergency_stop_post(scpi::ScpiRouter& router,
                                                      const WebServerOptions& opts,
                                                      const HttpRequest& req) {
    const auto ct = req.header("content-type");
    const bool has_csrf_proof =
        req.header("x-astrolabe-control").has_value() ||
        (ct.has_value() && is_json_content_type(*ct));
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

[[nodiscard]] HttpResponse handle_scpi_post(scpi::ScpiRouter& router,
                                            const WebServerOptions& opts,
                                            const HttpRequest& req) {
    HttpResponse perr;
    auto body = parse_body_or_error(req, perr);
    if (!body) return perr;
    const auto* cmd_v = body->find("command");
    const auto raw_cmd_opt = cmd_v ? cmd_v->as_string() : std::nullopt;
    if (!raw_cmd_opt) {
        return HttpResponse::error_json(400, "Bad Request", "MISSING_CMD",
                                        "command string required");
    }
    const std::string& raw_cmd = *raw_cmd_opt;
    if (has_nul_byte(raw_cmd) || raw_cmd.find('\r') != std::string::npos ||
        raw_cmd.find('\n') != std::string::npos) {
        return HttpResponse::error_json(400, "Bad Request", "INVALID_ARGUMENT",
                                        "command must not contain NUL, CR, or LF");
    }
    const std::string command = trim(raw_cmd);
    std::string inst_id;
    if (!parse_optional_inst_id(*body, inst_id, perr)) return perr;
    if (!router.has_inst(inst_id)) {
        return HttpResponse::error_json(404, "Not Found", "UNKNOWN_INST",
                                        "Unknown INST context: " + inst_id);
    }

    const auto guard_err = check_control_guard(opts, req);
    std::optional<std::string> reply;
    if (!guard_err) {
        reply = router.execute_line(command, inst_id);
    } else {
        if (!router.is_read_only_line(command)) return *guard_err;
        reply = router.execute_read_only_line(command, inst_id);
    }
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

} // namespace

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
        return handle_emergency_stop_post(router, opts, req);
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
        return handle_scpi_post(router, opts, req);
    }
    return HttpResponse::error_json(404, "Not Found", "NOT_FOUND",
                                    "Unknown API endpoint: " + req.path);
}

} // namespace astrolabe::web::detail
