#pragma once

#include "json_codec.hpp"
#include "web_internal.hpp"

#include <astrolabe/core/async_logger.hpp>
#include <astrolabe/core/string_utils.hpp>

#include <cmath>
#include <cstdint>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace astrolabe::web::detail {

[[nodiscard]] inline bool has_nul_byte(std::string_view s) noexcept {
    return s.find('\0') != std::string_view::npos;
}

[[nodiscard]] inline bool has_ascii_ctl(std::string_view s) noexcept {
    for (char c : s) {
        const auto u = static_cast<unsigned char>(c);
        if (u < 0x20u || u == 0x7Fu) return true;
    }
    return false;
}

// Requires a non-empty trimmed fixture token (<= 64 chars) restricted to [A-Za-z0-9_.-].
[[nodiscard]] inline std::optional<std::string> validate_fixture_id(std::string_view raw) {
    if (has_ascii_ctl(raw)) return std::nullopt;
    const std::string_view trimmed = trim_view(raw);
    if (trimmed.empty() || trimmed.size() > 64) return std::nullopt;
    for (char c : trimmed) {
        const auto u = static_cast<unsigned char>(c);
        const bool ok = (u >= 'A' && u <= 'Z') || (u >= 'a' && u <= 'z') ||
                        (u >= '0' && u <= '9') || u == '_' || u == '.' || u == '-';
        if (!ok) return std::nullopt;
    }
    return to_upper(trimmed);
}

[[nodiscard]] inline bool parse_optional_inst_id(const JsonValue& body,
                                                 std::string& inst_out,
                                                 HttpResponse& err_out) {
    inst_out = "GLOBAL";
    const auto* iv = body.find("inst_id");
    if (!iv || iv->is_null()) return true;
    const auto s = iv->as_string();
    if (!s || has_ascii_ctl(*s) || trim_view(*s).empty()) {
        err_out = HttpResponse::error_json(400, "Bad Request", "INVALID_ARGUMENT",
                                           "inst_id must be a non-empty string");
        return false;
    }
    inst_out = to_upper(trim_view(*s));
    return true;
}

[[nodiscard]] inline std::optional<double> parse_json_finite_double(const JsonValue* v) noexcept {
    if (!v) return std::nullopt;
    const auto n = v->as_number();
    if (!n || !std::isfinite(*n)) return std::nullopt;
    return *n;
}

// Parse a JSON number strictly as an exact unsigned integer within [min_val, max_val].
// Caps upper bound at IEEE-754 exact integer range (2^53) to prevent float-to-uint64 UB.
[[nodiscard]] inline std::optional<std::uint64_t> parse_json_u64_bounded(
    const JsonValue* v,
    std::uint64_t min_val,
    std::uint64_t max_val) noexcept {
    if (!v) return std::nullopt;
    const auto n = v->as_number();
    constexpr double kMaxExactDoubleInt = 9007199254740992.0; // 2^53
    if (!n || !std::isfinite(*n) || *n < 0.0 || *n > kMaxExactDoubleInt || std::floor(*n) != *n) {
        return std::nullopt;
    }
    const auto u = static_cast<std::uint64_t>(*n);
    if (u < min_val || u > max_val) return std::nullopt;
    return u;
}

[[nodiscard]] inline std::string trigger_to_string(TriggerSource t) {
    switch (t) {
        case TriggerSource::Immediate: return "IMMEDIATE";
        case TriggerSource::RfBurst: return "RF_BURST";
        case TriggerSource::External: return "EXTERNAL";
    }
    return "IMMEDIATE";
}

[[nodiscard]] inline std::optional<TriggerSource> parse_trigger(std::string_view s) {
    const std::string u = to_upper(trim(s));
    if (u == "IMMEDIATE" || u == "IMM") return TriggerSource::Immediate;
    if (u == "RF_BURST" || u == "RFBURST" || u == "BURST") return TriggerSource::RfBurst;
    if (u == "EXTERNAL" || u == "EXT") return TriggerSource::External;
    return std::nullopt;
}

[[nodiscard]] inline bool check_token(const WebServerOptions& opts, const HttpRequest& req) {
    if (opts.control_token.empty()) {
        return true;
    }
    const auto tok = req.header("x-astrolabe-token");
    if (!tok) return false;
    return constant_time_equals(*tok, opts.control_token);
}

[[nodiscard]] inline std::optional<HttpResponse> check_control_guard(const WebServerOptions& opts,
                                                                     const HttpRequest& req) {
    const auto ctl = req.header("x-astrolabe-control");
    if (!ctl || to_upper(trim(*ctl)) != "UNLOCK") {
        return HttpResponse::error_json(
            403, "Forbidden", "CONTROL_LOCKED",
            "Read-only monitor mode is active. Unlock Engineering Control to perform writes.");
    }
    if (!check_token(opts, req)) {
        return HttpResponse::error_json(
            403, "Forbidden", "INVALID_TOKEN",
            "Invalid or missing X-Astrolabe-Token for control operation.");
    }
    return std::nullopt;
}

[[nodiscard]] inline ParameterMap extract_param_map(const JsonValue* obj_val) {
    ParameterMap out;
    if (!obj_val || !obj_val->is_object()) return out;
    for (const auto& [k, v] : *obj_val->as_object()) {
        if (auto s = v.as_string()) {
            out[k] = *s;
        } else if (auto n = v.as_number()) {
            if (!std::isfinite(*n)) continue;
            if (std::floor(*n) == *n && std::abs(*n) < 1e15) {
                out[k] = std::to_string(static_cast<std::int64_t>(*n));
            } else {
                JsonWriter jw;
                jw.value_double(*n);
                out[k] = jw.take();
            }
        } else if (auto b = v.as_bool()) {
            out[k] = *b ? "1" : "0";
        }
    }
    return out;
}

[[nodiscard]] inline bool parse_optional_param_map(const JsonValue& body,
                                                   ParameterMap& out,
                                                   HttpResponse& err_out) {
    out.clear();
    const auto* pv = body.find("params");
    if (!pv || pv->is_null()) return true;
    if (!pv->is_object()) {
        err_out = HttpResponse::error_json(400, "Bad Request", "INVALID_ARGUMENT",
                                           "params must be a JSON object");
        return false;
    }
    out = extract_param_map(pv);
    return true;
}

[[nodiscard]] inline std::optional<JsonValue> parse_body_or_error(const HttpRequest& req,
                                                                  HttpResponse& err_out) {
    if (trim(req.body).empty()) {
        return JsonValue(JsonValue::Object{});
    }
    auto parsed = JsonValue::parse(req.body);
    if (!parsed) {
        err_out = HttpResponse::error_json(400, "Bad Request", "INVALID_JSON",
                                           parsed.error().message);
        return std::nullopt;
    }
    if (!parsed->is_object()) {
        err_out = HttpResponse::error_json(400, "Bad Request", "INVALID_JSON",
                                           "Request JSON body must be an object");
        return std::nullopt;
    }
    return std::move(*parsed);
}

[[nodiscard]] inline HttpResponse map_engine_error(const Error& err) {
    int status = 400;
    const char* code_str = "ENGINE_ERROR";
    if (err.code == ErrorCode::InvalidArgument && err.message.rfind("Unknown INST", 0) == 0) {
        return HttpResponse::error_json(404, "Not Found", "UNKNOWN_INST", err.message);
    }
    switch (err.code) {
        case ErrorCode::StandardNotFound:
            status = 404;
            code_str = "STANDARD_NOT_FOUND";
            break;
        case ErrorCode::DynamicRangeOverload:
            status = 422;
            code_str = "SIGNAL_OVERDRIVEN";
            break;
        case ErrorCode::DynamicRangeUnderload:
            status = 422;
            code_str = "SIGNAL_UNDERDRIVEN";
            break;
        case ErrorCode::HardwareCapabilityExceeded:
            status = 422;
            code_str = "CAPABILITY_EXCEEDED";
            break;
        case ErrorCode::InternalError:
        case ErrorCode::StorageError:
        case ErrorCode::HardwareIoError:
            status = 500;
            break;
        default:
            break;
    }
    return HttpResponse::error_json(status, status == 404 ? "Not Found"
                                           : status == 422 ? "Unprocessable Entity"
                                           : status == 500 ? "Internal Server Error"
                                                           : "Bad Request",
                                    code_str, err.message);
}

void write_vsa_config(JsonWriter& jw,
                      const VsaConfig& c,
                      double eff_loss_db,
                      double eff_rx_gain_db);
void write_vsg_config(JsonWriter& jw,
                      const VsgConfig& c,
                      double eff_loss_db,
                      double eff_tx_gain_db,
                      bool tx_active);
void write_measurement_json(JsonWriter& jw,
                            const MeasurementResult& res,
                            const std::string& std_key);
void write_logger_stats(JsonWriter& jw, const LoggerStats& st);

[[nodiscard]] HttpResponse handle_inst_vsa_patch(scpi::ScpiRouter& router,
                                                 const std::string& inst_id,
                                                 const JsonValue& body);
[[nodiscard]] HttpResponse handle_inst_vsg_patch(scpi::ScpiRouter& router,
                                                 const std::string& inst_id,
                                                 const JsonValue& body);
[[nodiscard]] HttpResponse handle_inst_api_routes(scpi::ScpiRouter& router,
                                                  const WebServerOptions& opts,
                                                  const HttpRequest& req,
                                                  const std::vector<std::string>& segs);
[[nodiscard]] HttpResponse handle_cal_fixture_diag_routes(scpi::ScpiRouter& router,
                                                          const WebServerOptions& opts,
                                                          const HttpRequest& req,
                                                          const std::vector<std::string>& segs);
[[nodiscard]] HttpResponse handle_fixtures_routes(scpi::ScpiRouter& router,
                                                  const WebServerOptions& opts,
                                                  const HttpRequest& req,
                                                  const std::vector<std::string>& segs);
[[nodiscard]] HttpResponse handle_diagnostics_routes(scpi::ScpiRouter& router,
                                                     const WebServerOptions& opts,
                                                     const HttpRequest& req,
                                                     const std::vector<std::string>& segs);

} // namespace astrolabe::web::detail
