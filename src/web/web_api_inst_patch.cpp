#include "web_api_common.hpp"

#include <cmath>
#include <string>
#include <vector>

namespace astrolabe::web::detail {

HttpResponse handle_inst_vsa_patch(scpi::ScpiRouter& router,
                                   const std::string& inst_id,
                                   const JsonValue& body) {
    const auto& caps = router.engine().device().capabilities();
    VsaConfigPatch patch;
    auto bad_arg = [](std::string_view msg) {
        return HttpResponse::error_json(400, "Bad Request", "INVALID_ARGUMENT", msg);
    };

    if (const auto* f = body.find("center_freq_hz")) {
        const auto v = parse_json_finite_double(f);
        if (!v || *v <= 0.0) return bad_arg("center_freq_hz must be a positive finite number");
        patch.center_freq_hz = *v;
    }
    if (const auto* sr = body.find("sample_rate_hz")) {
        const auto v = parse_json_finite_double(sr);
        if (!v || *v <= 0.0) return bad_arg("sample_rate_hz must be a positive finite number");
        patch.sample_rate_hz = *v;
    }
    if (const auto* bw = body.find("bandwidth_hz")) {
        const auto v = parse_json_finite_double(bw);
        if (!v || *v <= 0.0) return bad_arg("bandwidth_hz must be a positive finite number");
        patch.bandwidth_hz = *v;
    }
    if (const auto* rl = body.find("ref_level_dbm")) {
        const auto v = parse_json_finite_double(rl);
        if (!v) return bad_arg("ref_level_dbm must be a finite number");
        patch.ref_level_dbm = *v;
    }
    if (const auto* ct = body.find("capture_time_s")) {
        const auto v = parse_json_finite_double(ct);
        if (!v || *v <= 0.0) return bad_arg("capture_time_s must be a positive finite number");
        patch.capture_time_s = *v;
    }
    if (const auto* cc = body.find("capture_count")) {
        const auto v = parse_json_u64_bounded(cc, 1, 100000);
        if (!v) return bad_arg("capture_count must be an integer in [1, 100000]");
        patch.capture_count = static_cast<std::size_t>(*v);
    }
    if (const auto* ts = body.find("trigger_source")) {
        const auto s = ts->as_string();
        if (!s) return bad_arg("trigger_source must be a string");
        const auto parsed = parse_trigger(*s);
        if (!parsed) return bad_arg("trigger_source must be IMMEDIATE, RF_BURST, or EXTERNAL");
        patch.trigger_source = *parsed;
    }
    if (const auto* tl = body.find("trigger_level_dbm")) {
        const auto v = parse_json_finite_double(tl);
        if (!v) return bad_arg("trigger_level_dbm must be a finite number");
        patch.trigger_level_dbm = *v;
    }
    if (const auto* sm = body.find("stitch_mode")) {
        const auto s = sm->as_string();
        if (!s) return bad_arg("stitch_mode must be a string");
        const std::string u = to_upper(trim(*s));
        if (u == "OFF" || u == "0") {
            patch.stitch_mode = StitchMode::Off;
        } else if (u == "AUTO" || u == "ON" || u == "1") {
            patch.stitch_mode = StitchMode::Auto;
        } else {
            return bad_arg("stitch_mode must be AUTO or OFF");
        }
    }
    if (const auto* ag = body.find("mask_auto_gain")) {
        const auto b = ag->as_bool();
        if (!b) return bad_arg("mask_auto_gain must be a boolean");
        patch.mask_auto_gain = *b;
    }
    if (const auto* chs = body.find("channels")) {
        const auto* arr = chs->as_array();
        if (!arr || arr->empty() || arr->size() > 64) {
            return bad_arg("channels must be a non-empty array of channel indices");
        }
        std::vector<std::size_t> next_ch;
        next_ch.reserve(arr->size());
        for (const auto& el : *arr) {
            const auto ch = parse_json_u64_bounded(&el, 0, 1024);
            if (!ch) return bad_arg("channels entries must be non-negative integers");
            next_ch.push_back(static_cast<std::size_t>(*ch));
        }
        patch.channels = std::move(next_ch);
    }
    if (const auto* lo = body.find("path_loss_override_db")) {
        if (lo->is_null()) {
            patch.clear_path_loss_override = true;
        } else {
            const auto v = parse_json_finite_double(lo);
            if (!v) return bad_arg("path_loss_override_db must be a finite number or null");
            patch.path_loss_override_db = *v;
        }
    }
    if (const auto* go = body.find("hw_gain_override_db")) {
        if (go->is_null()) {
            patch.clear_hw_gain_override = true;
        } else {
            const auto v = parse_json_finite_double(go);
            if (!v) return bad_arg("hw_gain_override_db must be a finite number or null");
            if (*v < caps.rx_min_gain_db || *v > caps.rx_max_gain_db) {
                return map_engine_error(
                    Error{ErrorCode::HardwareCapabilityExceeded,
                          "Requested VSA hardware gain outside " + caps.model_name + " RX range"});
            }
            patch.hw_gain_override_db = *v;
        }
    }

    auto r = router.patch_inst_vsa(inst_id, patch);
    if (!r) return map_engine_error(r.error());
    JsonWriter jw;
    jw.begin_object();
    jw.field_bool("ok", true);
    jw.end_object();
    return HttpResponse::json(200, "OK", jw.take());
}

HttpResponse handle_inst_vsg_patch(scpi::ScpiRouter& router,
                                   const std::string& inst_id,
                                   const JsonValue& body) {
    const auto& caps = router.engine().device().capabilities();
    VsgConfigPatch patch;
    auto bad_arg = [](std::string_view msg) {
        return HttpResponse::error_json(400, "Bad Request", "INVALID_ARGUMENT", msg);
    };

    if (const auto* f = body.find("center_freq_hz")) {
        const auto v = parse_json_finite_double(f);
        if (!v || *v <= 0.0) return bad_arg("center_freq_hz must be a positive finite number");
        patch.center_freq_hz = *v;
    }
    if (const auto* p = body.find("power_dbm")) {
        const auto v = parse_json_finite_double(p);
        if (!v) return bad_arg("power_dbm must be a finite number");
        patch.power_dbm = *v;
    }
    if (const auto* rc = body.find("repeat_count")) {
        const auto v = parse_json_u64_bounded(rc, 0, 1000000000ULL);
        if (!v) return bad_arg("repeat_count must be a non-negative integer");
        patch.repeat_count = *v;
    }
    if (const auto* chs = body.find("channels")) {
        const auto* arr = chs->as_array();
        if (!arr || arr->empty() || arr->size() > 64) {
            return bad_arg("channels must be a non-empty array of channel indices");
        }
        std::vector<std::size_t> next_ch;
        next_ch.reserve(arr->size());
        for (const auto& el : *arr) {
            const auto ch = parse_json_u64_bounded(&el, 0, 1024);
            if (!ch) return bad_arg("channels entries must be non-negative integers");
            next_ch.push_back(static_cast<std::size_t>(*ch));
        }
        patch.channels = std::move(next_ch);
    }
    if (const auto* lo = body.find("path_loss_override_db")) {
        if (lo->is_null()) {
            patch.clear_path_loss_override = true;
        } else {
            const auto v = parse_json_finite_double(lo);
            if (!v) return bad_arg("path_loss_override_db must be a finite number or null");
            patch.path_loss_override_db = *v;
        }
    }
    if (const auto* go = body.find("hw_gain_override_db")) {
        if (go->is_null()) {
            patch.clear_hw_gain_override = true;
        } else {
            const auto v = parse_json_finite_double(go);
            if (!v) return bad_arg("hw_gain_override_db must be a finite number or null");
            if (*v < caps.tx_min_gain_db || *v > caps.tx_max_gain_db) {
                return map_engine_error(
                    Error{ErrorCode::HardwareCapabilityExceeded,
                          "Requested VSG hardware gain outside " + caps.model_name + " TX range"});
            }
            patch.hw_gain_override_db = *v;
        }
    }

    auto r = router.patch_inst_vsg(inst_id, patch);
    if (!r) return map_engine_error(r.error());
    JsonWriter jw;
    jw.begin_object();
    jw.field_bool("ok", true);
    jw.end_object();
    return HttpResponse::json(200, "OK", jw.take());
}

} // namespace astrolabe::web::detail
