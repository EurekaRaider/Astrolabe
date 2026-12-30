#include "web_api_common.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace astrolabe::web::detail {

namespace {

[[nodiscard]] HttpResponse bad_arg_json(std::string_view msg) {
    return HttpResponse::error_json(400, "Bad Request", "INVALID_ARGUMENT", msg);
}

[[nodiscard]] bool is_auto_loss_keyword(std::string_view token) {
    const std::string u = to_upper(trim_view(token));
    return u == "AUTO" || u == "OFF" || u == "TABLE" || u == "TABL";
}

[[nodiscard]] bool parse_pipe_loss_override_str(
    std::string_view raw,
    bool force_channel_vector,
    std::optional<double>& scalar_loss_db,
    std::optional<std::vector<std::optional<double>>>& chan_loss_db,
    bool& clear_all) {
    const std::string_view trimmed = trim_view(raw);
    if (trimmed.empty() || is_auto_loss_keyword(trimmed)) {
        clear_all = true;
        return true;
    }
    if (trimmed.find('|') == std::string_view::npos) {
        auto v_db = parse_double(trimmed);
        if (!v_db || !std::isfinite(*v_db)) return false;
        if (force_channel_vector) {
            chan_loss_db = std::vector<std::optional<double>>{*v_db};
        } else {
            scalar_loss_db = *v_db;
        }
        clear_all = false;
        return true;
    }

    std::vector<std::optional<double>> vec_db;
    std::size_t pos = 0;
    while (pos <= trimmed.size()) {
        const std::size_t bar = trimmed.find('|', pos);
        const std::string_view seg =
            (bar == std::string_view::npos) ? trimmed.substr(pos) : trimmed.substr(pos, bar - pos);
        const std::string_view tok = trim_view(seg);
        if (tok.empty() || vec_db.size() >= 64) return false;
        if (is_auto_loss_keyword(tok)) {
            vec_db.emplace_back(std::nullopt);
        } else {
            auto v_db = parse_double(tok);
            if (!v_db || !std::isfinite(*v_db)) return false;
            vec_db.emplace_back(*v_db);
        }
        if (bar == std::string_view::npos) break;
        pos = bar + 1;
    }

    const bool any_set = std::any_of(vec_db.begin(), vec_db.end(),
                                     [](const std::optional<double>& x) { return x.has_value(); });
    if (!any_set) {
        clear_all = true;
    } else {
        chan_loss_db = std::move(vec_db);
        scalar_loss_db.reset();
        clear_all = false;
    }
    return true;
}

[[nodiscard]] bool parse_channel_loss_array(
    const JsonValue::Array& arr,
    std::optional<double>& scalar_loss_db,
    std::optional<std::vector<std::optional<double>>>& chan_loss_db,
    bool& clear_all) {
    if (arr.size() > 64) return false;
    if (arr.empty()) {
        if (!scalar_loss_db && !chan_loss_db) clear_all = true;
        return true;
    }
    std::vector<std::optional<double>> vec_db;
    vec_db.reserve(arr.size());
    for (const auto& el : arr) {
        if (el.is_null()) {
            vec_db.emplace_back(std::nullopt);
        } else if (auto s = el.as_string()) {
            const std::string_view tok = trim_view(*s);
            if (tok.empty() || is_auto_loss_keyword(tok)) {
                vec_db.emplace_back(std::nullopt);
            } else if (auto dv = parse_double(tok); dv && std::isfinite(*dv)) {
                vec_db.emplace_back(*dv);
            } else {
                return false;
            }
        } else if (auto dv = parse_json_finite_double(&el)) {
            vec_db.emplace_back(*dv);
        } else {
            return false;
        }
    }
    const bool any_set = std::any_of(vec_db.begin(), vec_db.end(),
                                     [](const std::optional<double>& x) { return x.has_value(); });
    if (any_set) {
        chan_loss_db = std::move(vec_db);
        scalar_loss_db.reset();
        clear_all = false;
    } else if (!scalar_loss_db) {
        clear_all = true;
    }
    return true;
}

[[nodiscard]] bool parse_loss_override_fields(
    const JsonValue& body,
    std::optional<double>& out_scalar_loss_db,
    std::optional<std::vector<std::optional<double>>>& out_chan_loss_db,
    bool& out_clear_loss,
    HttpResponse& err_out) {
    std::optional<double> scalar_loss_db;
    std::optional<std::vector<std::optional<double>>> chan_loss_db;
    bool clear_loss = false;

    if (const auto* lo = body.find("path_loss_override_db")) {
        if (lo->is_null()) {
            clear_loss = true;
        } else if (auto s = lo->as_string()) {
            if (!parse_pipe_loss_override_str(*s, false, scalar_loss_db, chan_loss_db,
                                              clear_loss)) {
                err_out = bad_arg_json(
                    "path_loss_override_db must be a finite number, pipe-delimited list, or null");
                return false;
            }
        } else if (auto v_db = parse_json_finite_double(lo)) {
            scalar_loss_db = *v_db;
            clear_loss = false;
        } else {
            err_out = bad_arg_json("path_loss_override_db must be a finite number or null");
            return false;
        }
    }

    if (const auto* clo = body.find("channel_loss_override_db")) {
        if (clo->is_null()) {
            if (!scalar_loss_db && !chan_loss_db) clear_loss = true;
        } else if (const auto* arr = clo->as_array()) {
            if (!parse_channel_loss_array(*arr, scalar_loss_db, chan_loss_db, clear_loss)) {
                err_out = bad_arg_json(
                    "channel_loss_override_db entries must be finite numbers, \"AUTO\", or null");
                return false;
            }
        } else if (auto s = clo->as_string()) {
            bool str_clear = false;
            if (!parse_pipe_loss_override_str(*s, true, scalar_loss_db, chan_loss_db, str_clear)) {
                err_out = bad_arg_json(
                    "channel_loss_override_db string must be pipe-delimited numbers or AUTO");
                return false;
            }
            if (str_clear && !scalar_loss_db && !chan_loss_db) clear_loss = true;
        } else {
            err_out = bad_arg_json(
                "channel_loss_override_db must be an array, pipe-delimited string, or null");
            return false;
        }
    }

    out_scalar_loss_db = scalar_loss_db;
    out_chan_loss_db = std::move(chan_loss_db);
    out_clear_loss = (!out_scalar_loss_db && !out_chan_loss_db) && clear_loss;
    return true;
}

[[nodiscard]] bool parse_validated_channels(const JsonValue* chs_val,
                                            const scpi::InstStateSnapshot& snap,
                                            std::size_t hw_max_channels,
                                            std::vector<std::size_t>& out_channels,
                                            HttpResponse& err_out) {
    const auto* arr = chs_val->as_array();
    if (!arr || arr->empty() || arr->size() > 64) {
        err_out = bad_arg_json("channels must be a non-empty array of channel indices");
        return false;
    }
    const bool check_inst_membership = !snap.is_global && !snap.physical_channels.empty();
    std::vector<std::size_t> next_ch;
    next_ch.reserve(arr->size());
    for (const auto& el : *arr) {
        const auto ch_u64 = parse_json_u64_bounded(&el, 0, 1024);
        if (!ch_u64) {
            err_out = bad_arg_json("channels entries must be non-negative integers");
            return false;
        }
        const auto ch = static_cast<std::size_t>(*ch_u64);
        if (std::find(next_ch.begin(), next_ch.end(), ch) != next_ch.end()) {
            err_out = bad_arg_json("Duplicate physical channel in channels list");
            return false;
        }
        if (check_inst_membership) {
            const bool bound = std::find(snap.physical_channels.begin(),
                                         snap.physical_channels.end(),
                                         ch) != snap.physical_channels.end();
            if (!bound || ch >= hw_max_channels) {
                err_out = bad_arg_json("Channel " + std::to_string(ch) + " is not assigned to " +
                                       snap.inst_id);
                return false;
            }
        } else if (ch >= hw_max_channels) {
            err_out = bad_arg_json("Channel index " + std::to_string(ch) +
                                   " exceeds hardware channel count");
            return false;
        }
        next_ch.push_back(ch);
    }
    out_channels = std::move(next_ch);
    return true;
}

[[nodiscard]] bool parse_vsa_numeric_and_mode_fields(const JsonValue& body,
                                                     VsaConfigPatch& patch,
                                                     HttpResponse& err_out) {
    if (const auto* f = body.find("center_freq_hz")) {
        const auto v_hz = parse_json_finite_double(f);
        if (!v_hz || *v_hz <= 0.0) {
            err_out = bad_arg_json("center_freq_hz must be a positive finite number");
            return false;
        }
        patch.center_freq_hz = *v_hz;
    }
    if (const auto* sr = body.find("sample_rate_hz")) {
        const auto v_hz = parse_json_finite_double(sr);
        if (!v_hz || *v_hz <= 0.0) {
            err_out = bad_arg_json("sample_rate_hz must be a positive finite number");
            return false;
        }
        patch.sample_rate_hz = *v_hz;
    }
    if (const auto* bw = body.find("bandwidth_hz")) {
        const auto v_hz = parse_json_finite_double(bw);
        if (!v_hz || *v_hz <= 0.0) {
            err_out = bad_arg_json("bandwidth_hz must be a positive finite number");
            return false;
        }
        patch.bandwidth_hz = *v_hz;
    }
    if (const auto* rl = body.find("ref_level_dbm")) {
        const auto v_dbm = parse_json_finite_double(rl);
        if (!v_dbm) {
            err_out = bad_arg_json("ref_level_dbm must be a finite number");
            return false;
        }
        patch.ref_level_dbm = *v_dbm;
    }
    if (const auto* ct = body.find("capture_time_s")) {
        const auto v_s = parse_json_finite_double(ct);
        if (!v_s || *v_s <= 0.0) {
            err_out = bad_arg_json("capture_time_s must be a positive finite number");
            return false;
        }
        patch.capture_time_s = *v_s;
    }
    if (const auto* cc = body.find("capture_count")) {
        const auto v = parse_json_u64_bounded(cc, 1, 1024);
        if (!v) {
            err_out = bad_arg_json("capture_count must be an integer in [1, 1024]");
            return false;
        }
        patch.capture_count = static_cast<std::size_t>(*v);
    }
    return true;
}

[[nodiscard]] bool parse_vsa_trigger_and_flags(const JsonValue& body,
                                               VsaConfigPatch& patch,
                                               HttpResponse& err_out) {
    if (const auto* ts = body.find("trigger_source")) {
        const auto s = ts->as_string();
        if (!s) {
            err_out = bad_arg_json("trigger_source must be a string");
            return false;
        }
        const auto parsed = parse_trigger(*s);
        if (!parsed) {
            err_out = bad_arg_json("trigger_source must be IMMEDIATE, RF_BURST, or EXTERNAL");
            return false;
        }
        patch.trigger_source = *parsed;
    }
    if (const auto* tl = body.find("trigger_level_dbm")) {
        const auto v_dbm = parse_json_finite_double(tl);
        if (!v_dbm) {
            err_out = bad_arg_json("trigger_level_dbm must be a finite number");
            return false;
        }
        patch.trigger_level_dbm = *v_dbm;
    }
    if (const auto* sm = body.find("stitch_mode")) {
        const auto s = sm->as_string();
        if (!s) {
            err_out = bad_arg_json("stitch_mode must be a string");
            return false;
        }
        const std::string u = to_upper(trim(*s));
        if (u == "OFF" || u == "0") {
            patch.stitch_mode = StitchMode::Off;
        } else if (u == "AUTO" || u == "ON" || u == "1") {
            patch.stitch_mode = StitchMode::Auto;
        } else {
            err_out = bad_arg_json("stitch_mode must be AUTO or OFF");
            return false;
        }
    }
    if (const auto* ag = body.find("mask_auto_gain")) {
        const auto b = ag->as_bool();
        if (!b) {
            err_out = bad_arg_json("mask_auto_gain must be a boolean");
            return false;
        }
        patch.mask_auto_gain = *b;
    }
    return true;
}

[[nodiscard]] HttpResponse cap_exceeded_json(std::string msg) {
    return map_engine_error(Error{ErrorCode::HardwareCapabilityExceeded, std::move(msg)});
}

[[nodiscard]] bool validate_vsa_hw_capabilities(const VsaConfig& base_cfg,
                                                const VsaConfigPatch& patch,
                                                const HardwareCapabilities& caps,
                                                HttpResponse& err_out) {
    if (patch.center_freq_hz &&
        (*patch.center_freq_hz < caps.min_freq_hz || *patch.center_freq_hz > caps.max_freq_hz)) {
        err_out = cap_exceeded_json("Requested VSA center_freq_hz outside " + caps.model_name +
                                    " frequency range");
        return false;
    }
    if (patch.sample_rate_hz &&
        (*patch.sample_rate_hz < 1.0e3 || *patch.sample_rate_hz > caps.max_sample_rate_hz)) {
        err_out = cap_exceeded_json("Requested VSA sample_rate_hz outside " + caps.model_name +
                                    " sample rate range (min 1 kHz)");
        return false;
    }
    if (patch.bandwidth_hz &&
        (*patch.bandwidth_hz < 1.0 || *patch.bandwidth_hz > caps.max_instantaneous_bw_hz)) {
        err_out = cap_exceeded_json("Requested VSA bandwidth_hz outside " + caps.model_name +
                                    " instantaneous bandwidth range (min 1 Hz)");
        return false;
    }
    if (patch.capture_time_s && *patch.capture_time_s > 1.0) {
        err_out = cap_exceeded_json("capture_time_s must be <= 1.0 s");
        return false;
    }
    const double eff_sr_hz = patch.sample_rate_hz.value_or(base_cfg.sample_rate_hz);
    const double eff_time_s = patch.capture_time_s.value_or(base_cfg.capture_time_s);
    if (eff_sr_hz * eff_time_s > 67108864.0) {
        err_out = cap_exceeded_json("Capture sample budget (sample_rate_hz * capture_time_s) "
                                    "exceeds 64Mi samples per channel");
        return false;
    }
    return true;
}

} // namespace

HttpResponse handle_inst_vsa_patch(scpi::ScpiRouter& router,
                                   const std::string& inst_id,
                                   const JsonValue& body) {
    auto snap = router.snapshot_inst(inst_id);
    if (!snap) return map_engine_error(snap.error());
    const auto& caps = router.engine().device().capabilities();

    VsaConfigPatch patch;
    HttpResponse err_resp;
    if (!parse_vsa_numeric_and_mode_fields(body, patch, err_resp) ||
        !parse_vsa_trigger_and_flags(body, patch, err_resp) ||
        !validate_vsa_hw_capabilities(snap->vsa_cfg, patch, caps, err_resp)) {
        return err_resp;
    }
    if (const auto* chs = body.find("channels")) {
        std::vector<std::size_t> next_ch;
        if (!parse_validated_channels(chs, *snap, caps.num_rx_channels, next_ch, err_resp)) {
            return err_resp;
        }
        patch.channels = std::move(next_ch);
    }
    if (!parse_loss_override_fields(body, patch.path_loss_override_db,
                                    patch.channel_loss_override_db, patch.clear_path_loss_override,
                                    err_resp)) {
        return err_resp;
    }
    if (const auto* go = body.find("hw_gain_override_db")) {
        if (go->is_null()) {
            patch.clear_hw_gain_override = true;
        } else {
            const auto v_db = parse_json_finite_double(go);
            if (!v_db) return bad_arg_json("hw_gain_override_db must be a finite number or null");
            if (*v_db < caps.rx_min_gain_db || *v_db > caps.rx_max_gain_db) {
                return map_engine_error(
                    Error{ErrorCode::HardwareCapabilityExceeded,
                          "Requested VSA hardware gain outside " + caps.model_name + " RX range"});
            }
            patch.hw_gain_override_db = *v_db;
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
    auto snap = router.snapshot_inst(inst_id);
    if (!snap) return map_engine_error(snap.error());
    const auto& caps = router.engine().device().capabilities();

    VsgConfigPatch patch;
    if (const auto* f = body.find("center_freq_hz")) {
        const auto v_hz = parse_json_finite_double(f);
        if (!v_hz || *v_hz <= 0.0) {
            return bad_arg_json("center_freq_hz must be a positive finite number");
        }
        if (*v_hz < caps.min_freq_hz || *v_hz > caps.max_freq_hz) {
            return cap_exceeded_json("Requested VSG center_freq_hz outside " + caps.model_name +
                                     " frequency range");
        }
        patch.center_freq_hz = *v_hz;
    }
    if (const auto* p = body.find("power_dbm")) {
        const auto v_dbm = parse_json_finite_double(p);
        if (!v_dbm) return bad_arg_json("power_dbm must be a finite number");
        patch.power_dbm = *v_dbm;
    }
    if (const auto* rc = body.find("repeat_count")) {
        const auto v = parse_json_u64_bounded(rc, 0, 1000000000ULL);
        if (!v) return bad_arg_json("repeat_count must be a non-negative integer");
        patch.repeat_count = *v;
    }

    HttpResponse err_resp;
    if (const auto* chs = body.find("channels")) {
        std::vector<std::size_t> next_ch;
        if (!parse_validated_channels(chs, *snap, caps.num_tx_channels, next_ch, err_resp)) {
            return err_resp;
        }
        patch.channels = std::move(next_ch);
        patch.channels_explicit = true;
    }
    if (!parse_loss_override_fields(body, patch.path_loss_override_db,
                                    patch.channel_loss_override_db, patch.clear_path_loss_override,
                                    err_resp)) {
        return err_resp;
    }
    if (const auto* go = body.find("hw_gain_override_db")) {
        if (go->is_null()) {
            patch.clear_hw_gain_override = true;
        } else {
            const auto v_db = parse_json_finite_double(go);
            if (!v_db) return bad_arg_json("hw_gain_override_db must be a finite number or null");
            if (*v_db < caps.tx_min_gain_db || *v_db > caps.tx_max_gain_db) {
                return map_engine_error(
                    Error{ErrorCode::HardwareCapabilityExceeded,
                          "Requested VSG hardware gain outside " + caps.model_name + " TX range"});
            }
            patch.hw_gain_override_db = *v_db;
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
