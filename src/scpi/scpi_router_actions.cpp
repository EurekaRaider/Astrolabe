#include <astrolabe/core/string_utils.hpp>
#include <astrolabe/scpi/scpi_router.hpp>

#include <algorithm>
#include <string>
#include <utility>
#include <vector>

namespace astrolabe::scpi {

Result<MeasurementResult> ScpiRouter::initiate_inst_measurement(std::string_view inst_id,
                                                                std::string_view std_prefix,
                                                                const ParameterMap& extra_params) {
    if (!has_inst(inst_id)) {
        return make_error(ErrorCode::InvalidArgument, "Unknown INST context: " + std::string(inst_id));
    }
    auto ctx = resolve_context(inst_id);
    const std::string std_key = to_upper(trim(std_prefix));
    ParameterMap merged;
    {
        std::lock_guard<std::mutex> lock(ctx->state_mu);
        if (const auto sp_it = ctx->standard_params.find(std_key);
            sp_it != ctx->standard_params.end()) {
            merged = sp_it->second;
        }
    }
    merge_standard_param_map(merged, extra_params);

    auto res = ctx->is_global
                   ? engine_.initiate_measurement(std_key, merged)
                   : engine_.initiate_measurement_with_config(get_vsa_config(*ctx), std_key, merged);
    if (!res) {
        int scpi_err = -200;
        if (res.error().code == ErrorCode::DynamicRangeOverload ||
            res.error().code == ErrorCode::DynamicRangeUnderload ||
            res.error().code == ErrorCode::HardwareCapabilityExceeded) {
            scpi_err = -222;
        }
        push_error(*ctx, scpi_err, res.error().message);
        notify_change("error", ctx->inst_id, std_key);
        return res;
    }

    std::shared_ptr<const MeasurementResult> shared_res;
    if (!ctx->is_global) {
        shared_res = std::make_shared<const MeasurementResult>(*res);
        std::lock_guard<std::mutex> lock(ctx->state_mu);
        ctx->last_results[std_key] = shared_res;
    } else {
        shared_res = engine_.last_result_ptr(std_key);
    }
    if (shared_res) {
        record_history(ctx->inst_id, std_key, shared_res);
    }
    notify_change("measurement", ctx->inst_id, std_key);
    return res;
}

Result<MeasurementResult> ScpiRouter::run_inst_stitched_mask(std::string_view inst_id,
                                                             std::string_view std_prefix,
                                                             double total_span_hz,
                                                             double rbw_hz,
                                                             const ParameterMap& extra_params) {
    if (!has_inst(inst_id)) {
        return make_error(ErrorCode::InvalidArgument, "Unknown INST context: " + std::string(inst_id));
    }
    auto ctx = resolve_context(inst_id);
    const std::string std_key = to_upper(trim(std_prefix));
    ParameterMap merged;
    {
        std::lock_guard<std::mutex> lock(ctx->state_mu);
        if (const auto sp_it = ctx->standard_params.find(std_key);
            sp_it != ctx->standard_params.end()) {
            merged = sp_it->second;
        }
    }
    merge_standard_param_map(merged, extra_params);
    auto res = ctx->is_global
                   ? engine_.run_stitched_mask(std_key, total_span_hz, rbw_hz, merged)
                   : engine_.run_stitched_mask_with_config(get_vsa_config(*ctx), std_key,
                                                           total_span_hz, rbw_hz, merged);
    if (!res) {
        push_error(*ctx, -200, res.error().message);
        notify_change("error", ctx->inst_id, std_key);
        return res;
    }
    auto shared_res = ctx->is_global ? engine_.last_result_ptr(std_key)
                                     : std::make_shared<const MeasurementResult>(*res);
    {
        std::lock_guard<std::mutex> lock(ctx->state_mu);
        ctx->last_spectrum = res->spectrum;
        if (!ctx->is_global) {
            ctx->last_results[std_key] = shared_res;
        }
    }
    if (shared_res) {
        record_history(ctx->inst_id, std_key, shared_res);
    }
    notify_change("measurement", ctx->inst_id, std_key);
    return res;
}

Result<SpectrumTrace> ScpiRouter::capture_inst_stitched_spectrum(
    std::string_view inst_id,
    double total_span_hz,
    double rbw_hz,
    const std::optional<double>& loss_ov) {
    if (!has_inst(inst_id)) {
        return make_error(ErrorCode::InvalidArgument, "Unknown INST context: " + std::string(inst_id));
    }
    auto ctx = resolve_context(inst_id);
    const auto cfg = get_vsa_config(*ctx);
    auto spec = engine_.capture_stitched_spectrum_with_config(cfg, cfg.center_freq_hz, total_span_hz,
                                                              rbw_hz, loss_ov);
    if (!spec) {
        push_error(*ctx, -200, spec.error().message);
        notify_change("error", ctx->inst_id);
        return spec;
    }
    {
        std::lock_guard<std::mutex> lock(ctx->state_mu);
        ctx->last_spectrum = *spec;
    }
    notify_change("spectrum", ctx->inst_id, "STITCHED");
    return spec;
}

Result<void> ScpiRouter::start_inst_vsg(std::string_view inst_id,
                                        std::string_view std_prefix,
                                        const ParameterMap& params) {
    if (!has_inst(inst_id)) {
        return make_error(ErrorCode::InvalidArgument, "Unknown INST context: " + std::string(inst_id));
    }
    auto ctx = resolve_context(inst_id);
    auto map_tx_err = [](ErrorCode c) noexcept {
        return (c == ErrorCode::DynamicRangeOverload || c == ErrorCode::DynamicRangeUnderload ||
                c == ErrorCode::HardwareCapabilityExceeded)
                   ? -222
                   : -200;
    };
    std::uint64_t seq_before = 0;
    VsgConfig cfg;
    std::shared_ptr<const IdealBasebandWaveform> wf;
    {
        std::lock_guard<std::mutex> lock(ctx->state_mu);
        seq_before = ctx->tx_stop_seq;
        ctx->cal_vsg_cw_active = false;
        ctx->cal_vsg_cw_gain_override_db.reset();
        if (!ctx->is_global) {
            cfg = ctx->vsg_cfg;
            wf = ctx->loaded_waveform;
        }
    }
    const std::string std_arg = to_upper(trim(std_prefix));
    if (ctx->is_global) {
        Result<void> r;
        if (!std_arg.empty()) {
            r = engine_.generate_and_play(std_arg, params);
        } else if (engine_.has_loaded_waveform()) {
            r = engine_.play_loaded_waveform(params);
        } else {
            r = engine_.generate_and_play("GPRF", params);
        }
        if (!r) {
            push_error(*ctx, map_tx_err(r.error().code), r.error().message);
            return r;
        }
        bool stopped_during_start = false;
        {
            std::lock_guard<std::mutex> lock(ctx->state_mu);
            stopped_during_start = (ctx->tx_stop_seq != seq_before);
        }
        if (stopped_during_start) {
            (void)engine_.stop_tx();
        }
        notify_change("vsg", ctx->inst_id, std_arg);
        return {};
    }

    std::shared_ptr<const IdealBasebandWaveform> generated_wf;
    if (!std_arg.empty() || !wf) {
        const std::string target_std = std_arg.empty() ? "GPRF" : std_arg;
        auto r = engine_.generate_and_play_with_config(cfg, target_std, params);
        if (!r) {
            push_error(*ctx, map_tx_err(r.error().code), r.error().message);
            return std::unexpected(r.error());
        }
        generated_wf = std::move(*r);
    } else {
        auto r = engine_.start_tx_with_config(std::move(wf), cfg, params);
        if (!r) {
            push_error(*ctx, map_tx_err(r.error().code), r.error().message);
            return r;
        }
    }
    bool stopped_during_start = false;
    {
        std::lock_guard<std::mutex> lock(ctx->state_mu);
        if (ctx->tx_stop_seq == seq_before) {
            if (generated_wf) {
                ctx->loaded_waveform = std::move(generated_wf);
            }
            ctx->vsg_cfg.playing = true;
        } else {
            ctx->vsg_cfg.playing = false;
            stopped_during_start = true;
        }
    }
    if (stopped_during_start) {
        (void)engine_.stop_tx_channels(cfg.channels);
    }
    notify_change("vsg", ctx->inst_id, std_arg);
    return {};
}

Result<void> ScpiRouter::stop_inst_vsg(std::string_view inst_id) {
    if (!has_inst(inst_id)) {
        return make_error(ErrorCode::InvalidArgument, "Unknown INST context: " + std::string(inst_id));
    }
    auto ctx = resolve_context(inst_id);
    std::vector<std::size_t> chs;
    {
        std::lock_guard<std::mutex> lock(ctx->state_mu);
        ++ctx->tx_stop_seq;
        ctx->vsg_cfg.playing = false;
        ctx->cal_vsg_cw_active = false;
        ctx->cal_vsg_cw_gain_override_db.reset();
        chs = ctx->vsg_cfg.channels;
    }
    auto r = ctx->is_global ? engine_.stop_tx() : engine_.stop_tx_channels(chs);
    notify_change("vsg", ctx->inst_id);
    return r;
}

Result<void> ScpiRouter::set_inst_cal_cw(std::string_view inst_id,
                                         bool enable,
                                         double tone_offset_hz,
                                         std::optional<double> hw_gain_override_db) {
    if (!has_inst(inst_id)) {
        return make_error(ErrorCode::InvalidArgument,
                          "Unknown INST context: " + std::string(inst_id));
    }
    auto ctx = resolve_context(inst_id);
    if (!enable) {
        std::vector<std::size_t> chs;
        {
            std::lock_guard<std::mutex> lock(ctx->state_mu);
            ++ctx->tx_stop_seq;
            ctx->vsg_cfg.playing = false;
            ctx->cal_vsg_cw_active = false;
            ctx->cal_vsg_cw_gain_override_db.reset();
            chs = ctx->vsg_cfg.channels;
        }
        auto r = ctx->is_global ? engine_.stop_tx() : engine_.stop_tx_channels(chs);
        notify_change("calibration", ctx->inst_id);
        return r;
    }

    std::uint64_t seq_before = 0;
    {
        std::lock_guard<std::mutex> lock(ctx->state_mu);
        seq_before = ctx->tx_stop_seq;
    }
    const auto cfg = get_vsg_config(*ctx);
    auto r = ctx->is_global
                 ? engine_.start_vsg_cal_cw(tone_offset_hz, hw_gain_override_db)
                 : engine_.start_vsg_cal_cw_with_config(cfg, tone_offset_hz, hw_gain_override_db);
    if (!r) {
        return r;
    }
    bool stopped_during_start = false;
    {
        std::lock_guard<std::mutex> lock(ctx->state_mu);
        if (ctx->tx_stop_seq == seq_before) {
            ctx->cal_vsg_cw_active = true;
            ctx->cal_vsg_cw_gain_override_db = hw_gain_override_db;
            if (!ctx->is_global) {
                ctx->vsg_cfg.playing = true;
            }
        } else {
            ctx->cal_vsg_cw_active = false;
            ctx->cal_vsg_cw_gain_override_db.reset();
            if (!ctx->is_global) {
                ctx->vsg_cfg.playing = false;
            }
            stopped_during_start = true;
        }
    }
    if (stopped_during_start) {
        if (ctx->is_global) {
            (void)engine_.stop_tx();
        } else {
            (void)engine_.stop_tx_channels(cfg.channels);
        }
    }
    notify_change("calibration", ctx->inst_id);
    return {};
}

Result<MultiDutRunReport> ScpiRouter::run_parallel_stations_and_record() {
    for (const auto& st : engine_.list_stations()) {
        if (!has_inst(st.name)) continue;
        auto ctx = resolve_context(st.name);
        if (!ctx || ctx->is_global) continue;
        std::optional<VsaConfig> vsa_ov;
        std::string fix_ov;
        ParameterMap def_params;
        {
            std::lock_guard<std::mutex> lock(ctx->state_mu);
            if (ctx->vsa_explicitly_modified) {
                vsa_ov = ctx->vsa_cfg;
            }
            fix_ov = ctx->fixture_id;
            auto pit = ctx->standard_params.find(to_upper(st.standard_prefix));
            if (pit != ctx->standard_params.end()) {
                def_params = pit->second;
            }
        }
        engine_.sync_station_inst_context(st.name, std::move(vsa_ov), std::move(fix_ov),
                                          std::move(def_params));
    }

    auto rep = engine_.run_parallel_stations();
    if (!rep) {
        return rep;
    }

    const auto stations = engine_.list_stations();
    const auto eps = list_inst_endpoints();
    for (const auto& [st_name, st_res] : rep->station_results) {
        std::string std_key = to_upper(st_res.standard);
        std::vector<std::size_t> chs;
        for (const auto& st : stations) {
            if (st.name == st_name) {
                std_key = to_upper(st.standard_prefix);
                chs = st.channels;
                break;
            }
        }
        if (!has_inst(st_name)) {
            std::uint16_t keep_port = 0;
            for (const auto& ep : eps) {
                if (ep.inst_id == st_name) {
                    keep_port = ep.bound_port;
                    break;
                }
            }
            if (auto r = register_inst(InstEndpointConfig{st_name, chs, keep_port}); !r) {
                return std::unexpected(r.error());
            }
        }
        auto shared_res = std::make_shared<const MeasurementResult>(st_res);
        auto ctx = resolve_context(st_name);
        {
            std::lock_guard<std::mutex> lock(ctx->state_mu);
            ctx->last_results[std_key] = shared_res;
            if (!st_res.spectrum.power_dbm.empty()) {
                ctx->last_spectrum = st_res.spectrum;
            }
        }
        record_history(st_name, std_key, shared_res);
        notify_change("measurement", st_name, std_key);
    }
    notify_change("parallel_run", "GLOBAL");
    return rep;
}

Result<void> ScpiRouter::load_inst_waveform(std::string_view inst_id, const std::string& path) {
    if (!has_inst(inst_id)) {
        return make_error(ErrorCode::InvalidArgument, "Unknown INST context: " + std::string(inst_id));
    }
    auto ctx = resolve_context(inst_id);
    if (ctx->is_global) {
        auto r = engine_.load_waveform_file(path);
        if (r) notify_change("vsg", ctx->inst_id);
        return r;
    }
    auto r = engine_.load_waveform_file_isolated(path);
    if (!r) {
        return std::unexpected(r.error());
    }
    {
        std::lock_guard<std::mutex> lock(ctx->state_mu);
        ctx->loaded_waveform = std::move(*r);
    }
    notify_change("vsg", ctx->inst_id);
    return {};
}

Result<void> ScpiRouter::clear_inst_errors(std::string_view inst_id) {
    if (!has_inst(inst_id)) {
        return make_error(ErrorCode::InvalidArgument, "Unknown INST context: " + std::string(inst_id));
    }
    auto ctx = resolve_context(inst_id);
    {
        std::lock_guard<std::mutex> lock(ctx->err_mu);
        ctx->error_queue.clear();
    }
    notify_change("errors", ctx->inst_id);
    return {};
}

Result<void> ScpiRouter::reset_inst(std::string_view inst_id) {
    if (!has_inst(inst_id)) {
        return make_error(ErrorCode::InvalidArgument, "Unknown INST context: " + std::string(inst_id));
    }
    (void)execute_line("*RST", inst_id);
    return {};
}

Result<void> ScpiRouter::emergency_stop_all_rf() {
    std::vector<std::shared_ptr<InstContext>> all_ctxs;
    {
        std::lock_guard<std::mutex> lock(contexts_mu_);
        all_ctxs.reserve(contexts_.size());
        for (const auto& [_, c] : contexts_) {
            all_ctxs.push_back(c);
        }
    }
    for (auto& c : all_ctxs) {
        std::lock_guard<std::mutex> st(c->state_mu);
        ++c->tx_stop_seq;
        c->vsg_cfg.playing = false;
        c->cal_vsg_cw_active = false;
        c->cal_vsg_cw_gain_override_db.reset();
    }
    auto r = engine_.stop_tx();
    notify_change("rf_emergency_stop", "GLOBAL");
    return r;
}

} // namespace astrolabe::scpi
