#include "web_api_common.hpp"

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace astrolabe::web::detail {

namespace {

void write_channel_loss_overrides_json(JsonWriter& jw,
                                       const std::vector<std::optional<double>>& overrides_db) {
    jw.key("channel_loss_override_db");
    jw.begin_array();
    for (const auto& ch_loss_db : overrides_db) {
        if (ch_loss_db && std::isfinite(*ch_loss_db)) {
            jw.value_double(*ch_loss_db);
        } else {
            jw.value_null();
        }
    }
    jw.end_array();
}

void write_mask_segments_json(JsonWriter& jw, const MeasurementResult& res) {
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
}

void write_rb_profile_json(JsonWriter& jw, const ResourceBlockProfile& rbp) {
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
    for (float v_dbc : rbp.rb_power_dbc) {
        jw.value_double(std::isfinite(v_dbc) ? static_cast<double>(v_dbc) : -85.0);
    }
    jw.end_array();
    jw.key("allocated");
    jw.begin_array();
    for (std::uint8_t a : rbp.rb_allocated) jw.value_uint(a != 0 ? 1u : 0u);
    jw.end_array();
    jw.end_object();
}

void write_measurement_traces_json(JsonWriter& jw, const MeasurementResult& res) {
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
    write_mask_segments_json(jw, res);
    write_rb_profile_json(jw, res.rb_profile);
    jw.end_object();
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
    write_channel_loss_overrides_json(jw, c.channel_loss_override_db);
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
    write_channel_loss_overrides_json(jw, c.channel_loss_override_db);
    if (c.hw_gain_override_db) {
        jw.field_double("hw_gain_override_db", *c.hw_gain_override_db);
    } else {
        jw.field_null("hw_gain_override_db");
    }
    jw.field_double("effective_tx_gain_db", eff_tx_gain_db);
    jw.field_double("effective_loss_db", eff_loss_db);
    jw.end_object();
}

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

    write_measurement_traces_json(jw, res);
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

} // namespace astrolabe::web::detail
