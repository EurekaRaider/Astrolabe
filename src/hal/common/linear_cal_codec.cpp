#include <astrolabe/hal/linear_cal_codec.hpp>

#include <astrolabe/core/string_utils.hpp>

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <iomanip>
#include <locale>
#include <sstream>
#include <string>
#include <string_view>
#include <vector>

namespace astrolabe::hal {

namespace {

[[nodiscard]] Result<CalRecordStatus> apply_iq_dc_cal_point(LinearIqCalState& st,
                                                            const CalibrationPoint& pt) {
    const auto dci = static_cast<float>(pt.reference_value);
    const auto dcq = static_cast<float>(pt.measured_value);
    if (!std::isfinite(dci) || !std::isfinite(dcq)) {
        return make_error(ErrorCode::CalibrationError,
                          "DC offset exceeds float range in CalibrationPoint");
    }
    const ComplexF dc(dci, dcq);
    const double band_freq_hz = (pt.freq_hz > 0.0) ? pt.freq_hz : 0.0;
    if (pt.type == CalEntryType::RxIqDc) {
        if (pt.channel == 0 && band_freq_hz == 0.0) {
            st.rx_dc_offset = dc;
            st.rx_iq_phase = pt.extra_a;
            st.rx_iq_gain = pt.extra_b;
        }
        upsert_channel_iq_dc(
            st.rx_iq_channels, ChannelIqDc{pt.channel, dc, pt.extra_b, pt.extra_a, band_freq_hz});
    } else {
        if (pt.channel == 0 && band_freq_hz == 0.0) {
            st.tx_dc_offset = dc;
            st.tx_iq_phase = pt.extra_a;
            st.tx_iq_gain = pt.extra_b;
        }
        upsert_channel_iq_dc(
            st.tx_iq_channels, ChannelIqDc{pt.channel, dc, pt.extra_b, pt.extra_a, band_freq_hz});
    }
    return CalRecordStatus{};
}

[[nodiscard]] Result<double> parse_cal_double_field(std::string_view sv) {
    auto r = parse_double(sv);
    if (!r) return make_error(ErrorCode::CalibrationError, r.error().message);
    return *r;
}

[[nodiscard]] Result<float> parse_cal_float_field(std::string_view sv, const std::string& line) {
    auto r = parse_double(sv);
    if (!r) return make_error(ErrorCode::CalibrationError, r.error().message);
    if (!std::isfinite(static_cast<float>(*r))) {
        return make_error(ErrorCode::CalibrationError,
                          "Float field out of range in calibration payload: " + line);
    }
    return static_cast<float>(*r);
}

[[nodiscard]] Result<void> parse_iqdc_csv_line(const std::string& val,
                                               const std::string& line,
                                               std::vector<ChannelIqDc>& dst) {
    std::istringstream csv(val);
    std::string ch_s, dci_s, dcq_s, ph_s, gi_s, freq_s;
    if (!std::getline(csv, ch_s, ',') || !std::getline(csv, dci_s, ',') ||
        !std::getline(csv, dcq_s, ',') || !std::getline(csv, ph_s, ',') ||
        !std::getline(csv, gi_s, ',')) {
        return make_error(ErrorCode::CalibrationError,
                          "Malformed per-channel IQDC entry: " + line);
    }
    auto ch = parse_size(ch_s);
    auto dci = parse_cal_float_field(dci_s, line);
    auto dcq = parse_cal_float_field(dcq_s, line);
    auto ph = parse_double(ph_s);
    auto gi = parse_double(gi_s);
    if (!ch || !dci || !dcq || !ph || !gi) {
        return make_error(ErrorCode::CalibrationError,
                          "Invalid numeric field in IQDC entry: " + line);
    }
    double freq_hz = 0.0;
    if (std::getline(csv, freq_s, ',') && !trim_view(freq_s).empty()) {
        auto parsed_f = parse_double(freq_s);
        if (!parsed_f || *parsed_f < 0.0) {
            return make_error(ErrorCode::CalibrationError,
                              "Invalid frequency in IQDC entry: " + line);
        }
        freq_hz = *parsed_f;
    }
    upsert_channel_iq_dc(dst, ChannelIqDc{*ch, ComplexF(*dci, *dcq), *gi, *ph, freq_hz});
    return {};
}

[[nodiscard]] Result<void> parse_power_csv_line(const std::string& val,
                                                const std::string& line,
                                                std::vector<CalPoint2D>& dst) {
    std::istringstream csv(val);
    std::string f_s, g_s, o_s, ch_s;
    if (!std::getline(csv, f_s, ',') || !std::getline(csv, g_s, ',') ||
        !std::getline(csv, o_s, ',')) {
        return make_error(ErrorCode::CalibrationError,
                          "Malformed calibration table entry: " + line);
    }
    auto f = parse_double(f_s);
    auto g = parse_double(g_s);
    auto o = parse_double(o_s);
    if (!f || !g || !o) {
        return make_error(ErrorCode::CalibrationError,
                          "Invalid numeric field in calibration entry: " + line);
    }
    std::size_t ch = 0;
    if (std::getline(csv, ch_s, ',') && !trim_view(ch_s).empty()) {
        auto parsed_ch = parse_size(ch_s);
        if (!parsed_ch) {
            return make_error(ErrorCode::CalibrationError,
                              "Invalid channel index in calibration entry: " + line);
        }
        ch = *parsed_ch;
    }
    upsert_cal_point_2d(dst, CalPoint2D{*f, *g, *o, ch});
    return {};
}

[[nodiscard]] Result<void> parse_ceiling_csv_line(const std::string& val,
                                                  const std::string& line,
                                                  std::vector<CalGainCeiling>& dst) {
    std::istringstream csv(val);
    std::string f_s, g_s, ch_s;
    if (!std::getline(csv, f_s, ',') || !std::getline(csv, g_s, ',')) {
        return make_error(ErrorCode::CalibrationError, "Malformed gain ceiling entry: " + line);
    }
    auto f = parse_double(f_s);
    auto g = parse_double(g_s);
    if (!f || !g) {
        return make_error(ErrorCode::CalibrationError,
                          "Invalid numeric field in gain ceiling entry: " + line);
    }
    std::size_t ch = 0;
    if (std::getline(csv, ch_s, ',') && !trim_view(ch_s).empty()) {
        auto parsed_ch = parse_size(ch_s);
        if (!parsed_ch) {
            return make_error(ErrorCode::CalibrationError,
                              "Invalid channel in gain ceiling entry: " + line);
        }
        ch = *parsed_ch;
    }
    upsert_gain_ceiling(dst, CalGainCeiling{*f, *g, ch});
    return {};
}

struct CalParseScratch {
    LinearIqCalState st;
    float dc_i{0.0f};
    float dc_q{0.0f};
    float tx_dc_i{0.0f};
    float tx_dc_q{0.0f};
};

[[nodiscard]] Result<void> set_double_member(CalParseScratch& s,
                                             double LinearIqCalState::*field,
                                             const std::string& val) {
    auto r = parse_cal_double_field(val);
    if (!r) return std::unexpected(r.error());
    s.st.*field = *r;
    return {};
}

[[nodiscard]] Result<void> set_float_member(CalParseScratch& s,
                                            float CalParseScratch::*field,
                                            const std::string& val,
                                            const std::string& line) {
    auto r = parse_cal_float_field(val, line);
    if (!r) return std::unexpected(r.error());
    s.*field = *r;
    return {};
}

[[nodiscard]] Result<void> apply_cal_kv_line(CalParseScratch& s,
                                             const std::string& key,
                                             const std::string& val,
                                             const std::string& line) {
    using HandlerFn = Result<void> (*)(CalParseScratch&, const std::string&, const std::string&);
    struct KvSpec {
        std::string_view key;
        HandlerFn fn;
    };
    static constexpr std::array<KvSpec, 15> kTable{{
        {"freq_ppm", [](CalParseScratch& x, const std::string& v, const std::string&) { return set_double_member(x, &LinearIqCalState::freq_ppm, v); }},
        {"dc_i", [](CalParseScratch& x, const std::string& v, const std::string& l) { return set_float_member(x, &CalParseScratch::dc_i, v, l); }},
        {"dc_q", [](CalParseScratch& x, const std::string& v, const std::string& l) { return set_float_member(x, &CalParseScratch::dc_q, v, l); }},
        {"iq_gain", [](CalParseScratch& x, const std::string& v, const std::string&) { return set_double_member(x, &LinearIqCalState::rx_iq_gain, v); }},
        {"iq_phase", [](CalParseScratch& x, const std::string& v, const std::string&) { return set_double_member(x, &LinearIqCalState::rx_iq_phase, v); }},
        {"tx_dc_i", [](CalParseScratch& x, const std::string& v, const std::string& l) { return set_float_member(x, &CalParseScratch::tx_dc_i, v, l); }},
        {"tx_dc_q", [](CalParseScratch& x, const std::string& v, const std::string& l) { return set_float_member(x, &CalParseScratch::tx_dc_q, v, l); }},
        {"tx_iq_gain", [](CalParseScratch& x, const std::string& v, const std::string&) { return set_double_member(x, &LinearIqCalState::tx_iq_gain, v); }},
        {"tx_iq_phase", [](CalParseScratch& x, const std::string& v, const std::string&) { return set_double_member(x, &LinearIqCalState::tx_iq_phase, v); }},
        {"rx_iqdc", [](CalParseScratch& x, const std::string& v, const std::string& l) { return parse_iqdc_csv_line(v, l, x.st.rx_iq_channels); }},
        {"tx_iqdc", [](CalParseScratch& x, const std::string& v, const std::string& l) { return parse_iqdc_csv_line(v, l, x.st.tx_iq_channels); }},
        {"rx", [](CalParseScratch& x, const std::string& v, const std::string& l) { return parse_power_csv_line(v, l, x.st.rx_table); }},
        {"tx", [](CalParseScratch& x, const std::string& v, const std::string& l) { return parse_power_csv_line(v, l, x.st.tx_table); }},
        {"rx_ceil", [](CalParseScratch& x, const std::string& v, const std::string& l) { return parse_ceiling_csv_line(v, l, x.st.rx_gain_ceilings); }},
        {"tx_ceil", [](CalParseScratch& x, const std::string& v, const std::string& l) { return parse_ceiling_csv_line(v, l, x.st.tx_gain_ceilings); }},
    }};

    for (const auto& entry : kTable) {
        if (key == entry.key) {
            return entry.fn(s, val, line);
        }
    }
    return {};
}

} // namespace

Result<CalRecordStatus> apply_cal_point_to_state_with_status(LinearIqCalState& st,
                                                             const CalibrationPoint& pt) {
    if (!std::isfinite(pt.freq_hz) || !std::isfinite(pt.gain_db) ||
        !std::isfinite(pt.reference_value) || !std::isfinite(pt.measured_value) ||
        !std::isfinite(pt.extra_a) || !std::isfinite(pt.extra_b)) {
        return make_error(ErrorCode::InvalidArgument, "Non-finite value in CalibrationPoint");
    }
    switch (pt.type) {
    case CalEntryType::RxPower:
        return check_and_upsert_cal_gain_point(
            st.rx_table, st.rx_gain_ceilings,
            CalPoint2D{pt.freq_hz, pt.gain_db, pt.reference_value - pt.measured_value, pt.channel});
    case CalEntryType::TxPower:
        return check_and_upsert_cal_gain_point(
            st.tx_table, st.tx_gain_ceilings,
            CalPoint2D{pt.freq_hz, pt.gain_db, pt.reference_value - pt.measured_value, pt.channel});
    case CalEntryType::FreqPpm:
        st.freq_ppm = pt.reference_value;
        return CalRecordStatus{};
    case CalEntryType::RxIqDc:
    case CalEntryType::TxIqDc:
        return apply_iq_dc_cal_point(st, pt);
    }
    return make_error(ErrorCode::InvalidArgument, "Unsupported CalibrationPoint type");
}

Result<void> apply_cal_point_to_state(LinearIqCalState& st, const CalibrationPoint& pt) {
    auto r = apply_cal_point_to_state_with_status(st, pt);
    if (!r) return std::unexpected(r.error());
    return {};
}

std::string serialize_linear_iq_cal_state(const LinearIqCalState& st) {
    std::ostringstream oss;
    oss.imbue(std::locale::classic());
    oss << std::setprecision(12)
        << "freq_ppm=" << st.freq_ppm << "\n"
        << "dc_i=" << st.rx_dc_offset.real() << "\n"
        << "dc_q=" << st.rx_dc_offset.imag() << "\n"
        << "iq_gain=" << st.rx_iq_gain << "\n"
        << "iq_phase=" << st.rx_iq_phase << "\n"
        << "tx_dc_i=" << st.tx_dc_offset.real() << "\n"
        << "tx_dc_q=" << st.tx_dc_offset.imag() << "\n"
        << "tx_iq_gain=" << st.tx_iq_gain << "\n"
        << "tx_iq_phase=" << st.tx_iq_phase << "\n";
    for (const auto& e : st.rx_iq_channels) {
        oss << "rx_iqdc=" << e.channel << "," << e.dc_offset.real() << "," << e.dc_offset.imag()
            << "," << e.iq_phase << "," << e.iq_gain << "," << e.freq_hz << "\n";
    }
    for (const auto& e : st.tx_iq_channels) {
        oss << "tx_iqdc=" << e.channel << "," << e.dc_offset.real() << "," << e.dc_offset.imag()
            << "," << e.iq_phase << "," << e.iq_gain << "," << e.freq_hz << "\n";
    }
    for (const auto& p : st.rx_table) {
        oss << "rx=" << p.freq_hz << "," << p.gain_db << "," << p.offset_db << "," << p.channel
            << "\n";
    }
    for (const auto& p : st.tx_table) {
        oss << "tx=" << p.freq_hz << "," << p.gain_db << "," << p.offset_db << "," << p.channel
            << "\n";
    }
    for (const auto& c : st.rx_gain_ceilings) {
        oss << "rx_ceil=" << c.freq_hz << "," << c.max_linear_gain_db << "," << c.channel << "\n";
    }
    for (const auto& c : st.tx_gain_ceilings) {
        oss << "tx_ceil=" << c.freq_hz << "," << c.max_linear_gain_db << "," << c.channel << "\n";
    }
    return oss.str();
}

Result<LinearIqCalState> parse_linear_iq_cal_state(std::string_view payload_blob) {
    CalParseScratch scratch;
    std::istringstream iss{std::string(payload_blob)};
    std::string line;
    while (std::getline(iss, line)) {
        if (!line.empty() && line.back() == '\r') line.pop_back();
        if (trim_view(line).empty()) continue;
        const auto eq = line.find('=');
        if (eq == std::string::npos) {
            return make_error(ErrorCode::CalibrationError,
                              "Malformed calibration payload line (missing '='): " + line);
        }
        const std::string key = trim(line.substr(0, eq));
        const std::string val = trim(line.substr(eq + 1));
        if (auto r = apply_cal_kv_line(scratch, key, val, line); !r) {
            return std::unexpected(r.error());
        }
    }

    scratch.st.rx_dc_offset = ComplexF(scratch.dc_i, scratch.dc_q);
    scratch.st.tx_dc_offset = ComplexF(scratch.tx_dc_i, scratch.tx_dc_q);
    sort_cal_points_2d(scratch.st.rx_table);
    sort_cal_points_2d(scratch.st.tx_table);
    return std::move(scratch.st);
}

std::string format_linear_cal_summary(std::uint64_t ver,
                                      std::string_view backend,
                                      std::string_view model,
                                      std::size_t vsa_pts,
                                      std::size_t vsg_pts,
                                      std::size_t rx_ceil,
                                      std::size_t tx_ceil,
                                      std::string_view fixture_id,
                                      std::size_t fixture_pts,
                                      double freq_ppm) {
    std::ostringstream oss;
    oss.imbue(std::locale::classic());
    oss << std::fixed << std::setprecision(4) << "ver=" << ver << ",backend=" << backend;
    if (!model.empty()) {
        oss << ",model=" << model;
    }
    oss << ",vsa_pts=" << vsa_pts << ",vsg_pts=" << vsg_pts << ",rx_ceil=" << rx_ceil
        << ",tx_ceil=" << tx_ceil << ",fixture=" << fixture_id << ",fixture_pts=" << fixture_pts
        << ",freq_ppm=" << freq_ppm;
    return oss.str();
}

} // namespace astrolabe::hal
