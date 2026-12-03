#pragma once

#include <astrolabe/core/string_utils.hpp>
#include <astrolabe/hal/linear_cal_table.hpp>

#include <cmath>
#include <iomanip>
#include <locale>
#include <sstream>
#include <string>
#include <string_view>

namespace astrolabe::hal {

[[nodiscard]] inline Result<CalRecordStatus> apply_cal_point_to_state_with_status(
    LinearIqCalState& st,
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
    case CalEntryType::RxIqDc: {
        const ComplexF dc(static_cast<float>(pt.reference_value),
                          static_cast<float>(pt.measured_value));
        if (pt.channel == 0) {
            st.rx_dc_offset = dc;
            st.rx_iq_phase = pt.extra_a;
            st.rx_iq_gain = pt.extra_b;
        }
        upsert_channel_iq_dc(st.rx_iq_channels,
                             ChannelIqDc{pt.channel, dc, pt.extra_b, pt.extra_a});
        return CalRecordStatus{};
    }
    case CalEntryType::TxIqDc: {
        const ComplexF dc(static_cast<float>(pt.reference_value),
                          static_cast<float>(pt.measured_value));
        if (pt.channel == 0) {
            st.tx_dc_offset = dc;
            st.tx_iq_phase = pt.extra_a;
            st.tx_iq_gain = pt.extra_b;
        }
        upsert_channel_iq_dc(st.tx_iq_channels,
                             ChannelIqDc{pt.channel, dc, pt.extra_b, pt.extra_a});
        return CalRecordStatus{};
    }
    }
    return make_error(ErrorCode::InvalidArgument, "Unsupported CalibrationPoint type");
}

[[nodiscard]] inline Result<void> apply_cal_point_to_state(LinearIqCalState& st,
                                                           const CalibrationPoint& pt) {
    auto r = apply_cal_point_to_state_with_status(st, pt);
    if (!r) return std::unexpected(r.error());
    return {};
}

[[nodiscard]] inline std::string serialize_linear_iq_cal_state(const LinearIqCalState& st) {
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
            << "," << e.iq_phase << "," << e.iq_gain << "\n";
    }
    for (const auto& e : st.tx_iq_channels) {
        oss << "tx_iqdc=" << e.channel << "," << e.dc_offset.real() << "," << e.dc_offset.imag()
            << "," << e.iq_phase << "," << e.iq_gain << "\n";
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

namespace detail {

[[nodiscard]] inline Result<void> parse_iqdc_csv_line(const std::string& val,
                                                      const std::string& line,
                                                      std::vector<ChannelIqDc>& dst) {
    std::istringstream csv(val);
    std::string ch_s, dci_s, dcq_s, ph_s, gi_s;
    if (!std::getline(csv, ch_s, ',') || !std::getline(csv, dci_s, ',') ||
        !std::getline(csv, dcq_s, ',') || !std::getline(csv, ph_s, ',') ||
        !std::getline(csv, gi_s, ',')) {
        return make_error(ErrorCode::CalibrationError,
                          "Malformed per-channel IQDC entry: " + line);
    }
    auto ch = parse_size(ch_s);
    auto dci = parse_double(dci_s);
    auto dcq = parse_double(dcq_s);
    auto ph = parse_double(ph_s);
    auto gi = parse_double(gi_s);
    if (!ch || !dci || !dcq || !ph || !gi) {
        return make_error(ErrorCode::CalibrationError,
                          "Invalid numeric field in IQDC entry: " + line);
    }
    upsert_channel_iq_dc(
        dst, ChannelIqDc{*ch, ComplexF(static_cast<float>(*dci), static_cast<float>(*dcq)),
                         *gi, *ph});
    return {};
}

[[nodiscard]] inline Result<void> parse_power_csv_line(const std::string& val,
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
    dst.push_back(CalPoint2D{*f, *g, *o, ch});
    return {};
}

[[nodiscard]] inline Result<void> parse_ceiling_csv_line(const std::string& val,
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

} // namespace detail

[[nodiscard]] inline Result<LinearIqCalState> parse_linear_iq_cal_state(
    std::string_view payload_blob) {
    LinearIqCalState st;
    float dc_i = 0.0f;
    float dc_q = 0.0f;
    float tx_dc_i = 0.0f;
    float tx_dc_q = 0.0f;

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

        auto req_double = [&](double& dst) -> Result<void> {
            auto r = parse_double(val);
            if (!r) return make_error(ErrorCode::CalibrationError, r.error().message);
            dst = *r;
            return {};
        };
        auto req_float = [&](float& dst) -> Result<void> {
            auto r = parse_double(val);
            if (!r) return make_error(ErrorCode::CalibrationError, r.error().message);
            dst = static_cast<float>(*r);
            return {};
        };

        Result<void> r{};
        if (key == "freq_ppm") r = req_double(st.freq_ppm);
        else if (key == "dc_i") r = req_float(dc_i);
        else if (key == "dc_q") r = req_float(dc_q);
        else if (key == "iq_gain") r = req_double(st.rx_iq_gain);
        else if (key == "iq_phase") r = req_double(st.rx_iq_phase);
        else if (key == "tx_dc_i") r = req_float(tx_dc_i);
        else if (key == "tx_dc_q") r = req_float(tx_dc_q);
        else if (key == "tx_iq_gain") r = req_double(st.tx_iq_gain);
        else if (key == "tx_iq_phase") r = req_double(st.tx_iq_phase);
        else if (key == "rx_iqdc") r = detail::parse_iqdc_csv_line(val, line, st.rx_iq_channels);
        else if (key == "tx_iqdc") r = detail::parse_iqdc_csv_line(val, line, st.tx_iq_channels);
        else if (key == "rx") r = detail::parse_power_csv_line(val, line, st.rx_table);
        else if (key == "tx") r = detail::parse_power_csv_line(val, line, st.tx_table);
        else if (key == "rx_ceil") r = detail::parse_ceiling_csv_line(val, line, st.rx_gain_ceilings);
        else if (key == "tx_ceil") r = detail::parse_ceiling_csv_line(val, line, st.tx_gain_ceilings);
        if (!r) return std::unexpected(r.error());
    }

    st.rx_dc_offset = ComplexF(dc_i, dc_q);
    st.tx_dc_offset = ComplexF(tx_dc_i, tx_dc_q);
    sort_cal_points_2d(st.rx_table);
    sort_cal_points_2d(st.tx_table);
    return st;
}

[[nodiscard]] inline std::string format_linear_cal_summary(std::uint64_t ver,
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
