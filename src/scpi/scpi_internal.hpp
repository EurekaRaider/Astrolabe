#pragma once

#include <astrolabe/core/string_utils.hpp>
#include <astrolabe/core/types.hpp>
#include <astrolabe/scpi/scpi_parser.hpp>

#include <iomanip>
#include <locale>
#include <optional>
#include <sstream>
#include <string>
#include <string_view>
#include <vector>

namespace astrolabe::scpi::detail {

[[nodiscard]] inline std::string fmt_double(double v, int prec = 6) {
    std::ostringstream oss;
    oss.imbue(std::locale::classic());
    oss << std::fixed << std::setprecision(prec) << v;
    return oss.str();
}

[[nodiscard]] inline int map_cal_scpi_err(ErrorCode code) noexcept {
    if (code == ErrorCode::DynamicRangeOverload || code == ErrorCode::DynamicRangeUnderload ||
        code == ErrorCode::HardwareCapabilityExceeded) {
        return -222;
    }
    return -200;
}

[[nodiscard]] inline bool is_auto_loss_mode(std::string_view raw) {
    const std::string mode = to_upper(trim(raw));
    return mode == "AUTO" || mode == "TABLE" || mode == "TABL" || mode == "OFF";
}

[[nodiscard]] inline bool match(const ScpiCommand& cmd, std::size_t idx, std::string_view pat) {
    return idx < cmd.header_nodes.size() && ScpiParser::match_mnemonic(cmd.header_nodes[idx], pat);
}

[[nodiscard]] inline std::optional<bool> parse_scpi_bool(std::string_view raw) {
    const std::string u = to_upper(trim(raw));
    if (u == "ON" || u == "1" || u == "TRUE") return true;
    if (u == "OFF" || u == "0" || u == "FALSE") return false;
    return std::nullopt;
}

[[nodiscard]] inline std::string format_channels_plus(const std::vector<std::size_t>& chs) {
    if (chs.empty()) return "0";
    std::ostringstream oss;
    for (std::size_t i = 0; i < chs.size(); ++i) {
        if (i > 0) oss << '+';
        oss << chs[i];
    }
    return oss.str();
}

} // namespace astrolabe::scpi::detail
