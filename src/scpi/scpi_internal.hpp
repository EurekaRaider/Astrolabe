#pragma once

#include <astrolabe/core/string_utils.hpp>
#include <astrolabe/core/types.hpp>
#include <astrolabe/plugin/standard_module.hpp>
#include <astrolabe/scpi/scpi_parser.hpp>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <iomanip>
#include <locale>
#include <optional>
#include <sstream>
#include <string>
#include <string_view>
#include <vector>

namespace astrolabe::scpi::detail {

[[nodiscard]] inline std::string fmt_double(double val, int prec = 6) {
    std::ostringstream oss;
    oss.imbue(std::locale::classic());
    oss << std::fixed << std::setprecision(prec) << val;
    return oss.str();
}

[[nodiscard]] inline int map_cal_scpi_err(ErrorCode code) noexcept {
    if (code == ErrorCode::DynamicRangeOverload || code == ErrorCode::DynamicRangeUnderload ||
        code == ErrorCode::HardwareCapabilityExceeded) {
        return -222;
    }
    return -200;
}

[[nodiscard]] inline int map_tx_scpi_err(ErrorCode code) noexcept {
    return map_cal_scpi_err(code);
}

[[nodiscard]] inline bool is_auto_loss_mode(std::string_view raw) {
    const std::string mode = to_upper(trim(raw));
    return mode == "AUTO" || mode == "TABLE" || mode == "TABL" || mode == "OFF";
}

[[nodiscard]] inline bool match(const ScpiCommand& cmd,
                                std::size_t idx,
                                std::string_view pat) noexcept {
    return idx < cmd.header_nodes.size() && ScpiParser::match_mnemonic(cmd.header_nodes[idx], pat);
}

[[nodiscard]] inline bool match_leaf(const ScpiCommand& cmd,
                                     std::size_t idx,
                                     std::string_view pat) noexcept {
    return cmd.header_nodes.size() == idx + 1 &&
           ScpiParser::match_mnemonic(cmd.header_nodes[idx], pat);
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

inline void merge_semicolon_kv_tokens(std::string_view raw_kv,
                                      ParameterMap& params,
                                      const IStandardModule* mod) {
    std::size_t pos = 0;
    while (pos <= raw_kv.size()) {
        const std::size_t semi = raw_kv.find(';', pos);
        const std::string_view tok =
            trim_view((semi == std::string_view::npos) ? raw_kv.substr(pos)
                                                       : raw_kv.substr(pos, semi - pos));
        const std::size_t eq = tok.find('=');
        if (eq != std::string_view::npos) {
            const std::string_view key = trim_view(tok.substr(0, eq));
            const std::string_view val = trim_view(tok.substr(eq + 1));
            if (!key.empty()) {
                if (mod != nullptr) {
                    mod->merge_param_entry(params, key, val);
                } else {
                    merge_plain_param_entry(params, key, val);
                }
            }
        }
        if (semi == std::string_view::npos) break;
        pos = semi + 1;
    }
}

enum class BinaryBlockScan : std::uint8_t {
    NotBlock,
    Valid,
    Incomplete,
    Malformed,
};

struct BinaryBlockSpan {
    BinaryBlockScan status{BinaryBlockScan::NotBlock};
    std::size_t total_bytes{0};
};

// Inspect `sv` at `hash_pos` (where sv[hash_pos] == '#' outside quotes) for an IEEE 488.2
// definite-length binary block #<1-9><len><bytes>.
[[nodiscard]] inline BinaryBlockSpan inspect_definite_binary_block(
    std::string_view sv,
    std::size_t hash_pos) noexcept {
    if (hash_pos >= sv.size() || sv[hash_pos] != '#') {
        return {};
    }
    if (hash_pos + 1 >= sv.size()) {
        return {BinaryBlockScan::Incomplete, 0};
    }
    const char digit_ch = sv[hash_pos + 1];
    if (digit_ch < '1' || digit_ch > '9') {
        return {BinaryBlockScan::NotBlock, 0};
    }
    const auto num_digits = static_cast<std::size_t>(digit_ch - '0');
    const std::size_t avail_end = std::min(sv.size(), hash_pos + 2 + num_digits);
    std::size_t payload_bytes = 0;
    for (std::size_t k = hash_pos + 2; k < avail_end; ++k) {
        if (!is_ascii_digit(sv[k])) {
            return {BinaryBlockScan::Malformed, 0};
        }
        payload_bytes = payload_bytes * 10 + static_cast<std::size_t>(sv[k] - '0');
    }
    if (hash_pos + 2 + num_digits > sv.size()) {
        return {BinaryBlockScan::Incomplete, 0};
    }
    const std::size_t total_bytes = 2 + num_digits + payload_bytes;
    if (hash_pos + total_bytes > sv.size()) {
        return {BinaryBlockScan::Incomplete, total_bytes};
    }
    return {BinaryBlockScan::Valid, total_bytes};
}

// Trim outer ASCII whitespace without ever stripping trailing bytes that belong to a binary block.
[[nodiscard]] inline std::string_view trim_view_protecting_tail(
    std::string_view sv,
    std::size_t protected_end) noexcept {
    std::size_t start = 0;
    while (start < sv.size() && is_ascii_space(sv[start])) {
        ++start;
    }
    std::size_t end = sv.size();
    const std::size_t floor_end = std::max(start, std::min(sv.size(), protected_end));
    while (end > floor_end && is_ascii_space(sv[end - 1])) {
        --end;
    }
    return sv.substr(start, end - start);
}

enum class StreamFrameStatus : std::uint8_t {
    LineReady,
    Incomplete,
    Overflow,
};

struct StreamFrameResult {
    StreamFrameStatus status{StreamFrameStatus::Incomplete};
    std::size_t line_len_bytes{0};
    std::size_t consume_bytes{0};
    std::size_t protected_tail_end{0};
};

// Scan a TCP stream buffer or HiSLIP multiline payload for the next '\n' command boundary,
// skipping raw payload bytes (including embedded '\n', ';', ',') inside unquoted #<1-9><len><bytes>.
[[nodiscard]] inline StreamFrameResult scan_next_scpi_line(std::string_view buf,
                                                           std::size_t max_line_bytes,
                                                           bool eof_reached) noexcept {
    char quote_char = '\0';
    std::size_t last_block_end = 0;
    for (std::size_t i = 0; i < buf.size(); ++i) {
        const char c = buf[i];
        if (c == '\n') {
            std::size_t line_end = i;
            if (line_end > last_block_end && buf[line_end - 1] == '\r') {
                --line_end;
            }
            if (line_end > max_line_bytes) {
                return {StreamFrameStatus::Overflow, 0, 0, 0};
            }
            return {StreamFrameStatus::LineReady, line_end, i + 1, last_block_end};
        }
        if (quote_char != '\0') {
            if (c == quote_char) {
                if (i + 1 < buf.size() && buf[i + 1] == quote_char) {
                    ++i;
                } else {
                    quote_char = '\0';
                }
            }
            continue;
        }
        if (c == '"' || c == '\'') {
            quote_char = c;
            continue;
        }
        if (c == '#') {
            const auto blk = inspect_definite_binary_block(buf, i);
            if (blk.status == BinaryBlockScan::Valid) {
                if (i + blk.total_bytes > max_line_bytes) {
                    return {StreamFrameStatus::Overflow, 0, 0, 0};
                }
                last_block_end = i + blk.total_bytes;
                i = last_block_end - 1;
            } else if (blk.status == BinaryBlockScan::Incomplete && !eof_reached) {
                if (blk.total_bytes > 0 && i + blk.total_bytes > max_line_bytes) {
                    return {StreamFrameStatus::Overflow, 0, 0, 0};
                }
                return {StreamFrameStatus::Incomplete, 0, 0, 0};
            }
        }
    }
    if (buf.size() > max_line_bytes) {
        return {StreamFrameStatus::Overflow, 0, 0, 0};
    }
    if (eof_reached && !buf.empty()) {
        std::size_t line_end = buf.size();
        if (line_end > last_block_end && buf[line_end - 1] == '\r') {
            --line_end;
        }
        return {StreamFrameStatus::LineReady, line_end, buf.size(), last_block_end};
    }
    return {StreamFrameStatus::Incomplete, 0, 0, 0};
}

} // namespace astrolabe::scpi::detail
