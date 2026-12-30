#pragma once

#include "scpi_numeric.hpp"

#include <astrolabe/core/string_utils.hpp>
#include <astrolabe/core/types.hpp>
#include <astrolabe/plugin/standard_module.hpp>
#include <astrolabe/scpi/scpi_parser.hpp>

#include <algorithm>
#include <array>
#include <charconv>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <optional>
#include <string>
#include <string_view>
#include <system_error>
#include <vector>

namespace astrolabe::scpi::detail {

[[nodiscard]] inline bool contains_ascii_control(std::string_view sv) noexcept {
    for (unsigned char c : sv) {
        if (c < 0x20u || c == 0x7Fu) return true;
    }
    return false;
}

[[nodiscard]] inline std::string fmt_double(double val, int prec = 6) {
    const int clamped_prec = std::clamp(prec, 0, 12);
    if (std::isnan(val)) return "nan";
    if (std::isinf(val)) return (val < 0.0) ? "-inf" : "inf";
    std::array<char, 64> buf{};
    const auto [ptr, ec] = std::to_chars(buf.data(), buf.data() + buf.size(), val,
                                         std::chars_format::fixed, clamped_prec);
    if (ec == std::errc{}) {
        return std::string(buf.data(), static_cast<std::size_t>(ptr - buf.data()));
    }
    const int n = std::snprintf(buf.data(), buf.size(), "%.*f", clamped_prec, val);
    return (n > 0) ? std::string(buf.data(), std::min<std::size_t>(buf.size() - 1, n)) : "0";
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

[[nodiscard]] inline int parse_optional_scpi_db(std::string_view raw,
                                                const char* err_msg,
                                                std::optional<double>& dst_db,
                                                std::string& err_msg_out) {
    if (is_auto_loss_mode(raw)) {
        dst_db.reset();
        return 0;
    }
    const auto val_db = parse_scpi_db(raw);
    if (!val_db) {
        err_msg_out = (val_db.scpi_error == -131) ? val_db.error_msg : std::string(err_msg);
        return val_db.scpi_error;
    }
    dst_db = *val_db;
    return 0;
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
    std::string out;
    for (std::size_t i = 0; i < chs.size(); ++i) {
        if (i > 0) out.push_back('+');
        out.append(std::to_string(chs[i]));
    }
    return out;
}

[[nodiscard]] inline std::optional<std::string> normalize_fixture_port_token(
    std::string_view raw_tok,
    std::size_t default_one_based_idx = 0,
    std::size_t max_ports = 64) {
    const std::string tok = to_upper(trim(raw_tok));
    if (tok.empty()) return std::nullopt;
    if (default_one_based_idx >= 1 && default_one_based_idx <= max_ports) {
        if (ScpiParser::match_mnemonic(tok, "PORT")) {
            return "PORT" + std::to_string(default_one_based_idx);
        }
        if (ScpiParser::match_mnemonic(tok, "VSA")) {
            return "VSA" + std::to_string(default_one_based_idx);
        }
        if (ScpiParser::match_mnemonic(tok, "VSG")) {
            return "VSG" + std::to_string(default_one_based_idx);
        }
    }
    for (const auto& [pat, canon] :
         std::array<std::pair<std::string_view, const char*>, 3>{{
             {"PORT", "PORT"},
             {"VSA", "VSA"},
             {"VSG", "VSG"},
         }}) {
        if (const auto idx = ScpiParser::match_indexed_mnemonic(tok, pat);
            idx && *idx >= 1 && *idx <= max_ports) {
            return std::string(canon) + std::to_string(*idx);
        }
    }
    return std::nullopt;
}

// Shared fixture ID validator matching Web API: 1..64 chars restricted to [A-Za-z0-9_.-].
[[nodiscard]] inline std::optional<std::string> validate_scpi_fixture_id(std::string_view raw) {
    if (contains_ascii_control(raw)) return std::nullopt;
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

inline void merge_semicolon_kv_tokens(std::string_view raw_kv,
                                      ParameterMap& params,
                                      const IStandardModule* mod) {
    ParameterMap incoming;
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
                merge_plain_param_entry(incoming, key, val);
            }
        }
        if (semi == std::string_view::npos) break;
        pos = semi + 1;
    }
    if (mod != nullptr) {
        mod->merge_param_map(params, incoming);
    } else {
        for (const auto& [k, v] : incoming) {
            merge_plain_param_entry(params, k, v);
        }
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
    if (digit_ch == '0') {
        return {BinaryBlockScan::Malformed, 0};
    }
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

// Queries that mutate hardware/calibration/file/measurement state must NOT execute after a prior
// error on the same compound SCPI line; non-mutating and undefined queries still dispatch safely.
[[nodiscard]] inline bool is_mutating_scpi_query(const ScpiCommand& cmd,
                                                 bool is_std_prefix) noexcept {
    if (!cmd.is_query || cmd.syntax_error || cmd.header_nodes.empty()) return false;
    if (match(cmd, 0, "CALibration")) {
        if (match_leaf(cmd, 1, "COMMit")) return true;
        return (match(cmd, 1, "VSA") || match(cmd, 1, "VSG") || match(cmd, 1, "FREQuency")) &&
               match_leaf(cmd, 2, "MEASure");
    }
    if (match(cmd, 0, "ROUTe") && match(cmd, 1, "INSTance") && match(cmd, 2, "PARallel") &&
        match_leaf(cmd, 3, "RUN")) {
        return true;
    }
    if (match(cmd, 0, "VSG") && match(cmd, 1, "WAVEform") && match_leaf(cmd, 2, "GENerate")) {
        return true;
    }
    if (match(cmd, 0, "VSA") && match(cmd, 1, "SPECtrum") && match_leaf(cmd, 2, "STITch")) {
        return true;
    }
    return is_std_prefix && match(cmd, 1, "MASK") && match_leaf(cmd, 2, "STITch");
}

} // namespace astrolabe::scpi::detail
