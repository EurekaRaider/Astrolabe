#include "scpi_internal.hpp"

#include <astrolabe/core/string_utils.hpp>
#include <astrolabe/scpi/scpi_parser.hpp>

#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace astrolabe::scpi {

namespace {

struct SplitSegment {
    std::string text;
    std::size_t protected_tail_end{0};
    bool malformed_block{false};
};

[[nodiscard]] bool is_ascii_alpha(char c) noexcept {
    return (c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z');
}

[[nodiscard]] bool is_valid_header_node(std::string_view node, bool allow_leading_star) noexcept {
    if (node.empty()) return false;
    std::size_t idx = 0;
    if (node[0] == '*') {
        if (!allow_leading_star || node.size() < 2) return false;
        idx = 1;
    }
    if (!is_ascii_alpha(node[idx])) return false;
    for (std::size_t i = idx + 1; i < node.size(); ++i) {
        const char c = node[i];
        if (!is_ascii_alpha(c) && !is_ascii_digit(c) && c != '_') {
            return false;
        }
    }
    return true;
}

void flush_split_segment(std::vector<SplitSegment>& out,
                         std::string& cur,
                         std::size_t& protected_end,
                         bool& malformed_blk,
                         bool keep_empty_segments) {
    std::size_t ltrim_count = 0;
    while (ltrim_count < cur.size() && is_ascii_space(cur[ltrim_count])) ++ltrim_count;
    const std::string_view trimmed = detail::trim_view_protecting_tail(cur, protected_end);
    const std::size_t adj_protected =
        (protected_end > ltrim_count) ? std::min(trimmed.size(), protected_end - ltrim_count) : 0;
    if (keep_empty_segments || !trimmed.empty() || malformed_blk) {
        out.push_back(SplitSegment{std::string(trimmed), adj_protected, malformed_blk});
    }
    cur.clear();
    protected_end = 0;
    malformed_blk = false;
}

std::vector<SplitSegment> split_preserving_quotes_and_blocks(
    std::string_view sv,
    char delim,
    bool keep_empty_segments,
    bool* unterminated_quote_out) {
    std::vector<SplitSegment> out;
    std::string cur;
    std::size_t protected_end = 0;
    bool malformed_blk = false;
    char quote_char = '\0';

    for (std::size_t i = 0; i < sv.size(); ++i) {
        const char c = sv[i];
        if (quote_char != '\0') {
            cur.push_back(c);
            if (c == quote_char) {
                if (i + 1 < sv.size() && sv[i + 1] == quote_char) cur.push_back(sv[++i]);
                else quote_char = '\0';
            }
            continue;
        }
        if (c == '"' || c == '\'') {
            quote_char = c;
            cur.push_back(c);
        } else if (c == '#') {
            const auto blk = detail::inspect_definite_binary_block(sv, i);
            if (blk.status == detail::BinaryBlockScan::Valid) {
                cur.append(sv.substr(i, blk.total_bytes));
                protected_end = cur.size();
                i += blk.total_bytes - 1;
            } else {
                if (blk.status != detail::BinaryBlockScan::NotBlock) malformed_blk = true;
                cur.push_back(c);
            }
        } else if (c == delim) {
            flush_split_segment(out, cur, protected_end, malformed_blk, keep_empty_segments);
        } else {
            cur.push_back(c);
        }
    }

    if (unterminated_quote_out != nullptr) *unterminated_quote_out = (quote_char != '\0');
    flush_split_segment(out, cur, protected_end, malformed_blk, keep_empty_segments);
    return out;
}

bool decode_argument_token(const SplitSegment& seg,
                           std::string& out_arg,
                           std::string& err_out,
                           bool& block_err_out) {
    block_err_out = false;
    if (seg.malformed_block) {
        block_err_out = true;
        err_out = "Malformed or truncated IEEE 488.2 binary block";
        return false;
    }
    if (seg.text.empty()) {
        err_out = "Empty comma-separated SCPI parameter";
        return false;
    }
    // Definite-length binary block argument: preserve exact raw bytes without quote stripping.
    if (seg.text.front() == '#') {
        const auto blk = detail::inspect_definite_binary_block(seg.text, 0);
        if (blk.status == detail::BinaryBlockScan::Valid && blk.total_bytes == seg.text.size()) {
            out_arg = seg.text;
            return true;
        }
        if (blk.status != detail::BinaryBlockScan::NotBlock) {
            block_err_out = true;
            err_out = "Malformed IEEE 488.2 binary block parameter";
            return false;
        }
    }

    const char front_c = seg.text.front();
    if (front_c == '"' || front_c == '\'') {
        if (seg.text.size() < 2 || seg.text.back() != front_c) {
            err_out = "Malformed quoted SCPI parameter";
            return false;
        }
        std::string unescaped;
        unescaped.reserve(seg.text.size() - 2);
        for (std::size_t i = 1; i + 1 < seg.text.size(); ++i) {
            if (seg.text[i] == front_c) {
                if (i + 2 < seg.text.size() && seg.text[i + 1] == front_c) {
                    unescaped.push_back(front_c);
                    ++i;
                } else {
                    err_out = "Unexpected trailing characters after quoted SCPI parameter";
                    return false;
                }
            } else {
                unescaped.push_back(seg.text[i]);
            }
        }
        out_arg = std::move(unescaped);
        return true;
    }

    if (seg.text.find_first_of("\"'") != std::string::npos) {
        err_out = "Unquoted SCPI parameter contains unexpected quote character";
        return false;
    }
    if (seg.protected_tail_end > 0) {
        block_err_out = true;
        err_out = "Binary block cannot be embedded inside an unquoted SCPI parameter";
        return false;
    }
    out_arg = seg.text;
    return true;
}

void parse_header_nodes(std::string_view raw_header, ScpiCommand& cmd) {
    if (raw_header.find_first_of("\"'#") != std::string_view::npos) {
        cmd.syntax_error = true;
        cmd.error_detail = "Quotes or block delimiters are not permitted in SCPI header";
    }
    if (!raw_header.empty() && raw_header.front() == ':') {
        cmd.has_leading_colon = true;
        raw_header.remove_prefix(1);
    }
    if (raw_header.empty() || raw_header.front() == ':' || raw_header.back() == ':' ||
        raw_header.find("::") != std::string_view::npos) {
        cmd.syntax_error = true;
        if (cmd.error_detail.empty()) {
            cmd.error_detail = "Invalid SCPI header syntax";
        }
    }

    const bool has_colon = (raw_header.find(':') != std::string_view::npos);
    std::size_t pos = 0;
    while (pos < raw_header.size()) {
        const std::size_t colon = raw_header.find(':', pos);
        const std::string_view node = (colon == std::string_view::npos)
                                          ? raw_header.substr(pos)
                                          : raw_header.substr(pos, colon - pos);
        if (!node.empty()) {
            const bool allow_star =
                cmd.header_nodes.empty() && !cmd.has_leading_colon && !has_colon;
            if (!is_valid_header_node(node, allow_star) && !cmd.syntax_error) {
                cmd.syntax_error = true;
                cmd.error_detail = "Invalid character in SCPI header mnemonic";
            }
            cmd.header_nodes.push_back(to_upper(node));
        }
        if (colon == std::string_view::npos) break;
        pos = colon + 1;
    }
}

[[nodiscard]] std::string_view advance_and_trim_protected(
    std::string_view sv,
    std::size_t skip_prefix,
    std::size_t& protected_end) noexcept {
    if (skip_prefix >= sv.size()) {
        protected_end = 0;
        return {};
    }
    sv.remove_prefix(skip_prefix);
    protected_end = (protected_end > skip_prefix) ? (protected_end - skip_prefix) : 0;
    std::size_t ltrim = 0;
    while (ltrim < sv.size() && is_ascii_space(sv[ltrim])) {
        ++ltrim;
    }
    const std::string_view out = detail::trim_view_protecting_tail(sv, protected_end);
    protected_end = (protected_end > ltrim) ? std::min(out.size(), protected_end - ltrim) : 0;
    return out;
}

ScpiCommand parse_single_segment(const SplitSegment& part, bool trailing_unterminated_quote) {
    ScpiCommand cmd;
    std::size_t sp = 0;
    while (sp < part.text.size() && !is_ascii_space(part.text[sp])) {
        ++sp;
    }
    std::string_view header_sv(part.text.data(), sp);
    std::size_t arg_protected = part.protected_tail_end;
    std::string_view arg_sv = advance_and_trim_protected(part.text, sp, arg_protected);

    if (!header_sv.empty() && header_sv.back() == '?') {
        cmd.is_query = true;
        header_sv.remove_suffix(1);
    } else if (!arg_sv.empty() && arg_sv.front() == '?' &&
               (arg_sv.size() == 1 || is_ascii_space(arg_sv[1]))) {
        cmd.is_query = true;
        arg_sv = advance_and_trim_protected(arg_sv, 1, arg_protected);
    }

    parse_header_nodes(header_sv, cmd);

    if (part.malformed_block && !cmd.syntax_error) {
        cmd.syntax_error = true;
        cmd.block_data_error = true;
        cmd.error_detail = "Malformed or truncated IEEE 488.2 binary block";
    }

    if (!arg_sv.empty()) {
        bool arg_unterminated = false;
        const auto raw_args = split_preserving_quotes_and_blocks(
            arg_sv, ',', /*keep_empty_segments=*/true, &arg_unterminated);
        if (arg_unterminated && !cmd.syntax_error) {
            cmd.syntax_error = true;
            cmd.error_detail = "Unterminated quoted string in SCPI parameter";
        }
        for (const auto& seg : raw_args) {
            std::string decoded;
            std::string arg_err;
            bool blk_err = false;
            if (!decode_argument_token(seg, decoded, arg_err, blk_err)) {
                if (!cmd.syntax_error) {
                    cmd.syntax_error = true;
                    cmd.block_data_error = blk_err;
                    cmd.error_detail = std::move(arg_err);
                }
            }
            cmd.args.push_back(std::move(decoded));
        }
    } else if (trailing_unterminated_quote && !cmd.syntax_error) {
        cmd.syntax_error = true;
        cmd.error_detail = "Unterminated quoted string in SCPI header";
    }

    if (cmd.syntax_error && cmd.header_nodes.empty()) {
        cmd.header_nodes.emplace_back("<INVALID>");
    }
    return cmd;
}

} // namespace

std::vector<ScpiCommand> ScpiParser::parse_line(std::string_view line) {
    std::vector<ScpiCommand> commands;
    if (trim_view(line).empty()) {
        return commands;
    }
    bool line_unterminated = false;
    const auto parts = split_preserving_quotes_and_blocks(
        line, ';', /*keep_empty_segments=*/true, &line_unterminated);

    for (std::size_t p_idx = 0; p_idx < parts.size(); ++p_idx) {
        if (parts[p_idx].text.empty() && !parts[p_idx].malformed_block) {
            ScpiCommand bad;
            bad.syntax_error = true;
            bad.error_detail = "Empty SCPI compound command unit";
            bad.header_nodes.emplace_back("<INVALID>");
            commands.push_back(std::move(bad));
            continue;
        }
        const bool is_last = (p_idx + 1 == parts.size());
        ScpiCommand cmd = parse_single_segment(parts[p_idx], line_unterminated && is_last);
        if (!cmd.header_nodes.empty()) {
            commands.push_back(std::move(cmd));
        }
    }
    return commands;
}

std::vector<ScpiCommand> ScpiParser::resolve_compound_commands(
    const std::vector<ScpiCommand>& raw_cmds) {
    std::vector<ScpiCommand> out;
    out.reserve(raw_cmds.size());
    std::vector<std::string> active_prefix;

    for (const auto& cmd : raw_cmds) {
        if (cmd.header_nodes.empty()) {
            continue;
        }
        if (cmd.syntax_error) {
            out.push_back(cmd);
            continue;
        }
        ScpiCommand resolved = cmd;
        if (cmd.header_nodes[0][0] != '*') {
            if (!cmd.has_leading_colon && !active_prefix.empty()) {
                resolved.header_nodes.clear();
                resolved.header_nodes.reserve(active_prefix.size() + cmd.header_nodes.size());
                resolved.header_nodes.insert(resolved.header_nodes.end(), active_prefix.begin(),
                                             active_prefix.end());
                resolved.header_nodes.insert(resolved.header_nodes.end(), cmd.header_nodes.begin(),
                                             cmd.header_nodes.end());
            }
            resolved.has_leading_colon = true;
            if (resolved.header_nodes.size() >= 2) {
                active_prefix.assign(resolved.header_nodes.begin(),
                                     resolved.header_nodes.end() - 1);
            } else {
                active_prefix.clear();
            }
        }
        out.push_back(std::move(resolved));
    }
    return out;
}

bool ScpiParser::match_mnemonic(std::string_view token, std::string_view pattern) noexcept {
    if (token.empty() || pattern.empty()) {
        return false;
    }
    if (token.size() == pattern.size()) {
        bool exact_long = true;
        for (std::size_t i = 0; i < pattern.size(); ++i) {
            if (ascii_to_upper(token[i]) != ascii_to_upper(pattern[i])) {
                exact_long = false;
                break;
            }
        }
        if (exact_long) return true;
    }

    std::size_t tok_idx = 0;
    for (char pc : pattern) {
        if (pc >= 'a' && pc <= 'z') {
            continue;
        }
        if (tok_idx >= token.size() || ascii_to_upper(token[tok_idx]) != pc) {
            return false;
        }
        ++tok_idx;
    }
    return tok_idx == token.size();
}

std::optional<std::uint64_t> ScpiParser::match_indexed_mnemonic(std::string_view token,
                                                                std::string_view base_pattern) {
    std::size_t digit_pos = token.size();
    while (digit_pos > 0 && is_ascii_digit(token[digit_pos - 1])) {
        --digit_pos;
    }
    if (digit_pos == 0 || digit_pos == token.size()) {
        return std::nullopt;
    }
    if (!match_mnemonic(token.substr(0, digit_pos), base_pattern)) {
        return std::nullopt;
    }
    const auto idx = parse_u64(token.substr(digit_pos));
    return idx ? std::optional<std::uint64_t>(*idx) : std::nullopt;
}

std::string ScpiParser::format_binary_block(std::span<const std::byte> data) {
    const std::string len_str = std::to_string(data.size());
    std::string out;
    if (len_str.size() > 9) {
        out.reserve(2 + data.size());
        out.append("#0");
        out.append(reinterpret_cast<const char*>(data.data()), data.size());
        return out;
    }
    out.reserve(2 + len_str.size() + data.size());
    out.push_back('#');
    out.push_back(static_cast<char>('0' + len_str.size()));
    out.append(len_str);
    out.append(reinterpret_cast<const char*>(data.data()), data.size());
    return out;
}

} // namespace astrolabe::scpi
