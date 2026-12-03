#include <astrolabe/core/string_utils.hpp>
#include <astrolabe/scpi/scpi_parser.hpp>

#include <cctype>

namespace astrolabe::scpi {

namespace {

std::vector<std::string> split_preserving_quotes(std::string_view s,
                                                 char delim,
                                                 bool* unterminated_quote_out = nullptr) {
    std::vector<std::string> out;
    std::string cur;
    char quote_char = '\0';
    for (std::size_t i = 0; i < s.size(); ++i) {
        const char c = s[i];
        if (quote_char != '\0') {
            cur.push_back(c);
            if (c == quote_char) {
                if (i + 1 < s.size() && s[i + 1] == quote_char) {
                    cur.push_back(s[++i]);
                } else {
                    quote_char = '\0';
                }
            }
        } else if (c == '"' || c == '\'') {
            quote_char = c;
            cur.push_back(c);
        } else if (c == delim) {
            out.push_back(trim(cur));
            cur.clear();
        } else {
            cur.push_back(c);
        }
    }
    if (unterminated_quote_out) {
        *unterminated_quote_out = (quote_char != '\0');
    }
    const std::string last = trim(cur);
    if (!last.empty()) {
        out.push_back(last);
    }
    return out;
}

std::string strip_quotes(std::string s) {
    if (s.size() >= 2 && ((s.front() == '"' && s.back() == '"') ||
                          (s.front() == '\'' && s.back() == '\''))) {
        const char q = s.front();
        std::string unescaped;
        unescaped.reserve(s.size() - 2);
        for (std::size_t i = 1; i + 1 < s.size(); ++i) {
            if (s[i] == q && i + 2 < s.size() && s[i + 1] == q) {
                unescaped.push_back(q);
                ++i;
            } else {
                unescaped.push_back(s[i]);
            }
        }
        return unescaped;
    }
    return s;
}

} // namespace

std::vector<ScpiCommand> ScpiParser::parse_line(std::string_view line) {
    std::vector<ScpiCommand> commands;
    bool line_unterminated = false;
    const auto parts = split_preserving_quotes(line, ';', &line_unterminated);

    for (std::size_t p_idx = 0; p_idx < parts.size(); ++p_idx) {
        const auto& part = parts[p_idx];
        if (part.empty()) continue;

        ScpiCommand cmd;
        std::size_t sp = 0;
        while (sp < part.size() && !std::isspace(static_cast<unsigned char>(part[sp]))) {
            ++sp;
        }
        std::string header = part.substr(0, sp);
        std::string arg_str = (sp < part.size()) ? trim(part.substr(sp)) : "";

        if (!header.empty() && header.back() == '?') {
            cmd.is_query = true;
            header.pop_back();
        } else if (!arg_str.empty() && arg_str.front() == '?') {
            cmd.is_query = true;
            arg_str = trim(std::string_view(arg_str).substr(1));
        }

        if (!header.empty() && header.front() == ':') {
            cmd.has_leading_colon = true;
            header.erase(header.begin());
        }

        if (header.empty() || header.front() == ':' || header.back() == ':' ||
            header.find("::") != std::string::npos) {
            cmd.syntax_error = true;
            cmd.error_detail = "Invalid SCPI header syntax";
        }

        std::size_t pos = 0;
        while (pos < header.size()) {
            const std::size_t colon = header.find(':', pos);
            const std::string node = (colon == std::string::npos)
                                         ? header.substr(pos)
                                         : header.substr(pos, colon - pos);
            if (!node.empty()) {
                cmd.header_nodes.push_back(to_upper(node));
            }
            if (colon == std::string::npos) break;
            pos = colon + 1;
        }

        if (!arg_str.empty()) {
            bool arg_unterminated = false;
            for (auto& a : split_preserving_quotes(arg_str, ',', &arg_unterminated)) {
                cmd.args.push_back(strip_quotes(std::move(a)));
            }
            if (arg_unterminated) {
                cmd.syntax_error = true;
                cmd.error_detail = "Unterminated quoted string in SCPI parameter";
            }
        } else if (line_unterminated && p_idx + 1 == parts.size()) {
            cmd.syntax_error = true;
            cmd.error_detail = "Unterminated quoted string in SCPI header";
        }

        if (cmd.syntax_error && cmd.header_nodes.empty()) {
            cmd.header_nodes.emplace_back("<INVALID>");
        }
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

bool ScpiParser::match_mnemonic(std::string_view token, std::string_view pattern) {
    std::string short_form;
    std::string long_form;
    for (char c : pattern) {
        if (std::isupper(static_cast<unsigned char>(c)) ||
            std::isdigit(static_cast<unsigned char>(c)) || c == '*') {
            short_form.push_back(c);
        }
        long_form.push_back(static_cast<char>(std::toupper(static_cast<unsigned char>(c))));
    }

    const std::string upper_tok = to_upper(token);
    return upper_tok == short_form || upper_tok == long_form;
}

std::optional<std::uint64_t> ScpiParser::match_indexed_mnemonic(std::string_view token,
                                                                std::string_view base_pattern) {
    std::size_t digit_pos = token.size();
    while (digit_pos > 0 && std::isdigit(static_cast<unsigned char>(token[digit_pos - 1]))) {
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
        // IEEE 488.2 definite-length header holds at most 9 digits (< 1 GB);
        // fall back to indefinite-length #0 framing rather than emitting an invalid ASCII digit.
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
