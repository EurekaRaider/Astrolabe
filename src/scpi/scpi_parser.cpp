#include <astrolabe/scpi/scpi_parser.hpp>

#include <cctype>

namespace astrolabe::scpi {

namespace {

std::string trim(std::string_view sv) {
    std::size_t start = 0;
    while (start < sv.size() && std::isspace(static_cast<unsigned char>(sv[start]))) {
        ++start;
    }
    std::size_t end = sv.size();
    while (end > start && std::isspace(static_cast<unsigned char>(sv[end - 1]))) {
        --end;
    }
    return std::string(sv.substr(start, end - start));
}

std::string to_upper(std::string s) {
    for (char& c : s) {
        c = static_cast<char>(std::toupper(static_cast<unsigned char>(c)));
    }
    return s;
}

std::vector<std::string> split_preserving_quotes(std::string_view s, char delim) {
    std::vector<std::string> out;
    std::string cur;
    bool in_quotes = false;
    for (std::size_t i = 0; i < s.size(); ++i) {
        const char c = s[i];
        if (c == '"') {
            in_quotes = !in_quotes;
            cur.push_back(c);
        } else if (c == delim && !in_quotes) {
            out.push_back(trim(cur));
            cur.clear();
        } else {
            cur.push_back(c);
        }
    }
    const std::string last = trim(cur);
    if (!last.empty()) {
        out.push_back(last);
    }
    return out;
}

std::string strip_quotes(std::string s) {
    if (s.size() >= 2 && s.front() == '"' && s.back() == '"') {
        return s.substr(1, s.size() - 2);
    }
    return s;
}

} // namespace

std::vector<ScpiCommand> ScpiParser::parse_line(std::string_view line) {
    std::vector<ScpiCommand> commands;
    const auto parts = split_preserving_quotes(line, ';');

    for (const auto& part : parts) {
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
        }
        if (!header.empty() && header.front() == ':') {
            header.erase(header.begin());
        }

        // Split header by ':'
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
            for (auto& a : split_preserving_quotes(arg_str, ',')) {
                cmd.args.push_back(strip_quotes(std::move(a)));
            }
        }

        if (!cmd.header_nodes.empty()) {
            commands.push_back(std::move(cmd));
        }
    }

    return commands;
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

    std::string upper_tok;
    upper_tok.reserve(token.size());
    for (char c : token) {
        upper_tok.push_back(static_cast<char>(std::toupper(static_cast<unsigned char>(c))));
    }
    return upper_tok == short_form || upper_tok == long_form;
}

std::string ScpiParser::format_binary_block(std::span<const std::byte> data) {
    const std::string len_str = std::to_string(data.size());
    std::string out;
    out.reserve(2 + len_str.size() + data.size());
    out.push_back('#');
    out.push_back(static_cast<char>('0' + len_str.size()));
    out.append(len_str);
    out.append(reinterpret_cast<const char*>(data.data()), data.size());
    return out;
}

} // namespace astrolabe::scpi
