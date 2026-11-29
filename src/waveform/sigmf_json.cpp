#include "sigmf_json.hpp"

#include <astrolabe/core/string_utils.hpp>

#include <cctype>
#include <cstddef>
#include <cstdint>
#include <utility>

namespace astrolabe::waveform::detail {

std::string json_escape(const std::string& s) {
    static constexpr char kHex[] = "0123456789abcdef";
    std::string out;
    out.reserve(s.size() + 8);
    for (char c : s) {
        const auto uc = static_cast<unsigned char>(c);
        switch (c) {
        case '"': out += "\\\""; break;
        case '\\': out += "\\\\"; break;
        case '\b': out += "\\b"; break;
        case '\f': out += "\\f"; break;
        case '\n': out += "\\n"; break;
        case '\r': out += "\\r"; break;
        case '\t': out += "\\t"; break;
        default:
            if (uc < 0x20u) {
                out += "\\u00";
                out.push_back(kHex[(uc >> 4) & 0x0Fu]);
                out.push_back(kHex[uc & 0x0Fu]);
            } else {
                out.push_back(c);
            }
            break;
        }
    }
    return out;
}


namespace {

class MiniSigMfJsonParser {
public:
    explicit MiniSigMfJsonParser(std::string_view src) : src_(src) {}

    bool parse_global(SigMfGlobalFields& out) {
        skip_ws();
        if (!consume('{')) return false;
        bool found_global = false;
        bool closed = false;
        skip_ws();
        if (peek() == '}') {
            ++pos_;
            return false;
        }
        while (pos_ < src_.size()) {
            skip_ws();
            std::string key;
            if (!parse_string(key)) return false;
            skip_ws();
            if (!consume(':')) return false;
            skip_ws();
            if (key == "global") {
                if (!parse_global_object(out)) return false;
                found_global = true;
            } else {
                if (!skip_value(0)) return false;
            }
            skip_ws();
            if (consume(',')) continue;
            if (consume('}')) {
                closed = true;
                break;
            }
            return false;
        }
        if (!closed || !found_global) return false;
        skip_ws();
        return pos_ == src_.size();
    }

private:
    static constexpr int kMaxDepth = 32;

    char peek() const noexcept { return (pos_ < src_.size()) ? src_[pos_] : '\0'; }

    void skip_ws() noexcept {
        while (pos_ < src_.size() && std::isspace(static_cast<unsigned char>(src_[pos_]))) {
            ++pos_;
        }
    }

    bool consume(char ch) noexcept {
        if (pos_ < src_.size() && src_[pos_] == ch) {
            ++pos_;
            return true;
        }
        return false;
    }

    bool parse_string(std::string& out) {
        if (!consume('"')) return false;
        out.clear();
        while (pos_ < src_.size()) {
            const char c = src_[pos_++];
            if (c == '"') return true;
            if (static_cast<unsigned char>(c) < 0x20u) return false;
            if (c == '\\') {
                if (pos_ >= src_.size()) return false;
                const char esc = src_[pos_++];
                switch (esc) {
                case '"': out.push_back('"'); break;
                case '\\': out.push_back('\\'); break;
                case '/': out.push_back('/'); break;
                case 'b': out.push_back('\b'); break;
                case 'f': out.push_back('\f'); break;
                case 'n': out.push_back('\n'); break;
                case 'r': out.push_back('\r'); break;
                case 't': out.push_back('\t'); break;
                case 'u': {
                    if (pos_ + 4 > src_.size()) return false;
                    std::uint32_t cp = 0;
                    for (int i = 0; i < 4; ++i) {
                        const char h = src_[pos_++];
                        cp <<= 4;
                        if (h >= '0' && h <= '9') cp |= static_cast<std::uint32_t>(h - '0');
                        else if (h >= 'a' && h <= 'f') cp |= static_cast<std::uint32_t>(h - 'a' + 10);
                        else if (h >= 'A' && h <= 'F') cp |= static_cast<std::uint32_t>(h - 'A' + 10);
                        else return false;
                    }
                    out.push_back((cp < 0x80u) ? static_cast<char>(cp) : '?');
                    break;
                }
                default: return false;
                }
            } else {
                out.push_back(c);
            }
        }
        return false;
    }

    bool parse_number(double& out) {
        const std::size_t start = pos_;
        if (peek() == '-') ++pos_;
        if (pos_ >= src_.size() || !std::isdigit(static_cast<unsigned char>(src_[pos_]))) {
            return false;
        }
        while (pos_ < src_.size() && std::isdigit(static_cast<unsigned char>(src_[pos_]))) ++pos_;
        if (peek() == '.') {
            ++pos_;
            if (pos_ >= src_.size() || !std::isdigit(static_cast<unsigned char>(src_[pos_]))) {
                return false;
            }
            while (pos_ < src_.size() && std::isdigit(static_cast<unsigned char>(src_[pos_]))) {
                ++pos_;
            }
        }
        if (peek() == 'e' || peek() == 'E') {
            ++pos_;
            if (peek() == '+' || peek() == '-') ++pos_;
            if (pos_ >= src_.size() || !std::isdigit(static_cast<unsigned char>(src_[pos_]))) {
                return false;
            }
            while (pos_ < src_.size() && std::isdigit(static_cast<unsigned char>(src_[pos_]))) {
                ++pos_;
            }
        }
        auto parsed = parse_double(src_.substr(start, pos_ - start));
        if (!parsed) return false;
        out = *parsed;
        return true;
    }

    bool skip_value(int depth) {
        if (depth > kMaxDepth) return false;
        skip_ws();
        const char c = peek();
        if (c == '"') {
            std::string tmp;
            return parse_string(tmp);
        }
        if (c == '{') {
            ++pos_;
            skip_ws();
            if (consume('}')) return true;
            while (pos_ < src_.size()) {
                skip_ws();
                std::string k;
                if (!parse_string(k)) return false;
                skip_ws();
                if (!consume(':')) return false;
                if (!skip_value(depth + 1)) return false;
                skip_ws();
                if (consume(',')) continue;
                return consume('}');
            }
            return false;
        }
        if (c == '[') {
            ++pos_;
            skip_ws();
            if (consume(']')) return true;
            while (pos_ < src_.size()) {
                if (!skip_value(depth + 1)) return false;
                skip_ws();
                if (consume(',')) continue;
                return consume(']');
            }
            return false;
        }
        if (c == 't' && src_.substr(pos_, 4) == "true") { pos_ += 4; return true; }
        if (c == 'f' && src_.substr(pos_, 5) == "false") { pos_ += 5; return true; }
        if (c == 'n' && src_.substr(pos_, 4) == "null") { pos_ += 4; return true; }
        double num = 0.0;
        return parse_number(num);
    }

    bool parse_global_object(SigMfGlobalFields& out) {
        if (!consume('{')) return false;
        skip_ws();
        if (consume('}')) return true;
        while (pos_ < src_.size()) {
            skip_ws();
            std::string key;
            if (!parse_string(key)) return false;
            skip_ws();
            if (!consume(':')) return false;
            skip_ws();
            const char c = peek();
            if (c == '"') {
                std::string val;
                if (!parse_string(val)) return false;
                out.strings[std::move(key)] = std::move(val);
            } else if (c == '-' || std::isdigit(static_cast<unsigned char>(c))) {
                double val = 0.0;
                if (!parse_number(val)) return false;
                out.numbers[std::move(key)] = val;
            } else {
                if (!skip_value(1)) return false;
            }
            skip_ws();
            if (consume(',')) continue;
            return consume('}');
        }
        return false;
    }

    std::string_view src_;
    std::size_t pos_{0};
};

} // namespace

bool parse_sigmf_global_json(std::string_view src, SigMfGlobalFields& out) {
    MiniSigMfJsonParser parser(src);
    return parser.parse_global(out);
}

} // namespace astrolabe::waveform::detail
