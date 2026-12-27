#include "json_codec.hpp"

#include <charconv>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <string>
#include <string_view>
#include <system_error>
#include <utility>

namespace astrolabe::web {

namespace {

class Parser {
public:
    explicit Parser(std::string_view src) : src_(src) {}

    [[nodiscard]] Result<JsonValue> parse_root() {
        skip_ws();
        auto val = parse_value(0);
        if (!val) return val;
        skip_ws();
        if (pos_ != src_.size()) {
            return make_error(ErrorCode::InvalidArgument, "Unexpected trailing characters in JSON");
        }
        return val;
    }

private:
    static constexpr int kMaxDepth = 32;

    void skip_ws() noexcept {
        while (pos_ < src_.size()) {
            const char c = src_[pos_];
            if (c == ' ' || c == '\t' || c == '\r' || c == '\n') ++pos_;
            else break;
        }
    }

    [[nodiscard]] Result<JsonValue> parse_value(int depth) {
        if (depth > kMaxDepth) {
            return make_error(ErrorCode::InvalidArgument, "JSON nesting depth exceeded");
        }
        skip_ws();
        if (pos_ >= src_.size()) {
            return make_error(ErrorCode::InvalidArgument, "Unexpected end of JSON input");
        }
        switch (src_[pos_]) {
        case '{':
            return parse_object(depth + 1);
        case '[':
            return parse_array(depth + 1);
        case '"': {
            auto s = parse_string();
            if (!s) return std::unexpected(s.error());
            return JsonValue(std::move(*s));
        }
        case 't':
            if (src_.substr(pos_, 4) == "true") {
                pos_ += 4;
                return JsonValue(true);
            }
            break;
        case 'f':
            if (src_.substr(pos_, 5) == "false") {
                pos_ += 5;
                return JsonValue(false);
            }
            break;
        case 'n':
            if (src_.substr(pos_, 4) == "null") {
                pos_ += 4;
                return JsonValue(nullptr);
            }
            break;
        case '-':
        case '0': case '1': case '2': case '3': case '4':
        case '5': case '6': case '7': case '8': case '9':
            return parse_number();
        default:
            break;
        }
        return make_error(ErrorCode::InvalidArgument, "Unexpected token in JSON");
    }

    [[nodiscard]] Result<JsonValue> parse_object(int depth) {
        ++pos_;
        JsonValue::Object obj;
        skip_ws();
        if (pos_ < src_.size() && src_[pos_] == '}') {
            ++pos_;
            return JsonValue(std::move(obj));
        }
        while (true) {
            skip_ws();
            if (pos_ >= src_.size() || src_[pos_] != '"') {
                return make_error(ErrorCode::InvalidArgument, "Expected string key in JSON object");
            }
            auto k = parse_string();
            if (!k) return std::unexpected(k.error());
            skip_ws();
            if (pos_ >= src_.size() || src_[pos_] != ':') {
                return make_error(ErrorCode::InvalidArgument, "Expected ':' in JSON object");
            }
            ++pos_;
            auto v = parse_value(depth);
            if (!v) return v;
            obj[std::move(*k)] = std::move(*v);
            skip_ws();
            if (pos_ >= src_.size()) {
                return make_error(ErrorCode::InvalidArgument, "Unterminated JSON object");
            }
            if (src_[pos_] == '}') {
                ++pos_;
                return JsonValue(std::move(obj));
            }
            if (src_[pos_] != ',') {
                return make_error(ErrorCode::InvalidArgument, "Expected ',' or '}' in JSON object");
            }
            ++pos_;
        }
    }

    [[nodiscard]] Result<JsonValue> parse_array(int depth) {
        ++pos_;
        JsonValue::Array arr;
        skip_ws();
        if (pos_ < src_.size() && src_[pos_] == ']') {
            ++pos_;
            return JsonValue(std::move(arr));
        }
        while (true) {
            auto v = parse_value(depth);
            if (!v) return v;
            arr.push_back(std::move(*v));
            skip_ws();
            if (pos_ >= src_.size()) {
                return make_error(ErrorCode::InvalidArgument, "Unterminated JSON array");
            }
            if (src_[pos_] == ']') {
                ++pos_;
                return JsonValue(std::move(arr));
            }
            if (src_[pos_] != ',') {
                return make_error(ErrorCode::InvalidArgument, "Expected ',' or ']' in JSON array");
            }
            ++pos_;
        }
    }

    static void append_utf8(std::string& out, std::uint32_t cp) {
        if (cp <= 0x7Fu) {
            out.push_back(static_cast<char>(cp));
        } else if (cp <= 0x7FFu) {
            out.push_back(static_cast<char>(0xC0u | (cp >> 6)));
            out.push_back(static_cast<char>(0x80u | (cp & 0x3Fu)));
        } else if (cp <= 0xFFFFu) {
            out.push_back(static_cast<char>(0xE0u | (cp >> 12)));
            out.push_back(static_cast<char>(0x80u | ((cp >> 6) & 0x3Fu)));
            out.push_back(static_cast<char>(0x80u | (cp & 0x3Fu)));
        } else if (cp <= 0x10FFFFu) {
            out.push_back(static_cast<char>(0xF0u | (cp >> 18)));
            out.push_back(static_cast<char>(0x80u | ((cp >> 12) & 0x3Fu)));
            out.push_back(static_cast<char>(0x80u | ((cp >> 6) & 0x3Fu)));
            out.push_back(static_cast<char>(0x80u | (cp & 0x3Fu)));
        }
    }

    [[nodiscard]] Result<std::uint32_t> parse_hex4() {
        if (pos_ + 4 > src_.size()) {
            return make_error(ErrorCode::InvalidArgument, "Truncated \\u escape in JSON string");
        }
        std::uint32_t val = 0;
        for (int i = 0; i < 4; ++i) {
            const char c = src_[pos_++];
            val <<= 4;
            if (c >= '0' && c <= '9') val |= static_cast<std::uint32_t>(c - '0');
            else if (c >= 'a' && c <= 'f') val |= static_cast<std::uint32_t>(10 + c - 'a');
            else if (c >= 'A' && c <= 'F') val |= static_cast<std::uint32_t>(10 + c - 'A');
            else return make_error(ErrorCode::InvalidArgument, "Invalid hex digit in \\u escape");
        }
        return val;
    }

    [[nodiscard]] Result<void> parse_unicode_escape(std::string& out) {
        auto cp = parse_hex4();
        if (!cp) return std::unexpected(cp.error());
        if (*cp >= 0xDC00u && *cp <= 0xDFFFu) {
            return make_error(ErrorCode::InvalidArgument,
                              "Unexpected lone UTF-16 low surrogate in JSON string");
        }
        if (*cp >= 0xD800u && *cp <= 0xDBFFu) {
            if (pos_ + 2 > src_.size() || src_[pos_] != '\\' || src_[pos_ + 1] != 'u') {
                return make_error(ErrorCode::InvalidArgument,
                                  "Missing UTF-16 low surrogate in JSON string");
            }
            pos_ += 2;
            auto low = parse_hex4();
            if (!low) return std::unexpected(low.error());
            if (*low < 0xDC00u || *low > 0xDFFFu) {
                return make_error(ErrorCode::InvalidArgument,
                                  "Invalid UTF-16 surrogate pair in JSON string");
            }
            append_utf8(out, 0x10000u + (((*cp - 0xD800u) << 10) | (*low - 0xDC00u)));
            return {};
        }
        append_utf8(out, *cp);
        return {};
    }

    [[nodiscard]] Result<void> parse_escape_sequence(std::string& out) {
        if (pos_ >= src_.size()) {
            return make_error(ErrorCode::InvalidArgument, "Unterminated escape in JSON string");
        }
        switch (src_[pos_++]) {
        case '"': out.push_back('"'); return {};
        case '\\': out.push_back('\\'); return {};
        case '/': out.push_back('/'); return {};
        case 'b': out.push_back('\b'); return {};
        case 'f': out.push_back('\f'); return {};
        case 'n': out.push_back('\n'); return {};
        case 'r': out.push_back('\r'); return {};
        case 't': out.push_back('\t'); return {};
        case 'u': return parse_unicode_escape(out);
        default:
            return make_error(ErrorCode::InvalidArgument, "Invalid escape in JSON string");
        }
    }

    [[nodiscard]] Result<std::string> parse_string() {
        ++pos_;
        std::string out;
        while (pos_ < src_.size()) {
            const auto u = static_cast<unsigned char>(src_[pos_]);
            if (u == '"') {
                ++pos_;
                return out;
            }
            if (u < 0x20u) {
                return make_error(ErrorCode::InvalidArgument, "Unescaped control char in JSON string");
            }
            if (u >= 0x80u) {
                const std::size_t seq_len = detail::utf8_multibyte_len(src_, pos_);
                if (seq_len == 0) {
                    return make_error(ErrorCode::InvalidArgument, "Invalid UTF-8 in JSON string");
                }
                out.append(src_.substr(pos_, seq_len));
                pos_ += seq_len;
                continue;
            }
            ++pos_;
            if (u != '\\') {
                out.push_back(static_cast<char>(u));
                continue;
            }
            if (auto r = parse_escape_sequence(out); !r) return std::unexpected(r.error());
        }
        return make_error(ErrorCode::InvalidArgument, "Unterminated JSON string");
    }

    [[nodiscard]] Result<JsonValue> parse_number() {
        const std::size_t start = pos_;
        if (src_[pos_] == '-') ++pos_;
        if (pos_ >= src_.size() || src_[pos_] < '0' || src_[pos_] > '9') {
            return make_error(ErrorCode::InvalidArgument, "Invalid JSON number");
        }
        if (src_[pos_] == '0') ++pos_;
        else while (pos_ < src_.size() && src_[pos_] >= '0' && src_[pos_] <= '9') ++pos_;
        if (pos_ < src_.size() && src_[pos_] == '.') {
            ++pos_;
            if (pos_ >= src_.size() || src_[pos_] < '0' || src_[pos_] > '9') {
                return make_error(ErrorCode::InvalidArgument, "Invalid fractional JSON number");
            }
            while (pos_ < src_.size() && src_[pos_] >= '0' && src_[pos_] <= '9') ++pos_;
        }
        if (pos_ < src_.size() && (src_[pos_] == 'e' || src_[pos_] == 'E')) {
            ++pos_;
            if (pos_ < src_.size() && (src_[pos_] == '+' || src_[pos_] == '-')) ++pos_;
            if (pos_ >= src_.size() || src_[pos_] < '0' || src_[pos_] > '9') {
                return make_error(ErrorCode::InvalidArgument, "Invalid exponent in JSON number");
            }
            while (pos_ < src_.size() && src_[pos_] >= '0' && src_[pos_] <= '9') ++pos_;
        }

        const std::string_view token = src_.substr(start, pos_ - start);
        double val = 0.0;
        const auto [ptr, ec] = std::from_chars(token.data(), token.data() + token.size(), val);
        if (ec != std::errc{} || ptr != token.data() + token.size() || !std::isfinite(val)) {
            return make_error(ErrorCode::InvalidArgument, "Out-of-range JSON number");
        }
        return JsonValue(val);
    }

    std::string_view src_;
    std::size_t pos_{0};
};

} // namespace

Result<JsonValue> JsonValue::parse(std::string_view text) {
    Parser p(text);
    return p.parse_root();
}

} // namespace astrolabe::web
