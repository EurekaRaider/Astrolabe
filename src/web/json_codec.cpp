#include "json_codec.hpp"

#include <array>
#include <charconv>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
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
            if (c == ' ' || c == '\t' || c == '\r' || c == '\n') {
                ++pos_;
            } else {
                break;
            }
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
        const char c = src_[pos_];
        if (c == '{') return parse_object(depth + 1);
        if (c == '[') return parse_array(depth + 1);
        if (c == '"') {
            auto s = parse_string();
            if (!s) return std::unexpected(s.error());
            return JsonValue(std::move(*s));
        }
        if (c == 't' && src_.substr(pos_, 4) == "true") {
            pos_ += 4;
            return JsonValue(true);
        }
        if (c == 'f' && src_.substr(pos_, 5) == "false") {
            pos_ += 5;
            return JsonValue(false);
        }
        if (c == 'n' && src_.substr(pos_, 4) == "null") {
            pos_ += 4;
            return JsonValue(nullptr);
        }
        if (c == '-' || (c >= '0' && c <= '9')) return parse_number();
        return make_error(ErrorCode::InvalidArgument, "Unexpected token in JSON");
    }

    [[nodiscard]] Result<JsonValue> parse_object(int depth) {
        ++pos_; // '{'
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
        ++pos_; // '['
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
            const std::uint32_t full = 0x10000u + (((*cp - 0xD800u) << 10) | (*low - 0xDC00u));
            append_utf8(out, full);
            return {};
        }
        append_utf8(out, *cp);
        return {};
    }

    [[nodiscard]] Result<void> parse_escape_sequence(std::string& out) {
        if (pos_ >= src_.size()) {
            return make_error(ErrorCode::InvalidArgument, "Unterminated escape in JSON string");
        }
        const char esc = src_[pos_++];
        switch (esc) {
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
        ++pos_; // '"'
        std::string out;
        while (pos_ < src_.size()) {
            const char c = src_[pos_++];
            if (c == '"') return out;
            if (static_cast<unsigned char>(c) < 0x20u) {
                return make_error(ErrorCode::InvalidArgument, "Unescaped control char in JSON string");
            }
            if (c != '\\') {
                out.push_back(c);
                continue;
            }
            if (auto r = parse_escape_sequence(out); !r) {
                return std::unexpected(r.error());
            }
        }
        return make_error(ErrorCode::InvalidArgument, "Unterminated JSON string");
    }

    [[nodiscard]] Result<JsonValue> parse_number() {
        const std::size_t start = pos_;
        if (src_[pos_] == '-') ++pos_;
        if (pos_ >= src_.size() || src_[pos_] < '0' || src_[pos_] > '9') {
            return make_error(ErrorCode::InvalidArgument, "Invalid JSON number");
        }
        if (src_[pos_] == '0') {
            ++pos_;
        } else {
            while (pos_ < src_.size() && src_[pos_] >= '0' && src_[pos_] <= '9') ++pos_;
        }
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

void JsonWriter::write_comma_if_needed() {
    if (expecting_value_after_key_) {
        expecting_value_after_key_ = false;
        return;
    }
    if (!need_comma_.empty()) {
        if (need_comma_.back()) {
            buf_.push_back(',');
        } else {
            need_comma_.back() = true;
        }
    }
}

void JsonWriter::append_escaped(std::string_view s) {
    buf_.push_back('"');
    for (unsigned char c : s) {
        switch (c) {
            case '"': buf_.append("\\\""); break;
            case '\\': buf_.append("\\\\"); break;
            case '\b': buf_.append("\\b"); break;
            case '\f': buf_.append("\\f"); break;
            case '\n': buf_.append("\\n"); break;
            case '\r': buf_.append("\\r"); break;
            case '\t': buf_.append("\\t"); break;
            default:
                if (c < 0x20u) {
                    char ubuf[8];
                    std::snprintf(ubuf, sizeof(ubuf), "\\u%04x", static_cast<unsigned>(c));
                    buf_.append(ubuf);
                } else {
                    buf_.push_back(static_cast<char>(c));
                }
                break;
        }
    }
    buf_.push_back('"');
}

void JsonWriter::begin_object() {
    write_comma_if_needed();
    buf_.push_back('{');
    need_comma_.push_back(false);
}

void JsonWriter::end_object() {
    if (!need_comma_.empty()) need_comma_.pop_back();
    buf_.push_back('}');
}

void JsonWriter::begin_array() {
    write_comma_if_needed();
    buf_.push_back('[');
    need_comma_.push_back(false);
}

void JsonWriter::end_array() {
    if (!need_comma_.empty()) need_comma_.pop_back();
    buf_.push_back(']');
}

void JsonWriter::key(std::string_view k) {
    if (!need_comma_.empty()) {
        if (need_comma_.back()) {
            buf_.push_back(',');
        } else {
            need_comma_.back() = true;
        }
    }
    append_escaped(k);
    buf_.push_back(':');
    expecting_value_after_key_ = true;
}

void JsonWriter::value_null() {
    write_comma_if_needed();
    buf_.append("null");
}

void JsonWriter::value_bool(bool b) {
    write_comma_if_needed();
    buf_.append(b ? "true" : "false");
}

void JsonWriter::value_int(std::int64_t v) {
    write_comma_if_needed();
    std::array<char, 32> num_buf{};
    const auto [ptr, ec] = std::to_chars(num_buf.data(), num_buf.data() + num_buf.size(), v);
    if (ec == std::errc{}) {
        buf_.append(num_buf.data(), static_cast<std::size_t>(ptr - num_buf.data()));
    }
}

void JsonWriter::value_uint(std::uint64_t v) {
    write_comma_if_needed();
    std::array<char, 32> num_buf{};
    const auto [ptr, ec] = std::to_chars(num_buf.data(), num_buf.data() + num_buf.size(), v);
    if (ec == std::errc{}) {
        buf_.append(num_buf.data(), static_cast<std::size_t>(ptr - num_buf.data()));
    }
}

void JsonWriter::value_double(double v) {
    write_comma_if_needed();
    if (!std::isfinite(v)) {
        buf_.append("null");
        return;
    }
    if (v == 0.0) v = 0.0;
    std::array<char, 64> num_buf{};
    const auto [ptr, ec] = std::to_chars(num_buf.data(), num_buf.data() + num_buf.size(), v,
                                         std::chars_format::general, 12);
    if (ec == std::errc{}) {
        buf_.append(num_buf.data(), static_cast<std::size_t>(ptr - num_buf.data()));
        return;
    }
    buf_.append("null");
}

void JsonWriter::value_string(std::string_view s) {
    write_comma_if_needed();
    append_escaped(s);
}

} // namespace astrolabe::web
