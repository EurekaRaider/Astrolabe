#include "json_codec.hpp"

#include <array>
#include <charconv>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <string_view>
#include <system_error>

namespace astrolabe::web {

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
    for (std::size_t i = 0; i < s.size();) {
        const auto c = static_cast<unsigned char>(s[i]);
        if (c >= 0x80u) {
            const std::size_t seq_len = detail::utf8_multibyte_len(s, i);
            if (seq_len > 0) {
                buf_.append(s.substr(i, seq_len));
                i += seq_len;
            } else {
                buf_.append("\\ufffd");
                ++i;
            }
            continue;
        }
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
        ++i;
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
