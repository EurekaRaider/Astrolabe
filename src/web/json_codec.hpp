#pragma once

#include <astrolabe/core/types.hpp>

#include <cstddef>
#include <cstdint>
#include <functional>
#include <map>
#include <optional>
#include <string>
#include <string_view>
#include <variant>
#include <vector>

namespace astrolabe::web {

namespace detail {

[[nodiscard]] inline bool is_utf8_cont(unsigned char b) noexcept {
    return (b & 0xC0u) == 0x80u;
}

// Validates a multi-byte UTF-8 sequence starting at s[pos] (for leading byte >= 0x80).
// Returns 2, 3, or 4 when well-formed per RFC 3629 (rejecting overlongs, surrogates, > U+10FFFF),
// or 0 for any ill-formed or truncated byte sequence.
[[nodiscard]] inline std::size_t utf8_multibyte_len(std::string_view s, std::size_t pos) noexcept {
    if (pos >= s.size()) return 0;
    const auto b0 = static_cast<unsigned char>(s[pos]);
    if (b0 >= 0xC2u && b0 <= 0xDFu) {
        if (pos + 2 > s.size()) return 0;
        return is_utf8_cont(static_cast<unsigned char>(s[pos + 1])) ? 2u : 0u;
    }
    if (b0 >= 0xE0u && b0 <= 0xEFu) {
        if (pos + 3 > s.size()) return 0;
        const auto b1 = static_cast<unsigned char>(s[pos + 1]);
        const auto b2 = static_cast<unsigned char>(s[pos + 2]);
        const unsigned char min_b1 = (b0 == 0xE0u) ? 0xA0u : 0x80u;
        const unsigned char max_b1 = (b0 == 0xEDu) ? 0x9Fu : 0xBFu;
        return (b1 >= min_b1 && b1 <= max_b1 && is_utf8_cont(b2)) ? 3u : 0u;
    }
    if (b0 >= 0xF0u && b0 <= 0xF4u) {
        if (pos + 4 > s.size()) return 0;
        const auto b1 = static_cast<unsigned char>(s[pos + 1]);
        const auto b2 = static_cast<unsigned char>(s[pos + 2]);
        const auto b3 = static_cast<unsigned char>(s[pos + 3]);
        const unsigned char min_b1 = (b0 == 0xF0u) ? 0x90u : 0x80u;
        const unsigned char max_b1 = (b0 == 0xF4u) ? 0x8Fu : 0xBFu;
        return (b1 >= min_b1 && b1 <= max_b1 && is_utf8_cont(b2) && is_utf8_cont(b3)) ? 4u : 0u;
    }
    return 0;
}

} // namespace detail

// Minimal self-contained RFC 8259 JSON DOM & serializer (zero external dependencies).
class JsonValue {
public:
    using Object = std::map<std::string, JsonValue, std::less<>>;
    using Array = std::vector<JsonValue>;
    using Storage = std::variant<std::nullptr_t, bool, double, std::string, Array, Object>;

    JsonValue() : data_(nullptr) {}
    JsonValue(std::nullptr_t) : data_(nullptr) {}
    JsonValue(bool b) : data_(b) {}
    JsonValue(int v) : data_(static_cast<double>(v)) {}
    JsonValue(std::uint64_t v) : data_(static_cast<double>(v)) {}
    JsonValue(double v) : data_(v) {}
    JsonValue(const char* s) : data_(std::string(s ? s : "")) {}
    JsonValue(std::string s) : data_(std::move(s)) {}
    JsonValue(Array a) : data_(std::move(a)) {}
    JsonValue(Object o) : data_(std::move(o)) {}

    [[nodiscard]] bool is_null() const noexcept { return std::holds_alternative<std::nullptr_t>(data_); }
    [[nodiscard]] bool is_bool() const noexcept { return std::holds_alternative<bool>(data_); }
    [[nodiscard]] bool is_number() const noexcept { return std::holds_alternative<double>(data_); }
    [[nodiscard]] bool is_string() const noexcept { return std::holds_alternative<std::string>(data_); }
    [[nodiscard]] bool is_array() const noexcept { return std::holds_alternative<Array>(data_); }
    [[nodiscard]] bool is_object() const noexcept { return std::holds_alternative<Object>(data_); }

    [[nodiscard]] std::optional<bool> as_bool() const noexcept {
        if (const auto* p = std::get_if<bool>(&data_)) return *p;
        return std::nullopt;
    }
    [[nodiscard]] std::optional<double> as_number() const noexcept {
        if (const auto* p = std::get_if<double>(&data_)) return *p;
        return std::nullopt;
    }
    [[nodiscard]] std::optional<std::string> as_string() const {
        if (const auto* p = std::get_if<std::string>(&data_)) return *p;
        return std::nullopt;
    }
    [[nodiscard]] const Array* as_array() const noexcept { return std::get_if<Array>(&data_); }
    [[nodiscard]] const Object* as_object() const noexcept { return std::get_if<Object>(&data_); }

    [[nodiscard]] const JsonValue* find(std::string_view key) const noexcept {
        const auto* obj = as_object();
        if (!obj) return nullptr;
        auto it = obj->find(key);
        return (it != obj->end()) ? &it->second : nullptr;
    }

    [[nodiscard]] static Result<JsonValue> parse(std::string_view text);

private:
    Storage data_;
};

// Lightweight streaming JSON builder (guarantees valid RFC 8259 output, NaN/Inf -> null).
class JsonWriter {
public:
    JsonWriter() { buf_.reserve(1024); }

    void begin_object();
    void end_object();
    void begin_array();
    void end_array();

    void key(std::string_view k);
    void value_null();
    void value_bool(bool b);
    void value_int(std::int64_t v);
    void value_uint(std::uint64_t v);
    void value_double(double v);
    void value_string(std::string_view s);

    void field_null(std::string_view k) { key(k); value_null(); }
    void field_bool(std::string_view k, bool b) { key(k); value_bool(b); }
    void field_int(std::string_view k, std::int64_t v) { key(k); value_int(v); }
    void field_uint(std::string_view k, std::uint64_t v) { key(k); value_uint(v); }
    void field_double(std::string_view k, double v) { key(k); value_double(v); }
    void field_string(std::string_view k, std::string_view s) { key(k); value_string(s); }

    [[nodiscard]] std::string take() { return std::move(buf_); }
    [[nodiscard]] const std::string& str() const noexcept { return buf_; }

private:
    void write_comma_if_needed();
    void append_escaped(std::string_view s);

    std::string buf_;
    std::vector<bool> need_comma_;
    bool expecting_value_after_key_{false};
};

} // namespace astrolabe::web
