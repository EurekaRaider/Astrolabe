#pragma once

#include <astrolabe/core/types.hpp>

#include <charconv>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <numbers>
#include <string>
#include <string_view>
#include <system_error>
#if !(defined(__cpp_lib_to_chars) && __cpp_lib_to_chars >= 201611L)
#include <locale>
#include <sstream>
#endif

namespace astrolabe {

[[nodiscard]] inline bool is_ascii_space(char c) noexcept {
    return c == ' ' || c == '\t' || c == '\n' || c == '\r' || c == '\f' || c == '\v';
}

[[nodiscard]] inline bool is_ascii_digit(char c) noexcept {
    return c >= '0' && c <= '9';
}

[[nodiscard]] inline char ascii_to_upper(char c) noexcept {
    return (c >= 'a' && c <= 'z') ? static_cast<char>(c - ('a' - 'A')) : c;
}

[[nodiscard]] inline char ascii_to_lower(char c) noexcept {
    return (c >= 'A' && c <= 'Z') ? static_cast<char>(c + ('a' - 'A')) : c;
}

[[nodiscard]] inline std::string_view trim_view(std::string_view sv) noexcept {
    std::size_t start = 0;
    while (start < sv.size() && is_ascii_space(sv[start])) {
        ++start;
    }
    std::size_t end = sv.size();
    while (end > start && is_ascii_space(sv[end - 1])) {
        --end;
    }
    return sv.substr(start, end - start);
}

[[nodiscard]] inline std::string trim(std::string_view sv) {
    return std::string(trim_view(sv));
}

[[nodiscard]] inline std::string to_upper(std::string_view sv) {
    std::string out;
    out.reserve(sv.size());
    for (char c : sv) {
        out.push_back(ascii_to_upper(c));
    }
    return out;
}

[[nodiscard]] inline std::string to_lower(std::string_view sv) {
    std::string out;
    out.reserve(sv.size());
    for (char c : sv) {
        out.push_back(ascii_to_lower(c));
    }
    return out;
}

// O(1) IEEE-754 exact phase wrapping into [-pi, +pi] (never infinite-loops on large/NaN values)
[[nodiscard]] inline double wrap_pi(double rad) noexcept {
    if (!std::isfinite(rad)) {
        return 0.0;
    }
    return std::remainder(rad, 2.0 * std::numbers::pi);
}

// Exception-free, locale-independent floating-point parser returning Result<double>.
[[nodiscard]] inline Result<double> parse_double(std::string_view sv) {
    sv = trim_view(sv);
    if (sv.empty() || sv.size() >= 120) {
        return make_error(ErrorCode::InvalidArgument,
                          "Invalid numeric value: '" + std::string(sv) + "'");
    }
    std::string_view norm = sv;
    if (norm.front() == '+') {
        norm.remove_prefix(1);
        if (norm.empty() || (!is_ascii_digit(norm.front()) && norm.front() != '.')) {
            return make_error(ErrorCode::InvalidArgument,
                              "Malformed floating-point value: '" + std::string(sv) + "'");
        }
    }
    double val = 0.0;
#if defined(__cpp_lib_to_chars) && __cpp_lib_to_chars >= 201611L
    const auto [ptr, ec] = std::from_chars(norm.data(), norm.data() + norm.size(), val);
    if (ec != std::errc{} || ptr != norm.data() + norm.size() || !std::isfinite(val)) {
        return make_error(ErrorCode::InvalidArgument,
                          "Malformed floating-point value: '" + std::string(sv) + "'");
    }
#else
    for (char c : norm) {
        if (!is_ascii_digit(c) && c != '.' && c != 'e' && c != 'E' && c != '+' && c != '-') {
            return make_error(ErrorCode::InvalidArgument,
                              "Malformed floating-point value: '" + std::string(sv) + "'");
        }
    }
    std::istringstream iss{std::string(norm)};
    iss.imbue(std::locale::classic());
    iss >> val;
    if (iss.fail() || !iss.eof() || !std::isfinite(val)) {
        return make_error(ErrorCode::InvalidArgument,
                          "Malformed floating-point value: '" + std::string(sv) + "'");
    }
#endif
    return val;
}

// Exception-free signed integer parser returning Result<int>.
[[nodiscard]] inline Result<int> parse_int(std::string_view sv) {
    sv = trim_view(sv);
    if (sv.empty()) {
        return make_error(ErrorCode::InvalidArgument, "Empty integer argument");
    }
    std::string_view norm = sv;
    if (norm.front() == '+') {
        norm.remove_prefix(1);
        if (norm.empty() || !is_ascii_digit(norm.front())) {
            return make_error(ErrorCode::InvalidArgument,
                              "Malformed integer value: '" + std::string(sv) + "'");
        }
    }
    int val = 0;
    const auto [ptr, ec] = std::from_chars(norm.data(), norm.data() + norm.size(), val);
    if (ec != std::errc{} || ptr != norm.data() + norm.size()) {
        return make_error(ErrorCode::InvalidArgument,
                          "Malformed integer value: '" + std::string(sv) + "'");
    }
    return val;
}

// Exception-free unsigned 64-bit integer parser returning Result<std::uint64_t>.
[[nodiscard]] inline Result<std::uint64_t> parse_u64(std::string_view sv) {
    sv = trim_view(sv);
    if (sv.empty()) {
        return make_error(ErrorCode::InvalidArgument, "Empty unsigned integer argument");
    }
    std::string_view norm = sv;
    if (norm.front() == '+') {
        norm.remove_prefix(1);
        if (norm.empty() || !is_ascii_digit(norm.front())) {
            return make_error(ErrorCode::InvalidArgument,
                              "Malformed unsigned integer: '" + std::string(sv) + "'");
        }
    }
    std::uint64_t val = 0;
    const auto [ptr, ec] = std::from_chars(norm.data(), norm.data() + norm.size(), val);
    if (ec != std::errc{} || ptr != norm.data() + norm.size()) {
        return make_error(ErrorCode::InvalidArgument,
                          "Malformed unsigned integer: '" + std::string(sv) + "'");
    }
    return val;
}

[[nodiscard]] inline Result<std::size_t> parse_size(std::string_view sv) {
    auto r = parse_u64(sv);
    if (!r) {
        return std::unexpected(r.error());
    }
    if (*r > static_cast<std::uint64_t>(std::numeric_limits<std::size_t>::max())) {
        return make_error(ErrorCode::InvalidArgument,
                          "Unsigned integer exceeds platform size_t range: '" + std::string(sv) + "'");
    }
    return static_cast<std::size_t>(*r);
}

} // namespace astrolabe
