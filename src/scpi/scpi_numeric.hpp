#pragma once

#include <astrolabe/core/string_utils.hpp>

#include <array>
#include <charconv>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <system_error>

namespace astrolabe::scpi::detail {

template <typename T>
struct ScpiNumResult {
    std::optional<T> value;
    int scpi_error{0}; // 0 on ok, -104 data type, -131 invalid suffix, -222 out of range
    std::string error_msg;

    [[nodiscard]] explicit operator bool() const noexcept { return value.has_value(); }
    [[nodiscard]] const T& operator*() const noexcept { return *value; }
};

struct ScpiUnitEntry {
    std::string_view suffix;
    double scale;
};

[[nodiscard]] inline bool is_scpi_alpha(char c) noexcept {
    return (c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z');
}

[[nodiscard]] inline std::optional<std::size_t> scan_scpi_real_prefix(std::string_view sv) noexcept {
    std::size_t i = 0;
    if (i < sv.size() && (sv[i] == '+' || sv[i] == '-')) ++i;
    std::size_t int_digits = 0;
    while (i < sv.size() && is_ascii_digit(sv[i])) {
        ++i;
        ++int_digits;
    }
    std::size_t frac_digits = 0;
    if (i < sv.size() && sv[i] == '.') {
        ++i;
        while (i < sv.size() && is_ascii_digit(sv[i])) {
            ++i;
            ++frac_digits;
        }
    }
    if (int_digits == 0 && frac_digits == 0) return std::nullopt;
    if (i < sv.size() && (sv[i] == 'e' || sv[i] == 'E')) {
        std::size_t j = i + 1;
        const bool has_sign = (j < sv.size() && (sv[j] == '+' || sv[j] == '-'));
        if (has_sign) ++j;
        if (j < sv.size() && is_ascii_digit(sv[j])) {
            while (j < sv.size() && is_ascii_digit(sv[j])) ++j;
            i = j;
        } else if (has_sign || j == sv.size()) {
            return std::nullopt;
        }
    }
    return i;
}

[[nodiscard]] inline bool is_valid_radix_digit(char c, int base) noexcept {
    if (c >= '0' && c <= '9') return (c - '0') < base;
    if (base == 16) {
        const char u = ascii_to_upper(c);
        return u >= 'A' && u <= 'F';
    }
    return false;
}

// Locale-independent classification when parse_double() fails on a syntactically valid real token.
// Returns 0.0 on underflow/zero, -222 on overflow, or retries normalized mantissa for >120-char zeros.
[[nodiscard]] inline ScpiNumResult<double> classify_scpi_real_range(std::string_view num_tok,
                                                                    std::string_view full_sv) {
    std::size_t i = (!num_tok.empty() && (num_tok[0] == '+' || num_tok[0] == '-')) ? 1u : 0u;
    const bool neg = (!num_tok.empty() && num_tok[0] == '-');
    std::size_t first_nz = std::string_view::npos;
    std::size_t dot_pos = std::string_view::npos;
    std::size_t mant_end = num_tok.size();
    for (std::size_t k = i; k < num_tok.size(); ++k) {
        const char c = num_tok[k];
        if (c == 'e' || c == 'E') {
            mant_end = k;
            break;
        }
        if (c == '.') dot_pos = k;
        else if (c >= '1' && c <= '9' && first_nz == std::string_view::npos) first_nz = k;
    }
    if (first_nz == std::string_view::npos) return {0.0, 0, {}};
    if (dot_pos == std::string_view::npos) dot_pos = mant_end;

    std::int64_t exp_val = 0;
    if (mant_end < num_tok.size()) {
        std::size_t e = mant_end + 1;
        const bool eneg = (e < num_tok.size() && num_tok[e] == '-');
        if (e < num_tok.size() && (num_tok[e] == '+' || num_tok[e] == '-')) ++e;
        while (e < num_tok.size() && is_ascii_digit(num_tok[e])) {
            if (exp_val < 1000000) exp_val = exp_val * 10 + (num_tok[e] - '0');
            ++e;
        }
        if (eneg) exp_val = -exp_val;
    }
    const std::int64_t shift = (first_nz < dot_pos)
                                   ? static_cast<std::int64_t>(dot_pos - first_nz - 1)
                                   : -static_cast<std::int64_t>(first_nz - dot_pos);
    const std::int64_t eff_exp = exp_val + shift;
    if (eff_exp > 308) {
        return {std::nullopt, -222, "Numeric value overflow: '" + std::string(full_sv) + "'"};
    }
    if (eff_exp < -324) return {0.0, 0, {}};

    std::string norm = neg ? "-" : "";
    std::size_t sig = 0;
    for (std::size_t k = first_nz; k < mant_end && sig < 24; ++k) {
        if (is_ascii_digit(num_tok[k])) {
            if (sig == 1) norm.push_back('.');
            norm.push_back(num_tok[k]);
            ++sig;
        }
    }
    norm.push_back('e');
    norm.append(std::to_string(eff_exp));
    if (const auto retry = parse_double(norm)) return {*retry, 0, {}};
    if (eff_exp >= 308) {
        return {std::nullopt, -222, "Numeric value overflow: '" + std::string(full_sv) + "'"};
    }
    if (eff_exp <= -308) return {0.0, 0, {}};
    return {std::nullopt, -104, "Invalid numeric value: '" + std::string(full_sv) + "'"};
}

[[nodiscard]] inline ScpiNumResult<double> parse_scpi_real_with_suffix(
    std::string_view raw,
    std::span<const ScpiUnitEntry> allowed_units) {
    const std::string_view sv = trim_view(raw);
    if (sv.empty()) {
        return {std::nullopt, -104, "Empty numeric argument"};
    }
    const auto num_end = scan_scpi_real_prefix(sv);
    if (!num_end) {
        return {std::nullopt, -104, "Invalid numeric value: '" + std::string(sv) + "'"};
    }
    // Validate suffix syntax and allowed unit table before evaluating numeric range/overflow.
    const std::string_view tail = trim_view(sv.substr(*num_end));
    double unit_scale = 1.0;
    if (!tail.empty()) {
        if (!is_scpi_alpha(tail.front())) {
            return {std::nullopt, -104, "Malformed numeric value: '" + std::string(sv) + "'"};
        }
        const std::string suffix = to_upper(tail);
        bool matched = false;
        for (const auto& unit : allowed_units) {
            if (suffix == unit.suffix) {
                unit_scale = unit.scale;
                matched = true;
                break;
            }
        }
        if (!matched) {
            return {std::nullopt, -131, "Invalid suffix: '" + std::string(tail) + "'"};
        }
    }

    const std::string_view num_tok = sv.substr(0, *num_end);
    double base_val = 0.0;
    if (const auto parsed = parse_double(num_tok)) {
        base_val = *parsed;
    } else {
        const auto ranged = classify_scpi_real_range(num_tok, sv);
        if (!ranged) return ranged;
        base_val = *ranged;
    }
    const double scaled = base_val * unit_scale;
    if (!std::isfinite(scaled)) {
        return {std::nullopt, -222, "Numeric value overflow: '" + std::string(sv) + "'"};
    }
    return {scaled, 0, {}};
}

[[nodiscard]] inline ScpiNumResult<double> parse_scpi_freq_hz(std::string_view raw) {
    static constexpr std::array<ScpiUnitEntry, 5> kUnits{{
        {"HZ", 1.0},
        {"KHZ", 1e3},
        {"MHZ", 1e6},
        {"MAHZ", 1e6},
        {"GHZ", 1e9},
    }};
    return parse_scpi_real_with_suffix(raw, kUnits);
}

[[nodiscard]] inline ScpiNumResult<double> parse_scpi_time_s(std::string_view raw) {
    static constexpr std::array<ScpiUnitEntry, 4> kUnits{{
        {"S", 1.0},
        {"MS", 1e-3},
        {"US", 1e-6},
        {"NS", 1e-9},
    }};
    return parse_scpi_real_with_suffix(raw, kUnits);
}

[[nodiscard]] inline ScpiNumResult<double> parse_scpi_db(std::string_view raw) {
    static constexpr std::array<ScpiUnitEntry, 1> kUnits{{{"DB", 1.0}}};
    return parse_scpi_real_with_suffix(raw, kUnits);
}

[[nodiscard]] inline ScpiNumResult<double> parse_scpi_dbm(std::string_view raw) {
    static constexpr std::array<ScpiUnitEntry, 1> kUnits{{{"DBM", 1.0}}};
    return parse_scpi_real_with_suffix(raw, kUnits);
}

[[nodiscard]] inline ScpiNumResult<double> parse_scpi_ppm(std::string_view raw) {
    static constexpr std::array<ScpiUnitEntry, 1> kUnits{{{"PPM", 1.0}}};
    return parse_scpi_real_with_suffix(raw, kUnits);
}

[[nodiscard]] inline ScpiNumResult<std::uint64_t> parse_scpi_nondecimal_u64(std::string_view sv) {
    if (sv.size() < 3 || sv[0] != '#') {
        return {std::nullopt, -104, "Malformed non-decimal integer: '" + std::string(sv) + "'"};
    }
    const char fmt = ascii_to_upper(sv[1]);
    int base = 0;
    if (fmt == 'H') base = 16;
    else if (fmt == 'Q') base = 8;
    else if (fmt == 'B') base = 2;
    else {
        return {std::nullopt, -104, "Unsupported non-decimal prefix: '" + std::string(sv) + "'"};
    }
    const std::string_view digits = sv.substr(2);
    if (digits.empty()) {
        return {std::nullopt, -104, "Malformed non-decimal integer: '" + std::string(sv) + "'"};
    }
    for (char c : digits) {
        if (!is_valid_radix_digit(c, base)) {
            return {std::nullopt, -104, "Malformed non-decimal integer: '" + std::string(sv) + "'"};
        }
    }
    std::uint64_t val = 0;
    const auto [ptr, ec] = std::from_chars(digits.data(), digits.data() + digits.size(), val, base);
    if (ec == std::errc::result_out_of_range) {
        return {std::nullopt, -222, "Non-decimal integer out of range: '" + std::string(sv) + "'"};
    }
    if (ec != std::errc{} || ptr != digits.data() + digits.size()) {
        return {std::nullopt, -104, "Malformed non-decimal integer: '" + std::string(sv) + "'"};
    }
    return {val, 0, {}};
}

[[nodiscard]] inline ScpiNumResult<std::uint64_t> parse_scpi_u64(std::string_view raw) {
    const std::string_view sv = trim_view(raw);
    if (sv.empty()) return {std::nullopt, -104, "Empty unsigned integer argument"};
    if (sv.front() == '#') return parse_scpi_nondecimal_u64(sv);

    std::size_t i = (sv.front() == '+') ? 1u : 0u;
    const std::size_t start = i;
    while (i < sv.size() && is_ascii_digit(sv[i])) ++i;
    if (i == start) {
        return {std::nullopt, -104, "Malformed unsigned integer: '" + std::string(sv) + "'"};
    }
    const std::string_view tail = trim_view(sv.substr(i));
    if (!tail.empty()) {
        if (is_scpi_alpha(tail.front())) {
            return {std::nullopt, -131, "Invalid suffix: '" + std::string(tail) + "'"};
        }
        return {std::nullopt, -104, "Malformed unsigned integer: '" + std::string(sv) + "'"};
    }
    std::uint64_t val = 0;
    const auto [ptr, ec] = std::from_chars(sv.data() + start, sv.data() + i, val);
    if (ec == std::errc::result_out_of_range) {
        return {std::nullopt, -222, "Unsigned integer out of range: '" + std::string(sv) + "'"};
    }
    if (ec != std::errc{} || ptr != sv.data() + i) {
        return {std::nullopt, -104, "Malformed unsigned integer: '" + std::string(sv) + "'"};
    }
    return {val, 0, {}};
}

[[nodiscard]] inline ScpiNumResult<int> parse_scpi_int(std::string_view raw) {
    const std::string_view sv = trim_view(raw);
    if (sv.empty()) return {std::nullopt, -104, "Empty integer argument"};
    if (sv.front() == '#') {
        auto u = parse_scpi_nondecimal_u64(sv);
        if (!u) return {std::nullopt, u.scpi_error, std::move(u.error_msg)};
        if (*u > static_cast<std::uint64_t>(std::numeric_limits<int>::max())) {
            return {std::nullopt, -222, "Integer value out of range: '" + std::string(sv) + "'"};
        }
        return {static_cast<int>(*u), 0, {}};
    }
    std::size_t i = (sv.front() == '+' || sv.front() == '-') ? 1u : 0u;
    const std::size_t digit_start = i;
    while (i < sv.size() && is_ascii_digit(sv[i])) ++i;
    if (i == digit_start) {
        return {std::nullopt, -104, "Malformed integer value: '" + std::string(sv) + "'"};
    }
    const std::string_view tail = trim_view(sv.substr(i));
    if (!tail.empty()) {
        if (is_scpi_alpha(tail.front())) {
            return {std::nullopt, -131, "Invalid suffix: '" + std::string(tail) + "'"};
        }
        return {std::nullopt, -104, "Malformed integer value: '" + std::string(sv) + "'"};
    }
    const std::size_t parse_start = (sv.front() == '+') ? 1u : 0u;
    int val = 0;
    const auto [ptr, ec] = std::from_chars(sv.data() + parse_start, sv.data() + i, val);
    if (ec == std::errc::result_out_of_range) {
        return {std::nullopt, -222, "Integer value out of range: '" + std::string(sv) + "'"};
    }
    if (ec != std::errc{} || ptr != sv.data() + i) {
        return {std::nullopt, -104, "Malformed integer value: '" + std::string(sv) + "'"};
    }
    return {val, 0, {}};
}

} // namespace astrolabe::scpi::detail
