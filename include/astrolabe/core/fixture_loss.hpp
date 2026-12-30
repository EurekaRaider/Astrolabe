#pragma once

#include <astrolabe/core/rf_config.hpp>

#include <algorithm>
#include <array>
#include <charconv>
#include <cmath>
#include <cstddef>
#include <limits>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace astrolabe {

enum class CalEntryType {
    RxPower,
    TxPower,
    FreqPpm,
    RxIqDc,
    TxIqDc,
};

struct CalibrationPoint {
    CalEntryType type{CalEntryType::RxPower};
    std::size_t channel{0};
    double freq_hz{0.0};
    double gain_db{0.0};
    double bw_hz{0.0};
    double temp_c{25.0};
    double reference_value{0.0}; // Golden power (dBm) or golden freq offset (Hz/ppm)
    double measured_value{0.0};  // Uncalibrated reading or secondary parameter
    double extra_a{0.0};         // e.g. dc_q or phase_imbal_rad
    double extra_b{0.0};         // e.g. gain_imbal
};

struct FixturePathLossPoint {
    std::string port_id{"PORT1"};
    std::string fixture_id{"DEFAULT"};
    double freq_hz{0.0};
    double loss_db{0.0};
};

namespace fixture_detail {

[[nodiscard]] inline std::string_view format_port_tag(const char* prefix3,
                                                      std::size_t one_based_idx,
                                                      std::array<char, 24>& buf) noexcept {
    buf[0] = prefix3[0];
    buf[1] = prefix3[1];
    buf[2] = prefix3[2];
    auto [ptr, ec] = std::to_chars(buf.data() + 3, buf.data() + buf.size(), one_based_idx);
    if (ec != std::errc{}) return {};
    return std::string_view(buf.data(), static_cast<std::size_t>(ptr - buf.data()));
}

[[nodiscard]] inline std::string_view format_port4_tag(std::string_view suffix,
                                                       std::array<char, 24>& buf) noexcept {
    if (suffix.size() + 4 > buf.size()) return {};
    buf[0] = 'P';
    buf[1] = 'O';
    buf[2] = 'R';
    buf[3] = 'T';
    std::copy(suffix.begin(), suffix.end(), buf.begin() + 4);
    return std::string_view(buf.data(), 4 + suffix.size());
}

// Zero-allocation single-pass bracketing piecewise-linear interpolation that handles
// unsorted input points safely by finding tightest lower and upper neighbors around `freq_hz`.
template <typename PredicateFn>
[[nodiscard]] inline std::optional<double> interpolate_filtered_loss_db(
    std::span<const FixturePathLossPoint> losses,
    double freq_hz,
    PredicateFn&& pred) noexcept {
    if (losses.empty() || !std::isfinite(freq_hz)) {
        return std::nullopt;
    }
    bool any = false;
    double min_f = std::numeric_limits<double>::infinity();
    double min_loss = 0.0;
    double max_f = -std::numeric_limits<double>::infinity();
    double max_loss = 0.0;
    double lo_f = -std::numeric_limits<double>::infinity();
    double lo_loss = 0.0;
    double hi_f = std::numeric_limits<double>::infinity();
    double hi_loss = 0.0;

    for (const auto& pt : losses) {
        if (!std::isfinite(pt.freq_hz) || !std::isfinite(pt.loss_db) || !pred(pt)) {
            continue;
        }
        any = true;
        if (pt.freq_hz <= min_f) {
            min_f = pt.freq_hz;
            min_loss = pt.loss_db;
        }
        if (pt.freq_hz >= max_f) {
            max_f = pt.freq_hz;
            max_loss = pt.loss_db;
        }
        if (pt.freq_hz <= freq_hz && pt.freq_hz >= lo_f) {
            lo_f = pt.freq_hz;
            lo_loss = pt.loss_db;
        }
        if (pt.freq_hz >= freq_hz && pt.freq_hz <= hi_f) {
            hi_f = pt.freq_hz;
            hi_loss = pt.loss_db;
        }
    }
    if (!any) return std::nullopt;
    if (freq_hz <= min_f) return min_loss;
    if (freq_hz >= max_f) return max_loss;
    const double span_hz = hi_f - lo_f;
    if (span_hz <= 0.0) return lo_loss;
    return lo_loss + ((freq_hz - lo_f) / span_hz) * (hi_loss - lo_loss);
}

} // namespace fixture_detail

// Shared piecewise-linear fixture path loss interpolation across frequency points (safe on unsorted spans).
[[nodiscard]] inline double interpolate_fixture_loss_db(
    std::span<const FixturePathLossPoint> losses,
    double freq_hz) noexcept {
    return fixture_detail::interpolate_filtered_loss_db(
               losses, freq_hz, [](const FixturePathLossPoint&) noexcept { return true; })
        .value_or(0.0);
}

// Zero-allocation per-port fixture loss lookup without cross-contaminating VSA-only and VSG-only tables.
[[nodiscard]] inline double interpolate_port_fixture_loss_db(
    std::span<const FixturePathLossPoint> losses,
    double freq_hz,
    std::string_view port_id,
    std::string_view fixture_id = "") noexcept {
    if (losses.empty() || !std::isfinite(freq_hz)) {
        return 0.0;
    }
    auto match_exact = [&](std::string_view target) noexcept -> std::optional<double> {
        return fixture_detail::interpolate_filtered_loss_db(
            losses, freq_hz, [&](const FixturePathLossPoint& pt) noexcept {
                if (!fixture_id.empty() && pt.fixture_id != fixture_id) return false;
                return pt.port_id == target;
            });
    };

    if (!port_id.empty()) {
        if (auto v = match_exact(port_id)) return *v;
        if (port_id.size() > 3 &&
            (port_id.rfind("VSA", 0) == 0 || port_id.rfind("VSG", 0) == 0)) {
            std::array<char, 24> shared_buf{};
            const std::string_view shared_port =
                fixture_detail::format_port4_tag(port_id.substr(3), shared_buf);
            if (!shared_port.empty()) {
                if (auto v = match_exact(shared_port)) return *v;
            }
            const std::string_view primary_role =
                (port_id[2] == 'A') ? std::string_view("VSA1") : std::string_view("VSG1");
            if (primary_role != port_id) {
                if (auto v = match_exact(primary_role)) return *v;
            }
        }
    }
    if (auto v = match_exact("PORT1")) return *v;
    if (auto v = match_exact("")) return *v;
    return 0.0;
}

// Zero-allocation channel- and instrument-role-aware fixture loss lookup:
//   VSA channel c (n = c + 1): VSA<n> -> PORT<n> -> VSA1 -> PORT1 -> 0.0 dB
//   VSG channel c (n = c + 1): VSG<n> -> PORT<n> -> VSG1 -> PORT1 -> 0.0 dB
[[nodiscard]] inline double interpolate_channel_fixture_loss_db(
    std::span<const FixturePathLossPoint> losses,
    double freq_hz,
    std::size_t channel_idx,
    RfDirection dir,
    std::string_view fixture_id = "") noexcept {
    std::array<char, 24> buf{};
    const std::string_view role_port =
        fixture_detail::format_port_tag(dir == RfDirection::Rx ? "VSA" : "VSG", channel_idx + 1, buf);
    return interpolate_port_fixture_loss_db(losses, freq_hz, role_port, fixture_id);
}

// Pre-indexed, zero-allocation O(log N) immutable fixture loss table compiled into RCU snapshots.
class IndexedFixtureLossTable {
public:
    struct Curve {
        std::string fixture_id;
        std::string port_id;
        std::vector<std::pair<double, double>> points; // Sorted by freq_hz ascending
    };

    IndexedFixtureLossTable() = default;
    explicit IndexedFixtureLossTable(std::span<const FixturePathLossPoint> losses) {
        build(losses);
    }

    void build(std::span<const FixturePathLossPoint> losses) {
        curves_.clear();
        merged_port_curves_.clear();
        for (const auto& pt : losses) {
            if (!std::isfinite(pt.freq_hz) || !std::isfinite(pt.loss_db)) continue;
            append_curve_point(curves_, pt.fixture_id, pt.port_id, pt.freq_hz, pt.loss_db);
            append_curve_point(merged_port_curves_, "", pt.port_id, pt.freq_hz, pt.loss_db);
        }
        finalize_curves(curves_);
        finalize_curves(merged_port_curves_);
    }

    [[nodiscard]] double lookup_port_db(double freq_hz,
                                        std::string_view port_id,
                                        std::string_view fixture_id) const noexcept {
        const auto& pool = fixture_id.empty() ? merged_port_curves_ : curves_;
        if (pool.empty() || !std::isfinite(freq_hz)) return 0.0;
        auto eval_port = [&](std::string_view target) noexcept -> std::optional<double> {
            for (const auto& c : pool) {
                if (!fixture_id.empty() && c.fixture_id != fixture_id) continue;
                if (c.port_id != target || c.points.empty()) continue;
                return eval_curve_db(c, freq_hz);
            }
            return std::nullopt;
        };

        if (!port_id.empty()) {
            if (auto v = eval_port(port_id)) return *v;
            if (port_id.size() > 3 &&
                (port_id.rfind("VSA", 0) == 0 || port_id.rfind("VSG", 0) == 0)) {
                std::array<char, 24> shared_buf{};
                const std::string_view shared_port =
                    fixture_detail::format_port4_tag(port_id.substr(3), shared_buf);
                if (!shared_port.empty()) {
                    if (auto v = eval_port(shared_port)) return *v;
                }
                const std::string_view primary_role =
                    (port_id[2] == 'A') ? std::string_view("VSA1") : std::string_view("VSG1");
                if (primary_role != port_id) {
                    if (auto v = eval_port(primary_role)) return *v;
                }
            }
        }
        if (auto v = eval_port("PORT1")) return *v;
        if (auto v = eval_port("")) return *v;
        return 0.0;
    }

    [[nodiscard]] double lookup_channel_db(double freq_hz,
                                           std::size_t channel_idx,
                                           RfDirection dir,
                                           std::string_view fixture_id) const noexcept {
        std::array<char, 24> buf{};
        const std::string_view role_port =
            fixture_detail::format_port_tag(dir == RfDirection::Rx ? "VSA" : "VSG", channel_idx + 1, buf);
        return lookup_port_db(freq_hz, role_port, fixture_id);
    }

private:
    static void append_curve_point(std::vector<Curve>& dst,
                                   std::string_view fixture_id,
                                   std::string_view port_id,
                                   double freq_hz,
                                   double loss_db) {
        auto it = std::find_if(dst.begin(), dst.end(), [&](const Curve& c) {
            return c.fixture_id == fixture_id && c.port_id == port_id;
        });
        if (it == dst.end()) {
            dst.push_back(Curve{std::string(fixture_id), std::string(port_id), {{freq_hz, loss_db}}});
        } else {
            it->points.emplace_back(freq_hz, loss_db);
        }
    }

    static void finalize_curves(std::vector<Curve>& dst) {
        for (auto& c : dst) {
            std::stable_sort(c.points.begin(), c.points.end(),
                             [](const auto& a, const auto& b) { return a.first < b.first; });
            std::vector<std::pair<double, double>> dedup;
            dedup.reserve(c.points.size());
            for (const auto& pt : c.points) {
                if (!dedup.empty() && dedup.back().first == pt.first) {
                    dedup.back().second = pt.second; // Last-wins for duplicate frequencies
                } else {
                    dedup.push_back(pt);
                }
            }
            c.points = std::move(dedup);
        }
    }

    [[nodiscard]] static double eval_curve_db(const Curve& c, double freq_hz) noexcept {
        if (freq_hz <= c.points.front().first) return c.points.front().second;
        if (freq_hz >= c.points.back().first) return c.points.back().second;
        const auto hi = std::lower_bound(
            c.points.begin(), c.points.end(), freq_hz,
            [](const auto& p, double f) noexcept { return p.first < f; });
        if (hi == c.points.begin()) return hi->second;
        const auto lo = hi - 1;
        const double span_hz = hi->first - lo->first;
        if (span_hz <= 0.0) return lo->second;
        return lo->second + ((freq_hz - lo->first) / span_hz) * (hi->second - lo->second);
    }

    std::vector<Curve> curves_;
    std::vector<Curve> merged_port_curves_;
};

// Resolve effective loss for channel position `ch_pos` (mapped to physical channel `phys_ch`):
//   1. Per-channel override in cfg.channel_loss_override_db[ch_pos]
//   2. Uniform per-test override in cfg.path_loss_override_db
//   3. Active fixture loss table via `table_lookup(phys_ch)`
template <typename ConfigT, typename TableLookupFn>
[[nodiscard]] inline double resolve_channel_loss_db(const ConfigT& cfg,
                                                    std::size_t ch_pos,
                                                    std::size_t phys_ch,
                                                    TableLookupFn&& table_lookup) {
    if (ch_pos < cfg.channel_loss_override_db.size() &&
        cfg.channel_loss_override_db[ch_pos].has_value()) {
        return *cfg.channel_loss_override_db[ch_pos];
    }
    if (cfg.path_loss_override_db.has_value()) {
        return *cfg.path_loss_override_db;
    }
    return table_lookup(phys_ch);
}

} // namespace astrolabe
