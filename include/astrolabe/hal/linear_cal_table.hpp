#pragma once

#include <astrolabe/core/types.hpp>
#include <astrolabe/hal/rf_device.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <optional>
#include <utility>
#include <vector>

namespace astrolabe::hal {

// Unified 100 kHz frequency-column grouping tolerance across 2D calibration point upserts,
// column indexing, saturation knee detection, and per-band linear gain ceilings.
inline constexpr double kFreqColTolHz = 1.0e5;

inline void upsert_channel_iq_dc(std::vector<ChannelIqDc>& vec, const ChannelIqDc& entry) {
    auto it = std::find_if(vec.begin(), vec.end(),
                           [&](const ChannelIqDc& e) { return e.channel == entry.channel; });
    if (it != vec.end()) {
        *it = entry;
    } else {
        vec.push_back(entry);
        std::sort(vec.begin(), vec.end(),
                  [](const ChannelIqDc& a, const ChannelIqDc& b) { return a.channel < b.channel; });
    }
}

[[nodiscard]] inline ChannelIqDc lookup_channel_iq_dc(const std::vector<ChannelIqDc>& vec,
                                                      ComplexF fallback_dc,
                                                      double fallback_gain,
                                                      double fallback_phase,
                                                      std::size_t channel) noexcept {
    for (const auto& e : vec) {
        if (e.channel == channel) {
            return e;
        }
    }
    if (channel != 0) {
        for (const auto& e : vec) {
            if (e.channel == 0) {
                return e;
            }
        }
    }
    return ChannelIqDc{channel, fallback_dc, fallback_gain, fallback_phase};
}

inline void upsert_cal_point_2d(std::vector<CalPoint2D>& table, const CalPoint2D& pt) {
    auto it = std::find_if(table.begin(), table.end(), [&](const CalPoint2D& p) {
        return p.channel == pt.channel && std::abs(p.freq_hz - pt.freq_hz) <= kFreqColTolHz &&
               std::abs(p.gain_db - pt.gain_db) < 1e-3;
    });
    if (it != table.end()) {
        it->offset_db = pt.offset_db;
    } else {
        table.push_back(pt);
    }
}

inline void sort_cal_points_2d(std::vector<CalPoint2D>& vec) {
    std::sort(vec.begin(), vec.end(), [](const CalPoint2D& a, const CalPoint2D& b) {
        if (a.channel != b.channel) return a.channel < b.channel;
        if (a.freq_hz != b.freq_hz) return a.freq_hz < b.freq_hz;
        return a.gain_db < b.gain_db;
    });
}

inline void upsert_gain_ceiling(std::vector<CalGainCeiling>& vec, const CalGainCeiling& c) {
    auto it = std::find_if(vec.begin(), vec.end(), [&](const CalGainCeiling& e) {
        return e.channel == c.channel && std::abs(e.freq_hz - c.freq_hz) <= kFreqColTolHz;
    });
    if (it != vec.end()) {
        it->max_linear_gain_db = c.max_linear_gain_db;
    } else {
        vec.push_back(c);
        std::sort(vec.begin(), vec.end(), [](const CalGainCeiling& a, const CalGainCeiling& b) {
            if (a.channel != b.channel) return a.channel < b.channel;
            return a.freq_hz < b.freq_hz;
        });
    }
}

inline void clear_stale_lower_gain_ceiling(std::vector<CalGainCeiling>& vec,
                                           std::size_t channel,
                                           double freq_hz,
                                           double verified_linear_gain_db) {
    for (auto it = vec.begin(); it != vec.end();) {
        if (it->channel == channel && std::abs(it->freq_hz - freq_hz) <= kFreqColTolHz &&
            verified_linear_gain_db > it->max_linear_gain_db + 1e-3) {
            it = vec.erase(it);
        } else {
            ++it;
        }
    }
}

// Pre-indexed per-channel frequency-column 2D calibration table built once during
// compile_snapshot(). Guarantees ZERO heap allocations and ZERO sorting in noexcept hot-path
// RX/TX calibration lookups.
struct IndexedCalTable2D {
    struct FreqColumn {
        double freq_hz{0.0};
        std::vector<CalPoint2D> pts; // Sorted by gain_db ascending
    };
    struct ChannelData {
        std::size_t channel{0};
        std::vector<FreqColumn> cols; // Sorted by freq_hz ascending
    };

    std::vector<ChannelData> channels;
    // Fallback column index spanning all channels when neither requested channel nor ch0 exists.
    std::vector<FreqColumn> all_fallback_cols;

    [[nodiscard]] static std::vector<FreqColumn> build_columns(std::vector<CalPoint2D> pts) {
        std::sort(pts.begin(), pts.end(), [](const CalPoint2D& a, const CalPoint2D& b) {
            if (a.freq_hz != b.freq_hz) return a.freq_hz < b.freq_hz;
            return a.gain_db < b.gain_db;
        });
        std::vector<FreqColumn> cols;
        for (const auto& pt : pts) {
            if (!cols.empty() && std::abs(pt.freq_hz - cols.back().freq_hz) <= kFreqColTolHz) {
                cols.back().pts.push_back(pt);
            } else {
                cols.push_back(FreqColumn{pt.freq_hz, {pt}});
            }
        }
        for (auto& col : cols) {
            std::sort(col.pts.begin(), col.pts.end(),
                      [](const CalPoint2D& a, const CalPoint2D& b) { return a.gain_db < b.gain_db; });
        }
        return cols;
    }

    [[nodiscard]] static IndexedCalTable2D build(const std::vector<CalPoint2D>& table) {
        IndexedCalTable2D idx;
        if (table.empty()) return idx;

        std::vector<CalPoint2D> sorted = table;
        sort_cal_points_2d(sorted);

        std::size_t i = 0;
        while (i < sorted.size()) {
            const std::size_t ch = sorted[i].channel;
            std::vector<CalPoint2D> ch_pts;
            while (i < sorted.size() && sorted[i].channel == ch) {
                ch_pts.push_back(sorted[i++]);
            }
            idx.channels.push_back(ChannelData{ch, build_columns(std::move(ch_pts))});
        }
        idx.all_fallback_cols = build_columns(std::move(sorted));
        return idx;
    }

    [[nodiscard]] bool empty() const noexcept { return all_fallback_cols.empty(); }

    [[nodiscard]] static double interp_gain_in_col(const std::vector<CalPoint2D>& pts,
                                                   double g_db) noexcept {
        if (pts.empty()) return 0.0;
        if (pts.size() == 1 || g_db <= pts.front().gain_db) return pts.front().offset_db;
        if (g_db >= pts.back().gain_db) return pts.back().offset_db;
        for (std::size_t i = 0; i + 1 < pts.size(); ++i) {
            const double g0_db = pts[i].gain_db;
            const double g1_db = pts[i + 1].gain_db;
            if (g_db >= g0_db && g_db <= g1_db) {
                const double span_db = g1_db - g0_db;
                if (span_db <= 1e-9) return pts[i].offset_db;
                const double t = (g_db - g0_db) / span_db;
                return pts[i].offset_db + t * (pts[i + 1].offset_db - pts[i].offset_db);
            }
        }
        return pts.back().offset_db;
    }

    [[nodiscard]] const std::vector<FreqColumn>* select_columns(std::size_t channel) const noexcept {
        for (const auto& c : channels) {
            if (c.channel == channel && !c.cols.empty()) return &c.cols;
        }
        if (channel != 0) {
            for (const auto& c : channels) {
                if (c.channel == 0 && !c.cols.empty()) return &c.cols;
            }
        }
        return all_fallback_cols.empty() ? nullptr : &all_fallback_cols;
    }

    [[nodiscard]] double interpolate(double freq_hz,
                                     double gain_db,
                                     std::size_t channel) const noexcept {
        if (!std::isfinite(freq_hz) || !std::isfinite(gain_db)) return 0.0;
        const auto* cols = select_columns(channel);
        if (!cols || cols->empty()) return 0.0;
        if (cols->size() == 1 || freq_hz <= cols->front().freq_hz) {
            return interp_gain_in_col(cols->front().pts, gain_db);
        }
        if (freq_hz >= cols->back().freq_hz) {
            return interp_gain_in_col(cols->back().pts, gain_db);
        }
        for (std::size_t i = 0; i + 1 < cols->size(); ++i) {
            const double f0_hz = (*cols)[i].freq_hz;
            const double f1_hz = (*cols)[i + 1].freq_hz;
            if (freq_hz >= f0_hz && freq_hz <= f1_hz) {
                const double span_hz = f1_hz - f0_hz;
                if (span_hz <= 0.0) return interp_gain_in_col((*cols)[i].pts, gain_db);
                const double v0_db = interp_gain_in_col((*cols)[i].pts, gain_db);
                const double v1_db = interp_gain_in_col((*cols)[i + 1].pts, gain_db);
                const double t = (freq_hz - f0_hz) / span_hz;
                return v0_db + t * (v1_db - v0_db);
            }
        }
        return interp_gain_in_col(cols->back().pts, gain_db);
    }

    // Solve monotonic root F(G) = G - base_gain_db - offset_db(freq_hz, G) = 0 on
    // [min_gain_db, max_gain_db] via 24-step bisection (< 1e-5 dB), zero allocations.
    [[nodiscard]] double resolve_tx_gain_offset(double freq_hz,
                                                double base_gain_db,
                                                double min_gain_db,
                                                double max_gain_db,
                                                std::size_t channel) const noexcept {
        if (empty() || !std::isfinite(freq_hz) || !std::isfinite(base_gain_db) ||
            !std::isfinite(min_gain_db) || !std::isfinite(max_gain_db)) {
            return 0.0;
        }
        double lo_db = std::min(min_gain_db, max_gain_db);
        double hi_db = std::max(min_gain_db, max_gain_db);
        const auto eval_f = [&](double g_db) noexcept {
            return g_db - base_gain_db - interpolate(freq_hz, g_db, channel);
        };
        if (eval_f(lo_db) >= 0.0) return interpolate(freq_hz, lo_db, channel);
        if (eval_f(hi_db) <= 0.0) return interpolate(freq_hz, hi_db, channel);
        for (int iter = 0; iter < 24; ++iter) {
            const double mid_db = 0.5 * (lo_db + hi_db);
            if (eval_f(mid_db) < 0.0) {
                lo_db = mid_db;
            } else {
                hi_db = mid_db;
            }
        }
        return interpolate(freq_hz, 0.5 * (lo_db + hi_db), channel);
    }
};

// Pre-indexed per-channel gain ceiling lookup (zero allocations on hot path).
struct IndexedGainCeilingTable {
    struct ChannelCeilings {
        std::size_t channel{0};
        std::vector<CalGainCeiling> pts; // Sorted by freq_hz ascending
    };

    std::vector<ChannelCeilings> channels;

    [[nodiscard]] static IndexedGainCeilingTable build(const std::vector<CalGainCeiling>& vec) {
        IndexedGainCeilingTable idx;
        if (vec.empty()) return idx;
        std::vector<CalGainCeiling> sorted = vec;
        std::sort(sorted.begin(), sorted.end(), [](const CalGainCeiling& a, const CalGainCeiling& b) {
            if (a.channel != b.channel) return a.channel < b.channel;
            return a.freq_hz < b.freq_hz;
        });
        std::size_t i = 0;
        while (i < sorted.size()) {
            const std::size_t ch = sorted[i].channel;
            std::vector<CalGainCeiling> pts;
            while (i < sorted.size() && sorted[i].channel == ch) {
                pts.push_back(sorted[i++]);
            }
            idx.channels.push_back(ChannelCeilings{ch, std::move(pts)});
        }
        return idx;
    }

    [[nodiscard]] const std::vector<CalGainCeiling>* select_points(
        std::size_t channel) const noexcept {
        for (const auto& c : channels) {
            if (c.channel == channel && !c.pts.empty()) return &c.pts;
        }
        if (channel != 0) {
            for (const auto& c : channels) {
                if (c.channel == 0 && !c.pts.empty()) return &c.pts;
            }
        }
        return nullptr;
    }

    [[nodiscard]] std::optional<double> lookup(double freq_hz, std::size_t channel) const noexcept {
        if (!std::isfinite(freq_hz)) return std::nullopt;
        const auto* pts = select_points(channel);
        if (!pts || pts->empty()) return std::nullopt;
        if (pts->size() == 1 || freq_hz <= pts->front().freq_hz) {
            return pts->front().max_linear_gain_db;
        }
        if (freq_hz >= pts->back().freq_hz) {
            return pts->back().max_linear_gain_db;
        }
        for (std::size_t i = 0; i + 1 < pts->size(); ++i) {
            const double f0_hz = (*pts)[i].freq_hz;
            const double f1_hz = (*pts)[i + 1].freq_hz;
            if (freq_hz >= f0_hz && freq_hz <= f1_hz) {
                const double span_hz = f1_hz - f0_hz;
                if (span_hz <= 0.0) return (*pts)[i].max_linear_gain_db;
                const double t = (freq_hz - f0_hz) / span_hz;
                return (*pts)[i].max_linear_gain_db +
                       t * ((*pts)[i + 1].max_linear_gain_db - (*pts)[i].max_linear_gain_db);
            }
        }
        return pts->back().max_linear_gain_db;
    }
};

// Convenience offline/test helpers operating directly on unsorted vectors.
[[nodiscard]] inline std::optional<double> lookup_linear_max_gain_db(
    const std::vector<CalGainCeiling>& vec,
    double freq_hz,
    std::size_t channel) {
    return IndexedGainCeilingTable::build(vec).lookup(freq_hz, channel);
}

[[nodiscard]] inline double interpolate_cal_table_2d(const std::vector<CalPoint2D>& table,
                                                     double freq_hz,
                                                     double gain_db,
                                                     std::size_t channel) {
    return IndexedCalTable2D::build(table).interpolate(freq_hz, gain_db, channel);
}

[[nodiscard]] inline double resolve_calibrated_tx_gain_offset_db(
    const std::vector<CalPoint2D>& table,
    double freq_hz,
    double base_gain_db,
    double min_gain_db,
    double max_gain_db,
    std::size_t channel) {
    return IndexedCalTable2D::build(table).resolve_tx_gain_offset(
        freq_hz, base_gain_db, min_gain_db, max_gain_db, channel);
}

inline void compute_iq_compensation_matrix(double iq_phase_rad,
                                           double iq_gain,
                                           float& out_m10,
                                           float& out_m11) noexcept {
    const double cos_p = std::cos(iq_phase_rad);
    const double raw_denom = (1.0 + iq_gain) * (std::abs(cos_p) > 1e-6 ? cos_p : 1.0);
    const double denom = std::abs(raw_denom) > 1e-6 ? raw_denom : 1.0;
    out_m10 = static_cast<float>(std::abs(cos_p) > 1e-6 ? std::tan(iq_phase_rad) : 0.0);
    out_m11 = static_cast<float>(1.0 / denom);
}

[[nodiscard]] inline const CalPoint2D* find_nearest_lower_gain_point(
    const std::vector<CalPoint2D>& table,
    std::size_t channel,
    double freq_hz,
    double upper_gain_db) noexcept {
    const CalPoint2D* nearest_lower = nullptr;
    for (const auto& p : table) {
        if (p.channel != channel || std::abs(p.freq_hz - freq_hz) > kFreqColTolHz) {
            continue;
        }
        if (upper_gain_db - p.gain_db >= 0.5) {
            if (!nearest_lower || p.gain_db > nearest_lower->gain_db) {
                nearest_lower = &p;
            }
        }
    }
    return nearest_lower;
}

[[nodiscard]] inline std::optional<double> lock_ceiling_from_lower_points(
    const std::vector<CalPoint2D>& table,
    std::vector<CalGainCeiling>& ceilings,
    std::size_t channel,
    double freq_hz,
    double saturated_gain_db) {
    const CalPoint2D* nearest_lower =
        find_nearest_lower_gain_point(table, channel, freq_hz, saturated_gain_db);
    if (!nearest_lower) {
        return std::nullopt;
    }
    upsert_gain_ceiling(ceilings, CalGainCeiling{freq_hz, nearest_lower->gain_db, channel});
    return nearest_lower->gain_db;
}

[[nodiscard]] inline bool is_gain_step_compressed(double dg_db, double doff_db) noexcept {
    constexpr double kMinCompDb = 1.0;
    constexpr double kMinCompSlope = 0.45; // >= 45% of gain step lost to compression (P1dB)
    return dg_db >= 0.5 && doff_db >= kMinCompDb && (doff_db / dg_db) >= kMinCompSlope;
}

[[nodiscard]] inline CalRecordStatus check_and_upsert_cal_gain_point(
    std::vector<CalPoint2D>& table,
    std::vector<CalGainCeiling>& ceilings,
    const CalPoint2D& cand) {
    if (const CalPoint2D* nearest_lower =
            find_nearest_lower_gain_point(table, cand.channel, cand.freq_hz, cand.gain_db);
        nearest_lower != nullptr) {
        const double dg_db = cand.gain_db - nearest_lower->gain_db;
        const double doff_db = cand.offset_db - nearest_lower->offset_db;
        if (is_gain_step_compressed(dg_db, doff_db)) {
            const double lin_ceil_db = nearest_lower->gain_db;
            upsert_gain_ceiling(ceilings, CalGainCeiling{cand.freq_hz, lin_ceil_db, cand.channel});
            return CalRecordStatus{false, true, lin_ceil_db};
        }
    }

    bool purged_higher = false;
    for (auto it = table.begin(); it != table.end();) {
        if (it->channel == cand.channel && std::abs(it->freq_hz - cand.freq_hz) <= kFreqColTolHz &&
            is_gain_step_compressed(it->gain_db - cand.gain_db, it->offset_db - cand.offset_db)) {
            purged_higher = true;
            it = table.erase(it);
            continue;
        }
        ++it;
    }

    upsert_cal_point_2d(table, cand);
    if (purged_higher) {
        upsert_gain_ceiling(ceilings, CalGainCeiling{cand.freq_hz, cand.gain_db, cand.channel});
        return CalRecordStatus{true, true, cand.gain_db};
    }
    clear_stale_lower_gain_ceiling(ceilings, cand.channel, cand.freq_hz, cand.gain_db);
    return CalRecordStatus{true, false, std::nullopt};
}

} // namespace astrolabe::hal
