#include <astrolabe/hal/linear_cal_table.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <optional>
#include <utility>
#include <vector>

namespace astrolabe::hal {

namespace {

[[nodiscard]] bool same_iqdc_band(double f_a_hz, double f_b_hz) noexcept {
    if (f_a_hz <= 0.0 && f_b_hz <= 0.0) return true;
    if (f_a_hz <= 0.0 || f_b_hz <= 0.0) return false;
    return std::abs(f_a_hz - f_b_hz) <= kFreqColTolHz;
}

[[nodiscard]] std::optional<ChannelIqDc> lookup_iqdc_for_exact_channel(
    const std::vector<ChannelIqDc>& vec,
    std::size_t target_ch,
    double freq_hz) noexcept {
    const ChannelIqDc* baseline = nullptr;
    const ChannelIqDc* lo = nullptr;
    const ChannelIqDc* hi = nullptr;

    for (const auto& e : vec) {
        if (e.channel != target_ch) continue;
        if (e.freq_hz <= 0.0) {
            baseline = &e;
            continue;
        }
        if (!(freq_hz > 0.0) || !std::isfinite(freq_hz)) {
            if (!lo) lo = &e;
            continue;
        }
        if (e.freq_hz <= freq_hz && (!lo || e.freq_hz >= lo->freq_hz)) lo = &e;
        if (e.freq_hz >= freq_hz && (!hi || e.freq_hz < hi->freq_hz)) hi = &e;
    }

    if (freq_hz > 0.0 && std::isfinite(freq_hz)) {
        if (lo && hi) {
            if (lo == hi || (hi->freq_hz - lo->freq_hz) <= 1.0) return *lo;
            const double t = (freq_hz - lo->freq_hz) / (hi->freq_hz - lo->freq_hz);
            const auto tf = static_cast<float>(t);
            return ChannelIqDc{
                target_ch,
                lo->dc_offset * (1.0f - tf) + hi->dc_offset * tf,
                lo->iq_gain + t * (hi->iq_gain - lo->iq_gain),
                lo->iq_phase + t * (hi->iq_phase - lo->iq_phase),
                freq_hz,
            };
        }
        if (lo) return *lo;
        if (hi) return *hi;
    }
    if (baseline) return *baseline;
    if (lo) return *lo;
    return std::nullopt;
}

struct FreqBracket {
    const IndexedCalTable2D::FreqColumn* col0{nullptr};
    const IndexedCalTable2D::FreqColumn* col1{nullptr};
    double t{0.0};
};

[[nodiscard]] FreqBracket bracket_freq_columns(
    const std::vector<IndexedCalTable2D::FreqColumn>& cols,
    double freq_hz) noexcept {
    if (cols.empty()) return {};
    if (cols.size() == 1 || freq_hz <= cols.front().freq_hz) {
        return FreqBracket{&cols.front(), &cols.front(), 0.0};
    }
    if (freq_hz >= cols.back().freq_hz) {
        return FreqBracket{&cols.back(), &cols.back(), 0.0};
    }
    const auto it = std::lower_bound(
        cols.begin(), cols.end(), freq_hz,
        [](const IndexedCalTable2D::FreqColumn& c, double f) { return c.freq_hz < f; });
    if (it == cols.begin()) return FreqBracket{&(*it), &(*it), 0.0};
    if (it == cols.end()) return FreqBracket{&cols.back(), &cols.back(), 0.0};
    const auto& c1 = *it;
    const auto& c0 = *(it - 1);
    const double span_hz = c1.freq_hz - c0.freq_hz;
    const double t = (span_hz > 0.0) ? ((freq_hz - c0.freq_hz) / span_hz) : 0.0;
    return FreqBracket{&c0, &c1, t};
}

[[nodiscard]] double eval_bracket_at_gain(const FreqBracket& br, double gain_db) noexcept {
    if (!br.col0) return 0.0;
    const double v0 = IndexedCalTable2D::interp_gain_in_col(br.col0->pts, gain_db);
    if (!br.col1 || br.col1 == br.col0 || br.t <= 0.0) return v0;
    const double v1 = IndexedCalTable2D::interp_gain_in_col(br.col1->pts, gain_db);
    return v0 + br.t * (v1 - v0);
}

[[nodiscard]] std::vector<IndexedGainCeilingTable::Entry> build_channel_ceiling_entries(
    std::size_t ch,
    const std::vector<CalGainCeiling>& sorted_ceilings,
    const IndexedCalTable2D* cal_index) {
    std::vector<IndexedGainCeilingTable::Entry> pts;
    for (const auto& c : sorted_ceilings) {
        if (c.channel != ch) continue;
        if (!pts.empty() && std::abs(c.freq_hz - pts.back().freq_hz) <= kFreqColTolHz) {
            pts.back().max_linear_gain_db = c.max_linear_gain_db;
        } else {
            pts.push_back(IndexedGainCeilingTable::Entry{c.freq_hz, c.max_linear_gain_db});
        }
    }
    if (!cal_index) return pts;
    const auto cd_it = std::find_if(cal_index->channels.begin(), cal_index->channels.end(),
                                    [ch](const auto& cd) { return cd.channel == ch; });
    if (cd_it == cal_index->channels.end()) return pts;
    const std::size_t sat_count = pts.size();
    pts.reserve(sat_count + cd_it->cols.size());
    for (const auto& col : cd_it->cols) {
        const bool has_ceil =
            std::any_of(pts.begin(), pts.begin() + static_cast<std::ptrdiff_t>(sat_count),
                        [&](const auto& e) { return std::abs(e.freq_hz - col.freq_hz) <= kFreqColTolHz; });
        if (!has_ceil) pts.push_back(IndexedGainCeilingTable::Entry{col.freq_hz, std::nullopt});
    }
    std::sort(pts.begin(), pts.end(),
              [](const auto& a, const auto& b) { return a.freq_hz < b.freq_hz; });
    return pts;
}

} // namespace

void upsert_channel_iq_dc(std::vector<ChannelIqDc>& vec, const ChannelIqDc& entry) {
    const double norm_freq = (std::isfinite(entry.freq_hz) && entry.freq_hz > 0.0) ? entry.freq_hz : 0.0;
    ChannelIqDc clean = entry;
    clean.freq_hz = norm_freq;
    auto it = std::find_if(vec.begin(), vec.end(), [&](const ChannelIqDc& e) {
        return e.channel == clean.channel && same_iqdc_band(e.freq_hz, clean.freq_hz);
    });
    if (it != vec.end()) {
        *it = clean;
    } else {
        vec.push_back(clean);
    }
    std::sort(vec.begin(), vec.end(), [](const ChannelIqDc& a, const ChannelIqDc& b) {
        if (a.channel != b.channel) return a.channel < b.channel;
        return a.freq_hz < b.freq_hz;
    });
}

ChannelIqDc lookup_channel_iq_dc(const std::vector<ChannelIqDc>& vec,
                                 ComplexF fallback_dc,
                                 double fallback_gain,
                                 double fallback_phase,
                                 std::size_t channel,
                                 double freq_hz) noexcept {
    if (auto hit = lookup_iqdc_for_exact_channel(vec, channel, freq_hz)) {
        return *hit;
    }
    if (channel != 0) {
        if (auto hit0 = lookup_iqdc_for_exact_channel(vec, 0, freq_hz)) {
            hit0->channel = channel;
            return *hit0;
        }
    }
    return ChannelIqDc{channel, fallback_dc, fallback_gain, fallback_phase, freq_hz};
}

void upsert_cal_point_2d(std::vector<CalPoint2D>& table, const CalPoint2D& pt) {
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

void sort_cal_points_2d(std::vector<CalPoint2D>& vec) {
    std::sort(vec.begin(), vec.end(), [](const CalPoint2D& a, const CalPoint2D& b) {
        if (a.channel != b.channel) return a.channel < b.channel;
        if (a.freq_hz != b.freq_hz) return a.freq_hz < b.freq_hz;
        return a.gain_db < b.gain_db;
    });
}

void upsert_gain_ceiling(std::vector<CalGainCeiling>& vec, const CalGainCeiling& c) {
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

void clear_stale_lower_gain_ceiling(std::vector<CalGainCeiling>& vec,
                                    std::size_t channel,
                                    double freq_hz,
                                    double verified_linear_gain_db) {
    std::erase_if(vec, [&](const CalGainCeiling& e) {
        return e.channel == channel && std::abs(e.freq_hz - freq_hz) <= kFreqColTolHz &&
               verified_linear_gain_db > e.max_linear_gain_db + 1e-3;
    });
}

std::vector<IndexedCalTable2D::FreqColumn> IndexedCalTable2D::build_columns(
    std::vector<CalPoint2D> pts) {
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
        std::vector<CalPoint2D> dedup;
        dedup.reserve(col.pts.size());
        for (const auto& p : col.pts) {
            if (!dedup.empty() && std::abs(p.gain_db - dedup.back().gain_db) < 1e-3) {
                dedup.back().offset_db = p.offset_db;
            } else {
                dedup.push_back(p);
            }
        }
        col.pts = std::move(dedup);
    }
    return cols;
}

IndexedCalTable2D IndexedCalTable2D::build(const std::vector<CalPoint2D>& table) {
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
    return idx;
}

double IndexedCalTable2D::interp_gain_in_col(const std::vector<CalPoint2D>& pts,
                                             double g_db) noexcept {
    if (pts.empty()) return 0.0;
    if (pts.size() == 1 || g_db <= pts.front().gain_db) return pts.front().offset_db;
    if (g_db >= pts.back().gain_db) return pts.back().offset_db;
    const auto it = std::lower_bound(
        pts.begin(), pts.end(), g_db,
        [](const CalPoint2D& p, double g) { return p.gain_db < g; });
    if (it == pts.begin()) return it->offset_db;
    if (it == pts.end()) return pts.back().offset_db;
    const auto& p1 = *it;
    const auto& p0 = *(it - 1);
    const double span_db = p1.gain_db - p0.gain_db;
    if (span_db <= 1e-9) return p0.offset_db;
    const double t = (g_db - p0.gain_db) / span_db;
    return p0.offset_db + t * (p1.offset_db - p0.offset_db);
}

const std::vector<IndexedCalTable2D::FreqColumn>* IndexedCalTable2D::select_columns(
    std::size_t channel) const noexcept {
    for (const auto& c : channels) {
        if (c.channel == channel && !c.cols.empty()) return &c.cols;
    }
    if (channel != 0) {
        for (const auto& c : channels) {
            if (c.channel == 0 && !c.cols.empty()) return &c.cols;
        }
    }
    return nullptr;
}

double IndexedCalTable2D::interpolate(double freq_hz,
                                      double gain_db,
                                      std::size_t channel) const noexcept {
    if (!std::isfinite(freq_hz) || !std::isfinite(gain_db)) return 0.0;
    const auto* cols = select_columns(channel);
    if (!cols || cols->empty()) return 0.0;
    return eval_bracket_at_gain(bracket_freq_columns(*cols, freq_hz), gain_db);
}

double IndexedCalTable2D::resolve_tx_gain_offset(double freq_hz,
                                                 double base_gain_db,
                                                 double min_gain_db,
                                                 double max_gain_db,
                                                 std::size_t channel) const noexcept {
    if (empty() || !std::isfinite(freq_hz) || !std::isfinite(base_gain_db) ||
        !std::isfinite(min_gain_db) || !std::isfinite(max_gain_db)) {
        return 0.0;
    }
    const auto* cols = select_columns(channel);
    if (!cols || cols->empty()) return 0.0;
    // Bracket the 1-2 bounding frequency columns ONCE before the 24-step bisection loop!
    const FreqBracket br = bracket_freq_columns(*cols, freq_hz);

    double lo_db = std::min(min_gain_db, max_gain_db);
    double hi_db = std::max(min_gain_db, max_gain_db);
    const auto eval_f = [&](double g_db) noexcept {
        return g_db - base_gain_db - eval_bracket_at_gain(br, g_db);
    };
    if (eval_f(lo_db) >= 0.0) return eval_bracket_at_gain(br, lo_db);
    if (eval_f(hi_db) <= 0.0) return eval_bracket_at_gain(br, hi_db);
    for (int iter = 0; iter < 24; ++iter) {
        const double mid_db = 0.5 * (lo_db + hi_db);
        if (eval_f(mid_db) < 0.0) {
            lo_db = mid_db;
        } else {
            hi_db = mid_db;
        }
    }
    return eval_bracket_at_gain(br, 0.5 * (lo_db + hi_db));
}

IndexedGainCeilingTable IndexedGainCeilingTable::build(const std::vector<CalGainCeiling>& vec,
                                                       const IndexedCalTable2D* cal_index) {
    IndexedGainCeilingTable idx;
    if (vec.empty()) return idx;
    std::vector<CalGainCeiling> sorted = vec;
    std::stable_sort(sorted.begin(), sorted.end(),
                     [](const CalGainCeiling& a, const CalGainCeiling& b) {
                         if (a.channel != b.channel) return a.channel < b.channel;
                         return a.freq_hz < b.freq_hz;
                     });
    std::vector<std::size_t> ch_ids;
    for (const auto& c : sorted) ch_ids.push_back(c.channel);
    if (cal_index) {
        for (const auto& cd : cal_index->channels) {
            if (!cd.cols.empty()) ch_ids.push_back(cd.channel);
        }
    }
    std::sort(ch_ids.begin(), ch_ids.end());
    ch_ids.erase(std::unique(ch_ids.begin(), ch_ids.end()), ch_ids.end());
    for (std::size_t ch : ch_ids) {
        auto pts = build_channel_ceiling_entries(ch, sorted, cal_index);
        if (!pts.empty()) idx.channels.push_back(ChannelCeilings{ch, std::move(pts)});
    }
    return idx;
}

const std::vector<IndexedGainCeilingTable::Entry>* IndexedGainCeilingTable::select_points(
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

std::optional<double> IndexedGainCeilingTable::lookup(double freq_hz,
                                                      std::size_t channel) const noexcept {
    if (!std::isfinite(freq_hz)) return std::nullopt;
    const auto* pts = select_points(channel);
    if (!pts || pts->empty()) return std::nullopt;
    if (pts->size() == 1 || freq_hz <= pts->front().freq_hz) return pts->front().max_linear_gain_db;
    if (freq_hz >= pts->back().freq_hz) return pts->back().max_linear_gain_db;

    const auto it = std::lower_bound(
        pts->begin(), pts->end(), freq_hz,
        [](const Entry& p, double f) { return p.freq_hz < f; });
    if (it == pts->begin()) return it->max_linear_gain_db;
    if (it == pts->end()) return pts->back().max_linear_gain_db;
    const auto& p1 = *it;
    const auto& p0 = *(it - 1);
    if (!p0.max_linear_gain_db || !p1.max_linear_gain_db) {
        const bool p0_closer = (freq_hz - p0.freq_hz) <= (p1.freq_hz - freq_hz);
        return p0_closer ? p0.max_linear_gain_db : p1.max_linear_gain_db;
    }
    const double span_hz = p1.freq_hz - p0.freq_hz;
    if (span_hz <= 0.0) return *p0.max_linear_gain_db;
    const double t = (freq_hz - p0.freq_hz) / span_hz;
    return *p0.max_linear_gain_db + t * (*p1.max_linear_gain_db - *p0.max_linear_gain_db);
}

std::optional<double> lookup_linear_max_gain_db(const std::vector<CalGainCeiling>& vec,
                                                double freq_hz,
                                                std::size_t channel) {
    return IndexedGainCeilingTable::build(vec).lookup(freq_hz, channel);
}

double interpolate_cal_table_2d(const std::vector<CalPoint2D>& table,
                                double freq_hz,
                                double gain_db,
                                std::size_t channel) {
    return IndexedCalTable2D::build(table).interpolate(freq_hz, gain_db, channel);
}

double resolve_calibrated_tx_gain_offset_db(const std::vector<CalPoint2D>& table,
                                            double freq_hz,
                                            double base_gain_db,
                                            double min_gain_db,
                                            double max_gain_db,
                                            std::size_t channel) {
    return IndexedCalTable2D::build(table).resolve_tx_gain_offset(
        freq_hz, base_gain_db, min_gain_db, max_gain_db, channel);
}

void compute_iq_compensation_matrix(double iq_phase_rad,
                                    double iq_gain,
                                    float& out_m10,
                                    float& out_m11) noexcept {
    const double cos_p = std::cos(iq_phase_rad);
    const double raw_denom = (1.0 + iq_gain) * (std::abs(cos_p) > 1e-6 ? cos_p : 1.0);
    const double denom = std::abs(raw_denom) > 1e-6 ? raw_denom : 1.0;
    out_m10 = static_cast<float>(std::abs(cos_p) > 1e-6 ? std::tan(iq_phase_rad) : 0.0);
    out_m11 = static_cast<float>(1.0 / denom);
}

const CalPoint2D* find_nearest_lower_gain_point(const std::vector<CalPoint2D>& table,
                                                std::size_t channel,
                                                double freq_hz,
                                                double upper_gain_db) noexcept {
    const CalPoint2D* nearest_lower = nullptr;
    for (const auto& p : table) {
        if (p.channel != channel || std::abs(p.freq_hz - freq_hz) > kFreqColTolHz) continue;
        if (upper_gain_db - p.gain_db >= 0.5 && (!nearest_lower || p.gain_db > nearest_lower->gain_db)) {
            nearest_lower = &p;
        }
    }
    return nearest_lower;
}

std::optional<double> lock_ceiling_from_lower_points(const std::vector<CalPoint2D>& table,
                                                     std::vector<CalGainCeiling>& ceilings,
                                                     std::size_t channel,
                                                     double freq_hz,
                                                     double saturated_gain_db) {
    const CalPoint2D* nearest_lower =
        find_nearest_lower_gain_point(table, channel, freq_hz, saturated_gain_db);
    if (!nearest_lower) return std::nullopt;
    upsert_gain_ceiling(ceilings, CalGainCeiling{freq_hz, nearest_lower->gain_db, channel});
    return nearest_lower->gain_db;
}

bool is_gain_step_compressed(double dg_db, double doff_db) noexcept {
    constexpr double kMinCompDb = 1.0;
    constexpr double kMinCompSlope = 0.45;
    return dg_db >= 0.5 && doff_db >= kMinCompDb && (doff_db / dg_db) >= kMinCompSlope;
}

CalRecordStatus check_and_upsert_cal_gain_point(std::vector<CalPoint2D>& table,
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

    const std::size_t erased = std::erase_if(table, [&](const CalPoint2D& p) {
        return p.channel == cand.channel && std::abs(p.freq_hz - cand.freq_hz) <= kFreqColTolHz &&
               is_gain_step_compressed(p.gain_db - cand.gain_db, p.offset_db - cand.offset_db);
    });
    upsert_cal_point_2d(table, cand);
    if (erased > 0) {
        upsert_gain_ceiling(ceilings, CalGainCeiling{cand.freq_hz, cand.gain_db, cand.channel});
        return CalRecordStatus{true, true, cand.gain_db};
    }
    clear_stale_lower_gain_ceiling(ceilings, cand.channel, cand.freq_hz, cand.gain_db);
    return CalRecordStatus{true, false, std::nullopt};
}

} // namespace astrolabe::hal
