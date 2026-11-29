#include "trace_encoder.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>
#include <unordered_map>

namespace astrolabe::web {

namespace {

void push_u16_le(std::vector<std::uint8_t>& out, std::uint16_t v) {
    out.push_back(static_cast<std::uint8_t>(v & 0xFFu));
    out.push_back(static_cast<std::uint8_t>((v >> 8) & 0xFFu));
}

void push_u32_le(std::vector<std::uint8_t>& out, std::uint32_t v) {
    out.push_back(static_cast<std::uint8_t>(v & 0xFFu));
    out.push_back(static_cast<std::uint8_t>((v >> 8) & 0xFFu));
    out.push_back(static_cast<std::uint8_t>((v >> 16) & 0xFFu));
    out.push_back(static_cast<std::uint8_t>((v >> 24) & 0xFFu));
}

void push_f32_le(std::vector<std::uint8_t>& out, float f) {
    std::uint32_t bits = 0;
    std::memcpy(&bits, &f, sizeof(bits));
    push_u32_le(out, bits);
}

void push_f64_le(std::vector<std::uint8_t>& out, double d) {
    std::uint64_t bits = 0;
    std::memcpy(&bits, &d, sizeof(bits));
    for (int i = 0; i < 8; ++i) {
        out.push_back(static_cast<std::uint8_t>((bits >> (8 * i)) & 0xFFu));
    }
}

void push_magic(std::vector<std::uint8_t>& out, const char magic[4]) {
    out.insert(out.end(), magic, magic + 4);
}

} // namespace

std::vector<std::uint8_t> encode_spectrum_binary(const SpectrumTrace& trace,
                                                 std::size_t max_bins,
                                                 std::optional<double> start_hz_override,
                                                 std::optional<double> stop_hz_override) {
    std::vector<std::uint8_t> out;
    const std::size_t total_bins = trace.power_dbm.size();
    const std::size_t capped_bins = std::clamp<std::size_t>(max_bins, 32, 4096);

    if (total_bins == 0 || !std::isfinite(trace.start_freq_hz) ||
        !std::isfinite(trace.bin_spacing_hz) || trace.bin_spacing_hz <= 0.0) {
        out.reserve(40);
        push_magic(out, "ASPC");
        push_u32_le(out, 1u);
        push_u32_le(out, 0u);
        push_u32_le(out, static_cast<std::uint32_t>(trace.stitched_segments));
        push_f64_le(out, std::isfinite(trace.start_freq_hz) ? trace.start_freq_hz : 0.0);
        push_f64_le(out, std::isfinite(trace.bin_spacing_hz) ? trace.bin_spacing_hz : 0.0);
        push_f64_le(out, std::isfinite(trace.rbw_hz) ? trace.rbw_hz : 0.0);
        return out;
    }

    std::size_t idx_start = 0;
    std::size_t idx_end = total_bins;
    if (start_hz_override && std::isfinite(*start_hz_override)) {
        const double off = (*start_hz_override - trace.start_freq_hz) / trace.bin_spacing_hz;
        idx_start = static_cast<std::size_t>(
            std::clamp<double>(std::floor(off), 0.0, static_cast<double>(total_bins - 1)));
    }
    if (stop_hz_override && std::isfinite(*stop_hz_override)) {
        const double off = (*stop_hz_override - trace.start_freq_hz) / trace.bin_spacing_hz;
        idx_end = static_cast<std::size_t>(
            std::clamp<double>(std::ceil(off) + 1.0, static_cast<double>(idx_start + 1),
                               static_cast<double>(total_bins)));
    }
    if (idx_end <= idx_start) {
        idx_start = 0;
        idx_end = total_bins;
    }

    const std::size_t slice_bins = idx_end - idx_start;
    const std::size_t out_bins = std::min(slice_bins, capped_bins);
    const double out_start_hz =
        trace.start_freq_hz + static_cast<double>(idx_start) * trace.bin_spacing_hz;
    const double out_spacing_hz =
        (out_bins > 1)
            ? (static_cast<double>(slice_bins - 1) * trace.bin_spacing_hz /
               static_cast<double>(out_bins - 1))
            : trace.bin_spacing_hz;

    std::vector<float> mins(out_bins);
    std::vector<float> maxs(out_bins);

    if (out_bins == slice_bins) {
        for (std::size_t i = 0; i < out_bins; ++i) {
            const float raw_v = trace.power_dbm[idx_start + i];
            const float v = std::isfinite(raw_v) ? raw_v : -180.0f;
            mins[i] = v;
            maxs[i] = v;
        }
    } else {
        for (std::size_t b = 0; b < out_bins; ++b) {
            const std::size_t s = idx_start + (b * slice_bins) / out_bins;
            const std::size_t e =
                std::min(idx_end, std::max(s + 1, idx_start + ((b + 1) * slice_bins) / out_bins));
            float lo = std::numeric_limits<float>::infinity();
            float hi = -std::numeric_limits<float>::infinity();
            for (std::size_t k = s; k < e; ++k) {
                const float v = trace.power_dbm[k];
                if (!std::isfinite(v)) continue;
                if (v < lo) lo = v;
                if (v > hi) hi = v;
            }
            mins[b] = std::isfinite(lo) ? lo : -180.0f;
            maxs[b] = std::isfinite(hi) ? hi : -180.0f;
        }
    }

    out.reserve(40 + out_bins * 8);
    push_magic(out, "ASPC");
    push_u32_le(out, 1u);
    push_u32_le(out, static_cast<std::uint32_t>(out_bins));
    push_u32_le(out, static_cast<std::uint32_t>(trace.stitched_segments));
    push_f64_le(out, out_start_hz);
    push_f64_le(out, out_spacing_hz);
    push_f64_le(out, trace.rbw_hz);
    for (float v : mins) push_f32_le(out, v);
    for (float v : maxs) push_f32_le(out, v);
    return out;
}

std::vector<std::uint8_t> encode_timedomain_binary(const TimeDomainEnvelope& env,
                                                   std::size_t max_buckets) {
    std::vector<std::uint8_t> out;
    const std::size_t src_n = std::min({env.min_dbm.size(), env.avg_dbm.size(), env.max_dbm.size()});
    const std::size_t cap = std::clamp<std::size_t>(max_buckets, 16, 2048);
    const std::size_t out_n = std::min(src_n, cap);

    std::vector<float> mins(out_n);
    std::vector<float> avgs(out_n);
    std::vector<float> maxs(out_n);

    if (out_n == src_n) {
        for (std::size_t i = 0; i < out_n; ++i) {
            mins[i] = std::isfinite(env.min_dbm[i]) ? env.min_dbm[i] : -180.0f;
            avgs[i] = std::isfinite(env.avg_dbm[i]) ? env.avg_dbm[i] : -180.0f;
            maxs[i] = std::isfinite(env.max_dbm[i]) ? env.max_dbm[i] : -180.0f;
        }
    } else if (out_n > 0) {
        for (std::size_t b = 0; b < out_n; ++b) {
            const std::size_t s = (b * src_n) / out_n;
            const std::size_t e = std::min(src_n, std::max(s + 1, ((b + 1) * src_n) / out_n));
            float lo = std::numeric_limits<float>::infinity();
            float hi = -std::numeric_limits<float>::infinity();
            double sum = 0.0;
            std::size_t avg_cnt = 0;
            for (std::size_t k = s; k < e; ++k) {
                if (std::isfinite(env.min_dbm[k]) && env.min_dbm[k] < lo) lo = env.min_dbm[k];
                if (std::isfinite(env.max_dbm[k]) && env.max_dbm[k] > hi) hi = env.max_dbm[k];
                if (std::isfinite(env.avg_dbm[k])) {
                    sum += static_cast<double>(env.avg_dbm[k]);
                    ++avg_cnt;
                }
            }
            mins[b] = std::isfinite(lo) ? lo : -180.0f;
            avgs[b] = (avg_cnt > 0) ? static_cast<float>(sum / static_cast<double>(avg_cnt))
                                    : -180.0f;
            maxs[b] = std::isfinite(hi) ? hi : -180.0f;
        }
    }

    out.reserve(48 + out_n * 12);
    push_magic(out, "ATDM");
    push_u32_le(out, 1u);
    push_u32_le(out, static_cast<std::uint32_t>(out_n));
    push_u32_le(out, env.is_saturated ? 1u : 0u);
    push_f64_le(out, env.sample_rate_hz);
    push_f64_le(out, env.duration_s);
    push_f64_le(out, env.trigger_level_dbm);
    push_f64_le(out, env.adc_full_scale_dbm);
    for (float v : mins) push_f32_le(out, v);
    for (float v : avgs) push_f32_le(out, v);
    for (float v : maxs) push_f32_le(out, v);
    return out;
}

std::vector<std::uint8_t> encode_constellation_binary(std::span<const ComplexF> points,
                                                      bool density_mode,
                                                      std::size_t grid_size,
                                                      std::size_t max_points) {
    std::vector<std::uint8_t> out;
    const std::size_t total = points.size();
    const std::size_t gsize = std::clamp<std::size_t>(grid_size, 64, 256);

    double max_abs = 1.0;
    for (const auto& p : points) {
        const double ar = std::abs(static_cast<double>(p.real()));
        const double ai = std::abs(static_cast<double>(p.imag()));
        if (std::isfinite(ar) && ar > max_abs) max_abs = ar;
        if (std::isfinite(ai) && ai > max_abs) max_abs = ai;
    }
    const double scaled_d =
        std::min<double>(std::max(1.0, max_abs * 1.12),
                         static_cast<double>(std::numeric_limits<float>::max()));
    const float scale = static_cast<float>(scaled_d);

    if (!density_mode) {
        const std::size_t cap = std::clamp<std::size_t>(max_points, 64, 8192);
        std::vector<ComplexF> finite_pts;
        finite_pts.reserve(std::min(total, cap));
        if (total <= cap) {
            for (const auto& p : points) {
                if (std::isfinite(p.real()) && std::isfinite(p.imag())) {
                    finite_pts.push_back(p);
                }
            }
        } else {
            for (std::size_t i = 0; i < cap; ++i) {
                const std::size_t idx = (i * total) / cap;
                const auto& p = points[idx];
                if (std::isfinite(p.real()) && std::isfinite(p.imag())) {
                    finite_pts.push_back(p);
                }
            }
        }
        const std::size_t out_n = finite_pts.size();
        out.reserve(32 + out_n * 8);
        push_magic(out, "ACNS");
        push_u32_le(out, 1u); // version
        push_u32_le(out, 0u); // mode = scatter
        push_u32_le(out, static_cast<std::uint32_t>(out_n));
        push_u32_le(out, static_cast<std::uint32_t>(total));
        push_u32_le(out, 0u); // grid_size unused
        push_f32_le(out, scale);
        push_u32_le(out, 0u); // max_cell_count unused

        for (const auto& p : finite_pts) {
            push_f32_le(out, p.real());
            push_f32_le(out, p.imag());
        }
        return out;
    }

    // Mode 1: Sparse 2D persistence density histogram on gsize x gsize grid.
    std::unordered_map<std::uint32_t, std::uint32_t> cells;
    cells.reserve(std::min<std::size_t>(total, gsize * 16));
    std::uint32_t max_cell = 0;

    const float inv_span = 0.5f / scale;
    const float gmax = static_cast<float>(gsize - 1);
    for (const auto& p : points) {
        if (!std::isfinite(p.real()) || !std::isfinite(p.imag())) continue;
        const float nx = std::clamp(p.real() * inv_span + 0.5f, 0.0f, 1.0f);
        const float ny = std::clamp(-p.imag() * inv_span + 0.5f, 0.0f, 1.0f);
        const auto gx = static_cast<std::uint16_t>(nx * gmax);
        const auto gy = static_cast<std::uint16_t>(ny * gmax);
        const std::uint32_t key = (static_cast<std::uint32_t>(gy) << 16) | gx;
        const std::uint32_t cnt = ++cells[key];
        if (cnt > max_cell) max_cell = cnt;
    }

    out.reserve(32 + cells.size() * 8);
    push_magic(out, "ACNS");
    push_u32_le(out, 1u); // version
    push_u32_le(out, 1u); // mode = sparse 2D density
    push_u32_le(out, static_cast<std::uint32_t>(cells.size()));
    push_u32_le(out, static_cast<std::uint32_t>(total));
    push_u32_le(out, static_cast<std::uint32_t>(gsize));
    push_f32_le(out, scale);
    push_u32_le(out, max_cell);

    for (const auto& [key, cnt] : cells) {
        push_u16_le(out, static_cast<std::uint16_t>(key & 0xFFFFu));
        push_u16_le(out, static_cast<std::uint16_t>(key >> 16));
        push_u32_le(out, cnt);
    }
    return out;
}

} // namespace astrolabe::web
