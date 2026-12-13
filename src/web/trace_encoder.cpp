#include "trace_encoder.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>
#include <optional>
#include <span>
#include <unordered_map>
#include <utility>
#include <vector>

namespace astrolabe::web {

namespace {

constexpr float kNoiseFloorSentinelDbm = -180.0f;

[[nodiscard]] double sanitize_header_f64(double val) noexcept {
    return std::isfinite(val) ? val : 0.0;
}

void push_u16_le(std::vector<std::uint8_t>& out_bytes, std::uint16_t v) {
    out_bytes.push_back(static_cast<std::uint8_t>(v & 0xFFu));
    out_bytes.push_back(static_cast<std::uint8_t>((v >> 8) & 0xFFu));
}

void push_u32_le(std::vector<std::uint8_t>& out_bytes, std::uint32_t v) {
    out_bytes.push_back(static_cast<std::uint8_t>(v & 0xFFu));
    out_bytes.push_back(static_cast<std::uint8_t>((v >> 8) & 0xFFu));
    out_bytes.push_back(static_cast<std::uint8_t>((v >> 16) & 0xFFu));
    out_bytes.push_back(static_cast<std::uint8_t>((v >> 24) & 0xFFu));
}

void push_f32_le(std::vector<std::uint8_t>& out_bytes, float f) {
    std::uint32_t bits = 0;
    std::memcpy(&bits, &f, sizeof(bits));
    push_u32_le(out_bytes, bits);
}

void push_f64_le(std::vector<std::uint8_t>& out_bytes, double d) {
    const double clean = sanitize_header_f64(d);
    std::uint64_t bits = 0;
    std::memcpy(&bits, &clean, sizeof(bits));
    for (int i = 0; i < 8; ++i) {
        out_bytes.push_back(static_cast<std::uint8_t>((bits >> (8 * i)) & 0xFFu));
    }
}

void push_magic(std::vector<std::uint8_t>& out_bytes, const char magic[4]) {
    out_bytes.insert(out_bytes.end(), magic, magic + 4);
}

void write_spectrum_header(std::vector<std::uint8_t>& out_bytes,
                           std::size_t num_bins,
                           std::size_t stitched_segments,
                           double start_freq_hz,
                           double bin_spacing_hz,
                           double rbw_hz) {
    push_magic(out_bytes, "ASPC");
    push_u32_le(out_bytes, 1u);
    push_u32_le(out_bytes, static_cast<std::uint32_t>(num_bins));
    push_u32_le(out_bytes, static_cast<std::uint32_t>(stitched_segments));
    push_f64_le(out_bytes, start_freq_hz);
    push_f64_le(out_bytes, bin_spacing_hz);
    push_f64_le(out_bytes, rbw_hz);
}

[[nodiscard]] std::pair<std::size_t, std::size_t> compute_spectrum_slice_indices(
    const SpectrumTrace& trace,
    std::optional<double> start_hz_override,
    std::optional<double> stop_hz_override) noexcept {
    const std::size_t total_bins = trace.power_dbm.size();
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
        return {0, total_bins};
    }
    return {idx_start, idx_end};
}

void decimate_spectrum_min_max_dbm(std::span<const float> power_dbm,
                                   std::size_t idx_start,
                                   std::size_t idx_end,
                                   std::size_t out_bins,
                                   std::vector<float>& mins_dbm,
                                   std::vector<float>& maxs_dbm) {
    const std::size_t slice_bins = idx_end - idx_start;
    if (out_bins == slice_bins) {
        for (std::size_t i = 0; i < out_bins; ++i) {
            const float raw_dbm = power_dbm[idx_start + i];
            const float clean_dbm = std::isfinite(raw_dbm) ? raw_dbm : kNoiseFloorSentinelDbm;
            mins_dbm[i] = clean_dbm;
            maxs_dbm[i] = clean_dbm;
        }
        return;
    }

    for (std::size_t b = 0; b < out_bins; ++b) {
        const std::size_t s = idx_start + (b * slice_bins) / out_bins;
        const std::size_t e =
            std::min(idx_end, std::max(s + 1, idx_start + ((b + 1) * slice_bins) / out_bins));
        float lo_dbm = std::numeric_limits<float>::infinity();
        float hi_dbm = -std::numeric_limits<float>::infinity();
        for (std::size_t k = s; k < e; ++k) {
            const float v_dbm = power_dbm[k];
            if (!std::isfinite(v_dbm)) continue;
            if (v_dbm < lo_dbm) lo_dbm = v_dbm;
            if (v_dbm > hi_dbm) hi_dbm = v_dbm;
        }
        mins_dbm[b] = std::isfinite(lo_dbm) ? lo_dbm : kNoiseFloorSentinelDbm;
        maxs_dbm[b] = std::isfinite(hi_dbm) ? hi_dbm : kNoiseFloorSentinelDbm;
    }
}

void decimate_timedomain_buckets_dbm(const TimeDomainEnvelope& env,
                                     std::size_t src_n,
                                     std::size_t out_n,
                                     std::vector<float>& mins_dbm,
                                     std::vector<float>& avgs_dbm,
                                     std::vector<float>& maxs_dbm) {
    if (out_n == src_n) {
        for (std::size_t i = 0; i < out_n; ++i) {
            mins_dbm[i] = std::isfinite(env.min_dbm[i]) ? env.min_dbm[i] : kNoiseFloorSentinelDbm;
            avgs_dbm[i] = std::isfinite(env.avg_dbm[i]) ? env.avg_dbm[i] : kNoiseFloorSentinelDbm;
            maxs_dbm[i] = std::isfinite(env.max_dbm[i]) ? env.max_dbm[i] : kNoiseFloorSentinelDbm;
        }
        return;
    }
    if (out_n == 0) return;

    for (std::size_t b = 0; b < out_n; ++b) {
        const std::size_t s = (b * src_n) / out_n;
        const std::size_t e = std::min(src_n, std::max(s + 1, ((b + 1) * src_n) / out_n));
        float lo_dbm = std::numeric_limits<float>::infinity();
        float hi_dbm = -std::numeric_limits<float>::infinity();
        double sum_mw = 0.0;
        std::size_t avg_cnt = 0;
        for (std::size_t k = s; k < e; ++k) {
            if (std::isfinite(env.min_dbm[k]) && env.min_dbm[k] < lo_dbm) lo_dbm = env.min_dbm[k];
            if (std::isfinite(env.max_dbm[k]) && env.max_dbm[k] > hi_dbm) hi_dbm = env.max_dbm[k];
            const float sub_avg_dbm = env.avg_dbm[k];
            if (std::isfinite(sub_avg_dbm)) {
                // Average in linear power (mW) rather than arithmetic dBm so burst duty-cycle
                // energy is preserved under bucket decimation.
                const double bounded_dbm =
                    std::clamp(static_cast<double>(sub_avg_dbm), -300.0, 300.0);
                sum_mw += std::pow(10.0, bounded_dbm / 10.0);
                ++avg_cnt;
            }
        }
        mins_dbm[b] = std::isfinite(lo_dbm) ? lo_dbm : kNoiseFloorSentinelDbm;
        if (avg_cnt > 0) {
            const double mean_mw = sum_mw / static_cast<double>(avg_cnt);
            avgs_dbm[b] = static_cast<float>(10.0 * std::log10(std::max(1e-18, mean_mw)));
        } else {
            avgs_dbm[b] = kNoiseFloorSentinelDbm;
        }
        maxs_dbm[b] = std::isfinite(hi_dbm) ? hi_dbm : kNoiseFloorSentinelDbm;
    }
}

[[nodiscard]] float compute_constellation_scale(std::span<const ComplexF> points) noexcept {
    double max_abs = 1.0;
    for (const auto& p : points) {
        const double ar = std::abs(static_cast<double>(p.real()));
        const double ai = std::abs(static_cast<double>(p.imag()));
        if (std::isfinite(ar) && ar > max_abs) max_abs = ar;
        if (std::isfinite(ai) && ai > max_abs) max_abs = ai;
    }
    const double scaled_d = std::min<double>(
        std::max(1.0, max_abs * 1.12), static_cast<double>(std::numeric_limits<float>::max()));
    return static_cast<float>(scaled_d);
}

[[nodiscard]] std::vector<std::uint8_t> encode_constellation_scatter(
    std::span<const ComplexF> points,
    float scale,
    std::size_t max_points) {
    const std::size_t total = points.size();
    const std::size_t cap = std::clamp<std::size_t>(max_points, 64, 8192);
    std::vector<ComplexF> finite_pts;
    finite_pts.reserve(std::min(total, cap));

    if (total <= cap) {
        for (const auto& p : points) {
            if (std::isfinite(p.real()) && std::isfinite(p.imag())) finite_pts.push_back(p);
        }
    } else {
        for (std::size_t i = 0; i < cap; ++i) {
            const auto& p = points[(i * total) / cap];
            if (std::isfinite(p.real()) && std::isfinite(p.imag())) finite_pts.push_back(p);
        }
    }

    std::vector<std::uint8_t> out_bytes;
    out_bytes.reserve(32 + finite_pts.size() * 8);
    push_magic(out_bytes, "ACNS");
    push_u32_le(out_bytes, 1u); // version
    push_u32_le(out_bytes, 0u); // mode = scatter
    push_u32_le(out_bytes, static_cast<std::uint32_t>(finite_pts.size()));
    push_u32_le(out_bytes, static_cast<std::uint32_t>(total));
    push_u32_le(out_bytes, 0u); // grid_size unused
    push_f32_le(out_bytes, scale);
    push_u32_le(out_bytes, 0u); // max_cell_count unused
    for (const auto& p : finite_pts) {
        push_f32_le(out_bytes, p.real());
        push_f32_le(out_bytes, p.imag());
    }
    return out_bytes;
}

[[nodiscard]] std::vector<std::uint8_t> encode_constellation_density(
    std::span<const ComplexF> points,
    float scale,
    std::size_t grid_size) {
    const std::size_t total = points.size();
    const std::size_t gsize = std::clamp<std::size_t>(grid_size, 64, 256);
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

    std::vector<std::uint8_t> out_bytes;
    out_bytes.reserve(32 + cells.size() * 8);
    push_magic(out_bytes, "ACNS");
    push_u32_le(out_bytes, 1u); // version
    push_u32_le(out_bytes, 1u); // mode = sparse 2D density
    push_u32_le(out_bytes, static_cast<std::uint32_t>(cells.size()));
    push_u32_le(out_bytes, static_cast<std::uint32_t>(total));
    push_u32_le(out_bytes, static_cast<std::uint32_t>(gsize));
    push_f32_le(out_bytes, scale);
    push_u32_le(out_bytes, max_cell);
    for (const auto& [key, cnt] : cells) {
        push_u16_le(out_bytes, static_cast<std::uint16_t>(key & 0xFFFFu));
        push_u16_le(out_bytes, static_cast<std::uint16_t>(key >> 16));
        push_u32_le(out_bytes, cnt);
    }
    return out_bytes;
}

} // namespace

std::vector<std::uint8_t> encode_spectrum_binary(const SpectrumTrace& trace,
                                                 std::size_t max_bins,
                                                 std::optional<double> start_hz_override,
                                                 std::optional<double> stop_hz_override) {
    std::vector<std::uint8_t> out_bytes;
    const std::size_t total_bins = trace.power_dbm.size();
    if (total_bins == 0 || !std::isfinite(trace.start_freq_hz) ||
        !std::isfinite(trace.bin_spacing_hz) || trace.bin_spacing_hz <= 0.0) {
        out_bytes.reserve(40);
        write_spectrum_header(out_bytes, 0, trace.stitched_segments, trace.start_freq_hz,
                              trace.bin_spacing_hz, trace.rbw_hz);
        return out_bytes;
    }

    const std::size_t capped_bins = std::clamp<std::size_t>(max_bins, 32, 4096);
    const auto [idx_start, idx_end] =
        compute_spectrum_slice_indices(trace, start_hz_override, stop_hz_override);
    const std::size_t slice_bins = idx_end - idx_start;
    const std::size_t out_bins = std::min(slice_bins, capped_bins);
    const double out_start_hz =
        trace.start_freq_hz + static_cast<double>(idx_start) * trace.bin_spacing_hz;
    const double out_spacing_hz =
        (out_bins > 1)
            ? (static_cast<double>(slice_bins - 1) * trace.bin_spacing_hz /
               static_cast<double>(out_bins - 1))
            : trace.bin_spacing_hz;

    std::vector<float> mins_dbm(out_bins);
    std::vector<float> maxs_dbm(out_bins);
    decimate_spectrum_min_max_dbm(trace.power_dbm, idx_start, idx_end, out_bins, mins_dbm,
                                  maxs_dbm);

    out_bytes.reserve(40 + out_bins * 8);
    write_spectrum_header(out_bytes, out_bins, trace.stitched_segments, out_start_hz,
                          out_spacing_hz, trace.rbw_hz);
    for (float v_dbm : mins_dbm) push_f32_le(out_bytes, v_dbm);
    for (float v_dbm : maxs_dbm) push_f32_le(out_bytes, v_dbm);
    return out_bytes;
}

std::vector<std::uint8_t> encode_timedomain_binary(const TimeDomainEnvelope& env,
                                                   std::size_t max_buckets) {
    const std::size_t src_n =
        std::min({env.min_dbm.size(), env.avg_dbm.size(), env.max_dbm.size()});
    const std::size_t cap = std::clamp<std::size_t>(max_buckets, 16, 2048);
    const std::size_t out_n = std::min(src_n, cap);

    std::vector<float> mins_dbm(out_n);
    std::vector<float> avgs_dbm(out_n);
    std::vector<float> maxs_dbm(out_n);
    decimate_timedomain_buckets_dbm(env, src_n, out_n, mins_dbm, avgs_dbm, maxs_dbm);

    std::vector<std::uint8_t> out_bytes;
    out_bytes.reserve(48 + out_n * 12);
    push_magic(out_bytes, "ATDM");
    push_u32_le(out_bytes, 1u);
    push_u32_le(out_bytes, static_cast<std::uint32_t>(out_n));
    push_u32_le(out_bytes, env.is_saturated ? 1u : 0u);
    push_f64_le(out_bytes, env.sample_rate_hz);
    push_f64_le(out_bytes, env.duration_s);
    push_f64_le(out_bytes, env.trigger_level_dbm);
    push_f64_le(out_bytes, env.adc_full_scale_dbm);
    for (float v_dbm : mins_dbm) push_f32_le(out_bytes, v_dbm);
    for (float v_dbm : avgs_dbm) push_f32_le(out_bytes, v_dbm);
    for (float v_dbm : maxs_dbm) push_f32_le(out_bytes, v_dbm);
    return out_bytes;
}

std::vector<std::uint8_t> encode_constellation_binary(std::span<const ComplexF> points,
                                                      bool density_mode,
                                                      std::size_t grid_size,
                                                      std::size_t max_points) {
    const float scale = compute_constellation_scale(points);
    if (!density_mode) {
        return encode_constellation_scatter(points, scale, max_points);
    }
    return encode_constellation_density(points, scale, grid_size);
}

} // namespace astrolabe::web
