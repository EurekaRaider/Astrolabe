#include "host_engine_internal.hpp"

#include <astrolabe/core/aligned_pool.hpp>
#include <astrolabe/core/string_utils.hpp>
#include <astrolabe/core/types.hpp>
#include <astrolabe/dsp/fir_filter.hpp>
#include <astrolabe/dsp/simd_ops.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <iterator>
#include <numbers>
#include <span>
#include <vector>

namespace astrolabe::engine_detail {

namespace {

constexpr std::size_t kFallbackDdcChunkSamples = 65536;

[[nodiscard]] ComplexF fir_dot_boundary(std::span<const ComplexF> chunk,
                                        std::size_t local_center,
                                        std::size_t half_tap,
                                        std::span<const float> taps) noexcept {
    if (local_center >= chunk.size() + half_tap) {
        return ComplexF(0.0f, 0.0f);
    }
    const std::size_t m_begin = (local_center < half_tap) ? (half_tap - local_center) : 0;
    const std::size_t m_end = std::min(taps.size(), chunk.size() + half_tap - local_center);
    float acc_re = 0.0f;
    float acc_im = 0.0f;
    for (std::size_t m = m_begin; m < m_end; ++m) {
        const std::size_t idx = local_center + m - half_tap;
        const float tap = taps[m];
        acc_re += chunk[idx].real() * tap;
        acc_im += chunk[idx].imag() * tap;
    }
    return ComplexF(acc_re, acc_im);
}

void convolve_decimated_chunk(std::span<const ComplexF> chunk,
                              std::size_t in_begin,
                              std::span<const float> ddc_lpf,
                              std::size_t decim,
                              std::size_t k_start,
                              std::size_t k_end,
                              std::span<ComplexF> out_ch) noexcept {
    const std::size_t half_tap = ddc_lpf.size() / 2;
    const std::size_t right_len = ddc_lpf.size() - half_tap;
    for (std::size_t k = k_start; k < k_end; ++k) {
        const std::size_t local_center = k * decim - in_begin;
        if (local_center >= half_tap && local_center + right_len <= chunk.size()) {
            out_ch[k] = dsp::dot_complex_real_fir(chunk.data() + (local_center - half_tap), ddc_lpf);
        } else {
            out_ch[k] = fir_dot_boundary(chunk, local_center, half_tap, ddc_lpf);
        }
    }
}

[[nodiscard]] std::span<ComplexF> acquire_ddc_scratch(AlignedSlabPool<ComplexF>& slab_pool,
                                                      AlignedSlabPool<ComplexF>::Lease& lease,
                                                      std::vector<ComplexF>& fallback_chunk,
                                                      std::size_t wide_n,
                                                      std::size_t min_buf_cap) {
    lease = slab_pool.acquire();
    if (lease && lease.capacity() >= min_buf_cap) {
        return lease.span(lease.capacity());
    }
    const std::size_t bounded =
        std::max(min_buf_cap, std::min(wide_n, kFallbackDdcChunkSamples));
    fallback_chunk.resize(bounded);
    return fallback_chunk;
}

[[nodiscard]] std::size_t compute_station_output_samples(std::size_t wide_n,
                                                         std::size_t decim,
                                                         double actual_st_fs_hz,
                                                         double capture_time_s) noexcept {
    const std::size_t max_out_n = (decim > 0) ? (wide_n / decim) : 0;
    if (!(capture_time_s > 0.0) || !(actual_st_fs_hz > 0.0)) {
        return max_out_n;
    }
    const double requested = std::round(actual_st_fs_hz * capture_time_s);
    if (!std::isfinite(requested) || !(requested > 0.0)) {
        return max_out_n;
    }
    const auto target_n = static_cast<std::size_t>(std::max(64.0, requested));
    return std::min(max_out_n, target_n);
}

void decimate_without_lpf(std::span<const ComplexF> wide_ch,
                          double dphi_rad,
                          std::size_t decim,
                          std::size_t out_n,
                          std::span<ComplexF> out_ch) noexcept {
    for (std::size_t k = 0; k < out_n; ++k) {
        const std::size_t idx = k * decim;
        const double ph_rad = wrap_pi(static_cast<double>(idx) * dphi_rad);
        out_ch[k] = wide_ch[idx] *
                    ComplexF(static_cast<float>(std::cos(ph_rad)),
                             static_cast<float>(std::sin(ph_rad)));
    }
}

void run_streaming_ddc_chunks(std::span<const ComplexF> wide_ch,
                              std::span<ComplexF> scratch,
                              double dphi_rad,
                              std::span<const float> ddc_lpf,
                              std::size_t decim,
                              std::size_t out_n,
                              std::span<ComplexF> out_ch) noexcept {
    const std::size_t wide_n = wide_ch.size();
    const std::size_t half_tap = ddc_lpf.size() / 2;
    const std::size_t right_tap = ddc_lpf.size() - 1 - half_tap;
    const std::size_t buf_cap = scratch.size();

    for (std::size_t k_start = 0; k_start < out_n;) {
        const std::size_t first_center = k_start * decim;
        const std::size_t in_begin = (first_center > half_tap) ? (first_center - half_tap) : 0;
        std::size_t k_end = out_n;
        if (in_begin + buf_cap < wide_n) {
            const std::size_t max_center = in_begin + buf_cap - right_tap - 1;
            k_end = std::min(out_n, max_center / decim + 1);
            if (k_end <= k_start) {
                k_end = k_start + 1;
            }
        }
        const std::size_t in_end = std::min(wide_n, (k_end - 1) * decim + right_tap + 1);
        const std::size_t chunk_len = in_end - in_begin;
        auto chunk = scratch.subspan(0, chunk_len);
        std::copy_n(wide_ch.data() + in_begin, chunk_len, chunk.data());
        if (std::abs(dphi_rad) > 0.0) {
            const double init_ph_rad = wrap_pi(static_cast<double>(in_begin) * dphi_rad);
            dsp::frequency_shift_inplace(chunk, dphi_rad, init_ph_rad);
        }
        convolve_decimated_chunk(chunk, in_begin, ddc_lpf, decim, k_start, k_end, out_ch);
        k_start = k_end;
    }
}

void copy_station_channel_meta(const CalibratedBurstMeta& wide_meta,
                               std::size_t wide_ch_idx,
                               CalibratedBurstMeta& st_meta) {
    if (wide_ch_idx < wide_meta.channel_fixture_loss_db.size()) {
        st_meta.channel_fixture_loss_db.push_back(wide_meta.channel_fixture_loss_db[wide_ch_idx]);
    }
    if (wide_ch_idx < wide_meta.channel_hw_gains_db.size()) {
        st_meta.channel_hw_gains_db.push_back(wide_meta.channel_hw_gains_db[wide_ch_idx]);
    }
    const std::uint8_t ch_sat =
        (wide_ch_idx < wide_meta.channel_saturated.size())
            ? wide_meta.channel_saturated[wide_ch_idx]
            : (wide_meta.is_saturated ? 1u : 0u);
    st_meta.channel_saturated.push_back(ch_sat);
    if (ch_sat != 0u) {
        st_meta.is_saturated = true;
    }
}

[[nodiscard]] CalibratedIqBurst allocate_station_burst(const CalibratedBurstMeta& wide_meta,
                                                       const StationPlan& plan,
                                                       double actual_st_fs_hz,
                                                       std::size_t out_n) {
    CalibratedIqBurst st_burst;
    st_burst.meta = wide_meta;
    st_burst.meta.center_freq_hz = plan.st.center_freq_hz;
    st_burst.meta.sample_rate_hz = actual_st_fs_hz;
    st_burst.meta.bandwidth_hz = std::max(1e3, plan.scfg.bandwidth_hz);
    st_burst.meta.num_channels = plan.st.channels.size();
    st_burst.meta.samples_per_channel = out_n;
    st_burst.meta.applied_fixture_loss_db = plan.applied_loss_db;
    st_burst.meta.is_saturated = false;
    st_burst.meta.channel_saturated.clear();
    st_burst.meta.channel_fixture_loss_db.clear();
    st_burst.meta.channel_hw_gains_db.clear();
    st_burst.samples.resize(plan.st.channels.size() * out_n);
    return st_burst;
}

void apply_station_rx_cal_delta(const IRfDevice& device,
                                double st_freq_hz,
                                double mid_freq_hz,
                                double ch_gain_db,
                                std::size_t phys_ch,
                                std::span<ComplexF> out_ch) {
    if (std::abs(st_freq_hz - mid_freq_hz) <= 1.0) return;
    const double delta_db = device.lookup_rx_cal_offset_db(st_freq_hz, ch_gain_db, phys_ch) -
                            device.lookup_rx_cal_offset_db(mid_freq_hz, ch_gain_db, phys_ch);
    if (std::abs(delta_db) <= 1e-6) return;
    const auto scale = static_cast<float>(std::pow(10.0, delta_db / 20.0));
    for (auto& s : out_ch) {
        s *= scale;
    }
}

} // namespace

void decimate_shifted_channel(std::span<const ComplexF> wide_ch,
                              AlignedSlabPool<ComplexF>& slab_pool,
                              double dphi_rad,
                              std::span<const float> ddc_lpf,
                              std::size_t decim,
                              std::span<ComplexF> out_ch) {
    if (wide_ch.empty() || out_ch.empty() || decim == 0) {
        return;
    }
    const std::size_t out_n = std::min(out_ch.size(), wide_ch.size() / decim);
    if (out_n == 0) {
        return;
    }
    if (decim == 1) {
        std::copy_n(wide_ch.data(), out_n, out_ch.data());
        if (std::abs(dphi_rad) > 0.0) {
            dsp::frequency_shift_inplace(out_ch.subspan(0, out_n), dphi_rad, 0.0);
        }
        return;
    }
    if (ddc_lpf.empty()) {
        decimate_without_lpf(wide_ch, dphi_rad, decim, out_n, out_ch);
        return;
    }

    AlignedSlabPool<ComplexF>::Lease lease;
    std::vector<ComplexF> fallback_chunk;
    const std::span<ComplexF> scratch =
        acquire_ddc_scratch(slab_pool, lease, fallback_chunk, wide_ch.size(), ddc_lpf.size() + decim);
    run_streaming_ddc_chunks(wide_ch, scratch, dphi_rad, ddc_lpf, decim, out_n, out_ch);
}

CalibratedIqBurst extract_station_burst_ddc(const SharedDdcCtx& ctx,
                                            const IRfDevice& device,
                                            AlignedSlabPool<ComplexF>& slab_pool,
                                            const StationPlan& plan,
                                            double mid_freq_hz,
                                            double wide_fs_hz,
                                            double fs_st_hz,
                                            std::size_t decim) {
    const auto& st = plan.st;
    const double actual_wide_fs_hz =
        (ctx.wide_burst.meta.sample_rate_hz > 0.0) ? ctx.wide_burst.meta.sample_rate_hz : wide_fs_hz;
    const double actual_st_fs_hz =
        (ctx.wide_burst.meta.sample_rate_hz > 0.0 && decim > 0)
            ? (actual_wide_fs_hz / static_cast<double>(decim))
            : fs_st_hz;
    const std::size_t out_n = compute_station_output_samples(
        ctx.wide_burst.meta.samples_per_channel, decim, actual_st_fs_hz, plan.scfg.capture_time_s);
    CalibratedIqBurst st_burst =
        allocate_station_burst(ctx.wide_burst.meta, plan, actual_st_fs_hz, out_n);

    const double df_hz = st.center_freq_hz - mid_freq_hz;
    const double dphi_rad =
        (actual_wide_fs_hz > 0.0) ? (-2.0 * std::numbers::pi * df_hz / actual_wide_fs_hz) : 0.0;

    for (std::size_t c = 0; c < st.channels.size(); ++c) {
        const std::size_t phys_ch = st.channels[c];
        const auto it = std::find(ctx.all_channels.begin(), ctx.all_channels.end(), phys_ch);
        if (it == ctx.all_channels.end()) continue;
        const auto wide_ch_idx =
            static_cast<std::size_t>(std::distance(ctx.all_channels.begin(), it));
        copy_station_channel_meta(ctx.wide_burst.meta, wide_ch_idx, st_burst.meta);
        const auto wide_ch = ctx.wide_burst.channel_view(wide_ch_idx);
        auto out_ch = st_burst.channel_mutable_view(c);
        if (decim == 1 && std::abs(df_hz) < 1e-3) {
            std::copy_n(wide_ch.data(), std::min(out_n, wide_ch.size()), out_ch.data());
        } else {
            decimate_shifted_channel(wide_ch, slab_pool, dphi_rad, ctx.ddc_lpf, decim, out_ch);
        }
        const double ch_gain_db = (wide_ch_idx < ctx.wide_burst.meta.channel_hw_gains_db.size())
                                      ? ctx.wide_burst.meta.channel_hw_gains_db[wide_ch_idx]
                                      : ctx.wide_burst.meta.hw_gain_db;
        apply_station_rx_cal_delta(device, st.center_freq_hz, mid_freq_hz, ch_gain_db, phys_ch,
                                   out_ch);
    }
    if (!st_burst.meta.channel_hw_gains_db.empty()) {
        st_burst.meta.hw_gain_db = st_burst.meta.channel_hw_gains_db[0];
    }
    return st_burst;
}

} // namespace astrolabe::engine_detail
