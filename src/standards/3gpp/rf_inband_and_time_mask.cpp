#include <astrolabe/dsp/simd_ops.hpp>
#include <astrolabe/standards/3gpp/rf_spectrum_time.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <span>
#include <vector>

namespace astrolabe::standards::threegpp {

namespace {

// 3GPP TS 38.521-1 §6.4.2.3.2 / TS 38.101-1 Table 6.4.2.3-1 per-RB in-band emission limit (dBc
// relative to mean allocated RB power): linear power sum of general regrowth curve, mirrored IQ
// modulator image term (-25 dBc), and center DC-RB carrier-leakage term (-28 dBc of total power).
[[nodiscard]] double compute_3gpp_ibe_limit_dbc(std::size_t rb,
                                                std::size_t n_rb,
                                                std::size_t a0,
                                                std::size_t alloc_end) noexcept {
    const std::size_t eff_alloc = alloc_end - a0;
    const std::size_t delta_rb = (rb < a0) ? (a0 - rb) : (rb - (alloc_end - 1));
    const double gen_dbc = std::max(
        -30.0,
        -25.0 - 5.0 * static_cast<double>(delta_rb - 1) / static_cast<double>(eff_alloc));
    const double p_gen = std::pow(10.0, gen_dbc / 10.0);

    const std::size_t mirror_rb = n_rb - 1 - rb;
    const bool is_iq_image = (mirror_rb >= a0 && mirror_rb < alloc_end);
    const double p_iq = is_iq_image ? std::pow(10.0, -25.0 / 10.0) : 0.0;

    const bool is_dc_rb = (rb == n_rb / 2) || ((n_rb % 2 == 0) && (rb + 1 == n_rb / 2));
    const double p_dc =
        is_dc_rb ? (static_cast<double>(eff_alloc) * std::pow(10.0, -28.0 / 10.0)) : 0.0;

    return 10.0 * std::log10(std::max(1e-20, p_gen + p_iq + p_dc));
}

} // namespace

ResourceBlockProfile build_rb_power_profile(const ResourceGrid& grid,
                                            std::size_t alloc_rb_start,
                                            std::size_t alloc_rb_count,
                                            double scs_khz,
                                            std::span<const std::size_t> active_symbols) {
    ResourceBlockProfile out;
    const std::size_t n_rb = grid.num_subcarriers / 12;
    if (n_rb == 0 || grid.num_symbols == 0 || !std::isfinite(scs_khz) || !(scs_khz > 0.0)) {
        return out;
    }

    std::vector<double> rb_pwr(n_rb, 0.0);
    auto accum_sym = [&](std::size_t l) {
        if (l >= grid.num_symbols) return;
        const auto row = grid.symbol_row(l);
        for (std::size_t sc = 0; sc < n_rb * 12; ++sc) {
            const double p = static_cast<double>(std::norm(row[sc]));
            if (std::isfinite(p)) rb_pwr[sc / 12] += p;
        }
    };
    if (active_symbols.empty()) {
        for (std::size_t l = 0; l < grid.num_symbols; ++l) accum_sym(l);
    } else {
        for (std::size_t l : active_symbols) accum_sym(l);
    }

    const std::size_t a0 = std::min(alloc_rb_start, n_rb);
    const std::size_t a1 = std::min(n_rb, a0 + alloc_rb_count);
    double ref_mean = 0.0;
    if (a1 > a0) {
        for (std::size_t rb = a0; rb < a1; ++rb) ref_mean += rb_pwr[rb];
        ref_mean /= static_cast<double>(a1 - a0);
    } else {
        ref_mean = *std::max_element(rb_pwr.begin(), rb_pwr.end());
    }
    if (!(ref_mean > 1e-20) || !std::isfinite(ref_mean)) return out;

    out.total_rb = n_rb;
    out.scs_khz = scs_khz;
    out.rb_power_dbc.resize(n_rb);
    out.rb_allocated.resize(n_rb);
    for (std::size_t rb = 0; rb < n_rb; ++rb) {
        out.rb_allocated[rb] = (rb >= a0 && rb < a1) ? 1u : 0u;
        const double dbc = 10.0 * std::log10(std::max(1e-20, rb_pwr[rb] / ref_mean));
        out.rb_power_dbc[rb] = static_cast<float>(std::clamp(dbc, -85.0, 20.0));
    }
    return out;
}

InBandEmissionResult evaluate_inband_emissions(const ResourceGrid& grid,
                                               std::size_t alloc_rb_start,
                                               std::size_t alloc_rb_count) noexcept {
    InBandEmissionResult res;
    const std::size_t n_rb = grid.num_subcarriers / 12;
    const std::size_t a0 = std::min(alloc_rb_start, n_rb);
    const std::size_t alloc_end = std::min(n_rb, a0 + alloc_rb_count);
    const std::size_t eff_alloc = alloc_end - a0;
    if (n_rb == 0 || grid.num_symbols == 0 || eff_alloc == 0 || eff_alloc >= n_rb) {
        return res; // Full-RB allocation has no unallocated in-band RBs.
    }

    std::vector<double> rb_pwr(n_rb, 0.0);
    for (std::size_t l = 0; l < grid.num_symbols; ++l) {
        const auto row = grid.symbol_row(l);
        for (std::size_t sc = 0; sc < n_rb * 12; ++sc) {
            rb_pwr[sc / 12] += static_cast<double>(std::norm(row[sc]));
        }
    }
    double alloc_mean = 0.0;
    for (std::size_t rb = a0; rb < alloc_end; ++rb) {
        alloc_mean += rb_pwr[rb];
    }
    alloc_mean /= static_cast<double>(eff_alloc);
    if (!std::isfinite(alloc_mean)) {
        res.pass = false;
        res.worst_margin_db = -999.0;
        return res;
    }
    if (!(alloc_mean > 1e-20)) return res;

    for (std::size_t rb = 0; rb < n_rb; ++rb) {
        if (!std::isfinite(rb_pwr[rb])) {
            res.pass = false;
            res.worst_margin_db = -999.0;
            return res;
        }
        if (rb >= a0 && rb < alloc_end) continue;
        const double rel_dbc = 10.0 * std::log10(std::max(1e-20, rb_pwr[rb] / alloc_mean));
        res.max_unalloc_rb_dbc = std::max(res.max_unalloc_rb_dbc, rel_dbc);
        const double limit_dbc = compute_3gpp_ibe_limit_dbc(rb, n_rb, a0, alloc_end);
        const double margin_db = limit_dbc - rel_dbc;
        res.worst_margin_db = std::min(res.worst_margin_db, margin_db);
        if (margin_db < 0.0) res.pass = false;
    }
    return res;
}

TddOnOffMaskResult evaluate_tdd_on_off_mask(std::span<const ComplexF> iq,
                                            double sample_rate_hz,
                                            double off_limit_dbm) noexcept {
    TddOnOffMaskResult res;
    res.off_limit_dbm = off_limit_dbm;
    if (iq.empty() || !(sample_rate_hz > 0.0)) return res;

    const std::size_t blk_samples =
        std::max<std::size_t>(16, static_cast<std::size_t>(sample_rate_hz * 10e-6));
    const std::size_t n_blk = iq.size() / blk_samples;
    if (n_blk < 6) {
        res.on_power_dbm =
            10.0 * std::log10(std::max(1e-20, dsp::compute_power_stats_mw(iq).mean_mw));
        return res;
    }

    std::vector<double> blk_mw(n_blk, 0.0);
    double peak_blk_mw = 0.0;
    for (std::size_t b = 0; b < n_blk; ++b) {
        blk_mw[b] = dsp::compute_power_stats_mw(iq.subspan(b * blk_samples, blk_samples)).mean_mw;
        peak_blk_mw = std::max(peak_blk_mw, blk_mw[b]);
    }

    const double on_thresh_mw = peak_blk_mw * 0.25;
    const double off_thresh_mw = peak_blk_mw * 0.01;
    double on_sum_mw = 0.0;
    double off_sum_mw = 0.0;
    std::size_t on_cnt = 0;
    std::size_t off_cnt = 0;
    for (std::size_t b = 0; b < n_blk; ++b) {
        if (blk_mw[b] >= on_thresh_mw) {
            on_sum_mw += blk_mw[b];
            ++on_cnt;
            continue;
        }
        const bool isolated_off = (blk_mw[b] <= off_thresh_mw) &&
                                  !(b > 0 && blk_mw[b - 1] > off_thresh_mw) &&
                                  !(b + 1 < n_blk && blk_mw[b + 1] > off_thresh_mw);
        if (isolated_off) {
            off_sum_mw += blk_mw[b];
            ++off_cnt;
        }
    }

    if (on_cnt > 0) {
        res.on_power_dbm =
            10.0 * std::log10(std::max(1e-20, on_sum_mw / static_cast<double>(on_cnt)));
    }
    if (off_cnt >= 2) {
        res.is_bursty = true;
        res.off_power_dbm =
            10.0 * std::log10(std::max(1e-20, off_sum_mw / static_cast<double>(off_cnt)));
        res.pass = (res.off_power_dbm <= off_limit_dbm);
    }
    return res;
}

} // namespace astrolabe::standards::threegpp
