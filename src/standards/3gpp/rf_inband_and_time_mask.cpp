#include <astrolabe/dsp/simd_ops.hpp>
#include <astrolabe/standards/3gpp/rf_spectrum_time.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <span>
#include <vector>

namespace astrolabe::standards::threegpp {

namespace {

[[nodiscard]] double carrier_leakage_limit_dbc(double carrier_power_dbm) noexcept {
    const double p = std::isfinite(carrier_power_dbm) ? carrier_power_dbm : 0.0;
    if (p > 10.0) return -28.0;
    if (p >= 0.0) return -25.0;
    if (p >= -30.0) return -20.0;
    return -10.0;
}

// 3GPP TS 36.101 Table 6.5.2.3.1-1 / TS 38.101-1 Table 6.4.2.3-1 per-RB in-band emission limit
// (dBc relative to mean allocated RB power): linear power sum of general EVM/RB regrowth curve,
// mirrored IQ image term (-25/-28 dBc), and power-dependent center DC-RB carrier-leakage term.
[[nodiscard]] double compute_3gpp_ibe_limit_dbc(std::size_t rb,
                                                std::size_t n_rb,
                                                std::size_t a0,
                                                std::size_t alloc_end,
                                                ModScheme mod,
                                                double evm_limit_pct,
                                                bool null_dc_subcarrier,
                                                double carrier_power_dbm,
                                                double scs_khz) noexcept {
    const std::size_t eff_alloc = alloc_end - a0;
    const std::size_t delta_rb = (rb < a0) ? (a0 - rb) : (rb - (alloc_end - 1));
    const double alloc_d = static_cast<double>(eff_alloc);
    const double n_rb_d = static_cast<double>(n_rb);

    const double floor_nrb_dbc = -25.0 - 10.0 * std::log10(n_rb_d / alloc_d);
    const double evm_frac = std::clamp(
        std::isfinite(evm_limit_pct) ? (evm_limit_pct / 100.0) : 0.08, 0.01, 1.0);
    const double evm_slope_dbc =
        20.0 * std::log10(evm_frac) - 3.0 - 5.0 * static_cast<double>(delta_rb - 1) / alloc_d;
    const double p_rb_dbm =
        (std::isfinite(carrier_power_dbm) ? carrier_power_dbm : 0.0) - 10.0 * std::log10(alloc_d);
    const double eff_scs_khz =
        (std::isfinite(scs_khz) && scs_khz > 0.0) ? std::max(15.0, scs_khz) : 15.0;
    // TS 38.101-1 Table 6.4.2.3-1: -57 dBm / 180 kHz scales by +10*log10(SCS/15) per RB.
    const double abs_floor_dbc = -57.0 + 10.0 * std::log10(eff_scs_khz / 15.0) - p_rb_dbm;
    const double gen_dbc = std::max({floor_nrb_dbc, evm_slope_dbc, abs_floor_dbc});
    const double p_gen = std::pow(10.0, gen_dbc / 10.0);

    const std::size_t mirror_rb = n_rb - 1 - rb;
    const bool is_iq_image = (mirror_rb >= a0 && mirror_rb < alloc_end);
    const double iq_dbc = (mod == ModScheme::Qam256) ? -28.0 : -25.0;
    const double p_iq = is_iq_image ? std::pow(10.0, iq_dbc / 10.0) : 0.0;

    double p_dc = 0.0;
    if (!null_dc_subcarrier) {
        const bool even_nrb = (n_rb % 2 == 0);
        const bool is_dc_rb = (rb == n_rb / 2) || (even_nrb && (rb + 1 == n_rb / 2));
        if (is_dc_rb) {
            const double dc_dbc = carrier_leakage_limit_dbc(carrier_power_dbm);
            p_dc = alloc_d * std::pow(10.0, dc_dbc / 10.0);
        }
    }

    return 10.0 * std::log10(std::max(1e-20, p_gen + p_iq + p_dc));
}

void accumulate_grid_rb_powers(const ResourceGrid& grid,
                               std::size_t n_rb,
                               std::span<const std::size_t> active_symbols,
                               std::vector<double>& rb_pwr) noexcept {
    rb_pwr.assign(n_rb, 0.0);
    auto accum_sym = [&](std::size_t l) {
        if (l >= grid.num_symbols) return;
        const auto row = grid.symbol_row(l);
        for (std::size_t sc = 0; sc < n_rb * 12; ++sc) {
            const double re = row[sc].real();
            const double im = row[sc].imag();
            rb_pwr[sc / 12] += re * re + im * im;
        }
    };
    if (active_symbols.empty()) {
        for (std::size_t l = 0; l < grid.num_symbols; ++l) accum_sym(l);
    } else {
        for (std::size_t l : active_symbols) accum_sym(l);
    }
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
            const double re = row[sc].real();
            const double im = row[sc].imag();
            const double p = re * re + im * im;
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
                                               std::size_t alloc_rb_count,
                                               ModScheme mod,
                                               double evm_limit_pct,
                                               bool null_dc_subcarrier,
                                               std::span<const std::size_t> active_symbols,
                                               double carrier_power_dbm,
                                               double scs_khz) noexcept {
    InBandEmissionResult res;
    const std::size_t n_rb = grid.num_subcarriers / 12;
    const std::size_t a0 = std::min(alloc_rb_start, n_rb);
    const std::size_t alloc_end = std::min(n_rb, a0 + alloc_rb_count);
    const std::size_t eff_alloc = alloc_end - a0;
    if (n_rb == 0 || grid.num_symbols == 0 || eff_alloc == 0 || eff_alloc >= n_rb) {
        return res; // Full-RB allocation has no unallocated in-band RBs.
    }

    std::vector<double> rb_pwr;
    accumulate_grid_rb_powers(grid, n_rb, active_symbols, rb_pwr);
    for (double p : rb_pwr) {
        if (!std::isfinite(p)) {
            res.pass = false;
            res.worst_margin_db = -999.0;
            return res;
        }
    }
    double alloc_mean = 0.0;
    for (std::size_t rb = a0; rb < alloc_end; ++rb) {
        alloc_mean += rb_pwr[rb];
    }
    alloc_mean /= static_cast<double>(eff_alloc);
    if (!std::isfinite(alloc_mean) || !(alloc_mean > 1e-20)) {
        res.pass = false;
        res.worst_margin_db = -999.0;
        return res;
    }

    for (std::size_t rb = 0; rb < n_rb; ++rb) {
        if (rb >= a0 && rb < alloc_end) continue;
        const double rel_dbc = 10.0 * std::log10(std::max(1e-20, rb_pwr[rb] / alloc_mean));
        res.max_unalloc_rb_dbc = std::max(res.max_unalloc_rb_dbc, rel_dbc);
        const double limit_dbc = compute_3gpp_ibe_limit_dbc(
            rb, n_rb, a0, alloc_end, mod, evm_limit_pct, null_dc_subcarrier, carrier_power_dbm,
            scs_khz);
        const double margin_db = limit_dbc - rel_dbc;
        res.worst_margin_db = std::min(res.worst_margin_db, margin_db);
        if (margin_db < 0.0) res.pass = false;
    }
    return res;
}

TddOnOffMaskResult evaluate_tdd_on_off_mask(std::span<const ComplexF> iq,
                                            double sample_rate_hz,
                                            double off_limit_dbm,
                                            double ramp_exclusion_us) noexcept {
    TddOnOffMaskResult res;
    res.off_limit_dbm = off_limit_dbm;
    if (iq.empty() || !std::isfinite(sample_rate_hz) || !(sample_rate_hz > 0.0) ||
        !std::isfinite(off_limit_dbm) || !std::isfinite(ramp_exclusion_us) ||
        !dsp::all_finite_iq(iq)) {
        res.pass = false;
        return res;
    }

    const double raw_blk =
        std::clamp(sample_rate_hz * 10e-6, 16.0, static_cast<double>(iq.size() + 1));
    const auto blk_samples = static_cast<std::size_t>(raw_blk);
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

    // -17 dB below peak 10 us block avoids misclassifying deep 1-RB CP-OFDM fades as OFF
    // while still separating true OFF leakage behind active ON bursts.
    const double on_thresh_mw = peak_blk_mw * 0.02;
    const double raw_ramp =
        std::clamp(std::ceil(std::max(0.0, ramp_exclusion_us) / 10.0), 1.0, static_cast<double>(n_blk));
    const auto ramp_blks = static_cast<std::size_t>(raw_ramp);
    std::vector<std::uint8_t> on_or_ramp(n_blk, 0u);
    double on_sum_mw = 0.0;
    std::size_t on_cnt = 0;
    for (std::size_t b = 0; b < n_blk; ++b) {
        if (blk_mw[b] < on_thresh_mw) continue;
        on_sum_mw += blk_mw[b];
        ++on_cnt;
        const std::size_t lo = (b > ramp_blks) ? (b - ramp_blks) : 0;
        const std::size_t hi = std::min(n_blk - 1, b + ramp_blks);
        for (std::size_t r = lo; r <= hi; ++r) on_or_ramp[r] = 1u;
    }

    double off_sum_mw = 0.0;
    std::size_t off_cnt = 0;
    for (std::size_t b = 0; b < n_blk; ++b) {
        if (on_or_ramp[b] == 0u) {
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
