#include <astrolabe/dsp/simd_ops.hpp>
#include <astrolabe/dsp/spectrum_stitcher.hpp>
#include <astrolabe/standards/3gpp/rf_spectrum_time.hpp>

#include <algorithm>
#include <bit>
#include <cmath>
#include <limits>

namespace astrolabe::standards::threegpp {

namespace {

bool trace_is_valid_finite(const SpectrumTrace& tr) noexcept {
    if (tr.power_dbm.empty() || !std::isfinite(tr.start_freq_hz) ||
        !std::isfinite(tr.bin_spacing_hz) || !(tr.bin_spacing_hz > 0.0) ||
        !std::isfinite(tr.rbw_hz)) {
        return false;
    }
    for (float v : tr.power_dbm) {
        if (!std::isfinite(v)) return false;
    }
    return true;
}

int safe_clamped_bin(double raw_idx, int n_bins) noexcept {
    if (!std::isfinite(raw_idx) || n_bins <= 1) return 0;
    const double clamped = std::clamp(raw_idx, 0.0, static_cast<double>(n_bins - 1));
    return static_cast<int>(clamped);
}

bool span_covers(const SpectrumTrace& tr, double f_lo, double f_hi) noexcept {
    if (tr.power_dbm.empty() || !(tr.bin_spacing_hz > 0.0) || !std::isfinite(f_lo) ||
        !std::isfinite(f_hi)) {
        return false;
    }
    const double tr_end =
        tr.start_freq_hz + static_cast<double>(tr.power_dbm.size() - 1) * tr.bin_spacing_hz;
    return f_lo >= tr.start_freq_hz - tr.bin_spacing_hz &&
           f_hi <= tr_end + tr.bin_spacing_hz;
}

double bin_density_scale(const SpectrumTrace& tr) noexcept {
    const double rbw = (tr.rbw_hz > 0.0) ? tr.rbw_hz : (1.5 * tr.bin_spacing_hz);
    return tr.bin_spacing_hz / std::max(1.0, rbw);
}

void eval_sem_single_side(const SpectrumTrace& trace,
                          double edge_freq_hz,
                          double sign_dir,
                          const SemLimitSegment& seg,
                          SemEvalResult& io) noexcept {
    const double span_seg = std::max(1.0, seg.stop_offset_hz - seg.start_offset_hz);
    const double rbw_guard = std::max(0.5 * seg.meas_bw_hz, 1.5 * trace.rbw_hz);
    const double step_hz = std::max(trace.bin_spacing_hz, 0.5 * seg.meas_bw_hz);
    for (double off = seg.start_offset_hz + rbw_guard;
         off <= seg.stop_offset_hz - 0.25 * seg.meas_bw_hz + 1.0;
         off += step_hz) {
        const double fc = edge_freq_hz + sign_dir * off;
        const double f_lo = fc - 0.5 * seg.meas_bw_hz;
        const double f_hi = fc + 0.5 * seg.meas_bw_hz;
        if (!span_covers(trace, f_lo, f_hi)) continue;

        ++io.evaluated_points;
        const double meas_dbm = integrate_band_power_dbm(trace, f_lo, f_hi);
        const double t = std::clamp((off - seg.start_offset_hz) / span_seg, 0.0, 1.0);
        const double limit_dbm = seg.start_limit_dbm + t * (seg.stop_limit_dbm - seg.start_limit_dbm);
        const double margin_db = limit_dbm - meas_dbm;
        if (!std::isfinite(margin_db)) {
            io.pass = false;
            io.worst_margin_db = -999.0;
            continue;
        }
        if (margin_db < io.worst_margin_db) {
            io.worst_margin_db = margin_db;
            io.worst_offset_hz = sign_dir * off;
        }
        if (margin_db < 0.0) {
            io.pass = false;
        }
    }
}

} // namespace

Result<SpectrumTrace> build_burst_spectrum_trace(std::span<const ComplexF> iq,
                                                 double center_freq_hz,
                                                 double sample_rate_hz,
                                                 dsp::IFftBackend& fft,
                                                 std::size_t fft_size) {
    const std::size_t n_fft = std::clamp<std::size_t>(std::bit_ceil(fft_size), 256, 16384);
    auto psd = dsp::SegmentedSpectrumStitcher::compute_segment_psd_dbm(
        iq, center_freq_hz, sample_rate_hz, n_fft, fft);
    if (!psd) return std::unexpected(psd.error());

    SpectrumTrace tr;
    tr.bin_spacing_hz = psd->bin_spacing_hz;
    tr.rbw_hz = 1.5 * psd->bin_spacing_hz;
    tr.start_freq_hz = center_freq_hz - 0.5 * sample_rate_hz;
    tr.power_dbm = std::move(psd->power_dbm);
    tr.stitched_segments = 1;
    return tr;
}

double integrate_band_power_dbm(const SpectrumTrace& trace,
                                double f_low_hz,
                                double f_high_hz) noexcept {
    if (trace.power_dbm.empty() || !std::isfinite(trace.start_freq_hz) ||
        !std::isfinite(trace.bin_spacing_hz) || !(trace.bin_spacing_hz > 0.0) ||
        !std::isfinite(f_low_hz) || !std::isfinite(f_high_hz) || f_high_hz <= f_low_hz) {
        return -140.0;
    }
    const auto n_bins = static_cast<int>(trace.power_dbm.size());
    const double raw0 = std::ceil((f_low_hz - trace.start_freq_hz) / trace.bin_spacing_hz);
    const double raw1 = std::floor((f_high_hz - trace.start_freq_hz) / trace.bin_spacing_hz);
    if (raw1 < raw0) {
        const int idx = safe_clamped_bin(raw0, n_bins);
        const float bval = trace.power_dbm[static_cast<std::size_t>(idx)];
        if (!std::isfinite(bval)) return std::numeric_limits<double>::quiet_NaN();
        const double rbw = (trace.rbw_hz > 0.0 && std::isfinite(trace.rbw_hz))
                               ? trace.rbw_hz
                               : (1.5 * trace.bin_spacing_hz);
        const double ratio = (f_high_hz - f_low_hz) / std::max(1.0, rbw);
        return static_cast<double>(bval) + 10.0 * std::log10(std::max(1e-12, ratio));
    }
    const int i0 = safe_clamped_bin(raw0, n_bins);
    const int i1 = safe_clamped_bin(raw1, n_bins);

    const double scale = bin_density_scale(trace);
    double sum_mw = 0.0;
    for (int i = i0; i <= i1; ++i) {
        const float bval = trace.power_dbm[static_cast<std::size_t>(i)];
        if (!std::isfinite(bval)) return std::numeric_limits<double>::quiet_NaN();
        sum_mw += std::pow(10.0, static_cast<double>(bval) / 10.0) * scale;
    }
    return 10.0 * std::log10(std::max(1e-20, sum_mw));
}

double compute_obw_99_hz(const SpectrumTrace& trace,
                         double center_hz,
                         double max_half_span_hz) noexcept {
    if (trace.power_dbm.empty() || !std::isfinite(trace.start_freq_hz) ||
        !std::isfinite(trace.bin_spacing_hz) || !(trace.bin_spacing_hz > 0.0) ||
        !std::isfinite(center_hz) || !std::isfinite(max_half_span_hz) ||
        !(max_half_span_hz > 0.0)) {
        return 0.0;
    }
    const auto n_bins = static_cast<int>(trace.power_dbm.size());
    const int i0 = safe_clamped_bin(
        std::floor((center_hz - max_half_span_hz - trace.start_freq_hz) / trace.bin_spacing_hz),
        n_bins);
    const int i1 = safe_clamped_bin(
        std::ceil((center_hz + max_half_span_hz - trace.start_freq_hz) / trace.bin_spacing_hz),
        n_bins);
    if (i1 <= i0) return 0.0;

    std::vector<double> lin(static_cast<std::size_t>(i1 - i0 + 1));
    double total = 0.0;
    for (int i = i0; i <= i1; ++i) {
        const float bval = trace.power_dbm[static_cast<std::size_t>(i)];
        if (!std::isfinite(bval)) return 0.0;
        const double p = std::pow(10.0, static_cast<double>(bval) / 10.0);
        lin[static_cast<std::size_t>(i - i0)] = p;
        total += p;
    }
    if (!(total > 1e-20)) return 0.0;

    const double tail_target = 0.005 * total;
    double acc_lo = 0.0;
    std::size_t idx_lo = 0;
    while (idx_lo + 1 < lin.size() && acc_lo + lin[idx_lo] < tail_target) {
        acc_lo += lin[idx_lo++];
    }
    double acc_hi = 0.0;
    std::size_t idx_hi = lin.size() - 1;
    while (idx_hi > idx_lo && acc_hi + lin[idx_hi] < tail_target) {
        acc_hi += lin[idx_hi--];
    }
    return static_cast<double>(idx_hi - idx_lo + 1) * trace.bin_spacing_hz;
}

AclrResult evaluate_3gpp_aclr(const SpectrumTrace& trace,
                              double center_freq_hz,
                              const AclrSpec& spec) noexcept {
    AclrResult res;
    if (!trace_is_valid_finite(trace) || !std::isfinite(center_freq_hz) ||
        !(spec.main_integ_bw_hz > 0.0) || !(spec.adj_integ_bw_hz > 0.0)) {
        res.available = !trace.power_dbm.empty();
        if (res.available) res.worst_adj_dbc = 999.0;
        return res;
    }
    res.carrier_power_dbm = integrate_band_power_dbm(
        trace, center_freq_hz - 0.5 * spec.main_integ_bw_hz,
        center_freq_hz + 0.5 * spec.main_integ_bw_hz);
    if (!std::isfinite(res.carrier_power_dbm)) {
        res.available = true;
        res.worst_adj_dbc = 999.0;
        return res;
    }

    auto rel_dbc = [&](double offset_hz, double bw_hz, bool& covered_out) -> double {
        const double f_lo = center_freq_hz + offset_hz - 0.5 * bw_hz;
        const double f_hi = center_freq_hz + offset_hz + 0.5 * bw_hz;
        if (!span_covers(trace, f_lo, f_hi)) {
            covered_out = false;
            return -80.0;
        }
        covered_out = true;
        return integrate_band_power_dbm(trace, f_lo, f_hi) - res.carrier_power_dbm;
    };

    bool lo_cov = false, hi_cov = false, u_cov = false;
    res.adj_lower_dbc = rel_dbc(-spec.adj_offset_hz, spec.adj_integ_bw_hz, lo_cov);
    res.adj_upper_dbc = rel_dbc(+spec.adj_offset_hz, spec.adj_integ_bw_hz, hi_cov);
    res.utra1_lower_dbc = rel_dbc(-spec.utra1_offset_hz, spec.utra_integ_bw_hz, u_cov);
    res.utra1_upper_dbc = rel_dbc(+spec.utra1_offset_hz, spec.utra_integ_bw_hz, u_cov);
    res.utra2_lower_dbc = rel_dbc(-spec.utra2_offset_hz, spec.utra_integ_bw_hz, u_cov);
    res.utra2_upper_dbc = rel_dbc(+spec.utra2_offset_hz, spec.utra_integ_bw_hz, u_cov);

    res.available = lo_cov || hi_cov;
    if (!res.available) return res;
    if ((lo_cov && !std::isfinite(res.adj_lower_dbc)) ||
        (hi_cov && !std::isfinite(res.adj_upper_dbc))) {
        res.worst_adj_dbc = 999.0;
    } else if (lo_cov && hi_cov) {
        res.worst_adj_dbc = std::max(res.adj_lower_dbc, res.adj_upper_dbc);
    } else {
        res.worst_adj_dbc = lo_cov ? res.adj_lower_dbc : res.adj_upper_dbc;
    }
    return res;
}

SemEvalResult evaluate_3gpp_sem(const SpectrumTrace& trace,
                                double center_freq_hz,
                                double channel_bw_hz,
                                std::span<const SemLimitSegment> segments) noexcept {
    SemEvalResult res;
    if (!trace_is_valid_finite(trace) || !std::isfinite(center_freq_hz) ||
        !std::isfinite(channel_bw_hz) || !(channel_bw_hz > 0.0)) {
        res.pass = false;
        res.worst_margin_db = -999.0;
        return res;
    }
    res.reference_power_dbm = integrate_band_power_dbm(
        trace, center_freq_hz - 0.45 * channel_bw_hz, center_freq_hz + 0.45 * channel_bw_hz);
    const double upper_edge = center_freq_hz + 0.5 * channel_bw_hz;
    const double lower_edge = center_freq_hz - 0.5 * channel_bw_hz;

    for (const auto& seg : segments) {
        eval_sem_single_side(trace, upper_edge, +1.0, seg, res);
        eval_sem_single_side(trace, lower_edge, -1.0, seg, res);
    }
    return res;
}

std::vector<SpectrumMaskSegment> build_3gpp_sem_mask_overlay(
    const SpectrumTrace& trace,
    double center_freq_hz,
    double channel_bw_hz,
    double ref_power_dbm,
    std::span<const SemLimitSegment> segments) {
    if (segments.empty() || !std::isfinite(center_freq_hz) || !std::isfinite(channel_bw_hz) ||
        !(channel_bw_hz > 0.0)) {
        return {};
    }
    const double eff_rbw =
        (trace.rbw_hz > 0.0 && std::isfinite(trace.rbw_hz))
            ? trace.rbw_hz
            : ((trace.bin_spacing_hz > 0.0 && std::isfinite(trace.bin_spacing_hz))
                   ? std::max(1.0, 1.5 * trace.bin_spacing_hz)
                   : 100e3);
    const double lower_edge = center_freq_hz - 0.5 * channel_bw_hz;
    const double upper_edge = center_freq_hz + 0.5 * channel_bw_hz;
    const double safe_ref = std::isfinite(ref_power_dbm) ? ref_power_dbm : -30.0;

    double inband_peak = safe_ref + 10.0 * std::log10(eff_rbw / std::max(1.0, 0.9 * channel_bw_hz));
    if (!trace.power_dbm.empty() && std::isfinite(trace.start_freq_hz) &&
        std::isfinite(trace.bin_spacing_hz) && trace.bin_spacing_hz > 0.0) {
        for (std::size_t i = 0; i < trace.power_dbm.size(); ++i) {
            const double f = trace.start_freq_hz + static_cast<double>(i) * trace.bin_spacing_hz;
            if (f >= lower_edge && f <= upper_edge && std::isfinite(trace.power_dbm[i])) {
                inband_peak = std::max(inband_peak, static_cast<double>(trace.power_dbm[i]));
            }
        }
    }
    const double inband_cap_dbm = inband_peak + 3.0;

    std::vector<SpectrumMaskSegment> out;
    out.reserve(segments.size() * 2 + 1);
    for (std::size_t k = segments.size(); k > 0; --k) {
        const auto& seg = segments[k - 1];
        const double corr = 10.0 * std::log10(eff_rbw / std::max(1.0, seg.meas_bw_hz));
        out.push_back(SpectrumMaskSegment{lower_edge - seg.stop_offset_hz,
                                          lower_edge - seg.start_offset_hz,
                                          seg.stop_limit_dbm + corr,
                                          seg.start_limit_dbm + corr});
    }
    out.push_back(SpectrumMaskSegment{lower_edge, upper_edge, inband_cap_dbm, inband_cap_dbm});
    for (const auto& seg : segments) {
        const double corr = 10.0 * std::log10(eff_rbw / std::max(1.0, seg.meas_bw_hz));
        out.push_back(SpectrumMaskSegment{upper_edge + seg.start_offset_hz,
                                          upper_edge + seg.stop_offset_hz,
                                          seg.start_limit_dbm + corr,
                                          seg.stop_limit_dbm + corr});
    }
    return out;
}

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
        const std::size_t delta_rb = (rb < a0) ? (a0 - rb) : (rb - (alloc_end - 1));
        const std::size_t mirror_rb = n_rb - 1 - rb;
        const bool is_iq_image = (mirror_rb >= a0 && mirror_rb < alloc_end);
        const double limit_dbc = is_iq_image ? -25.0 : (delta_rb <= 4 ? -25.0 : -30.0);
        const double margin = limit_dbc - rel_dbc;
        res.worst_margin_db = std::min(res.worst_margin_db, margin);
        if (margin < 0.0) res.pass = false;
    }
    return res;
}

TddOnOffMaskResult evaluate_tdd_on_off_mask(std::span<const ComplexF> iq,
                                            double sample_rate_hz,
                                            double off_limit_dbm) noexcept {
    TddOnOffMaskResult res;
    res.off_limit_dbm = off_limit_dbm;
    if (iq.empty() || !(sample_rate_hz > 0.0)) return res;

    const std::size_t blk = std::max<std::size_t>(16, static_cast<std::size_t>(sample_rate_hz * 10e-6));
    const std::size_t n_blk = iq.size() / blk;
    if (n_blk < 6) {
        res.on_power_dbm =
            10.0 * std::log10(std::max(1e-20, dsp::compute_power_stats_mw(iq).mean_mw));
        return res;
    }

    std::vector<double> blk_mw(n_blk, 0.0);
    double peak_blk = 0.0;
    for (std::size_t b = 0; b < n_blk; ++b) {
        blk_mw[b] = dsp::compute_power_stats_mw(iq.subspan(b * blk, blk)).mean_mw;
        peak_blk = std::max(peak_blk, blk_mw[b]);
    }

    const double on_thresh = peak_blk * 0.25;
    const double off_thresh = peak_blk * 0.01;
    double on_sum = 0.0, off_sum = 0.0;
    std::size_t on_cnt = 0, off_cnt = 0;
    for (std::size_t b = 0; b < n_blk; ++b) {
        if (blk_mw[b] >= on_thresh) {
            on_sum += blk_mw[b];
            ++on_cnt;
            continue;
        }
        const bool isolated_off = (blk_mw[b] <= off_thresh) &&
                                  !(b > 0 && blk_mw[b - 1] > off_thresh) &&
                                  !(b + 1 < n_blk && blk_mw[b + 1] > off_thresh);
        if (isolated_off) {
            off_sum += blk_mw[b];
            ++off_cnt;
        }
    }

    if (on_cnt > 0) {
        res.on_power_dbm = 10.0 * std::log10(std::max(1e-20, on_sum / static_cast<double>(on_cnt)));
    }
    if (off_cnt >= 2) {
        res.is_bursty = true;
        res.off_power_dbm = 10.0 * std::log10(std::max(1e-20, off_sum / static_cast<double>(off_cnt)));
        res.pass = (res.off_power_dbm <= off_limit_dbm);
    }
    return res;
}

} // namespace astrolabe::standards::threegpp
