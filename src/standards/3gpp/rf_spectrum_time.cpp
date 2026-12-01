#include <astrolabe/dsp/simd_ops.hpp>
#include <astrolabe/dsp/spectrum_stitcher.hpp>
#include <astrolabe/standards/3gpp/rf_spectrum_time.hpp>

#include <algorithm>
#include <bit>
#include <cmath>

namespace astrolabe::standards::threegpp {

namespace {

bool span_covers(const SpectrumTrace& tr, double f_lo, double f_hi) noexcept {
    if (tr.power_dbm.empty() || !(tr.bin_spacing_hz > 0.0)) return false;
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

        const double meas_dbm = integrate_band_power_dbm(trace, f_lo, f_hi);
        const double t = std::clamp((off - seg.start_offset_hz) / span_seg, 0.0, 1.0);
        const double limit_dbm = seg.start_limit_dbm + t * (seg.stop_limit_dbm - seg.start_limit_dbm);
        const double margin_db = limit_dbm - meas_dbm;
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
    if (trace.power_dbm.empty() || !(trace.bin_spacing_hz > 0.0) || f_high_hz <= f_low_hz) {
        return -140.0;
    }
    const auto n_bins = static_cast<int>(trace.power_dbm.size());
    const int i0 = std::clamp(
        static_cast<int>(std::ceil((f_low_hz - trace.start_freq_hz) / trace.bin_spacing_hz)),
        0, n_bins - 1);
    const int i1 = std::clamp(
        static_cast<int>(std::floor((f_high_hz - trace.start_freq_hz) / trace.bin_spacing_hz)),
        0, n_bins - 1);
    if (i1 < i0) {
        const double rbw = (trace.rbw_hz > 0.0) ? trace.rbw_hz : (1.5 * trace.bin_spacing_hz);
        const double ratio = (f_high_hz - f_low_hz) / std::max(1.0, rbw);
        return static_cast<double>(trace.power_dbm[static_cast<std::size_t>(i0)]) +
               10.0 * std::log10(std::max(1e-12, ratio));
    }

    const double scale = bin_density_scale(trace);
    double sum_mw = 0.0;
    for (int i = i0; i <= i1; ++i) {
        sum_mw += std::pow(10.0, static_cast<double>(trace.power_dbm[static_cast<std::size_t>(i)]) /
                                     10.0) *
                  scale;
    }
    return 10.0 * std::log10(std::max(1e-20, sum_mw));
}

double compute_obw_99_hz(const SpectrumTrace& trace,
                         double center_hz,
                         double max_half_span_hz) noexcept {
    if (trace.power_dbm.empty() || !(trace.bin_spacing_hz > 0.0) || !(max_half_span_hz > 0.0)) {
        return 0.0;
    }
    const auto n_bins = static_cast<int>(trace.power_dbm.size());
    const int i0 = std::clamp(
        static_cast<int>(std::floor((center_hz - max_half_span_hz - trace.start_freq_hz) /
                                    trace.bin_spacing_hz)),
        0, n_bins - 1);
    const int i1 = std::clamp(
        static_cast<int>(std::ceil((center_hz + max_half_span_hz - trace.start_freq_hz) /
                                   trace.bin_spacing_hz)),
        0, n_bins - 1);
    if (i1 <= i0) return 0.0;

    std::vector<double> lin(static_cast<std::size_t>(i1 - i0 + 1));
    double total = 0.0;
    for (int i = i0; i <= i1; ++i) {
        const double p =
            std::pow(10.0, static_cast<double>(trace.power_dbm[static_cast<std::size_t>(i)]) / 10.0);
        lin[static_cast<std::size_t>(i - i0)] = p;
        total += p;
    }
    if (total <= 1e-20) return 0.0;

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
    res.carrier_power_dbm = integrate_band_power_dbm(
        trace, center_freq_hz - 0.5 * spec.main_integ_bw_hz,
        center_freq_hz + 0.5 * spec.main_integ_bw_hz);

    auto rel_dbc = [&](double offset_hz, double bw_hz) -> double {
        const double f_lo = center_freq_hz + offset_hz - 0.5 * bw_hz;
        const double f_hi = center_freq_hz + offset_hz + 0.5 * bw_hz;
        if (!span_covers(trace, f_lo, f_hi)) return -80.0;
        res.available = true;
        return integrate_band_power_dbm(trace, f_lo, f_hi) - res.carrier_power_dbm;
    };

    res.adj_lower_dbc = rel_dbc(-spec.adj_offset_hz, spec.adj_integ_bw_hz);
    res.adj_upper_dbc = rel_dbc(+spec.adj_offset_hz, spec.adj_integ_bw_hz);
    res.utra1_lower_dbc = rel_dbc(-spec.utra1_offset_hz, spec.utra_integ_bw_hz);
    res.utra1_upper_dbc = rel_dbc(+spec.utra1_offset_hz, spec.utra_integ_bw_hz);
    res.utra2_lower_dbc = rel_dbc(-spec.utra2_offset_hz, spec.utra_integ_bw_hz);
    res.utra2_upper_dbc = rel_dbc(+spec.utra2_offset_hz, spec.utra_integ_bw_hz);
    res.worst_adj_dbc = std::max(res.adj_lower_dbc, res.adj_upper_dbc);
    return res;
}

SemEvalResult evaluate_3gpp_sem(const SpectrumTrace& trace,
                                double center_freq_hz,
                                double channel_bw_hz,
                                std::span<const SemLimitSegment> segments) noexcept {
    SemEvalResult res;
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

InBandEmissionResult evaluate_inband_emissions(const ResourceGrid& grid,
                                               std::size_t alloc_rb_start,
                                               std::size_t alloc_rb_count) noexcept {
    InBandEmissionResult res;
    const std::size_t n_rb = grid.num_subcarriers / 12;
    if (n_rb == 0 || grid.num_symbols == 0 || alloc_rb_count == 0 || alloc_rb_count >= n_rb) {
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
    const std::size_t alloc_end = std::min(n_rb, alloc_rb_start + alloc_rb_count);
    for (std::size_t rb = alloc_rb_start; rb < alloc_end; ++rb) {
        alloc_mean += rb_pwr[rb];
    }
    alloc_mean /= static_cast<double>(alloc_rb_count);
    if (alloc_mean <= 1e-20) return res;

    for (std::size_t rb = 0; rb < n_rb; ++rb) {
        if (rb >= alloc_rb_start && rb < alloc_end) continue;
        const double rel_dbc = 10.0 * std::log10(std::max(1e-20, rb_pwr[rb] / alloc_mean));
        res.max_unalloc_rb_dbc = std::max(res.max_unalloc_rb_dbc, rel_dbc);
        const std::size_t delta_rb = (rb < alloc_rb_start) ? (alloc_rb_start - rb)
                                                           : (rb - (alloc_end - 1));
        const std::size_t mirror_rb = n_rb - 1 - rb;
        const bool is_iq_image = (mirror_rb >= alloc_rb_start && mirror_rb < alloc_end);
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
