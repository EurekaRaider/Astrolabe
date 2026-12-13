#include <astrolabe/dsp/spectrum_stitcher.hpp>
#include <astrolabe/standards/3gpp/rf_spectrum_time.hpp>

#include <algorithm>
#include <bit>
#include <cmath>
#include <cstddef>
#include <limits>
#include <span>
#include <vector>

namespace astrolabe::standards::threegpp {

namespace {

[[nodiscard]] bool trace_is_valid_finite(const SpectrumTrace& tr) noexcept {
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

[[nodiscard]] int safe_clamped_bin(double raw_idx, int n_bins) noexcept {
    if (!std::isfinite(raw_idx) || n_bins <= 1) return 0;
    const double clamped = std::clamp(raw_idx, 0.0, static_cast<double>(n_bins - 1));
    return static_cast<int>(clamped);
}

[[nodiscard]] bool span_covers(const SpectrumTrace& tr, double f_lo_hz, double f_hi_hz) noexcept {
    if (tr.power_dbm.empty() || !(tr.bin_spacing_hz > 0.0) || !std::isfinite(f_lo_hz) ||
        !std::isfinite(f_hi_hz)) {
        return false;
    }
    const double tr_end_hz =
        tr.start_freq_hz + static_cast<double>(tr.power_dbm.size() - 1) * tr.bin_spacing_hz;
    return f_lo_hz >= tr.start_freq_hz - tr.bin_spacing_hz &&
           f_hi_hz <= tr_end_hz + tr.bin_spacing_hz;
}

[[nodiscard]] double bin_density_scale(const SpectrumTrace& tr) noexcept {
    const double rbw_hz =
        (tr.rbw_hz > 0.0 && std::isfinite(tr.rbw_hz)) ? tr.rbw_hz : (1.5 * tr.bin_spacing_hz);
    return tr.bin_spacing_hz / std::max(1.0, rbw_hz);
}

void eval_sem_single_side(const SpectrumTrace& trace,
                          double edge_freq_hz,
                          double sign_dir,
                          const SemLimitSegment& seg,
                          SemEvalResult& io) noexcept {
    const double span_seg_hz = std::max(1.0, seg.stop_offset_hz - seg.start_offset_hz);
    const double rbw_guard_hz = std::max(0.5 * seg.meas_bw_hz, 1.5 * trace.rbw_hz);
    const double step_hz = std::max(trace.bin_spacing_hz, 0.5 * seg.meas_bw_hz);
    for (double off_hz = seg.start_offset_hz + rbw_guard_hz;
         off_hz <= seg.stop_offset_hz - 0.25 * seg.meas_bw_hz + 1.0;
         off_hz += step_hz) {
        const double fc_hz = edge_freq_hz + sign_dir * off_hz;
        const double f_lo_hz = fc_hz - 0.5 * seg.meas_bw_hz;
        const double f_hi_hz = fc_hz + 0.5 * seg.meas_bw_hz;
        if (!span_covers(trace, f_lo_hz, f_hi_hz)) continue;

        ++io.evaluated_points;
        const double meas_dbm = integrate_band_power_dbm(trace, f_lo_hz, f_hi_hz);
        const double t = std::clamp((off_hz - seg.start_offset_hz) / span_seg_hz, 0.0, 1.0);
        const double limit_dbm =
            seg.start_limit_dbm + t * (seg.stop_limit_dbm - seg.start_limit_dbm);
        const double margin_db = limit_dbm - meas_dbm;
        if (!std::isfinite(margin_db)) {
            io.pass = false;
            io.worst_margin_db = -999.0;
            continue;
        }
        if (margin_db < io.worst_margin_db) {
            io.worst_margin_db = margin_db;
            io.worst_offset_hz = sign_dir * off_hz;
        }
        if (margin_db < 0.0) {
            io.pass = false;
        }
    }
}

[[nodiscard]] double compute_inband_mask_cap_dbm(const SpectrumTrace& trace,
                                                 double lower_edge_hz,
                                                 double upper_edge_hz,
                                                 double channel_bw_hz,
                                                 double safe_ref_dbm,
                                                 double eff_rbw_hz) noexcept {
    double inband_peak_dbm =
        safe_ref_dbm + 10.0 * std::log10(eff_rbw_hz / std::max(1.0, 0.9 * channel_bw_hz));
    if (!trace.power_dbm.empty() && std::isfinite(trace.start_freq_hz) &&
        std::isfinite(trace.bin_spacing_hz) && trace.bin_spacing_hz > 0.0) {
        for (std::size_t i = 0; i < trace.power_dbm.size(); ++i) {
            const double f_hz =
                trace.start_freq_hz + static_cast<double>(i) * trace.bin_spacing_hz;
            if (f_hz >= lower_edge_hz && f_hz <= upper_edge_hz &&
                std::isfinite(trace.power_dbm[i])) {
                inband_peak_dbm =
                    std::max(inband_peak_dbm, static_cast<double>(trace.power_dbm[i]));
            }
        }
    }
    return inband_peak_dbm + 3.0;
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
    tr.rbw_hz = (psd->rbw_hz > 0.0) ? psd->rbw_hz : (1.5 * psd->bin_spacing_hz);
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
    const double raw_lo = (f_low_hz - trace.start_freq_hz) / trace.bin_spacing_hz;
    const double raw_hi = (f_high_hz - trace.start_freq_hz) / trace.bin_spacing_hz;
    const double scale = bin_density_scale(trace);
    if (n_bins == 1) {
        const float bval = trace.power_dbm[0];
        if (!std::isfinite(bval)) return std::numeric_limits<double>::quiet_NaN();
        const double p_mw =
            std::pow(10.0, static_cast<double>(bval) / 10.0) * (raw_hi - raw_lo) * scale;
        return 10.0 * std::log10(std::max(1e-20, p_mw));
    }

    const int i0 = safe_clamped_bin(std::floor(raw_lo + 0.5), n_bins);
    const int i1 = safe_clamped_bin(std::ceil(raw_hi - 0.5), n_bins);
    double sum_mw = 0.0;
    for (int i = i0; i <= i1; ++i) {
        const double cell_lo =
            (i == 0) ? -std::numeric_limits<double>::infinity() : (static_cast<double>(i) - 0.5);
        const double cell_hi = (i == n_bins - 1) ? std::numeric_limits<double>::infinity()
                                                 : (static_cast<double>(i) + 0.5);
        const double weight = std::min(raw_hi, cell_hi) - std::max(raw_lo, cell_lo);
        if (!(weight > 0.0)) continue;
        const float bval = trace.power_dbm[static_cast<std::size_t>(i)];
        if (!std::isfinite(bval)) return std::numeric_limits<double>::quiet_NaN();
        sum_mw += std::pow(10.0, static_cast<double>(bval) / 10.0) * (weight * scale);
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
    double total_mw = 0.0;
    for (int i = i0; i <= i1; ++i) {
        const float bval = trace.power_dbm[static_cast<std::size_t>(i)];
        if (!std::isfinite(bval)) return 0.0;
        const double p_mw = std::pow(10.0, static_cast<double>(bval) / 10.0);
        lin[static_cast<std::size_t>(i - i0)] = p_mw;
        total_mw += p_mw;
    }
    if (!(total_mw > 1e-20)) return 0.0;

    const double tail_target_mw = 0.005 * total_mw;
    double acc_lo_mw = 0.0;
    std::size_t idx_lo = 0;
    while (idx_lo + 1 < lin.size() && acc_lo_mw + lin[idx_lo] < tail_target_mw) {
        acc_lo_mw += lin[idx_lo++];
    }
    double acc_hi_mw = 0.0;
    std::size_t idx_hi = lin.size() - 1;
    while (idx_hi > idx_lo && acc_hi_mw + lin[idx_hi] < tail_target_mw) {
        acc_hi_mw += lin[idx_hi--];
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
        const double f_lo_hz = center_freq_hz + offset_hz - 0.5 * bw_hz;
        const double f_hi_hz = center_freq_hz + offset_hz + 0.5 * bw_hz;
        if (!span_covers(trace, f_lo_hz, f_hi_hz)) {
            covered_out = false;
            return -80.0;
        }
        covered_out = true;
        return integrate_band_power_dbm(trace, f_lo_hz, f_hi_hz) - res.carrier_power_dbm;
    };

    bool lo_cov = false;
    bool hi_cov = false;
    bool u_cov = false;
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
    const double upper_edge_hz = center_freq_hz + 0.5 * channel_bw_hz;
    const double lower_edge_hz = center_freq_hz - 0.5 * channel_bw_hz;

    for (const auto& seg : segments) {
        eval_sem_single_side(trace, upper_edge_hz, +1.0, seg, res);
        eval_sem_single_side(trace, lower_edge_hz, -1.0, seg, res);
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
    const double eff_rbw_hz =
        (trace.rbw_hz > 0.0 && std::isfinite(trace.rbw_hz))
            ? trace.rbw_hz
            : ((trace.bin_spacing_hz > 0.0 && std::isfinite(trace.bin_spacing_hz))
                   ? std::max(1.0, 1.5 * trace.bin_spacing_hz)
                   : 100e3);
    const double lower_edge_hz = center_freq_hz - 0.5 * channel_bw_hz;
    const double upper_edge_hz = center_freq_hz + 0.5 * channel_bw_hz;
    const double safe_ref_dbm = std::isfinite(ref_power_dbm) ? ref_power_dbm : -30.0;
    const double inband_cap_dbm = compute_inband_mask_cap_dbm(
        trace, lower_edge_hz, upper_edge_hz, channel_bw_hz, safe_ref_dbm, eff_rbw_hz);

    std::vector<SpectrumMaskSegment> out;
    out.reserve(segments.size() * 2 + 1);
    for (std::size_t k = segments.size(); k > 0; --k) {
        const auto& seg = segments[k - 1];
        const double corr_db = 10.0 * std::log10(eff_rbw_hz / std::max(1.0, seg.meas_bw_hz));
        out.push_back(SpectrumMaskSegment{lower_edge_hz - seg.stop_offset_hz,
                                          lower_edge_hz - seg.start_offset_hz,
                                          seg.stop_limit_dbm + corr_db,
                                          seg.start_limit_dbm + corr_db});
    }
    out.push_back(SpectrumMaskSegment{lower_edge_hz, upper_edge_hz, inband_cap_dbm, inband_cap_dbm});
    for (const auto& seg : segments) {
        const double corr_db = 10.0 * std::log10(eff_rbw_hz / std::max(1.0, seg.meas_bw_hz));
        out.push_back(SpectrumMaskSegment{upper_edge_hz + seg.start_offset_hz,
                                          upper_edge_hz + seg.stop_offset_hz,
                                          seg.start_limit_dbm + corr_db,
                                          seg.stop_limit_dbm + corr_db});
    }
    return out;
}

} // namespace astrolabe::standards::threegpp
