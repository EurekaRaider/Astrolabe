#include <astrolabe/dsp/spectrum_stitcher.hpp>
#include <astrolabe/standards/3gpp/rf_spectrum_time.hpp>

#include <algorithm>
#include <bit>
#include <cmath>
#include <cstddef>
#include <limits>
#include <numbers>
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

// Integrate WCDMA 3.84 Mcps root-raised-cosine (roll-off alpha = 0.22) channel power (dBm).
[[nodiscard]] double integrate_rrc_power_dbm(const SpectrumTrace& trace,
                                             double center_hz,
                                             double chip_rate_hz) noexcept {
    constexpr double kAlpha = 0.22;
    const double half_pass_hz = 0.5 * (1.0 - kAlpha) * chip_rate_hz;
    const double half_stop_hz = 0.5 * (1.0 + kAlpha) * chip_rate_hz;
    if (trace.power_dbm.empty() || !(trace.bin_spacing_hz > 0.0) || !(chip_rate_hz > 0.0)) {
        return -140.0;
    }
    const auto n_bins = static_cast<int>(trace.power_dbm.size());
    const int i0 = safe_clamped_bin(
        std::floor((center_hz - half_stop_hz - trace.start_freq_hz) / trace.bin_spacing_hz),
        n_bins);
    const int i1 = safe_clamped_bin(
        std::ceil((center_hz + half_stop_hz - trace.start_freq_hz) / trace.bin_spacing_hz),
        n_bins);
    const double scale = bin_density_scale(trace);
    double sum_mw = 0.0;
    for (int i = i0; i <= i1; ++i) {
        const double bin_f_hz = trace.start_freq_hz + static_cast<double>(i) * trace.bin_spacing_hz;
        const double df_hz = std::abs(bin_f_hz - center_hz);
        if (df_hz >= half_stop_hz) continue;
        double h2 = 1.0;
        if (df_hz > half_pass_hz) {
            h2 = 0.5 * (1.0 + std::cos((std::numbers::pi / (kAlpha * chip_rate_hz)) *
                                       (df_hz - half_pass_hz)));
        }
        const float bval = trace.power_dbm[static_cast<std::size_t>(i)];
        if (!std::isfinite(bval)) return std::numeric_limits<double>::quiet_NaN();
        sum_mw += std::pow(10.0, static_cast<double>(bval) / 10.0) * (h2 * scale);
    }
    return 10.0 * std::log10(std::max(1e-20, sum_mw));
}

struct SemEvalWindow {
    double seg_lo{0.0};
    double off_lo{0.0};
    double off_hi{0.0};
    double eval_lo{0.0};
    double eval_hi{0.0};
    bool valid{false};
};

[[nodiscard]] SemEvalWindow resolve_sem_eval_window(const SpectrumTrace& trace,
                                                    double edge_freq_hz,
                                                    double sign_dir,
                                                    const SemLimitSegment& seg) noexcept {
    const double span_seg_hz = seg.stop_offset_hz - seg.start_offset_hz;
    const double seg_lo = seg.start_offset_hz + 0.5 * seg.meas_bw_hz;
    // Carrier-edge skirt guard (1.5 * RBW) is measured from 0 Hz, not re-added on outer segments.
    const double off_lo = std::max(seg_lo, 1.5 * trace.rbw_hz);
    // Keep filter inside [start_offset, stop_offset] when span >= meas_bw_hz; for narrow
    // edge-referenced 3GPP segments (e.g., LTE 1.4 MHz [2.5, 2.8] MHz), sweep [start+MBW/2, stop+MBW/2].
    const double off_hi = (span_seg_hz >= seg.meas_bw_hz)
                              ? (seg.stop_offset_hz - 0.5 * seg.meas_bw_hz)
                              : (seg.stop_offset_hz + 0.5 * seg.meas_bw_hz);
    if (!std::isfinite(off_lo) || !std::isfinite(off_hi) || off_hi < off_lo) return {};

    const double tr_lo = trace.start_freq_hz - trace.bin_spacing_hz + 0.5 * seg.meas_bw_hz;
    const double tr_hi = trace.start_freq_hz +
                         static_cast<double>(trace.power_dbm.size()) * trace.bin_spacing_hz -
                         0.5 * seg.meas_bw_hz;
    const double cov_lo = (sign_dir > 0.0) ? (tr_lo - edge_freq_hz) : (edge_freq_hz - tr_hi);
    const double cov_hi = (sign_dir > 0.0) ? (tr_hi - edge_freq_hz) : (edge_freq_hz - tr_lo);
    const double eval_lo = std::max(off_lo, cov_lo);
    const double eval_hi = std::min(off_hi, cov_hi);
    if (!std::isfinite(eval_lo) || !std::isfinite(eval_hi) || eval_hi < eval_lo) return {};
    return SemEvalWindow{seg_lo, off_lo, off_hi, eval_lo, eval_hi, true};
}

void eval_sem_single_side(const SpectrumTrace& trace,
                          double edge_freq_hz,
                          double sign_dir,
                          const SemLimitSegment& seg,
                          SemEvalResult& io) noexcept {
    if (!std::isfinite(seg.start_offset_hz) || !std::isfinite(seg.stop_offset_hz) ||
        !std::isfinite(seg.start_limit_dbm) || !std::isfinite(seg.stop_limit_dbm) ||
        !std::isfinite(seg.meas_bw_hz) || !(seg.meas_bw_hz > 0.0) ||
        seg.start_offset_hz < 0.0 || !(seg.stop_offset_hz > seg.start_offset_hz)) {
        io.pass = false;
        io.worst_margin_db = -999.0;
        return;
    }
    const auto win = resolve_sem_eval_window(trace, edge_freq_hz, sign_dir, seg);
    if (!win.valid) return;

    const double step_hz = std::max(trace.bin_spacing_hz, 0.25 * seg.meas_bw_hz);
    const double raw_steps = (win.eval_hi - win.eval_lo) / step_hz;
    const std::size_t num_steps =
        (!std::isfinite(raw_steps) || raw_steps <= 0.0)
            ? 0u
            : std::min<std::size_t>(trace.power_dbm.size() + 4,
                                    static_cast<std::size_t>(std::ceil(raw_steps)));
    for (std::size_t step_i = 0; step_i <= num_steps; ++step_i) {
        const double off_hz =
            (step_i == num_steps)
                ? win.eval_hi
                : std::min(win.eval_hi, win.eval_lo + static_cast<double>(step_i) * step_hz);
        const double fc_hz = edge_freq_hz + sign_dir * off_hz;
        const double f_lo_hz = fc_hz - 0.5 * seg.meas_bw_hz;
        const double f_hi_hz = fc_hz + 0.5 * seg.meas_bw_hz;
        if (!span_covers(trace, f_lo_hz, f_hi_hz)) continue;
        ++io.evaluated_points;
        const double meas_dbm = integrate_band_power_dbm(trace, f_lo_hz, f_hi_hz);
        const double t = (win.off_hi > win.seg_lo)
                             ? std::clamp((off_hz - win.seg_lo) / (win.off_hi - win.seg_lo), 0.0, 1.0)
                             : 0.0;
        const double limit_dbm =
            seg.start_limit_dbm + t * (seg.stop_limit_dbm - seg.start_limit_dbm);
        const double margin_db = limit_dbm - meas_dbm;
        if (!std::isfinite(margin_db)) {
            io.pass = false;
            io.worst_margin_db = -999.0;
        } else {
            if (margin_db < io.worst_margin_db) {
                io.worst_margin_db = margin_db;
                io.worst_offset_hz = sign_dir * off_hz;
            }
            if (margin_db < 0.0) io.pass = false;
        }
    }
}

[[nodiscard]] double measure_aclr_offset_dbc(const SpectrumTrace& trace,
                                             double center_freq_hz,
                                             double carrier_power_dbm,
                                             double offset_hz,
                                             double bw_hz,
                                             bool use_rrc,
                                             bool& covered_out) noexcept {
    if (!std::isfinite(offset_hz) || !std::isfinite(bw_hz) ||
        !(bw_hz > 0.0) || !(std::abs(offset_hz) > 0.0)) {
        covered_out = false;
        return -80.0;
    }
    const double fc_hz = center_freq_hz + offset_hz;
    const double half_bw = 0.5 * (use_rrc ? 1.22 : 1.0) * bw_hz;
    if (!span_covers(trace, fc_hz - half_bw, fc_hz + half_bw)) {
        covered_out = false;
        return -80.0;
    }
    covered_out = true;
    const double ch_dbm =
        use_rrc ? integrate_rrc_power_dbm(trace, fc_hz, bw_hz)
                : integrate_band_power_dbm(trace, fc_hz - 0.5 * bw_hz, fc_hz + 0.5 * bw_hz);
    return ch_dbm - carrier_power_dbm;
}

} // namespace

Result<SpectrumTrace> build_burst_spectrum_trace(std::span<const ComplexF> iq,
                                                 double center_freq_hz,
                                                 double sample_rate_hz,
                                                 dsp::IFftBackend& fft,
                                                 std::size_t fft_size) {
    const std::size_t n_fft = std::clamp<std::size_t>(std::bit_ceil(fft_size), 256, 32768);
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
        const double weight = std::min(raw_hi, 1.0) - std::max(raw_lo, -1.0);
        if (!(weight > 0.0)) return -140.0;
        const double p_mw =
            std::pow(10.0, static_cast<double>(bval) / 10.0) * weight * scale;
        return 10.0 * std::log10(std::max(1e-20, p_mw));
    }

    const int i0 = safe_clamped_bin(std::floor(raw_lo + 0.5), n_bins);
    const int i1 = safe_clamped_bin(std::ceil(raw_hi - 0.5), n_bins);
    double sum_mw = 0.0;
    for (int i = i0; i <= i1; ++i) {
        const double cell_lo = (i == 0) ? -1.0 : (static_cast<double>(i) - 0.5);
        const double cell_hi = (i == n_bins - 1) ? static_cast<double>(n_bins)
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
    if (!span_covers(trace, center_freq_hz - 0.5 * spec.main_integ_bw_hz,
                     center_freq_hz + 0.5 * spec.main_integ_bw_hz)) {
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

    bool lo_cov = false, hi_cov = false, u1_lo = false, u1_hi = false, u2_lo = false, u2_hi = false;
    res.adj_lower_dbc = measure_aclr_offset_dbc(trace, center_freq_hz, res.carrier_power_dbm,
                                                -spec.adj_offset_hz, spec.adj_integ_bw_hz, false, lo_cov);
    res.adj_upper_dbc = measure_aclr_offset_dbc(trace, center_freq_hz, res.carrier_power_dbm,
                                                +spec.adj_offset_hz, spec.adj_integ_bw_hz, false, hi_cov);
    res.utra1_lower_dbc = measure_aclr_offset_dbc(trace, center_freq_hz, res.carrier_power_dbm,
                                                  -spec.utra1_offset_hz, spec.utra_integ_bw_hz, true, u1_lo);
    res.utra1_upper_dbc = measure_aclr_offset_dbc(trace, center_freq_hz, res.carrier_power_dbm,
                                                  +spec.utra1_offset_hz, spec.utra_integ_bw_hz, true, u1_hi);
    res.utra2_lower_dbc = measure_aclr_offset_dbc(trace, center_freq_hz, res.carrier_power_dbm,
                                                  -spec.utra2_offset_hz, spec.utra_integ_bw_hz, true, u2_lo);
    res.utra2_upper_dbc = measure_aclr_offset_dbc(trace, center_freq_hz, res.carrier_power_dbm,
                                                  +spec.utra2_offset_hz, spec.utra_integ_bw_hz, true, u2_hi);
    res.utra1_available = u1_lo || u1_hi;
    res.utra2_available = u2_lo || u2_hi;
    if (res.utra1_available || res.utra2_available) {
        auto su = [](double v) noexcept { return std::isfinite(v) ? v : 999.0; };
        res.worst_utra_dbc = std::max({u1_lo ? su(res.utra1_lower_dbc) : -120.0,
                                       u1_hi ? su(res.utra1_upper_dbc) : -120.0,
                                       u2_lo ? su(res.utra2_lower_dbc) : -120.0,
                                       u2_hi ? su(res.utra2_upper_dbc) : -120.0});
    }

    res.available = lo_cov || hi_cov;
    if (!res.available) return res;
    const bool bad_adj =
        (lo_cov && !std::isfinite(res.adj_lower_dbc)) || (hi_cov && !std::isfinite(res.adj_upper_dbc));
    res.worst_adj_dbc = bad_adj ? 999.0
                                : ((lo_cov && hi_cov) ? std::max(res.adj_lower_dbc, res.adj_upper_dbc)
                                                      : (lo_cov ? res.adj_lower_dbc : res.adj_upper_dbc));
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

    // 3GPP TS 36.521-1 / TS 38.521-1 SEM defines absolute out-of-band limits only; leaving the
    // in-band span open avoids drawing an inverted "U" cap below the shoulders at low TX power.
    std::vector<SpectrumMaskSegment> out;
    out.reserve(segments.size() * 2);
    for (std::size_t k = segments.size(); k > 0; --k) {
        const auto& seg = segments[k - 1];
        const double corr_db = 10.0 * std::log10(eff_rbw_hz / std::max(1.0, seg.meas_bw_hz));
        out.push_back(SpectrumMaskSegment{lower_edge_hz - seg.stop_offset_hz,
                                          lower_edge_hz - seg.start_offset_hz,
                                          seg.stop_limit_dbm + corr_db,
                                          seg.start_limit_dbm + corr_db});
    }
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
