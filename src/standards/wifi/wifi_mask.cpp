#include <astrolabe/standards/wifi/wifi_types.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>

namespace astrolabe::standards::wifi {

namespace {

struct MaskBreakpointsMhz {
    double f1_mhz{9.0};
    double f2_mhz{11.0};
    double f3_mhz{20.0};
    double f4_mhz{30.0};
};

[[nodiscard]] MaskBreakpointsMhz compute_ofdm_mask_breakpoints_mhz(WifiStandard std,
                                                                   WifiBandwidth bw) noexcept {
    const double bw_mhz = static_cast<double>(static_cast<int>(bw));
    const bool is_he_eht = (std == WifiStandard::Dot11ax || std == WifiStandard::Dot11be);
    MaskBreakpointsMhz bp;
    bp.f1_mhz = is_he_eht ? ((bw == WifiBandwidth::Bw20) ? 9.75 : (0.5 * bw_mhz - 0.5))
                          : (0.5 * bw_mhz - 1.0);
    bp.f2_mhz = is_he_eht ? ((bw == WifiBandwidth::Bw20) ? 10.25 : (0.5 * bw_mhz + 0.5))
                          : (0.5 * bw_mhz + 1.0);
    bp.f3_mhz = bw_mhz;
    bp.f4_mhz = 1.5 * bw_mhz;
    return bp;
}

[[nodiscard]] double wifi_mask_limit_db(double abs_offset_hz,
                                        WifiStandard std,
                                        WifiBandwidth bw) noexcept {
    const double offset_mhz = abs_offset_hz * 1.0e-6;
    if (std == WifiStandard::Dot11b) {
        if (offset_mhz <= 11.0) return 0.0;
        if (offset_mhz <= 22.0) return -30.0;
        return -50.0;
    }
    const auto bp = compute_ofdm_mask_breakpoints_mhz(std, bw);
    if (offset_mhz <= bp.f1_mhz) return 0.0;
    if (offset_mhz <= bp.f2_mhz) {
        return -20.0 * (offset_mhz - bp.f1_mhz) / (bp.f2_mhz - bp.f1_mhz);
    }
    if (offset_mhz <= bp.f3_mhz) {
        return -20.0 - 8.0 * (offset_mhz - bp.f2_mhz) / (bp.f3_mhz - bp.f2_mhz);
    }
    if (offset_mhz <= bp.f4_mhz) {
        return -28.0 - 12.0 * (offset_mhz - bp.f3_mhz) / (bp.f4_mhz - bp.f3_mhz);
    }
    return -40.0;
}

[[nodiscard]] bool measure_inband_peak_dbm(const SpectrumTrace& trace,
                                           double center_freq_hz,
                                           double bw_hz,
                                           double& out_ref_peak_dbm) noexcept {
    const double df_hz = trace.bin_spacing_hz;
    double ref_peak_dbm = -200.0;
    for (std::size_t idx = 0; idx < trace.power_dbm.size(); ++idx) {
        const float bin_dbm = trace.power_dbm[idx];
        if (!std::isfinite(bin_dbm)) return false;
        const double freq_hz = trace.start_freq_hz + static_cast<double>(idx) * df_hz;
        if (std::abs(freq_hz - center_freq_hz) <= 0.5 * bw_hz) {
            ref_peak_dbm = std::max(ref_peak_dbm, static_cast<double>(bin_dbm));
        }
    }
    out_ref_peak_dbm = ref_peak_dbm;
    return ref_peak_dbm > -190.0;
}

} // namespace

SpectralMaskEval evaluate_wifi_spectral_mask(const SpectrumTrace& trace,
                                             double center_freq_hz,
                                             WifiStandard std,
                                             WifiBandwidth bw) {
    SpectralMaskEval eval;
    const double df_hz = trace.bin_spacing_hz;
    if (trace.power_dbm.empty() || !std::isfinite(trace.start_freq_hz) ||
        !std::isfinite(df_hz) || !std::isfinite(center_freq_hz) || df_hz <= 0.0) {
        eval.pass = false;
        eval.worst_margin_db = -999.0;
        return eval;
    }

    const double bw_hz = static_cast<double>(static_cast<int>(bw)) * 1.0e6;
    const double trace_start_hz = trace.start_freq_hz;
    const double trace_end_hz =
        trace.start_freq_hz + static_cast<double>(trace.power_dbm.size() - 1) * df_hz;
    if (trace_start_hz > center_freq_hz - 0.45 * bw_hz ||
        trace_end_hz < center_freq_hz + 0.45 * bw_hz) {
        eval.pass = false;
        eval.worst_margin_db = -999.0;
        return eval;
    }

    double ref_peak_dbm = -200.0;
    if (!measure_inband_peak_dbm(trace, center_freq_hz, bw_hz, ref_peak_dbm)) {
        eval.reference_peak_dbm = ref_peak_dbm;
        eval.pass = false;
        eval.worst_margin_db = -999.0;
        return eval;
    }
    eval.reference_peak_dbm = ref_peak_dbm;
    eval.worst_margin_db = 1.0e9;
    eval.pass = true;

    for (std::size_t idx = 0; idx < trace.power_dbm.size(); ++idx) {
        const double freq_hz = trace.start_freq_hz + static_cast<double>(idx) * df_hz;
        const double offset_hz = freq_hz - center_freq_hz;
        const double rel_db = static_cast<double>(trace.power_dbm[idx]) - ref_peak_dbm;
        const double limit_db = wifi_mask_limit_db(std::abs(offset_hz), std, bw);
        const double margin_db = limit_db - rel_db;
        if (margin_db < eval.worst_margin_db) {
            eval.worst_margin_db = margin_db;
            eval.worst_offset_hz = offset_hz;
        }
        if (margin_db < 0.0) {
            eval.pass = false;
        }
    }
    return eval;
}

std::vector<SpectrumMaskSegment> build_wifi_spectral_mask_overlay(double center_freq_hz,
                                                                  double ref_peak_dbm,
                                                                  WifiStandard std,
                                                                  WifiBandwidth bw) {
    if (!std::isfinite(center_freq_hz) || !std::isfinite(ref_peak_dbm) || !(ref_peak_dbm > -199.0)) {
        return {};
    }
    if (std == WifiStandard::Dot11b) {
        return {
            {center_freq_hz - 33.0e6, center_freq_hz - 22.0e6, ref_peak_dbm - 50.0, ref_peak_dbm - 50.0},
            {center_freq_hz - 22.0e6, center_freq_hz - 11.0e6, ref_peak_dbm - 30.0, ref_peak_dbm - 30.0},
            {center_freq_hz - 11.0e6, center_freq_hz + 11.0e6, ref_peak_dbm, ref_peak_dbm},
            {center_freq_hz + 11.0e6, center_freq_hz + 22.0e6, ref_peak_dbm - 30.0, ref_peak_dbm - 30.0},
            {center_freq_hz + 22.0e6, center_freq_hz + 33.0e6, ref_peak_dbm - 50.0, ref_peak_dbm - 50.0},
        };
    }

    const auto bp = compute_ofdm_mask_breakpoints_mhz(std, bw);
    const double bw_mhz = static_cast<double>(static_cast<int>(bw));
    const double f1_hz = bp.f1_mhz * 1.0e6;
    const double f2_hz = bp.f2_mhz * 1.0e6;
    const double f3_hz = bp.f3_mhz * 1.0e6;
    const double f4_hz = bp.f4_mhz * 1.0e6;
    const double f5_hz = 2.0 * bw_mhz * 1.0e6;
    return {
        {center_freq_hz - f5_hz, center_freq_hz - f4_hz, ref_peak_dbm - 40.0, ref_peak_dbm - 40.0},
        {center_freq_hz - f4_hz, center_freq_hz - f3_hz, ref_peak_dbm - 40.0, ref_peak_dbm - 28.0},
        {center_freq_hz - f3_hz, center_freq_hz - f2_hz, ref_peak_dbm - 28.0, ref_peak_dbm - 20.0},
        {center_freq_hz - f2_hz, center_freq_hz - f1_hz, ref_peak_dbm - 20.0, ref_peak_dbm},
        {center_freq_hz - f1_hz, center_freq_hz + f1_hz, ref_peak_dbm, ref_peak_dbm},
        {center_freq_hz + f1_hz, center_freq_hz + f2_hz, ref_peak_dbm, ref_peak_dbm - 20.0},
        {center_freq_hz + f2_hz, center_freq_hz + f3_hz, ref_peak_dbm - 20.0, ref_peak_dbm - 28.0},
        {center_freq_hz + f3_hz, center_freq_hz + f4_hz, ref_peak_dbm - 28.0, ref_peak_dbm - 40.0},
        {center_freq_hz + f4_hz, center_freq_hz + f5_hz, ref_peak_dbm - 40.0, ref_peak_dbm - 40.0},
    };
}

} // namespace astrolabe::standards::wifi
