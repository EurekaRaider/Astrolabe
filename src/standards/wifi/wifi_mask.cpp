#include <astrolabe/standards/wifi/wifi_types.hpp>

#include <algorithm>
#include <cmath>

namespace astrolabe::standards::wifi {

SpectralMaskEval evaluate_wifi_spectral_mask(const SpectrumTrace& trace,
                                             double center_freq_hz,
                                             WifiStandard std,
                                             WifiBandwidth bw) {
    SpectralMaskEval eval;
    if (trace.power_dbm.empty() || !std::isfinite(trace.start_freq_hz) ||
        !std::isfinite(trace.bin_spacing_hz) || !std::isfinite(center_freq_hz) ||
        trace.bin_spacing_hz <= 0.0) {
        eval.pass = false;
        eval.worst_margin_db = -999.0;
        return eval;
    }

    const double bw_hz = static_cast<double>(static_cast<int>(bw)) * 1e6;
    const double trace_start = trace.start_freq_hz;
    const double trace_end =
        trace.start_freq_hz + static_cast<double>(trace.power_dbm.size()) * trace.bin_spacing_hz;
    // Require trace to cover at least the occupied channel (or >= 0.95*BW for single-shot nyquist)
    if (trace_start > center_freq_hz - 0.45 * bw_hz ||
        trace_end < center_freq_hz + 0.45 * bw_hz) {
        eval.pass = false;
        eval.worst_margin_db = -999.0;
        return eval;
    }
    double ref_peak = -200.0;
    for (std::size_t i = 0; i < trace.power_dbm.size(); ++i) {
        if (!std::isfinite(trace.power_dbm[i])) {
            eval.pass = false;
            eval.worst_margin_db = -999.0;
            return eval;
        }
        const double f = trace.start_freq_hz + (static_cast<double>(i) + 0.5) * trace.bin_spacing_hz;
        if (std::abs(f - center_freq_hz) <= 0.5 * bw_hz) {
            ref_peak = std::max(ref_peak, static_cast<double>(trace.power_dbm[i]));
        }
    }
    eval.reference_peak_dbm = ref_peak;
    if (!(ref_peak > -190.0)) {
        eval.pass = false;
        eval.worst_margin_db = -999.0;
        return eval;
    }

    auto mask_limit_dbr = [&](double abs_df_hz) -> double {
        const double f_mhz = abs_df_hz * 1e-6;
        if (std == WifiStandard::Dot11b) {
            if (f_mhz <= 11.0) return 0.0;
            if (f_mhz <= 22.0) return -30.0;
            return -50.0;
        }
        const double b = static_cast<double>(static_cast<int>(bw));
        const bool is_he_eht = (std == WifiStandard::Dot11ax || std == WifiStandard::Dot11be);
        const double f1 = 0.5 * b - (is_he_eht ? 0.5 : 1.0);
        const double f2 = 0.5 * b + 1.0;
        const double f3 = b;
        const double f4 = 1.5 * b;

        if (f_mhz <= f1) return 0.0;
        if (f_mhz <= f2) return -20.0 * (f_mhz - f1) / (f2 - f1);
        if (f_mhz <= f3) return -20.0 - 8.0 * (f_mhz - f2) / (f3 - f2);
        if (f_mhz <= f4) return -28.0 - 12.0 * (f_mhz - f3) / (f4 - f3);
        return -40.0;
    };

    eval.worst_margin_db = 1e9;
    eval.pass = true;
    for (std::size_t i = 0; i < trace.power_dbm.size(); ++i) {
        const double f = trace.start_freq_hz + (static_cast<double>(i) + 0.5) * trace.bin_spacing_hz;
        const double df = f - center_freq_hz;
        const double rel_dbr = static_cast<double>(trace.power_dbm[i]) - ref_peak;
        const double limit_dbr = mask_limit_dbr(std::abs(df));
        const double margin = limit_dbr - rel_dbr;
        if (margin < eval.worst_margin_db) {
            eval.worst_margin_db = margin;
            eval.worst_offset_hz = df;
        }
        if (margin < 0.0) {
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
            {center_freq_hz - 33e6, center_freq_hz - 22e6, ref_peak_dbm - 50.0, ref_peak_dbm - 50.0},
            {center_freq_hz - 22e6, center_freq_hz - 11e6, ref_peak_dbm - 30.0, ref_peak_dbm - 30.0},
            {center_freq_hz - 11e6, center_freq_hz + 11e6, ref_peak_dbm, ref_peak_dbm},
            {center_freq_hz + 11e6, center_freq_hz + 22e6, ref_peak_dbm - 30.0, ref_peak_dbm - 30.0},
            {center_freq_hz + 22e6, center_freq_hz + 33e6, ref_peak_dbm - 50.0, ref_peak_dbm - 50.0},
        };
    }
    const double b = static_cast<double>(static_cast<int>(bw)) * 1e6;
    const bool is_he_eht = (std == WifiStandard::Dot11ax || std == WifiStandard::Dot11be);
    const double f1 = 0.5 * b - (is_he_eht ? 0.5e6 : 1.0e6);
    const double f2 = 0.5 * b + 1.0e6;
    const double f3 = b;
    const double f4 = 1.5 * b;
    const double f5 = 2.0 * b;
    return {
        {center_freq_hz - f5, center_freq_hz - f4, ref_peak_dbm - 40.0, ref_peak_dbm - 40.0},
        {center_freq_hz - f4, center_freq_hz - f3, ref_peak_dbm - 40.0, ref_peak_dbm - 28.0},
        {center_freq_hz - f3, center_freq_hz - f2, ref_peak_dbm - 28.0, ref_peak_dbm - 20.0},
        {center_freq_hz - f2, center_freq_hz - f1, ref_peak_dbm - 20.0, ref_peak_dbm},
        {center_freq_hz - f1, center_freq_hz + f1, ref_peak_dbm, ref_peak_dbm},
        {center_freq_hz + f1, center_freq_hz + f2, ref_peak_dbm, ref_peak_dbm - 20.0},
        {center_freq_hz + f2, center_freq_hz + f3, ref_peak_dbm - 20.0, ref_peak_dbm - 28.0},
        {center_freq_hz + f3, center_freq_hz + f4, ref_peak_dbm - 28.0, ref_peak_dbm - 40.0},
        {center_freq_hz + f4, center_freq_hz + f5, ref_peak_dbm - 40.0, ref_peak_dbm - 40.0},
    };
}

} // namespace astrolabe::standards::wifi
