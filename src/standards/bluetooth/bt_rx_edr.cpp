#include "bt_internal.hpp"

#include <astrolabe/core/string_utils.hpp>
#include <astrolabe/dsp/fir_filter.hpp>
#include <astrolabe/dsp/simd_ops.hpp>

#include <algorithm>
#include <cmath>
#include <numbers>

namespace astrolabe::standards::bt_detail {

Result<MeasurementResult> analyze_bt_edr(BtMode mode,
                                         std::span<const ComplexF> burst_iq,
                                         double fs,
                                         std::uint64_t cal_ver,
                                         double avg_power_dbm,
                                         double peak_power_dbm,
                                         const SpectralMetrics& spec) {
    const double sym_rate = 1e6;
    const auto sps = static_cast<std::size_t>(std::round(fs / sym_rate));

    const std::size_t hdr_samples = 126 * sps;
    const std::size_t guard_samples = 5 * sps;
    if (burst_iq.size() < hdr_samples + guard_samples + 30 * sps) {
        return make_error(ErrorCode::InvalidArgument, "EDR burst too short for header + DPSK");
    }

    const auto gfsk_mid = burst_iq.subspan(8 * sps, 108 * sps);
    const auto gfsk_p = dsp::compute_power_stats_mw(gfsk_mid);
    const double gfsk_power_dbm = 10.0 * std::log10(std::max(1e-20, gfsk_p.mean_mw));

    double omega_i_sum = 0.0;
    const double freq_scale = fs / (2.0 * std::numbers::pi);
    for (std::size_t n = 1; n < gfsk_mid.size(); ++n) {
        const ComplexF prod = gfsk_mid[n] * std::conj(gfsk_mid[n - 1]);
        omega_i_sum += freq_scale * std::atan2(static_cast<double>(prod.imag()),
                                               static_cast<double>(prod.real()));
    }
    const double omega_i_hz = omega_i_sum / static_cast<double>(gfsk_mid.size() - 1);

    const std::size_t dpsk_start = hdr_samples + guard_samples;
    const auto dpsk_raw = burst_iq.subspan(dpsk_start);
    const auto dpsk_mid = (dpsk_raw.size() > 8 * sps)
                              ? dpsk_raw.subspan(4 * sps, dpsk_raw.size() - 8 * sps)
                              : dpsk_raw;
    const auto dpsk_p = dsp::compute_power_stats_mw(dpsk_mid);
    const double dpsk_power_dbm = 10.0 * std::log10(std::max(1e-20, dpsk_p.mean_mw));
    const double rel_power_db = dpsk_power_dbm - gfsk_power_dbm;

    std::vector<ComplexF> dpsk_derot(dpsk_raw.begin(), dpsk_raw.end());
    const double dphi_i = -2.0 * std::numbers::pi * omega_i_hz / fs;
    dsp::frequency_shift_inplace(dpsk_derot, dphi_i);

    const auto rrc_taps = dsp::build_rrc_taps(sps, 0.4, 8);
    const auto mf = dsp::convolve_same_real_fir(dpsk_derot, rrc_taps);

    const std::size_t start_sym_off = 12;
    const std::size_t end_trim_syms = 4;
    if (mf.size() <= (start_sym_off + end_trim_syms + 8) * sps) {
        return make_error(ErrorCode::InvalidArgument, "EDR DPSK payload too short");
    }
    const std::size_t payload_syms = mf.size() / sps - start_sym_off - end_trim_syms;

    double best_rms_devm = 1e9;
    double best_peak_devm = 1e9;
    double best_p99_devm = 1e9;
    double best_omega_0_hz = 0.0;
    std::vector<ComplexF> best_constellation;

    const bool is_edr2 = (mode == BtMode::Edr2);

    std::vector<ComplexF> syms(payload_syms);
    std::vector<double> devms;
    devms.reserve(payload_syms);

    for (std::size_t ph = 0; ph < sps; ++ph) {
        double sum_amp2 = 0.0;
        for (std::size_t k = 0; k < payload_syms; ++k) {
            const ComplexF s = mf[(start_sym_off + k) * sps + ph];
            syms[k] = s;
            sum_amp2 += static_cast<double>(s.real()) * s.real() +
                        static_cast<double>(s.imag()) * s.imag();
        }
        const double rms_amp =
            std::sqrt(std::max(1e-20, sum_amp2 / static_cast<double>(payload_syms)));

        double phase_err_sum = 0.0;
        for (std::size_t k = 1; k < payload_syms; ++k) {
            const ComplexF diff = syms[k] * std::conj(syms[k - 1]);
            const double dtheta =
                std::atan2(static_cast<double>(diff.imag()), static_cast<double>(diff.real()));
            const double ideal = is_edr2 ? snap_edr2_dphase(dtheta) : snap_edr3_dphase(dtheta);
            phase_err_sum += wrap_pi(dtheta - ideal);
        }
        const double avg_dphi_err = phase_err_sum / static_cast<double>(payload_syms - 1);
        const double omega_0_hz = avg_dphi_err * sym_rate / (2.0 * std::numbers::pi);
        const ComplexF fine_derot(static_cast<float>(std::cos(-avg_dphi_err)),
                                  static_cast<float>(std::sin(-avg_dphi_err)));

        devms.clear();
        std::vector<ComplexF> diff_const;
        diff_const.reserve(payload_syms - 1);
        double devm_sq_sum = 0.0;
        double peak_devm = 0.0;

        for (std::size_t k = 1; k < payload_syms; ++k) {
            const float prev_mag = std::abs(syms[k - 1]);
            const ComplexF unit_prev_conj =
                (prev_mag > 1e-12f) ? (std::conj(syms[k - 1]) / prev_mag) : ComplexF{1.0f, 0.0f};
            const ComplexF z = (syms[k] * unit_prev_conj * fine_derot) / static_cast<float>(rms_amp);
            diff_const.push_back(z);

            const double ang =
                std::atan2(static_cast<double>(z.imag()), static_cast<double>(z.real()));
            const double ideal_ang = is_edr2 ? snap_edr2_dphase(ang) : snap_edr3_dphase(ang);
            const ComplexF ideal_pt(static_cast<float>(std::cos(ideal_ang)),
                                    static_cast<float>(std::sin(ideal_ang)));
            const double err = static_cast<double>(std::abs(z - ideal_pt));
            devms.push_back(err);
            devm_sq_sum += err * err;
            if (err > peak_devm) peak_devm = err;
        }

        const double rms_devm = std::sqrt(devm_sq_sum / static_cast<double>(devms.size()));
        if (rms_devm < best_rms_devm) {
            best_rms_devm = rms_devm;
            best_peak_devm = peak_devm;
            std::sort(devms.begin(), devms.end());
            const std::size_t idx99 =
                std::min(devms.size() - 1,
                         static_cast<std::size_t>(std::floor(0.99 * static_cast<double>(devms.size()))));
            best_p99_devm = devms[idx99];
            best_omega_0_hz = omega_0_hz;
            best_constellation = std::move(diff_const);
        }
    }

    const double rms_pct = best_rms_devm * 100.0;
    const double peak_pct = best_peak_devm * 100.0;
    const double p99_pct = best_p99_devm * 100.0;
    const double omega_total_hz = omega_i_hz + best_omega_0_hz;

    const double rms_lim = is_edr2 ? 20.0 : 13.0;
    const double peak_lim = is_edr2 ? 35.0 : 25.0;
    const double p99_lim = is_edr2 ? 30.0 : 20.0;
    const bool pass = (rms_pct <= rms_lim) && (peak_pct <= peak_lim) && (p99_pct <= p99_lim) &&
                      (rel_power_db >= -4.0 && rel_power_db <= 1.0) &&
                      (std::abs(omega_i_hz) <= 75e3) && (std::abs(best_omega_0_hz) <= 10e3) &&
                      (std::abs(omega_total_hz) <= 75e3);

    MeasurementResult res;
    res.standard = "BT_" + bt_mode_to_string(mode);
    res.pass = pass;
    res.calibration_version = cal_ver;
    res.constellation = std::move(best_constellation);
    res.metrics = {
        MetricEntry{"POWER_AVG", avg_power_dbm, "dBm"},
        MetricEntry{"POWER_PEAK", peak_power_dbm, "dBm"},
        MetricEntry{"GFSK_POWER", gfsk_power_dbm, "dBm"},
        MetricEntry{"DPSK_POWER", dpsk_power_dbm, "dBm"},
        MetricEntry{"EDR_REL_POWER", rel_power_db, "dB"},
        MetricEntry{"OMEGA_I", omega_i_hz, "Hz"},
        MetricEntry{"OMEGA_0", best_omega_0_hz, "Hz"},
        MetricEntry{"OMEGA_TOTAL", omega_total_hz, "Hz"},
        MetricEntry{"DEVM_RMS_PCT", rms_pct, "%"},
        MetricEntry{"DEVM_PEAK_PCT", peak_pct, "%"},
        MetricEntry{"DEVM_99_PCT", p99_pct, "%"},
        MetricEntry{"ACP_ADJ1", spec.acp_adj1_dbm, "dBm"},
        MetricEntry{"ACP_ADJ2", spec.acp_adj2_dbm, "dBm"},
    };
    return res;
}

} // namespace astrolabe::standards::bt_detail
