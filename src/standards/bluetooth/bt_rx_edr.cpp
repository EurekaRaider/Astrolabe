#include "bt_internal.hpp"

#include <astrolabe/core/string_utils.hpp>
#include <astrolabe/dsp/fir_filter.hpp>
#include <astrolabe/dsp/simd_ops.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <numbers>
#include <span>
#include <utility>
#include <vector>

namespace astrolabe::standards::bt_detail {

namespace {

struct EdrSyncLock {
    std::size_t sync0_sample{0};
    double sync_metric{0.0};
};

[[nodiscard]] EdrSyncLock locate_edr_dpsk_sync(std::span<const ComplexF> mf,
                                               std::size_t nominal_sync0,
                                               std::size_t sps) noexcept {
    std::array<std::complex<double>, 10> sync_diff{};
    for (std::size_t m = 0; m < 10; ++m) {
        const double ang_rad = static_cast<double>(kEdrSyncSteps[m]) * 0.25 * std::numbers::pi;
        sync_diff[m] = {std::cos(ang_rad), std::sin(ang_rad)};
    }
    const std::size_t sync_span = 10 * sps;
    if (mf.size() <= sync_span + 2 * sps) return {nominal_sync0, 0.0};
    const std::size_t lo = (nominal_sync0 > 6 * sps) ? (nominal_sync0 - 6 * sps) : 0;
    const std::size_t hi = std::min(nominal_sync0 + 6 * sps, mf.size() - sync_span - 1);

    EdrSyncLock best{nominal_sync0, -1.0};
    for (std::size_t idx = lo; idx <= hi; ++idx) {
        std::complex<double> corr{0.0, 0.0};
        double e_diff = 0.0;
        for (std::size_t m = 0; m < 10; ++m) {
            const ComplexF d = mf[idx + (m + 1) * sps] * std::conj(mf[idx + m * sps]);
            corr += std::complex<double>(d.real(), d.imag()) * std::conj(sync_diff[m]);
            e_diff += static_cast<double>(std::norm(d));
        }
        const double metric = std::abs(corr) / std::sqrt(std::max(1e-24, 10.0 * e_diff));
        if (metric > best.sync_metric) {
            best.sync_metric = metric;
            best.sync0_sample = idx;
        }
    }
    return best;
}

struct EdrBlockEval {
    double rms_devm{1.0};
    double peak_devm{1.0};
    double omega_0_hz{0.0};
};

[[nodiscard]] double reconstruct_edr_block_ideal(
    std::span<const ComplexF> blk_syms,
    ComplexF prev_ref_sym,
    bool is_edr2,
    std::vector<double>& ideal_steps_rad,
    std::vector<std::complex<double>>& a_ideal) {
    const std::size_t m_len = blk_syms.size();
    auto snap_fn = [is_edr2](double rad) noexcept {
        return is_edr2 ? snap_edr2_dphase_rad(rad) : snap_edr3_dphase_rad(rad);
    };
    double coarse_err_sum = 0.0;
    for (std::size_t k = 0; k < m_len; ++k) {
        const ComplexF prev = (k == 0) ? prev_ref_sym : blk_syms[k - 1];
        const ComplexF diff = blk_syms[k] * std::conj(prev);
        const double dth_rad =
            std::atan2(static_cast<double>(diff.imag()), static_cast<double>(diff.real()));
        coarse_err_sum += wrap_pi(dth_rad - snap_fn(dth_rad));
    }
    const double dphi_init_rad = coarse_err_sum / static_cast<double>(m_len);

    ideal_steps_rad.resize(m_len);
    a_ideal.resize(m_len);
    std::complex<double> a_cur{1.0, 0.0};
    for (std::size_t k = 0; k < m_len; ++k) {
        const ComplexF prev = (k == 0) ? prev_ref_sym : blk_syms[k - 1];
        const ComplexF diff = blk_syms[k] * std::conj(prev);
        const double dth_rad =
            std::atan2(static_cast<double>(diff.imag()), static_cast<double>(diff.real())) -
            dphi_init_rad;
        ideal_steps_rad[k] = snap_fn(dth_rad);
        a_cur *= std::complex<double>(std::cos(ideal_steps_rad[k]), std::sin(ideal_steps_rad[k]));
        a_ideal[k] = a_cur;
    }
    return dphi_init_rad;
}

void refine_edr_block_cfo_and_c0(std::span<const ComplexF> blk_syms,
                                 std::span<const std::complex<double>> a_ideal,
                                 double& dphi_rad,
                                 std::complex<double>& c0_out) noexcept {
    const std::size_t m_len = blk_syms.size();
    const double k_mean = 0.5 * static_cast<double>(m_len - 1);
    double k_var = 0.0;
    for (std::size_t k = 0; k < m_len; ++k) {
        const double dk = static_cast<double>(k) - k_mean;
        k_var += dk * dk;
    }
    for (int iter = 0; iter < 3; ++iter) {
        c0_out = {0.0, 0.0};
        for (std::size_t k = 0; k < m_len; ++k) {
            const double ang_rad = -dphi_rad * static_cast<double>(k);
            const std::complex<double> yk(blk_syms[k].real(), blk_syms[k].imag());
            c0_out +=
                yk * std::conj(a_ideal[k]) * std::complex<double>(std::cos(ang_rad), std::sin(ang_rad));
        }
        c0_out /= static_cast<double>(m_len);
        const double c0_mag = std::abs(c0_out);
        if (c0_mag <= 1e-12 || k_var <= 1e-12) break;
        const std::complex<double> unit_c0_conj = std::conj(c0_out) / c0_mag;
        double slope_num = 0.0;
        for (std::size_t k = 0; k < m_len; ++k) {
            const double ang_rad = -dphi_rad * static_cast<double>(k);
            const std::complex<double> yk(blk_syms[k].real(), blk_syms[k].imag());
            const std::complex<double> u =
                yk * std::conj(a_ideal[k]) *
                std::complex<double>(std::cos(ang_rad), std::sin(ang_rad)) * unit_c0_conj;
            slope_num += (static_cast<double>(k) - k_mean) * std::atan2(u.imag(), u.real());
        }
        dphi_rad += slope_num / k_var;
    }
}

// Bluetooth RF.TS §4.6.2 50-symbol block joint ML estimation of (omega_0, c_0) and DEVM.
[[nodiscard]] EdrBlockEval evaluate_edr_50sym_block(
    std::span<const ComplexF> blk_syms,
    ComplexF prev_ref_sym,
    bool is_edr2,
    double sym_rate_hz,
    std::vector<double>& devms_out,
    std::vector<ComplexF>& diff_const_out) {
    const std::size_t m_len = blk_syms.size();
    std::vector<double> ideal_steps_rad;
    std::vector<std::complex<double>> a_ideal;
    double dphi_rad =
        reconstruct_edr_block_ideal(blk_syms, prev_ref_sym, is_edr2, ideal_steps_rad, a_ideal);
    std::complex<double> c0{1.0, 0.0};
    refine_edr_block_cfo_and_c0(blk_syms, a_ideal, dphi_rad, c0);

    EdrBlockEval out;
    out.omega_0_hz = dphi_rad * sym_rate_hz / (2.0 * std::numbers::pi);
    if (std::abs(c0) <= 1e-12) return out;

    double err2_sum = 0.0;
    double peak_err = 0.0;
    for (std::size_t k = 0; k < m_len; ++k) {
        const double ang_rad = -dphi_rad * static_cast<double>(k);
        const std::complex<double> yk(blk_syms[k].real(), blk_syms[k].imag());
        const std::complex<double> a_prev = (k == 0) ? std::complex<double>{1.0, 0.0} : a_ideal[k - 1];
        const std::complex<double> qk =
            (yk * std::complex<double>(std::cos(ang_rad), std::sin(ang_rad)) / c0) * std::conj(a_prev);
        const std::complex<double> ideal_pt(std::cos(ideal_steps_rad[k]), std::sin(ideal_steps_rad[k]));
        const double err = std::abs(qk - ideal_pt);
        devms_out.push_back(err);
        diff_const_out.emplace_back(static_cast<float>(qk.real()), static_cast<float>(qk.imag()));
        err2_sum += err * err;
        peak_err = std::max(peak_err, err);
    }
    out.rms_devm = std::sqrt(err2_sum / static_cast<double>(m_len));
    out.peak_devm = peak_err;
    return out;
}

struct EdrPayloadEval {
    double rms_devm{1e9};
    double peak_devm{1e9};
    double p99_devm{1e9};
    double worst_omega_0_hz{0.0};
    std::vector<ComplexF> constellation;
};

[[nodiscard]] EdrPayloadEval evaluate_edr_payload_blocks(std::span<const ComplexF> mf,
                                                         std::size_t sync0_sample,
                                                         std::size_t sps,
                                                         bool is_edr2,
                                                         double sym_rate_hz) {
    EdrPayloadEval res;
    const std::size_t ref_sample = sync0_sample + 10 * sps;
    if (mf.size() <= ref_sample + 8 * sps) return res;
    const std::size_t total_pay_syms = (mf.size() - ref_sample) / sps - 3;
    if (total_pay_syms < 8) return res;

    std::vector<ComplexF> all_syms(total_pay_syms);
    for (std::size_t k = 0; k < total_pay_syms; ++k) all_syms[k] = mf[ref_sample + (k + 1) * sps];

    constexpr std::size_t kBlockSyms = 50;
    const std::size_t n_blocks = std::max<std::size_t>(1, total_pay_syms / kBlockSyms);
    std::vector<double> all_devms;
    all_devms.reserve(total_pay_syms);
    res.constellation.reserve(total_pay_syms);
    res.rms_devm = 0.0;
    res.peak_devm = 0.0;

    for (std::size_t b = 0; b < n_blocks; ++b) {
        const std::size_t off = b * kBlockSyms;
        const std::size_t len = (total_pay_syms >= kBlockSyms) ? kBlockSyms : total_pay_syms;
        const ComplexF prev_sym = (off == 0) ? mf[ref_sample] : all_syms[off - 1];
        const auto blk = evaluate_edr_50sym_block(
            std::span<const ComplexF>(all_syms.data() + off, len), prev_sym, is_edr2, sym_rate_hz,
            all_devms, res.constellation);
        res.rms_devm = std::max(res.rms_devm, blk.rms_devm);
        res.peak_devm = std::max(res.peak_devm, blk.peak_devm);
        if (std::abs(blk.omega_0_hz) > std::abs(res.worst_omega_0_hz)) {
            res.worst_omega_0_hz = blk.omega_0_hz;
        }
    }
    if (!all_devms.empty()) {
        const std::size_t idx99 = std::min(
            all_devms.size() - 1,
            static_cast<std::size_t>(std::floor(0.99 * static_cast<double>(all_devms.size()))));
        std::nth_element(all_devms.begin(),
                         all_devms.begin() + static_cast<std::ptrdiff_t>(idx99),
                         all_devms.end());
        res.p99_devm = all_devms[idx99];
    }
    return res;
}

[[nodiscard]] double estimate_edr_header_omega_i_hz(std::span<const ComplexF> gfsk_mid,
                                                    double fs_hz) noexcept {
    if (gfsk_mid.size() < 2) return 0.0;
    double sum_hz = 0.0;
    const double freq_scale_hz = fs_hz / (2.0 * std::numbers::pi);
    for (std::size_t n = 1; n < gfsk_mid.size(); ++n) {
        const ComplexF prod = gfsk_mid[n] * std::conj(gfsk_mid[n - 1]);
        sum_hz += freq_scale_hz * std::atan2(static_cast<double>(prod.imag()),
                                             static_cast<double>(prod.real()));
    }
    return sum_hz / static_cast<double>(gfsk_mid.size() - 1);
}

[[nodiscard]] MeasurementResult assemble_edr_result(BtMode mode,
                                                    std::uint64_t cal_ver,
                                                    double avg_power_dbm,
                                                    double peak_power_dbm,
                                                    double gfsk_power_dbm,
                                                    double dpsk_power_dbm,
                                                    double omega_i_hz,
                                                    double sync_metric,
                                                    EdrPayloadEval&& best,
                                                    const SpectralMetrics& spec) {
    const bool is_edr2 = (mode == BtMode::Edr2);
    const double rel_power_db = dpsk_power_dbm - gfsk_power_dbm;
    const double rms_pct = best.rms_devm * 100.0;
    const double peak_pct = best.peak_devm * 100.0;
    const double p99_pct = best.p99_devm * 100.0;
    const double omega_total_hz = omega_i_hz + best.worst_omega_0_hz;
    const bool pass = (sync_metric >= 0.60) &&
                      (rms_pct <= (is_edr2 ? 20.0 : 13.0)) &&
                      (peak_pct <= (is_edr2 ? 35.0 : 25.0)) &&
                      (p99_pct <= (is_edr2 ? 30.0 : 20.0)) &&
                      (rel_power_db >= -4.0 && rel_power_db <= 1.0) &&
                      (std::abs(omega_i_hz) <= 75e3) &&
                      (std::abs(best.worst_omega_0_hz) <= 10e3) &&
                      (std::abs(omega_total_hz) <= 75e3) &&
                      check_bt_acp_pass(mode, spec);

    MeasurementResult res;
    res.standard = "BT_" + bt_mode_to_string(mode);
    res.pass = pass;
    res.calibration_version = cal_ver;
    res.constellation = std::move(best.constellation);
    res.metrics = {
        MetricEntry{"POWER_AVG", avg_power_dbm, "dBm"},
        MetricEntry{"POWER_PEAK", peak_power_dbm, "dBm"},
        MetricEntry{"GFSK_POWER", gfsk_power_dbm, "dBm"},
        MetricEntry{"DPSK_POWER", dpsk_power_dbm, "dBm"},
        MetricEntry{"EDR_REL_POWER", rel_power_db, "dB"},
        MetricEntry{"OMEGA_I", omega_i_hz, "Hz"},
        MetricEntry{"OMEGA_0", best.worst_omega_0_hz, "Hz"},
        MetricEntry{"OMEGA_TOTAL", omega_total_hz, "Hz"},
        MetricEntry{"DEVM_RMS_PCT", rms_pct, "%"},
        MetricEntry{"DEVM_PEAK_PCT", peak_pct, "%"},
        MetricEntry{"DEVM_99_PCT", p99_pct, "%"},
    };
    append_bt_acp_metrics(spec, res.metrics);
    return res;
}

} // namespace

Result<MeasurementResult> analyze_bt_edr(BtMode mode,
                                         std::span<const ComplexF> burst_iq,
                                         double fs_hz,
                                         std::uint64_t cal_ver,
                                         double avg_power_dbm,
                                         double peak_power_dbm,
                                         const SpectralMetrics& spec) {
    constexpr double kSymRateHz = 1.0e6;
    const auto sps = static_cast<std::size_t>(std::round(fs_hz / kSymRateHz));
    const std::size_t hdr_samples = 126 * sps;
    const std::size_t guard_samples = 5 * sps;
    if (burst_iq.size() < hdr_samples + guard_samples + 30 * sps) {
        return make_error(ErrorCode::InvalidArgument, "EDR burst too short for header + DPSK");
    }

    const auto gfsk_mid = burst_iq.subspan(8 * sps, 108 * sps);
    const double gfsk_power_dbm =
        10.0 * std::log10(std::max(1e-20, dsp::compute_power_stats_mw(gfsk_mid).mean_mw));
    const double omega_i_hz = estimate_edr_header_omega_i_hz(gfsk_mid, fs_hz);

    const std::size_t region_start = (hdr_samples > 2 * sps) ? (hdr_samples - 2 * sps) : 0;
    const std::size_t nominal_sync0 = (hdr_samples + guard_samples) - region_start;
    const auto dpsk_region = burst_iq.subspan(region_start);
    std::vector<ComplexF> dpsk_derot(dpsk_region.begin(), dpsk_region.end());
    dsp::frequency_shift_inplace(dpsk_derot, -2.0 * std::numbers::pi * omega_i_hz / fs_hz);
    const auto mf = dsp::convolve_same_real_fir(dpsk_derot, dsp::build_rrc_taps(sps, 0.4, 8));

    const auto sync = locate_edr_dpsk_sync(mf, nominal_sync0, sps);
    const std::size_t dpsk_pwr_lo =
        std::min(burst_iq.size() - 1, region_start + sync.sync0_sample + 2 * sps);
    const std::size_t dpsk_pwr_len =
        (burst_iq.size() > dpsk_pwr_lo + 2 * sps) ? (burst_iq.size() - dpsk_pwr_lo - 2 * sps) : 1;
    const double dpsk_power_dbm = 10.0 * std::log10(std::max(
        1e-20, dsp::compute_power_stats_mw(burst_iq.subspan(dpsk_pwr_lo, dpsk_pwr_len)).mean_mw));

    const bool is_edr2 = (mode == BtMode::Edr2);
    EdrPayloadEval best;
    for (int delta = -1; delta <= 1; ++delta) {
        const std::int64_t cand = static_cast<std::int64_t>(sync.sync0_sample) + delta;
        if (cand < 0 || static_cast<std::size_t>(cand) >= mf.size()) continue;
        auto ev =
            evaluate_edr_payload_blocks(mf, static_cast<std::size_t>(cand), sps, is_edr2, kSymRateHz);
        if (ev.rms_devm < best.rms_devm) best = std::move(ev);
    }
    if (best.constellation.empty()) {
        return make_error(ErrorCode::InvalidArgument, "EDR DPSK payload too short");
    }
    return assemble_edr_result(mode, cal_ver, avg_power_dbm, peak_power_dbm, gfsk_power_dbm,
                               dpsk_power_dbm, omega_i_hz, sync.sync_metric, std::move(best), spec);
}

} // namespace astrolabe::standards::bt_detail
