#include <astrolabe/core/string_utils.hpp>
#include <astrolabe/dsp/rational_resampler.hpp>
#include <astrolabe/dsp/simd_ops.hpp>
#include <astrolabe/standards/3gpp/phy_common.hpp>
#include <astrolabe/standards/3gpp/sequences.hpp>

#include <algorithm>
#include <charconv>
#include <cmath>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <numbers>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace astrolabe::standards::threegpp {

namespace {

[[nodiscard]] double estimate_prach_fractional_eps_chips(std::span<const ComplexF> prod,
                                                         std::size_t est_cv) noexcept {
    const std::size_t l_ra = prod.size();
    if (l_ra < 4) return 0.0;
    const std::size_t lag_d = l_ra / 2;
    std::complex<double> r_raw{0.0, 0.0};
    for (std::size_t k = 0; k + lag_d < l_ra; ++k) {
        r_raw += std::complex<double>(prod[k + lag_d].real(), prod[k + lag_d].imag()) *
                 std::conj(std::complex<double>(prod[k].real(), prod[k].imag()));
    }
    const double despin_rad = -2.0 * std::numbers::pi *
                              static_cast<double>((est_cv * lag_d) % l_ra) /
                              static_cast<double>(l_ra);
    const auto r_d = r_raw * std::complex<double>(std::cos(despin_rad), std::sin(despin_rad));
    if (std::norm(r_d) <= 1e-30) return 0.0;
    const double eps = (-std::atan2(r_d.imag(), r_d.real()) / (2.0 * std::numbers::pi)) *
                       (static_cast<double>(l_ra) / static_cast<double>(lag_d));
    return std::clamp(eps, -0.75, 0.75);
}

void classify_prach_preamble_causal(std::size_t est_cv,
                                    double eps_chips,
                                    std::size_t l_ra,
                                    std::size_t ncs,
                                    std::size_t pre_in_root,
                                    std::size_t& v_in_root_out,
                                    double& delta_chips_out) noexcept {
    const double l_d = static_cast<double>(l_ra);
    const double c_hat = static_cast<double>(est_cv) - eps_chips;
    if (ncs == 0) {
        v_in_root_out = 0;
        double d = std::fmod(-c_hat + 2.0 * l_d, l_d);
        delta_chips_out = (d > 0.5 * l_d) ? (d - l_d) : d;
        return;
    }
    const double ncs_d = static_cast<double>(ncs);
    const double neg_tol = std::min(0.30, 0.25 * ncs_d);
    for (std::size_t v = 0; v < pre_in_root; ++v) {
        const std::size_t c_v = (v * ncs) % l_ra;
        double d = std::fmod(static_cast<double>(c_v) - c_hat + 2.0 * l_d, l_d);
        if (d >= l_d - neg_tol) d -= l_d;
        if (d >= -neg_tol && d < ncs_d - neg_tol) {
            v_in_root_out = v;
            delta_chips_out = d;
            return;
        }
    }
    const bool near_zero = (l_ra - est_cv) < (ncs / 2);
    v_in_root_out = near_zero ? 0u : std::min<std::size_t>(pre_in_root - 1, (est_cv + ncs / 2) / ncs);
    double d = std::fmod(
        static_cast<double>((v_in_root_out * ncs) % l_ra) - c_hat + 2.0 * l_d, l_d);
    delta_chips_out = (d > 0.5 * l_d) ? (d - l_d) : d;
}

void compute_prach_delay_comp_evm(std::span<const ComplexF> rx_sub,
                                  std::span<const ComplexF> root_f,
                                  std::size_t c_v,
                                  double delta_chips,
                                  double& evm_pct_out,
                                  double& evm_peak_db_out) noexcept {
    const std::size_t l_ra = rx_sub.size();
    if (l_ra == 0 || root_f.size() < l_ra) {
        evm_pct_out = 100.0;
        evm_peak_db_out = 0.0;
        return;
    }
    const double w_step_rad =
        2.0 * std::numbers::pi * (static_cast<double>(c_v) - delta_chips) /
        static_cast<double>(l_ra);
    const std::complex<double> rot_step(std::cos(w_step_rad), std::sin(w_step_rad));
    std::complex<double> rot{1.0, 0.0};
    std::complex<double> num{0.0, 0.0};
    double den = 0.0;
    for (std::size_t k = 0; k < l_ra; ++k, rot *= rot_step) {
        const auto x_ref = std::complex<double>(root_f[k].real(), root_f[k].imag()) * rot;
        num += std::complex<double>(rx_sub[k].real(), rx_sub[k].imag()) * std::conj(x_ref);
        den += std::norm(x_ref);
    }
    if (!(den > 1e-20) || !(std::norm(num) > 1e-30)) {
        evm_pct_out = 100.0;
        evm_peak_db_out = 0.0;
        return;
    }
    const std::complex<double> h_hat = num / den;
    rot = {1.0, 0.0};
    double err2_sum = 0.0;
    double ref2_sum = 0.0;
    double max_err2 = 0.0;
    for (std::size_t k = 0; k < l_ra; ++k, rot *= rot_step) {
        const std::complex<double> y(rx_sub[k].real(), rx_sub[k].imag());
        const auto ref_k = h_hat * std::complex<double>(root_f[k].real(), root_f[k].imag()) * rot;
        const double e2 = std::norm(y - ref_k);
        err2_sum += e2;
        ref2_sum += std::norm(ref_k);
        max_err2 = std::max(max_err2, e2);
    }
    evm_pct_out = (ref2_sum > 1e-20) ? (100.0 * std::sqrt(err2_sum / ref2_sum)) : 100.0;
    const double mean_ref2 = std::max(ref2_sum / static_cast<double>(l_ra), 1e-20);
    evm_peak_db_out = 10.0 * std::log10(std::max(max_err2 / mean_ref2, 1e-10));
}

} // namespace

Result<bool> parse_3gpp_bool(std::string_view val, std::string_view key) {
    const std::string v = to_upper(trim_view(val));
    if (v == "1" || v == "ON" || v == "TRUE" || v == "YES") return true;
    if (v == "0" || v == "OFF" || v == "FALSE" || v == "NO") return false;
    return make_error(ErrorCode::InvalidArgument,
                      "Invalid boolean parameter '" + std::string(key) + "': " + std::string(val));
}

Result<int> parse_3gpp_int_range(std::string_view val, std::string_view key, int lo, int hi) {
    const auto parsed = parse_int(val);
    if (!parsed || *parsed < lo || *parsed > hi) {
        return make_error(ErrorCode::InvalidArgument,
                          "Parameter '" + std::string(key) + "' out of range [" +
                              std::to_string(lo) + ", " + std::to_string(hi) +
                              "]: " + std::string(val));
    }
    return *parsed;
}

Result<std::size_t> parse_3gpp_size_range(std::string_view val,
                                          std::string_view key,
                                          std::size_t lo,
                                          std::size_t hi) {
    const auto parsed = parse_size(val);
    if (!parsed || *parsed < lo || *parsed > hi) {
        return make_error(ErrorCode::InvalidArgument,
                          "Parameter '" + std::string(key) + "' out of range [" +
                              std::to_string(lo) + ", " + std::to_string(hi) +
                              "]: " + std::string(val));
    }
    return *parsed;
}

Result<std::uint32_t> parse_3gpp_u32(std::string_view val, std::string_view key) {
    const std::string_view t = trim_view(val);
    if (t.size() > 2 && t[0] == '0' && (t[1] == 'x' || t[1] == 'X')) {
        const std::string_view hex = t.substr(2);
        std::uint32_t v = 0;
        const auto [ptr, ec] = std::from_chars(hex.data(), hex.data() + hex.size(), v, 16);
        if (ec == std::errc{} && ptr == hex.data() + hex.size()) return v;
    } else {
        const auto parsed = parse_u64(t);
        if (parsed &&
            *parsed <= static_cast<std::uint64_t>(std::numeric_limits<std::uint32_t>::max())) {
            return static_cast<std::uint32_t>(*parsed);
        }
    }
    return make_error(ErrorCode::InvalidArgument,
                      "Invalid uint32 parameter '" + std::string(key) +
                          "': " + std::string(val));
}

Result<double> parse_3gpp_double_range(std::string_view val,
                                       std::string_view key,
                                       double lo,
                                       double hi) {
    const auto parsed = parse_double(val);
    if (!parsed || *parsed < lo || *parsed > hi) {
        return make_error(ErrorCode::InvalidArgument,
                          "Invalid numeric parameter '" + std::string(key) +
                              "': " + std::string(val));
    }
    return *parsed;
}

Result<bool> split_3gpp_cc_param_key(std::string_view raw_key,
                                     std::size_t& cc_idx_out,
                                     std::string& sub_key_out,
                                     bool& has_cc_prefix_out) {
    const std::string k = to_lower(trim_view(raw_key));
    if (k.empty()) return false;
    has_cc_prefix_out = false;
    cc_idx_out = 0;
    if (k.starts_with("cc0.") || k.starts_with("cc1.")) {
        has_cc_prefix_out = true;
        cc_idx_out = (k[2] == '1') ? 1u : 0u;
        sub_key_out = k.substr(4);
        return true;
    }
    if (k.starts_with("cc") && k.find('.') != std::string::npos) {
        return make_error(ErrorCode::InvalidArgument,
                          "Unsupported component carrier key (only cc0.* and cc1.* supported): " +
                              std::string(raw_key));
    }
    sub_key_out = k;
    return true;
}

Result<std::span<const ComplexF>> validate_3gpp_burst_iq(const CalibratedIqBurst& burst,
                                                         std::string_view standard_name) {
    const auto iq = burst.channel_view(0);
    if (iq.empty() || !(burst.meta.sample_rate_hz > 0.0) ||
        !std::isfinite(burst.meta.sample_rate_hz) || !std::isfinite(burst.meta.center_freq_hz)) {
        return make_error(ErrorCode::InvalidArgument,
                          "Empty or invalid " + std::string(standard_name) + " IQ burst");
    }
    if (!dsp::all_finite_iq(iq)) {
        return make_error(ErrorCode::InvalidArgument,
                          "Non-finite IQ samples in " + std::string(standard_name) + " capture");
    }
    return iq;
}

void finalize_3gpp_unit_rms_waveform(IdealBasebandWaveform& wf,
                                     std::size_t active_offset_samples,
                                     double idle_us) {
    if (wf.samples.empty()) return;
    const std::size_t active_off = std::min(active_offset_samples, wf.samples.size() - 1);
    const auto active_span = std::span<const ComplexF>(wf.samples).subspan(active_off);
    const auto pwr = dsp::compute_power_stats_mw(active_span);
    const float inv_rms =
        (pwr.mean_mw > 1e-20) ? static_cast<float>(1.0 / std::sqrt(pwr.mean_mw)) : 1.0f;
    for (auto& s : wf.samples) s *= inv_rms;

    const auto norm_pwr =
        dsp::compute_power_stats_mw(std::span<const ComplexF>(wf.samples).subspan(active_off));
    wf.papr_db =
        10.0 * std::log10(std::max(1.0, norm_pwr.peak_mw / std::max(1e-12, norm_pwr.mean_mw)));
    wf.packet_samples = wf.samples.size();
    const double safe_idle_us =
        (std::isfinite(idle_us) && idle_us > 0.0) ? std::min(idle_us, 100000.0) : 0.0;
    wf.idle_samples =
        (safe_idle_us > 0.0 && std::isfinite(wf.sample_rate_hz) && wf.sample_rate_hz > 0.0)
            ? static_cast<std::size_t>(std::llround(safe_idle_us * 1e-6 * wf.sample_rate_hz))
            : 0;
    if (wf.idle_samples > 0) {
        wf.samples.insert(wf.samples.end(), wf.idle_samples, ComplexF{0.0f, 0.0f});
    }
}

Result<void> resample_3gpp_waveform_if_needed(IdealBasebandWaveform& wf,
                                              std::optional<double> target_fs_hz,
                                              double min_nyquist_hz,
                                              std::string_view standard_name) {
    if (!target_fs_hz.has_value() || !(wf.sample_rate_hz > 0.0) ||
        std::abs(*target_fs_hz - wf.sample_rate_hz) <= 1.0) {
        return {};
    }
    if (*target_fs_hz < min_nyquist_hz) {
        return make_error(ErrorCode::InvalidArgument,
                          "Requested " + std::string(standard_name) +
                              " sample rate below Nyquist occupied bandwidth");
    }
    const double src_fs_hz = wf.sample_rate_hz;
    const std::size_t src_pkt =
        (wf.packet_samples > 0 && wf.packet_samples <= wf.samples.size()) ? wf.packet_samples
                                                                          : wf.samples.size();
    const double active_frac = [&]() {
        const auto active_all =
            dsp::compute_power_stats_mw(std::span<const ComplexF>(wf.samples.data(), src_pkt));
        return std::clamp(active_all.mean_mw, 1e-4, 1.0);
    }();

    auto resampled = dsp::resample_iq(wf.samples, src_fs_hz, *target_fs_hz);
    if (!resampled || resampled->empty()) {
        return resampled ? make_error(ErrorCode::InternalError, "Resampled 3GPP waveform is empty")
                         : std::unexpected(resampled.error());
    }
    const double ratio = *target_fs_hz / src_fs_hz;
    const std::size_t dst_pkt = std::min<std::size_t>(
        resampled->size(),
        static_cast<std::size_t>(std::max(1.0, std::round(static_cast<double>(src_pkt) * ratio))));
    const auto dst_pwr =
        dsp::compute_power_stats_mw(std::span<const ComplexF>(resampled->data(), dst_pkt));
    if (dst_pwr.mean_mw > 1e-20) {
        const float scale = static_cast<float>(std::sqrt(active_frac / dst_pwr.mean_mw));
        for (auto& s : *resampled) s *= scale;
    }
    const auto final_pwr =
        dsp::compute_power_stats_mw(std::span<const ComplexF>(resampled->data(), dst_pkt));
    wf.papr_db = 10.0 * std::log10(
        std::max(1.0, (final_pwr.peak_mw * active_frac) / std::max(1e-12, final_pwr.mean_mw)));
    wf.sample_rate_hz = *target_fs_hz;
    wf.packet_samples = dst_pkt;
    wf.idle_samples = resampled->size() - dst_pkt;
    wf.samples = std::move(*resampled);
    return {};
}

bool check_3gpp_freq_error_pass(std::optional<double> explicit_ppm_limit,
                                double center_freq_hz,
                                double freq_error_hz,
                                double tolerance_hz) noexcept {
    if (!std::isfinite(freq_error_hz)) return false;
    if (!explicit_ppm_limit.has_value() || !(center_freq_hz > 0.0) ||
        !std::isfinite(center_freq_hz)) {
        return true;
    }
    const double limit_hz = center_freq_hz * (*explicit_ppm_limit) * 1e-6 + tolerance_hz;
    return std::abs(freq_error_hz) <= limit_hz;
}

bool check_3gpp_aclr_pass(const AclrResult& aclr,
                          double adj_limit_dbc,
                          double utra1_limit_dbc,
                          double utra2_limit_dbc) noexcept {
    auto within = [](double v, double lim) noexcept { return std::isfinite(v) && (v <= lim); };
    if (aclr.available && !within(aclr.worst_adj_dbc, adj_limit_dbc)) return false;
    if (aclr.utra1_available &&
        (!within(aclr.utra1_lower_dbc, utra1_limit_dbc) ||
         !within(aclr.utra1_upper_dbc, utra1_limit_dbc))) {
        return false;
    }
    if (aclr.utra2_available && std::isfinite(utra2_limit_dbc) && utra2_limit_dbc < 100.0 &&
        (!within(aclr.utra2_lower_dbc, utra2_limit_dbc) ||
         !within(aclr.utra2_upper_dbc, utra2_limit_dbc))) {
        return false;
    }
    return true;
}

struct PrachRootMatch {
    std::size_t root_off{0};
    std::size_t best_lag{0};
    std::size_t pre_in_root{1};
    double peak_to_mean{-1.0};
    std::vector<ComplexF> root_f;
    std::vector<ComplexF> prod;
};

[[nodiscard]] Result<PrachRootMatch> search_prach_roots(std::span<const ComplexF> rx_sub,
                                                        std::size_t logical_root_idx,
                                                        std::size_t n_pre,
                                                        dsp::IFftBackend& fft) {
    const std::size_t l_ra = rx_sub.size();
    const std::size_t n_roots = (l_ra == 139) ? 138u : ((l_ra == 839) ? 838u : (l_ra - 1));
    const std::size_t num_search = (64u + n_pre - 1u) / n_pre;
    std::vector<ComplexF> root_f(l_ra), prod(l_ra), pdp(l_ra);
    PrachRootMatch best;

    for (std::size_t r_off = 0; r_off < num_search; ++r_off) {
        const std::size_t cand_root = (logical_root_idx + r_off) % n_roots;
        auto root_zc = generate_zadoff_chu(l_ra, lookup_3gpp_prach_physical_root(cand_root, l_ra), 0);
        if (!root_zc) return std::unexpected(root_zc.error());
        if (auto r = fft.forward(*root_zc, root_f); !r) return std::unexpected(r.error());
        for (std::size_t k = 0; k < l_ra; ++k) prod[k] = rx_sub[k] * std::conj(root_f[k]);
        if (auto r = fft.inverse(prod, pdp); !r) return std::unexpected(r.error());

        std::size_t best_lag = 0;
        double best_p = -1.0, sum_p = 0.0;
        for (std::size_t n = 0; n < l_ra; ++n) {
            const double re = pdp[n].real();
            const double im = pdp[n].imag();
            const double p = re * re + im * im;
            sum_p += p;
            if (p > best_p) {
                best_p = p;
                best_lag = n;
            }
        }
        const double mean_p = sum_p / static_cast<double>(l_ra);
        const double ptm = (mean_p > 1e-30 && std::isfinite(best_p) && std::isfinite(mean_p))
                               ? (best_p / mean_p)
                               : 0.0;
        if (best.root_f.empty() || (std::isfinite(ptm) && ptm > best.peak_to_mean)) {
            best.root_off = r_off;
            best.best_lag = best_lag;
            best.pre_in_root = std::min<std::size_t>(n_pre, 64u - r_off * n_pre);
            best.peak_to_mean = ptm;
            best.root_f = root_f;
            best.prod = prod;
        }
    }
    return best;
}

Result<PrachPdpResult> correlate_3gpp_prach_pdp(std::span<const ComplexF> rx_sub,
                                                std::size_t logical_root_idx,
                                                std::size_t raw_ncs,
                                                double scs_ra_hz,
                                                dsp::IFftBackend& fft) {
    const std::size_t l_ra = rx_sub.size();
    if (l_ra < 2 || !std::isfinite(scs_ra_hz) || !(scs_ra_hz > 0.0) ||
        !dsp::all_finite_iq(rx_sub) || raw_ncs >= l_ra) {
        return make_error(ErrorCode::InvalidArgument, "Invalid 3GPP PRACH PDP correlation inputs");
    }
    const std::size_t n_pre = (raw_ncs == 0) ? 1u : std::max<std::size_t>(1u, l_ra / raw_ncs);
    auto best = search_prach_roots(rx_sub, logical_root_idx, n_pre, fft);
    if (!best) return std::unexpected(best.error());

    const std::size_t est_cv = (l_ra - best->best_lag) % l_ra;
    const double eps_chips = estimate_prach_fractional_eps_chips(best->prod, est_cv);
    std::size_t v_in_root = 0;
    double delta_chips = 0.0;
    classify_prach_preamble_causal(est_cv, eps_chips, l_ra, raw_ncs, best->pre_in_root,
                                   v_in_root, delta_chips);

    PrachPdpResult out;
    out.peak_to_mean = std::max(0.0, best->peak_to_mean);
    out.detected = std::isfinite(out.peak_to_mean) && (out.peak_to_mean >= 10.0);
    out.detected_idx = best->root_off * n_pre + v_in_root;
    out.ta_us = (delta_chips / (static_cast<double>(l_ra) * scs_ra_hz)) * 1e6;
    const std::size_t c_v = (raw_ncs == 0) ? 0u : ((v_in_root * raw_ncs) % l_ra);
    compute_prach_delay_comp_evm(rx_sub, best->root_f, c_v, delta_chips, out.evm_pct,
                                 out.evm_peak_db);
    return out;
}

} // namespace astrolabe::standards::threegpp
