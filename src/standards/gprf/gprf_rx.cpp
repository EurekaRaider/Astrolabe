#include "gprf_internal.hpp"

#include <astrolabe/dsp/fft.hpp>
#include <astrolabe/dsp/simd_ops.hpp>

#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <cstddef>
#include <memory>
#include <numbers>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace astrolabe::standards::gprf_detail {

namespace {

struct GprfRxOptions {
    bool gated_mode{false};
    std::optional<double> gate_thresh_dbm;
    std::optional<double> chan_bw_hz;
};

constexpr std::array<std::string_view, 19> kContModes{{
    "CW", "CONT", "CONTINUOUS", "AVG", "AVERAGE", "NORMAL", "",
    "SINGLE", "SINGLE_TONE", "SINGLETONE", "TONE",
    "DUAL", "TWO_TONE", "TWOTONE", "DUAL_TONE", "DUALTONE",
    "MULTI", "MULTI_TONE", "MULTITONE",
}};

[[nodiscard]] double estimate_short_burst_freq_hz(std::span<const ComplexF> iq,
                                                  double fs_hz) noexcept {
    double sum_re = 0.0;
    double sum_im = 0.0;
    for (std::size_t n = 1; n < iq.size(); ++n) {
        const double xr = iq[n].real();
        const double xi = iq[n].imag();
        const double pr = iq[n - 1].real();
        const double pi = iq[n - 1].imag();
        sum_re += xr * pr + xi * pi;
        sum_im += xi * pr - xr * pi;
    }
    if (sum_re == 0.0 && sum_im == 0.0) return 0.0;
    return (fs_hz / (2.0 * std::numbers::pi)) * std::atan2(sum_im, sum_re);
}

[[nodiscard]] Result<GprfRxOptions> parse_gprf_rx_options(const ParameterMap& params) {
    if (auto r = parse_ranged_double(params, "papr_db", 0.0, 40.0, "GPRF papr_db in [0, 40]"); !r) {
        return std::unexpected(r.error());
    }
    if (auto r = parse_ranged_double(params, "min_snr_db", -20.0, 100.0,
                                     "GPRF min_snr_db in [-20, 100]");
        !r) {
        return std::unexpected(r.error());
    }
    if (auto r = parse_ranged_double(params, "req_evm_db", -100.0, 0.0,
                                     "GPRF req_evm_db in [-100, 0]");
        !r) {
        return std::unexpected(r.error());
    }
    GprfRxOptions opt;
    if (auto it = params.find("mode"); it != params.end()) {
        const std::string up = to_upper(trim_view(it->second));
        if (up == "GATED" || up == "BURST") {
            opt.gated_mode = true;
        } else if (std::find(kContModes.begin(), kContModes.end(), up) == kContModes.end()) {
            return make_error(ErrorCode::InvalidArgument,
                              "Unknown GPRF demodulator mode: '" + up + "'");
        }
    }
    auto g = parse_ranged_double(params, "gate_dbm", -180.0, 100.0,
                                 "GPRF gate_dbm must be in [-180, 100]");
    if (!g) return std::unexpected(g.error());
    opt.gate_thresh_dbm = *g;
    auto cb = parse_opt_double(params, "chan_bw_hz", "Invalid GPRF chan_bw_hz");
    if (!cb) return std::unexpected(cb.error());
    opt.chan_bw_hz = *cb;
    return opt;
}

[[nodiscard]] double integrate_gprf_fft_segment_mw(std::span<const ComplexF> fft_out,
                                                   double half_bins,
                                                   double norm) noexcept {
    const std::size_t n_fft = fft_out.size();
    double seg_mw = 0.0;
    for (std::size_t k = 0; k < n_fft; ++k) {
        const double signed_k =
            (k < n_fft / 2) ? static_cast<double>(k)
                            : static_cast<double>(k) - static_cast<double>(n_fft);
        double overlap = std::max(
            0.0, std::min(half_bins, signed_k + 0.5) - std::max(-half_bins, signed_k - 0.5));
        if (k == n_fft / 2) {
            const double pos_k = static_cast<double>(n_fft / 2);
            overlap += std::max(
                0.0, std::min(half_bins, pos_k + 0.5) - std::max(-half_bins, pos_k - 0.5));
        }
        if (overlap > 0.0) {
            const double re = fft_out[k].real();
            const double im = fft_out[k].imag();
            seg_mw += (re * re + im * im) * norm * overlap;
        }
    }
    return seg_mw;
}

struct GprfGateRun {
    std::size_t start{0};
    std::size_t end{0};
    double run_sum_mw{0.0};
    double off_sum_mw{0.0};
    std::size_t off_count{0};
};

[[nodiscard]] GprfGateRun find_longest_gated_run(std::span<const ComplexF> iq,
                                                 double gate_mw) noexcept {
    // Smooth instantaneous power over a 16-sample envelope window so continuous multi-tone
    // beat nulls do not shatter an active burst while trimming trailing sub-threshold samples.
    constexpr std::size_t kWin = 16;
    std::array<double, kWin> ring{};
    double win_sum_mw = 0.0;
    GprfGateRun best;
    std::size_t cur_start = 0;
    std::size_t last_on_end = 0;
    double cur_sum_mw = 0.0;
    double sum_at_last_on = 0.0;
    bool in_run = false;
    auto close_run = [&](std::size_t end_idx) noexcept {
        if (!in_run) return;
        const std::size_t trimmed_end = std::max(cur_start, last_on_end);
        if (trimmed_end < end_idx) {
            best.off_sum_mw += std::max(0.0, cur_sum_mw - sum_at_last_on);
            best.off_count += (end_idx - trimmed_end);
        }
        if (trimmed_end - cur_start > best.end - best.start) {
            best.start = cur_start;
            best.end = trimmed_end;
            best.run_sum_mw = sum_at_last_on;
        }
        in_run = false;
    };
    for (std::size_t idx = 0; idx < iq.size(); ++idx) {
        const double p_mw = static_cast<double>(iq[idx].real()) * iq[idx].real() +
                            static_cast<double>(iq[idx].imag()) * iq[idx].imag();
        const std::size_t slot = idx % kWin;
        if (idx >= kWin) win_sum_mw -= ring[slot];
        ring[slot] = p_mw;
        win_sum_mw += p_mw;
        const double env_mw = win_sum_mw / static_cast<double>(std::min(idx + 1, kWin));
        if (p_mw >= gate_mw || env_mw >= gate_mw) {
            if (!in_run) {
                cur_start = idx;
                last_on_end = idx;
                cur_sum_mw = 0.0;
                sum_at_last_on = 0.0;
                in_run = true;
            }
            cur_sum_mw += p_mw;
            if (p_mw >= gate_mw) {
                last_on_end = idx + 1;
                sum_at_last_on = cur_sum_mw;
            }
        } else {
            close_run(idx);
            best.off_sum_mw += p_mw;
            ++best.off_count;
        }
    }
    close_run(iq.size());
    return best;
}

struct GprfGateEval {
    bool pass{true};
    double gated_rms_dbm{-200.0};
    double gated_peak_dbm{-200.0};
    std::span<const ComplexF> meas_span;
};

[[nodiscard]] GprfGateEval evaluate_gprf_gated_burst(std::span<const ComplexF> iq,
                                                     double gate_thresh_dbm,
                                                     bool require_prominence) noexcept {
    const auto run = find_longest_gated_run(iq, std::pow(10.0, gate_thresh_dbm / 10.0));
    GprfGateEval ev;
    ev.meas_span = iq;
    const std::size_t best_len = run.end - run.start;
    if (best_len < 16) {
        ev.pass = false;
        return ev;
    }
    const double on_mean_mw = run.run_sum_mw / static_cast<double>(best_len);
    ev.gated_rms_dbm = 10.0 * std::log10(std::max(1e-20, on_mean_mw));
    if (require_prominence && run.off_count >= 16) {
        const double off_mean_mw = run.off_sum_mw / static_cast<double>(run.off_count);
        if (10.0 * std::log10(std::max(1e-20, on_mean_mw) / std::max(1e-20, off_mean_mw)) < 6.0) {
            ev.pass = false;
            return ev;
        }
    }
    ev.meas_span = iq.subspan(run.start, best_len);
    const auto gstats = dsp::compute_power_stats_mw(ev.meas_span);
    ev.gated_peak_dbm = 10.0 * std::log10(std::max(1e-20, gstats.peak_mw));
    return ev;
}

[[nodiscard]] Result<void> validate_gprf_burst_iq(const CalibratedIqBurst& burst) {
    const auto iq = burst.channel_view(0);
    if (iq.size() < 64 || !std::isfinite(burst.meta.sample_rate_hz) ||
        burst.meta.sample_rate_hz <= 0.0) {
        return make_error(ErrorCode::InvalidArgument,
                          "GPRF requires at least 64 samples and finite positive sample rate");
    }
    if (!dsp::all_finite_iq(iq)) {
        return make_error(ErrorCode::InvalidArgument, "Non-finite IQ samples in GPRF burst");
    }
    return {};
}

class GprfDemodulator final : public IDemodulator {
public:
    GprfDemodulator() : fft_(dsp::create_default_fft_backend()) {}

    Result<MeasurementResult> analyze(const CalibratedIqBurst& burst,
                                      const ParameterMap& params) override {
        if (auto v = validate_gprf_burst_iq(burst); !v) return std::unexpected(v.error());
        auto opt = parse_gprf_rx_options(params);
        if (!opt) return std::unexpected(opt.error());
        if (opt->chan_bw_hz &&
            (!std::isfinite(*opt->chan_bw_hz) || *opt->chan_bw_hz <= 0.0 ||
             *opt->chan_bw_hz > burst.meta.sample_rate_hz)) {
            return make_error(ErrorCode::InvalidArgument,
                              "GPRF chan_bw_hz must be in (0, sample_rate_hz]");
        }

        const auto iq = burst.channel_view(0);
        const auto pstats = dsp::compute_power_stats_mw(iq);
        double rms_dbm = 10.0 * std::log10(std::max(1e-20, pstats.mean_mw));
        double peak_dbm = 10.0 * std::log10(std::max(1e-20, pstats.peak_mw));
        double papr_db = peak_dbm - rms_dbm;
        if (opt->gated_mode && !opt->gate_thresh_dbm) opt->gate_thresh_dbm = peak_dbm - 20.0;

        bool gate_ok = true;
        std::span<const ComplexF> meas_span = iq;
        std::optional<double> gated_rms_dbm;
        if (opt->gate_thresh_dbm) {
            const auto gate =
                evaluate_gprf_gated_burst(iq, *opt->gate_thresh_dbm, opt->gated_mode);
            gated_rms_dbm = gate.gated_rms_dbm;
            if (opt->gated_mode) {
                gate_ok = gate.pass;
                rms_dbm = gate.pass ? gate.gated_rms_dbm : -200.0;
                peak_dbm = gate.pass ? gate.gated_peak_dbm : -200.0;
                papr_db = gate.pass ? std::max(0.0, peak_dbm - rms_dbm) : 0.0;
                if (gate.pass) meas_span = gate.meas_span;
            }
        }
        return finish_gprf_result(burst, *opt, meas_span, gate_ok, rms_dbm, peak_dbm, papr_db,
                                  gated_rms_dbm);
    }

private:
    void ensure_hann_window(std::size_t n_fft) {
        if (cached_win_.size() == n_fft) return;
        cached_win_.resize(n_fft);
        fft_in_.resize(n_fft);
        fft_out_.resize(n_fft);
        double pow_acc = 0.0;
        for (std::size_t i = 0; i < n_fft; ++i) {
            const float w =
                0.5f * (1.0f - std::cos(2.0f * std::numbers::pi_v<float> *
                                        static_cast<float>(i) / static_cast<float>(n_fft)));
            cached_win_[i] = w;
            pow_acc += static_cast<double>(w) * w;
        }
        cached_win_pow_ = pow_acc;
    }

    [[nodiscard]] Result<double> compute_channel_power_dbm(std::span<const ComplexF> iq,
                                                           double fs_hz,
                                                           double chan_bw_hz) {
        if (!std::isfinite(chan_bw_hz) || chan_bw_hz <= 0.0 || chan_bw_hz > fs_hz) {
            return make_error(ErrorCode::InvalidArgument,
                              "GPRF chan_bw_hz must be in (0, sample_rate_hz]");
        }
        const std::size_t n_fft = std::clamp<std::size_t>(std::bit_floor(iq.size()), 16, 16384);
        ensure_hann_window(n_fft);
        const double half_bins = (0.5 * chan_bw_hz) / (fs_hz / static_cast<double>(n_fft));
        const double norm = 1.0 / (static_cast<double>(n_fft) * std::max(1e-12, cached_win_pow_));
        const std::size_t step = std::max<std::size_t>(1, n_fft / 2);
        double ch_mw_acc = 0.0;
        std::size_t n_segs = 0;
        std::size_t last_off = 0;
        auto run_seg = [&](std::size_t off) -> Result<void> {
            dsp::apply_real_window(iq.subspan(off, n_fft), cached_win_, fft_in_);
            if (auto fr = fft_->forward(fft_in_, fft_out_); !fr) return std::unexpected(fr.error());
            ch_mw_acc += integrate_gprf_fft_segment_mw(fft_out_, half_bins, norm);
            ++n_segs;
            return {};
        };
        for (std::size_t off = 0; off + n_fft <= iq.size(); off += step) {
            if (auto r = run_seg(off); !r) return std::unexpected(r.error());
            last_off = off;
        }
        if (iq.size() > n_fft && last_off + n_fft < iq.size()) {
            if (auto r = run_seg(iq.size() - n_fft); !r) return std::unexpected(r.error());
        }
        const double mean_mw = (n_segs > 0) ? (ch_mw_acc / static_cast<double>(n_segs)) : 0.0;
        return 10.0 * std::log10(std::max(1e-20, mean_mw));
    }

    [[nodiscard]] Result<MeasurementResult> finish_gprf_result(
        const CalibratedIqBurst& burst,
        const GprfRxOptions& opt,
        std::span<const ComplexF> meas_span,
        bool gate_ok,
        double rms_dbm,
        double peak_dbm,
        double papr_db,
        std::optional<double> gated_rms_dbm) {
        std::optional<double> chan_pwr_dbm;
        if (opt.chan_bw_hz) {
            if (!gate_ok || meas_span.size() < 16) {
                chan_pwr_dbm = -200.0;
            } else {
                auto cp =
                    compute_channel_power_dbm(meas_span, burst.meta.sample_rate_hz, *opt.chan_bw_hz);
                if (!cp) return std::unexpected(cp.error());
                chan_pwr_dbm = *cp;
            }
        }
        double freq_err_hz = 0.0;
        if (gate_ok && meas_span.size() >= 64) {
            auto ferr = dsp::estimate_cw_frequency_hz(meas_span, burst.meta.sample_rate_hz, *fft_);
            if (!ferr && ferr.error().code != ErrorCode::DynamicRangeUnderload) {
                return std::unexpected(ferr.error());
            }
            if (ferr) freq_err_hz = *ferr;
        } else if (gate_ok && meas_span.size() >= 16) {
            freq_err_hz = estimate_short_burst_freq_hz(meas_span, burst.meta.sample_rate_hz);
        }

        MeasurementResult res;
        res.standard = "GPRF";
        res.pass = gate_ok;
        res.calibration_version = burst.meta.calibration_version;
        res.metrics = {{"POWER_RMS", rms_dbm, "dBm"},
                       {"POWER_PEAK", peak_dbm, "dBm"},
                       {"PAPR", papr_db, "dB"},
                       {"FREQ_ERROR", freq_err_hz, "Hz"}};
        if (gated_rms_dbm) res.metrics.push_back({"GATED_POWER_RMS", *gated_rms_dbm, "dBm"});
        if (chan_pwr_dbm) res.metrics.push_back({"CHANNEL_POWER", *chan_pwr_dbm, "dBm"});
        return res;
    }

    std::unique_ptr<dsp::IFftBackend> fft_;
    std::vector<float> cached_win_;
    std::vector<ComplexF> fft_in_;
    std::vector<ComplexF> fft_out_;
    double cached_win_pow_{0.0};
};

} // namespace

std::unique_ptr<IDemodulator> create_gprf_demodulator() {
    return std::make_unique<GprfDemodulator>();
}

} // namespace astrolabe::standards::gprf_detail
