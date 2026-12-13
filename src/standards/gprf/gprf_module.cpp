#include <astrolabe/core/string_utils.hpp>
#include <astrolabe/dsp/fft.hpp>
#include <astrolabe/dsp/simd_ops.hpp>
#include <astrolabe/standards/gprf/gprf_module.hpp>

#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <numbers>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace astrolabe::standards {

namespace {

[[nodiscard]] Result<std::optional<double>> parse_opt_double(const ParameterMap& params,
                                                             std::string_view key,
                                                             std::string_view err_msg) {
    auto it = params.find(std::string(key));
    if (it == params.end()) return std::nullopt;
    auto r = parse_double(it->second);
    if (!r || !std::isfinite(*r)) return make_error(ErrorCode::InvalidArgument, std::string(err_msg));
    return *r;
}

[[nodiscard]] Result<std::optional<double>> parse_ranged_double(const ParameterMap& params,
                                                                std::string_view key, double lo,
                                                                double hi, std::string_view err_msg) {
    auto v = parse_opt_double(params, key, err_msg);
    if (!v || !*v) return v;
    if (**v < lo || **v > hi) return make_error(ErrorCode::InvalidArgument, std::string(err_msg));
    return v;
}

[[nodiscard]] Result<bool> assign_opt_double(const ParameterMap& params, std::string_view key,
                                             double& dst, std::string_view err_msg) {
    auto v = parse_opt_double(params, key, err_msg);
    if (!v) return std::unexpected(v.error());
    if (!*v) return false;
    dst = **v;
    return true;
}

[[nodiscard]] double integrate_gprf_fft_segment_mw(std::span<const ComplexF> fft_out,
                                                   double half_bins, double norm) noexcept {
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
            const double re = fft_out[k].real(), im = fft_out[k].imag();
            seg_mw += (re * re + im * im) * norm * overlap;
        }
    }
    return seg_mw;
}

[[nodiscard]] Result<double> compute_gprf_channel_power_dbm(std::span<const ComplexF> iq,
                                                            double fs_hz, double chan_bw_hz,
                                                            dsp::IFftBackend& fft) {
    if (!std::isfinite(chan_bw_hz) || chan_bw_hz <= 0.0 || chan_bw_hz > fs_hz) {
        return make_error(ErrorCode::InvalidArgument,
                          "GPRF chan_bw_hz must be in (0, sample_rate_hz]");
    }
    const std::size_t n_fft = std::clamp<std::size_t>(std::bit_floor(iq.size()), 64, 16384);
    std::vector<float> win(n_fft);
    double win_pow = 0.0;
    for (std::size_t i = 0; i < n_fft; ++i) {
        const float w = 0.5f * (1.0f - std::cos(2.0f * std::numbers::pi_v<float> *
                                                static_cast<float>(i) / static_cast<float>(n_fft)));
        win[i] = w;
        win_pow += static_cast<double>(w) * w;
    }

    const double half_bins = (0.5 * chan_bw_hz) / (fs_hz / static_cast<double>(n_fft));
    const double norm = 1.0 / (static_cast<double>(n_fft) * std::max(1e-12, win_pow));
    const std::size_t step = std::max<std::size_t>(1, n_fft / 2);
    std::vector<ComplexF> fft_in(n_fft), fft_out(n_fft);
    double ch_mw_acc = 0.0;
    std::size_t n_segs = 0, last_off = 0;
    auto run_seg = [&](std::size_t off) -> Result<void> {
        dsp::apply_real_window(iq.subspan(off, n_fft), win, fft_in);
        if (auto fr = fft.forward(fft_in, fft_out); !fr) return std::unexpected(fr.error());
        ch_mw_acc += integrate_gprf_fft_segment_mw(fft_out, half_bins, norm);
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
    return 10.0 * std::log10(std::max(1e-20, (n_segs > 0) ? (ch_mw_acc / static_cast<double>(n_segs)) : 0.0));
}

struct GprfRxOptions {
    bool gated_mode{false};
    std::optional<double> gate_thresh_dbm, chan_bw_hz;
};

[[nodiscard]] Result<GprfRxOptions> parse_gprf_rx_options(const ParameterMap& params) {
    if (auto r = parse_ranged_double(params, "papr_db", 0.0, 40.0, "GPRF papr_db in [0, 40]"); !r) {
        return std::unexpected(r.error());
    }
    if (auto r = parse_ranged_double(params, "min_snr_db", -20.0, 100.0, "GPRF min_snr_db in [-20, 100]"); !r) {
        return std::unexpected(r.error());
    }
    if (auto r = parse_ranged_double(params, "req_evm_db", -100.0, 0.0, "GPRF req_evm_db in [-100, 0]"); !r) {
        return std::unexpected(r.error());
    }
    GprfRxOptions opt;
    if (auto it = params.find("mode"); it != params.end()) {
        const std::string up = to_upper(trim(it->second));
        if (up == "GATED" || up == "BURST") {
            opt.gated_mode = true;
        } else if (!up.empty() && up != "CW" && up != "CONT" && up != "CONTINUOUS" &&
                   up != "AVG" && up != "AVERAGE" && up != "NORMAL") {
            return make_error(ErrorCode::InvalidArgument, "Unknown GPRF demodulator mode: '" + up + "'");
        }
    }
    auto g = parse_opt_double(params, "gate_dbm", "Invalid GPRF gate_dbm");
    if (!g) return std::unexpected(g.error());
    opt.gate_thresh_dbm = *g;
    auto cb = parse_opt_double(params, "chan_bw_hz", "Invalid GPRF chan_bw_hz");
    if (!cb) return std::unexpected(cb.error());
    opt.chan_bw_hz = *cb;
    return opt;
}

struct GprfGateRun {
    std::size_t start{0}, end{0};
    double run_sum_mw{0.0}, total_sum_mw{0.0};
};

[[nodiscard]] GprfGateRun find_longest_gated_run(std::span<const ComplexF> iq, double gate_mw) noexcept {
    // Smooth instantaneous power over a short 16-sample envelope window so continuous multi-tone
    // beat nulls do not shatter an active burst while preserving crisp burst edges.
    constexpr std::size_t kWin = 16;
    std::array<double, kWin> ring{};
    double win_sum_mw = 0.0;
    GprfGateRun best;
    std::size_t cur_start = 0;
    double cur_sum_mw = 0.0;
    bool in_run = false;
    auto close_run = [&](std::size_t end_idx) noexcept {
        if (in_run && (end_idx - cur_start > best.end - best.start)) {
            best.start = cur_start;
            best.end = end_idx;
            best.run_sum_mw = cur_sum_mw;
        }
        in_run = false;
    };
    for (std::size_t idx = 0; idx < iq.size(); ++idx) {
        const double p_mw = static_cast<double>(iq[idx].real()) * iq[idx].real() +
                            static_cast<double>(iq[idx].imag()) * iq[idx].imag();
        best.total_sum_mw += p_mw;
        const std::size_t slot = idx % kWin;
        if (idx >= kWin) win_sum_mw -= ring[slot];
        ring[slot] = p_mw;
        win_sum_mw += p_mw;
        const double env_mw = win_sum_mw / static_cast<double>(std::min(idx + 1, kWin));
        if (p_mw >= gate_mw || env_mw >= gate_mw) {
            if (!in_run) {
                cur_start = idx;
                cur_sum_mw = 0.0;
                in_run = true;
            }
            cur_sum_mw += p_mw;
        } else {
            close_run(idx);
        }
    }
    close_run(iq.size());
    return best;
}

struct GprfGateEval {
    bool pass{true};
    double gated_rms_dbm{-200.0};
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
    const std::size_t off_cnt = iq.size() - best_len;
    if (require_prominence && off_cnt >= 16) {
        const double off_mean_mw =
            std::max(0.0, run.total_sum_mw - run.run_sum_mw) / static_cast<double>(off_cnt);
        if (10.0 * std::log10(std::max(1e-20, on_mean_mw) / std::max(1e-20, off_mean_mw)) < 6.0) {
            ev.pass = false;
            return ev;
        }
    }
    if (best_len >= 64) ev.meas_span = iq.subspan(run.start, best_len);
    return ev;
}

[[nodiscard]] Result<void> validate_gprf_burst_iq(const CalibratedIqBurst& burst) {
    const auto iq = burst.channel_view(0);
    if (iq.size() < 64 || !std::isfinite(burst.meta.sample_rate_hz) ||
        burst.meta.sample_rate_hz <= 0.0) {
        return make_error(ErrorCode::InvalidArgument,
                          "GPRF requires at least 64 samples and finite positive sample rate");
    }
    for (const auto& s : iq) {
        if (!std::isfinite(s.real()) || !std::isfinite(s.imag())) {
            return make_error(ErrorCode::InvalidArgument, "Non-finite IQ samples in GPRF burst");
        }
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

        const auto iq = burst.channel_view(0);
        const auto pstats = dsp::compute_power_stats_mw(iq);
        double rms_dbm = 10.0 * std::log10(std::max(1e-20, pstats.mean_mw));
        const double peak_dbm = 10.0 * std::log10(std::max(1e-20, pstats.peak_mw));
        double papr_db = peak_dbm - rms_dbm;
        if (opt->gated_mode && !opt->gate_thresh_dbm) opt->gate_thresh_dbm = peak_dbm - 20.0;

        bool gate_ok = true;
        std::span<const ComplexF> meas_span = iq;
        std::optional<double> gated_rms_dbm;
        if (opt->gate_thresh_dbm) {
            const auto gate = evaluate_gprf_gated_burst(iq, *opt->gate_thresh_dbm, opt->gated_mode);
            gated_rms_dbm = gate.gated_rms_dbm;
            if (opt->gated_mode) {
                gate_ok = gate.pass;
                rms_dbm = gate.pass ? gate.gated_rms_dbm : -200.0;
                papr_db = gate.pass ? (peak_dbm - rms_dbm) : 0.0;
                if (gate.pass) meas_span = gate.meas_span;
            }
        }
        std::optional<double> chan_pwr_dbm;
        if (opt->chan_bw_hz) {
            auto cp = compute_gprf_channel_power_dbm(
                meas_span, burst.meta.sample_rate_hz, *opt->chan_bw_hz, *fft_);
            if (!cp) return std::unexpected(cp.error());
            chan_pwr_dbm = *cp;
        }
        auto ferr = dsp::estimate_cw_frequency_hz(meas_span, burst.meta.sample_rate_hz, *fft_);
        if (!ferr) return std::unexpected(ferr.error());

        MeasurementResult res;
        res.standard = "GPRF";
        res.pass = gate_ok;
        res.calibration_version = burst.meta.calibration_version;
        res.metrics = {{"POWER_RMS", rms_dbm, "dBm"}, {"POWER_PEAK", peak_dbm, "dBm"},
                       {"PAPR", papr_db, "dB"}, {"FREQ_ERROR", *ferr, "Hz"}};
        if (gated_rms_dbm) res.metrics.push_back({"GATED_POWER_RMS", *gated_rms_dbm, "dBm"});
        if (chan_pwr_dbm) res.metrics.push_back({"CHANNEL_POWER", *chan_pwr_dbm, "dBm"});
        return res;
    }

private:
    std::unique_ptr<dsp::IFftBackend> fft_;
};

struct GprfTxParams {
    double fs_hz{10.0e6}, tone_offset_hz{0.0}, tone2_offset_hz{1.0e6}, spacing_hz{1.0e6};
    double duration_s{0.001};
    std::size_t num_tones{1};
    bool dual_tone{false};
};

[[nodiscard]] Result<void> validate_gprf_tx_nyquist(const GprfTxParams& p) {
    if (p.fs_hz <= 0.0 || p.fs_hz > 1.28e9 || p.duration_s <= 0.0 || p.duration_s > 1.0 ||
        (p.fs_hz * p.duration_s) > 33554432.0) {
        return make_error(ErrorCode::InvalidArgument, "Invalid GPRF waveform parameters");
    }
    if (std::abs(p.tone_offset_hz) >= 0.5 * p.fs_hz) {
        return make_error(ErrorCode::InvalidArgument, "GPRF tone offset_hz exceeds Nyquist (+/-fs/2)");
    }
    if (p.dual_tone || p.num_tones == 2) {
        if (!std::isfinite(p.tone2_offset_hz) || std::abs(p.tone2_offset_hz) >= 0.5 * p.fs_hz) {
            return make_error(ErrorCode::InvalidArgument,
                              "GPRF second tone offset2_hz exceeds Nyquist (+/-fs/2)");
        }
    } else if (p.num_tones > 2) {
        const double half_span_hz = 0.5 * static_cast<double>(p.num_tones - 1) * p.spacing_hz;
        if (std::abs(p.tone_offset_hz) + half_span_hz >= 0.5 * p.fs_hz) {
            return make_error(ErrorCode::InvalidArgument,
                              "GPRF multi-tone span exceeds Nyquist (+/-fs/2)");
        }
    }
    return {};
}

[[nodiscard]] Result<GprfTxParams> parse_gprf_tx_params(const ParameterMap& params) {
    GprfTxParams p;
    if (auto r = assign_opt_double(params, "srate", p.fs_hz, "Invalid GPRF srate"); !r) {
        return std::unexpected(r.error());
    }
    if (auto r = assign_opt_double(params, "offset_hz", p.tone_offset_hz, "Invalid GPRF offset_hz"); !r) {
        return std::unexpected(r.error());
    }
    auto has_off2 = assign_opt_double(params, "offset2_hz", p.tone2_offset_hz, "Invalid GPRF offset2_hz");
    if (!has_off2) return std::unexpected(has_off2.error());
    if (*has_off2) {
        p.dual_tone = true;
        p.num_tones = 2;
    }
    if (auto r = assign_opt_double(params, "duration_s", p.duration_s, "Invalid GPRF duration_s"); !r) {
        return std::unexpected(r.error());
    }
    if (auto r = assign_opt_double(params, "spacing_hz", p.spacing_hz, "Invalid GPRF spacing_hz"); !r) {
        return std::unexpected(r.error());
    } else if (*r && p.spacing_hz <= 0.0) {
        return make_error(ErrorCode::InvalidArgument, "GPRF spacing_hz must be positive");
    }
    if (auto it = params.find("tones"); it != params.end()) {
        auto r = parse_size(it->second);
        if (!r || *r == 0 || *r > 64) {
            return make_error(ErrorCode::InvalidArgument, "GPRF tones must be in 1..64");
        }
        p.num_tones = *r;
        if (p.num_tones == 2) p.dual_tone = true;
    }
    if (auto it = params.find("mode"); it != params.end()) {
        const std::string up = to_upper(trim(it->second));
        if (up == "DUAL" || up == "TWO_TONE" || up == "TWOTONE" ||
            up == "DUAL_TONE" || up == "DUALTONE") {
            p.dual_tone = true;
            p.num_tones = std::max<std::size_t>(2, p.num_tones);
        } else if (up == "MULTI" || up == "MULTI_TONE" || up == "MULTITONE") {
            p.num_tones = std::max<std::size_t>(3, p.num_tones);
        } else if (!up.empty() && up != "CW" && up != "SINGLE" && up != "SINGLE_TONE" &&
                   up != "SINGLETONE" && up != "TONE" && up != "CONT" && up != "CONTINUOUS") {
            return make_error(ErrorCode::InvalidArgument, "Unknown GPRF generator mode: '" + up + "'");
        }
    }
    if ((p.dual_tone || p.num_tones == 2) && !*has_off2) {
        p.tone2_offset_hz = p.tone_offset_hz + p.spacing_hz;
    }
    if (auto v = validate_gprf_tx_nyquist(p); !v) return std::unexpected(v.error());
    return p;
}

void accumulate_tone_phasor(std::span<ComplexF> out, double freq_hz, double fs_hz,
                            double init_phase_rad) noexcept {
    const double omega_rad = 2.0 * std::numbers::pi * freq_hz / fs_hz;
    const std::complex<double> step(std::cos(omega_rad), std::sin(omega_rad));
    std::complex<double> phasor{std::cos(init_phase_rad), std::sin(init_phase_rad)};
    for (std::size_t i = 0; i < out.size(); ++i) {
        if ((i & 255u) == 0u) {
            const double ph_rad = init_phase_rad + omega_rad * static_cast<double>(i);
            phasor = {std::cos(ph_rad), std::sin(ph_rad)};
        }
        out[i] += ComplexF(static_cast<float>(phasor.real()), static_cast<float>(phasor.imag()));
        phasor *= step;
    }
}

void normalize_gprf_unit_rms(IdealBasebandWaveform& wf) noexcept {
    const auto st = dsp::compute_power_stats_mw(wf.samples);
    if (st.mean_mw > 1e-12) {
        const auto inv_rms = static_cast<float>(1.0 / std::sqrt(st.mean_mw));
        for (auto& s : wf.samples) s *= inv_rms;
        wf.papr_db = 10.0 * std::log10(std::max(1.0, st.peak_mw / st.mean_mw));
    }
}

class GprfWaveformGenerator final : public IWaveformGenerator {
public:
    Result<IdealBasebandWaveform> generate(const ParameterMap& params) override {
        auto p = parse_gprf_tx_params(params);
        if (!p) return std::unexpected(p.error());
        const auto n =
            static_cast<std::size_t>(std::max<double>(64.0, std::round(p->fs_hz * p->duration_s)));

        IdealBasebandWaveform wf;
        wf.standard_name = "GPRF";
        wf.sample_rate_hz = p->fs_hz;
        wf.num_channels = 1;
        wf.packet_samples = n;
        if (p->num_tones <= 1 && !p->dual_tone) {
            wf.description = "CW single-tone waveform";
            wf.samples.assign(n, ComplexF{1.0f, 0.0f});
            dsp::frequency_shift_inplace(wf.samples,
                                         2.0 * std::numbers::pi * p->tone_offset_hz / p->fs_hz);
            return wf;
        }
        wf.samples.assign(n, ComplexF{0.0f, 0.0f});
        if (p->num_tones <= 2) {
            wf.description = "CW dual-tone waveform";
            wf.occupied_bw_hz = std::abs(p->tone2_offset_hz - p->tone_offset_hz);
            accumulate_tone_phasor(wf.samples, p->tone_offset_hz, p->fs_hz, 0.0);
            accumulate_tone_phasor(wf.samples, p->tone2_offset_hz, p->fs_hz, 0.0);
        } else {
            wf.description = "CW multi-tone (" + std::to_string(p->num_tones) + ") waveform";
            wf.occupied_bw_hz = static_cast<double>(p->num_tones - 1) * p->spacing_hz;
            const double center_idx = 0.5 * static_cast<double>(p->num_tones - 1);
            for (std::size_t t = 0; t < p->num_tones; ++t) {
                const double f_hz =
                    p->tone_offset_hz + (static_cast<double>(t) - center_idx) * p->spacing_hz;
                // Newman crest-reducing phases.
                const double phi0_rad = (std::numbers::pi * static_cast<double>(t * t)) /
                                        static_cast<double>(p->num_tones);
                accumulate_tone_phasor(wf.samples, f_hz, p->fs_hz, phi0_rad);
            }
        }
        normalize_gprf_unit_rms(wf);
        return wf;
    }
};

} // namespace

std::unique_ptr<IDemodulator> GprfModule::create_demodulator() const {
    return std::make_unique<GprfDemodulator>();
}

std::unique_ptr<IWaveformGenerator> GprfModule::create_waveform_generator() const {
    return std::make_unique<GprfWaveformGenerator>();
}

SignalCharacteristics GprfModule::signal_characteristics(const VsaConfig& vsa,
                                                         const ParameterMap& params) const {
    SignalCharacteristics sc;
    sc.papr_db = 0.0;
    sc.occupied_bw_hz = std::min(vsa.bandwidth_hz > 0.0 ? vsa.bandwidth_hz : 1.0e6, 1.0e6);
    sc.min_required_snr_db = 10.0;
    sc.required_evm_floor_db = -15.0;
    if (auto v = parse_ranged_double(params, "papr_db", 0.0, 40.0, ""); v && *v) sc.papr_db = **v;
    if (auto v = parse_ranged_double(params, "min_snr_db", -20.0, 100.0, ""); v && *v) {
        sc.min_required_snr_db = **v;
    }
    if (auto v = parse_ranged_double(params, "req_evm_db", -100.0, 0.0, ""); v && *v) {
        sc.required_evm_floor_db = **v;
    }
    return sc;
}

std::shared_ptr<IStandardModule> create_gprf_module() {
    return std::make_shared<GprfModule>();
}

} // namespace astrolabe::standards
