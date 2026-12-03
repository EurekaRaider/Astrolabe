#include <astrolabe/core/string_utils.hpp>
#include <astrolabe/dsp/fft.hpp>
#include <astrolabe/dsp/simd_ops.hpp>
#include <astrolabe/standards/gprf/gprf_module.hpp>

#include <algorithm>
#include <bit>
#include <cmath>
#include <numbers>
#include <vector>

namespace astrolabe::standards {

namespace {

Result<double> compute_gprf_channel_power_dbm(std::span<const ComplexF> iq,
                                              double fs,
                                              double chan_bw,
                                              dsp::IFftBackend& fft) {
    if (!std::isfinite(chan_bw) || chan_bw <= 0.0 || chan_bw > fs) {
        return make_error(ErrorCode::InvalidArgument,
                          "GPRF chan_bw_hz must be in (0, sample_rate_hz]");
    }
    const std::size_t n_fft = std::clamp<std::size_t>(std::bit_floor(iq.size()), 64, 16384);
    std::vector<float> win(n_fft);
    double win_pow = 0.0;
    for (std::size_t i = 0; i < n_fft; ++i) {
        const float w = 0.5f * (1.0f - std::cos(2.0f * std::numbers::pi_v<float> *
                                                static_cast<float>(i) /
                                                static_cast<float>(n_fft)));
        win[i] = w;
        win_pow += static_cast<double>(w) * w;
    }

    const double half_bw = 0.5 * chan_bw;
    const double df = fs / static_cast<double>(n_fft);
    const double norm = 1.0 / (static_cast<double>(n_fft) * std::max(1e-12, win_pow));
    const std::size_t step = std::max<std::size_t>(1, n_fft / 2);

    std::vector<ComplexF> fft_in(n_fft);
    std::vector<ComplexF> fft_out(n_fft);
    double ch_mw_acc = 0.0;
    std::size_t n_segs = 0;

    auto eval_seg = [&](std::size_t off) -> Result<void> {
        dsp::apply_real_window(iq.subspan(off, n_fft), win, fft_in);
        if (auto fr = fft.forward(fft_in, fft_out); !fr) {
            return std::unexpected(fr.error());
        }
        double seg_mw = 0.0;
        for (std::size_t k = 0; k < n_fft; ++k) {
            const double signed_k =
                (k < n_fft / 2) ? static_cast<double>(k)
                                : static_cast<double>(k) - static_cast<double>(n_fft);
            if (std::abs(signed_k * df) <= half_bw) {
                const double re = fft_out[k].real();
                const double im = fft_out[k].imag();
                seg_mw += (re * re + im * im) * norm;
            }
        }
        ch_mw_acc += seg_mw;
        ++n_segs;
        return {};
    };

    std::size_t last_off = 0;
    for (std::size_t off = 0; off + n_fft <= iq.size(); off += step) {
        if (auto r = eval_seg(off); !r) return std::unexpected(r.error());
        last_off = off;
    }
    if (iq.size() > n_fft && last_off + n_fft < iq.size()) {
        if (auto r = eval_seg(iq.size() - n_fft); !r) return std::unexpected(r.error());
    }
    const double mean_ch_mw = (n_segs > 0) ? (ch_mw_acc / static_cast<double>(n_segs)) : 0.0;
    return 10.0 * std::log10(std::max(1e-20, mean_ch_mw));
}

class GprfDemodulator final : public IDemodulator {
public:
    GprfDemodulator() : fft_(dsp::create_default_fft_backend()) {}

    Result<MeasurementResult> analyze(const CalibratedIqBurst& burst,
                                      const ParameterMap& params) override {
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

        const auto pstats = dsp::compute_power_stats_mw(iq);
        double rms_dbm = 10.0 * std::log10(std::max(1e-20, pstats.mean_mw));
        const double peak_dbm = 10.0 * std::log10(std::max(1e-20, pstats.peak_mw));
        double papr_db = peak_dbm - rms_dbm;

        bool gated_mode = false;
        std::optional<double> gate_thresh_dbm;
        if (auto it = params.find("mode"); it != params.end()) {
            const std::string up = to_upper(trim(it->second));
            if (up == "GATED" || up == "BURST") {
                gated_mode = true;
            }
        }
        if (auto it = params.find("gate_dbm"); it != params.end()) {
            auto r = parse_double(it->second);
            if (!r || !std::isfinite(*r)) {
                return make_error(ErrorCode::InvalidArgument, "Invalid GPRF gate_dbm");
            }
            gate_thresh_dbm = *r;
        }
        if (gated_mode && !gate_thresh_dbm) {
            gate_thresh_dbm = peak_dbm - 20.0;
        }

        bool gate_ok = true;
        std::span<const ComplexF> meas_span = iq;
        std::optional<double> gated_rms_dbm;
        if (gate_thresh_dbm) {
            const double gate_mw = std::pow(10.0, *gate_thresh_dbm / 10.0);
            double g_sum_mw = 0.0;
            std::size_t g_cnt = 0;
            std::size_t g_first = iq.size();
            std::size_t g_last = 0;
            for (std::size_t idx = 0; idx < iq.size(); ++idx) {
                const auto& s = iq[idx];
                const double p = static_cast<double>(s.real()) * s.real() +
                                 static_cast<double>(s.imag()) * s.imag();
                if (p >= gate_mw) {
                    g_sum_mw += p;
                    ++g_cnt;
                    g_first = std::min(g_first, idx);
                    g_last = idx;
                }
            }
            const double g_mean_mw = (g_cnt > 0) ? (g_sum_mw / static_cast<double>(g_cnt)) : 0.0;
            gated_rms_dbm = 10.0 * std::log10(std::max(1e-20, g_mean_mw));
            if (gated_mode) {
                if (g_cnt == 0) {
                    gate_ok = false;
                    rms_dbm = -200.0;
                    papr_db = 0.0;
                } else {
                    rms_dbm = *gated_rms_dbm;
                    papr_db = peak_dbm - rms_dbm;
                    if (g_last + 1 >= g_first + 64) {
                        meas_span = iq.subspan(g_first, g_last - g_first + 1);
                    }
                }
            }
        }

        std::optional<double> channel_power_dbm;
        if (auto it = params.find("chan_bw_hz"); it != params.end()) {
            auto r = parse_double(it->second);
            if (!r) return std::unexpected(r.error());
            auto cp = compute_gprf_channel_power_dbm(
                meas_span, burst.meta.sample_rate_hz, *r, *fft_);
            if (!cp) return std::unexpected(cp.error());
            channel_power_dbm = *cp;
        }

        auto ferr_res = dsp::estimate_cw_frequency_hz(meas_span, burst.meta.sample_rate_hz, *fft_);
        if (!ferr_res) {
            return std::unexpected(ferr_res.error());
        }
        const double total_freq_err_hz = *ferr_res;

        MeasurementResult res;
        res.standard = "GPRF";
        res.pass = gate_ok;
        res.calibration_version = burst.meta.calibration_version;
        res.metrics = {
            MetricEntry{"POWER_RMS", rms_dbm, "dBm"},
            MetricEntry{"POWER_PEAK", peak_dbm, "dBm"},
            MetricEntry{"PAPR", papr_db, "dB"},
            MetricEntry{"FREQ_ERROR", total_freq_err_hz, "Hz"},
        };
        if (gated_rms_dbm) {
            res.metrics.push_back(MetricEntry{"GATED_POWER_RMS", *gated_rms_dbm, "dBm"});
        }
        if (channel_power_dbm) {
            res.metrics.push_back(MetricEntry{"CHANNEL_POWER", *channel_power_dbm, "dBm"});
        }
        return res;
    }

private:
    std::unique_ptr<dsp::IFftBackend> fft_;
};

class GprfWaveformGenerator final : public IWaveformGenerator {
public:
    Result<IdealBasebandWaveform> generate(const ParameterMap& params) override {
        double fs = 10e6;
        double tone_offset_hz = 0.0;
        double duration_s = 0.001;
        bool dual_tone = false;
        double tone2_offset_hz = 1.0e6;
        std::size_t num_tones = 1;
        double spacing_hz = 1.0e6;
        if (auto it = params.find("srate"); it != params.end()) {
            auto r = parse_double(it->second);
            if (!r) return std::unexpected(r.error());
            fs = *r;
        }
        if (auto it = params.find("offset_hz"); it != params.end()) {
            auto r = parse_double(it->second);
            if (!r) return std::unexpected(r.error());
            tone_offset_hz = *r;
        }
        if (auto it = params.find("offset2_hz"); it != params.end()) {
            auto r = parse_double(it->second);
            if (!r) return std::unexpected(r.error());
            tone2_offset_hz = *r;
            dual_tone = true;
            num_tones = 2;
        }
        if (auto it = params.find("spacing_hz"); it != params.end()) {
            auto r = parse_double(it->second);
            if (!r || *r <= 0.0) {
                return make_error(ErrorCode::InvalidArgument, "GPRF spacing_hz must be positive");
            }
            spacing_hz = *r;
        }
        if (auto it = params.find("tones"); it != params.end()) {
            auto r = parse_size(it->second);
            if (!r || *r == 0 || *r > 64) {
                return make_error(ErrorCode::InvalidArgument, "GPRF tones must be in 1..64");
            }
            num_tones = *r;
            if (num_tones == 2 && !params.contains("offset2_hz")) {
                dual_tone = true;
                tone2_offset_hz = tone_offset_hz + spacing_hz;
            }
        }
        if (auto it = params.find("mode"); it != params.end()) {
            const auto up = to_upper(it->second);
            if (up == "DUAL" || up == "TWO_TONE" || up == "TWOTONE") {
                dual_tone = true;
                num_tones = std::max<std::size_t>(2, num_tones);
            }
        }
        if (auto it = params.find("duration_s"); it != params.end()) {
            auto r = parse_double(it->second);
            if (!r) return std::unexpected(r.error());
            duration_s = *r;
        }
        if (!std::isfinite(fs) || !std::isfinite(duration_s) || !std::isfinite(tone_offset_hz) ||
            !std::isfinite(spacing_hz) || fs <= 0.0 || fs > 1.28e9 ||
            duration_s <= 0.0 || duration_s > 1.0 || (fs * duration_s) > 33554432.0) {
            return make_error(ErrorCode::InvalidArgument, "Invalid GPRF waveform parameters");
        }
        if (std::abs(tone_offset_hz) >= 0.5 * fs) {
            return make_error(ErrorCode::InvalidArgument,
                              "GPRF tone offset_hz exceeds Nyquist (+/-fs/2)");
        }
        if ((dual_tone || num_tones == 2) &&
            (!std::isfinite(tone2_offset_hz) || std::abs(tone2_offset_hz) >= 0.5 * fs)) {
            return make_error(ErrorCode::InvalidArgument,
                              "GPRF second tone offset2_hz exceeds Nyquist (+/-fs/2)");
        }
        if (num_tones > 2) {
            const double half_span = 0.5 * static_cast<double>(num_tones - 1) * spacing_hz;
            if (std::abs(tone_offset_hz) + half_span >= 0.5 * fs) {
                return make_error(ErrorCode::InvalidArgument,
                                  "GPRF multi-tone span exceeds Nyquist (+/-fs/2)");
            }
        }

        const auto n = static_cast<std::size_t>(std::max<double>(64.0, std::round(fs * duration_s)));
        IdealBasebandWaveform wf;
        wf.standard_name = "GPRF";
        wf.sample_rate_hz = fs;
        wf.num_channels = 1;
        wf.packet_samples = n;
        wf.idle_samples = 0;

        if (num_tones <= 1 && !dual_tone) {
            wf.description = "CW single-tone waveform";
            wf.occupied_bw_hz = 0.0;
            wf.papr_db = 0.0;
            wf.samples.assign(n, ComplexF{1.0f, 0.0f});
            const double omega = 2.0 * std::numbers::pi * tone_offset_hz / fs;
            dsp::frequency_shift_inplace(wf.samples, omega);
        } else if (num_tones <= 2) {
            wf.description = "CW dual-tone waveform";
            wf.occupied_bw_hz = std::abs(tone2_offset_hz - tone_offset_hz);
            wf.samples.resize(n);
            const double w1 = 2.0 * std::numbers::pi * tone_offset_hz / fs;
            const double w2 = 2.0 * std::numbers::pi * tone2_offset_hz / fs;
            for (std::size_t i = 0; i < n; ++i) {
                const double p1 = w1 * static_cast<double>(i);
                const double p2 = w2 * static_cast<double>(i);
                wf.samples[i] = ComplexF(static_cast<float>(std::cos(p1) + std::cos(p2)),
                                         static_cast<float>(std::sin(p1) + std::sin(p2)));
            }
            // Enforce Sacred Baseband TX Contract (exact unit-RMS even if tones coincide).
            const auto st = dsp::compute_power_stats_mw(wf.samples);
            if (st.mean_mw > 1e-12) {
                const auto inv_rms = static_cast<float>(1.0 / std::sqrt(st.mean_mw));
                for (auto& s : wf.samples) s *= inv_rms;
                wf.papr_db = 10.0 * std::log10(std::max(1.0, st.peak_mw / st.mean_mw));
            }
        } else {
            wf.description = "CW multi-tone (" + std::to_string(num_tones) + ") waveform";
            wf.occupied_bw_hz = static_cast<double>(num_tones - 1) * spacing_hz;
            wf.samples.assign(n, ComplexF{0.0f, 0.0f});
            const double center_idx = 0.5 * static_cast<double>(num_tones - 1);
            for (std::size_t t = 0; t < num_tones; ++t) {
                const double f_t =
                    tone_offset_hz + (static_cast<double>(t) - center_idx) * spacing_hz;
                const double w_t = 2.0 * std::numbers::pi * f_t / fs;
                const double phi0 = (std::numbers::pi * static_cast<double>(t * t)) /
                                    static_cast<double>(num_tones); // Newman crest-reducing phases
                for (std::size_t i = 0; i < n; ++i) {
                    const double ph = phi0 + w_t * static_cast<double>(i);
                    wf.samples[i] += ComplexF(static_cast<float>(std::cos(ph)),
                                              static_cast<float>(std::sin(ph)));
                }
            }
            const auto st = dsp::compute_power_stats_mw(wf.samples);
            if (st.mean_mw > 1e-12) {
                const auto inv_rms = static_cast<float>(1.0 / std::sqrt(st.mean_mw));
                for (auto& s : wf.samples) s *= inv_rms;
                wf.papr_db = 10.0 * std::log10(std::max(1.0, st.peak_mw / st.mean_mw));
            }
        }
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
    sc.occupied_bw_hz = std::min(vsa.bandwidth_hz > 0.0 ? vsa.bandwidth_hz : 1e6, 1e6);
    sc.min_required_snr_db = 10.0;
    sc.required_evm_floor_db = -15.0;
    if (auto it = params.find("papr_db"); it != params.end()) {
        if (auto v = parse_double(it->second)) sc.papr_db = *v;
    }
    if (auto it = params.find("min_snr_db"); it != params.end()) {
        if (auto v = parse_double(it->second)) sc.min_required_snr_db = *v;
    }
    if (auto it = params.find("req_evm_db"); it != params.end()) {
        if (auto v = parse_double(it->second)) sc.required_evm_floor_db = *v;
    }
    return sc;
}

std::shared_ptr<IStandardModule> create_gprf_module() {
    return std::make_shared<GprfModule>();
}

} // namespace astrolabe::standards
