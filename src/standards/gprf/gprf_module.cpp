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

class GprfDemodulator final : public IDemodulator {
public:
    GprfDemodulator() : fft_(dsp::create_default_fft_backend()) {}

    Result<MeasurementResult> analyze(const CalibratedIqBurst& burst,
                                      const ParameterMap& /*params*/) override {
        const auto iq = burst.channel_view(0);
        if (iq.size() < 64 || burst.meta.sample_rate_hz <= 0.0) {
            return make_error(ErrorCode::InvalidArgument,
                              "GPRF requires at least 64 samples and positive sample rate");
        }

        // 1. Vectorized RMS / Peak Power directly from sqrt(mW) calibrated baseband IQ
        const auto pstats = dsp::compute_power_stats_mw(iq);
        const double rms_dbm = 10.0 * std::log10(std::max(1e-20, pstats.mean_mw));
        const double peak_dbm = 10.0 * std::log10(std::max(1e-20, pstats.peak_mw));
        const double papr_db = peak_dbm - rms_dbm;

        // 2. Two-stage Sub-Hz CW Frequency Error Estimator
        //    Stage A: Hann-windowed FFT peak + log-parabolic interpolation (coarse)
        const std::size_t n_fft =
            std::clamp<std::size_t>(std::bit_floor(iq.size()), 64, 16384);
        std::vector<float> win(n_fft);
        for (std::size_t i = 0; i < n_fft; ++i) {
            win[i] = 0.5f *
                     (1.0f - std::cos(2.0f * std::numbers::pi_v<float> * static_cast<float>(i) /
                                      static_cast<float>(n_fft)));
        }

        std::vector<ComplexF> fft_in(n_fft);
        std::vector<ComplexF> fft_out(n_fft);
        dsp::apply_real_window(iq.subspan(0, n_fft), win, fft_in);
        if (auto r = fft_->forward(fft_in, fft_out); !r) {
            return std::unexpected(r.error());
        }

        std::size_t peak_bin = 0;
        double peak_mag2 = -1.0;
        for (std::size_t k = 0; k < n_fft; ++k) {
            const double re = fft_out[k].real();
            const double im = fft_out[k].imag();
            const double m2 = re * re + im * im;
            if (m2 > peak_mag2) {
                peak_mag2 = m2;
                peak_bin = k;
            }
        }

        const std::size_t prev_bin = (peak_bin + n_fft - 1) % n_fft;
        const std::size_t next_bin = (peak_bin + 1) % n_fft;
        const auto log_mag = [&](std::size_t k) {
            const double re = fft_out[k].real();
            const double im = fft_out[k].imag();
            return 0.5 * std::log(std::max(1e-30, re * re + im * im));
        };
        const double lm1 = log_mag(prev_bin);
        const double l0 = log_mag(peak_bin);
        const double lp1 = log_mag(next_bin);
        const double denom = (lm1 - 2.0 * l0 + lp1);
        double delta = 0.0;
        if (std::abs(denom) > 1e-12) {
            delta = std::clamp(0.5 * (lm1 - lp1) / denom, -0.5, 0.5);
        }

        const double signed_bin =
            (peak_bin < n_fft / 2) ? static_cast<double>(peak_bin)
                                   : static_cast<double>(peak_bin) - static_cast<double>(n_fft);
        const double fs = burst.meta.sample_rate_hz;
        const double coarse_freq_hz = (signed_bin + delta) * (fs / static_cast<double>(n_fft));

        //    Stage B: Complex mix-down by -coarse_freq_hz + coherent block integration
        //             + unwrapped phase linear least-squares slope (CRLB-optimal sub-Hz refinement)
        const std::size_t num_blocks = std::clamp<std::size_t>(iq.size() / 32, 8, 64);
        const std::size_t block_len = iq.size() / num_blocks;

        double fine_freq_hz = 0.0;
        if (block_len >= 4 && num_blocks >= 4) {
            const double dphi_coarse = -2.0 * std::numbers::pi * coarse_freq_hz / fs;
            std::vector<double> phases;
            phases.reserve(num_blocks);

            for (std::size_t b = 0; b < num_blocks; ++b) {
                double sum_re = 0.0;
                double sum_im = 0.0;
                const std::size_t base = b * block_len;
                for (std::size_t j = 0; j < block_len; ++j) {
                    const std::size_t idx = base + j;
                    const double ph = dphi_coarse * static_cast<double>(idx);
                    const double c = std::cos(ph);
                    const double s = std::sin(ph);
                    const double x_re = iq[idx].real();
                    const double x_im = iq[idx].imag();
                    sum_re += x_re * c - x_im * s;
                    sum_im += x_re * s + x_im * c;
                }
                double angle = std::atan2(sum_im, sum_re);
                if (!phases.empty()) {
                    double diff = angle - phases.back();
                    while (diff > std::numbers::pi) diff -= 2.0 * std::numbers::pi;
                    while (diff < -std::numbers::pi) diff += 2.0 * std::numbers::pi;
                    angle = phases.back() + diff;
                }
                phases.push_back(angle);
            }

            // Linear least squares slope across blocks
            const double m_mean = 0.5 * static_cast<double>(num_blocks - 1);
            double num = 0.0;
            double den = 0.0;
            for (std::size_t m = 0; m < num_blocks; ++m) {
                const double dm = static_cast<double>(m) - m_mean;
                num += dm * phases[m];
                den += dm * dm;
            }
            if (den > 1e-12) {
                const double slope_rad_per_block = num / den;
                const double block_duration_s = static_cast<double>(block_len) / fs;
                fine_freq_hz = slope_rad_per_block / (2.0 * std::numbers::pi * block_duration_s);
            }
        }

        const double total_freq_err_hz = coarse_freq_hz + fine_freq_hz;

        MeasurementResult res;
        res.standard = "GPRF";
        res.pass = true;
        res.calibration_version = burst.meta.calibration_version;
        res.metrics = {
            MetricEntry{"POWER_RMS", rms_dbm, "dBm"},
            MetricEntry{"POWER_PEAK", peak_dbm, "dBm"},
            MetricEntry{"PAPR", papr_db, "dB"},
            MetricEntry{"FREQ_ERROR", total_freq_err_hz, "Hz"},
        };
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
        if (auto it = params.find("srate"); it != params.end()) {
            fs = std::stod(it->second);
        }
        if (auto it = params.find("offset_hz"); it != params.end()) {
            tone_offset_hz = std::stod(it->second);
        }
        if (auto it = params.find("duration_s"); it != params.end()) {
            duration_s = std::stod(it->second);
        }
        if (fs <= 0.0 || duration_s <= 0.0) {
            return make_error(ErrorCode::InvalidArgument, "Invalid GPRF waveform parameters");
        }

        const auto n = static_cast<std::size_t>(std::max<double>(64.0, std::round(fs * duration_s)));
        IdealBasebandWaveform wf;
        wf.standard_name = "GPRF";
        wf.description = "CW single-tone waveform";
        wf.sample_rate_hz = fs;
        wf.occupied_bw_hz = 0.0;
        wf.papr_db = 0.0;
        wf.num_channels = 1;
        wf.packet_samples = n;
        wf.idle_samples = 0;
        wf.samples.resize(n);

        // Unit-RMS complex exponential (|x[n]| == 1.0 -> mean(|x|^2) == 1.0)
        const double omega = 2.0 * std::numbers::pi * tone_offset_hz / fs;
        for (std::size_t i = 0; i < n; ++i) {
            const double ph = omega * static_cast<double>(i);
            wf.samples[i] = ComplexF(static_cast<float>(std::cos(ph)),
                                     static_cast<float>(std::sin(ph)));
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
    sc.papr_db = 0.0; // Pure CW tone has 0 dB PAPR
    sc.occupied_bw_hz = std::min(vsa.bandwidth_hz > 0.0 ? vsa.bandwidth_hz : 1e6, 1e6);
    sc.min_required_snr_db = 10.0;
    sc.required_evm_floor_db = -15.0;
    if (auto it = params.find("papr_db"); it != params.end()) {
        sc.papr_db = std::stod(it->second);
    }
    if (auto it = params.find("min_snr_db"); it != params.end()) {
        sc.min_required_snr_db = std::stod(it->second);
    }
    if (auto it = params.find("req_evm_db"); it != params.end()) {
        sc.required_evm_floor_db = std::stod(it->second);
    }
    return sc;
}

std::shared_ptr<IStandardModule> create_gprf_module() {
    return std::make_shared<GprfModule>();
}

} // namespace astrolabe::standards
