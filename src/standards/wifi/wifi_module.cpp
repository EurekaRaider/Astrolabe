#include <astrolabe/core/string_utils.hpp>
#include <astrolabe/dsp/fft.hpp>
#include <astrolabe/standards/wifi/wifi_module.hpp>

#include "wifi_11b.hpp"
#include "wifi_ofdm.hpp"

#include <algorithm>
#include <bit>
#include <cmath>

namespace astrolabe::standards {

namespace {

class WifiDemodulator final : public IDemodulator {
public:
    WifiDemodulator() : fft_(dsp::create_default_fft_backend()) {}

    Result<MeasurementResult> analyze(const CalibratedIqBurst& burst,
                                      const ParameterMap& params) override {
        wifi::WifiStandard std = wifi::WifiStandard::Auto;
        if (auto it = params.find("mode"); it != params.end()) {
            auto r = wifi::parse_wifi_standard(it->second);
            if (!r) return std::unexpected(r.error());
            std = *r;
        } else if (auto it2 = params.find("std"); it2 != params.end()) {
            auto r = wifi::parse_wifi_standard(it2->second);
            if (!r) return std::unexpected(r.error());
            std = *r;
        }

        if (std == wifi::WifiStandard::Dot11b) {
            return wifi::demodulate_11b_burst(burst, params, *fft_);
        }
        if (std == wifi::WifiStandard::Auto) {
            const double fs = burst.meta.sample_rate_hz;
            if (!std::isfinite(fs) || fs <= 0.0 || fs > 1.28e9) {
                return make_error(ErrorCode::InvalidArgument,
                                  "Wi-Fi demod requires finite positive sample rate <= 1.28 GSps");
            }
            const bool is_11m_grid = (fs >= 22.0e6 && std::abs(std::remainder(fs, 11.0e6)) <= 10.0);
            const auto n_fft_cand = static_cast<std::size_t>(std::round(fs / 312.5e3));
            const bool is_ofdm_grid =
                (fs >= 20.0e6 && n_fft_cand >= 64 && std::has_single_bit(n_fft_cand) &&
                 std::abs(fs - static_cast<double>(n_fft_cand) * 312.5e3) <= 1e3);
            if (is_11m_grid && !is_ofdm_grid) {
                return wifi::demodulate_11b_burst(burst, params, *fft_);
            }
            auto ofdm_res = wifi::demodulate_ofdm_burst(burst, params, *fft_);
            if (!ofdm_res && is_11m_grid) {
                return wifi::demodulate_11b_burst(burst, params, *fft_);
            }
            return ofdm_res;
        }
        return wifi::demodulate_ofdm_burst(burst, params, *fft_);
    }

private:
    std::unique_ptr<dsp::IFftBackend> fft_;
};

class WifiWaveformGenerator final : public IWaveformGenerator {
public:
    WifiWaveformGenerator() : fft_(dsp::create_default_fft_backend()) {}

    Result<IdealBasebandWaveform> generate(const ParameterMap& params) override {
        wifi::WifiStandard std = wifi::WifiStandard::Dot11ac;
        if (auto it = params.find("std"); it != params.end()) {
            auto r = wifi::parse_wifi_standard(it->second);
            if (!r) return std::unexpected(r.error());
            std = *r;
        } else if (auto it2 = params.find("mode"); it2 != params.end()) {
            auto r = wifi::parse_wifi_standard(it2->second);
            if (!r) return std::unexpected(r.error());
            std = *r;
        }

        if (std == wifi::WifiStandard::Dot11b) {
            return wifi::generate_11b_waveform(params);
        }
        return wifi::generate_ofdm_waveform(params, *fft_);
    }

private:
    std::unique_ptr<dsp::IFftBackend> fft_;
};

} // namespace

std::unique_ptr<IDemodulator> WifiModule::create_demodulator() const {
    return std::make_unique<WifiDemodulator>();
}

std::unique_ptr<IWaveformGenerator> WifiModule::create_waveform_generator() const {
    return std::make_unique<WifiWaveformGenerator>();
}

SignalCharacteristics WifiModule::signal_characteristics(const VsaConfig& vsa,
                                                         const ParameterMap& params) const {
    wifi::WifiStandard std = wifi::WifiStandard::Auto;
    if (auto it = params.find("mode"); it != params.end()) {
        if (auto r = wifi::parse_wifi_standard(it->second)) std = *r;
    } else if (auto it2 = params.find("std"); it2 != params.end()) {
        if (auto r = wifi::parse_wifi_standard(it2->second)) std = *r;
    }

    SignalCharacteristics sc;
    if (std == wifi::WifiStandard::Dot11b) {
        sc.papr_db = 4.5;
        sc.occupied_bw_hz = 22.0e6;
        sc.min_required_snr_db = 14.0;
        sc.required_evm_floor_db = -22.0;
        return sc;
    }

    sc.papr_db = 10.5;
    sc.occupied_bw_hz =
        (std::isfinite(vsa.bandwidth_hz) && vsa.bandwidth_hz > 0.0) ? vsa.bandwidth_hz : 20e6;
    sc.min_required_snr_db = 20.0;
    sc.required_evm_floor_db = -30.0;
    if (auto it = params.find("mcs"); it != params.end()) {
        if (auto m_res = parse_int(it->second)) {
            const int m = (std == wifi::WifiStandard::Dot11n) ? (*m_res % 8) : *m_res;
            if (m >= 12) {
                sc.min_required_snr_db = 43.0;
                sc.required_evm_floor_db = -44.0;
            } else if (m >= 10) {
                sc.min_required_snr_db = 38.0;
                sc.required_evm_floor_db = -40.0;
            } else if (m >= 8) {
                sc.min_required_snr_db = 32.0;
                sc.required_evm_floor_db = -36.0;
            } else if (m >= 5) {
                sc.min_required_snr_db = 25.0;
                sc.required_evm_floor_db = -32.0;
            }
        }
    }
    std::size_t nss = 1;
    if (auto it = params.find("nss"); it != params.end()) {
        if (auto n = parse_size(it->second); n && *n >= 1 && *n <= 4) {
            nss = *n;
        }
    } else if (std == wifi::WifiStandard::Dot11n && params.contains("mcs")) {
        if (auto m = parse_int(params.at("mcs")); m && *m >= 0 && *m <= 31) {
            nss = static_cast<std::size_t>(*m / 8 + 1);
        }
    }
    if (nss > 1) {
        sc.papr_db = std::min(12.0, sc.papr_db + 0.5 * static_cast<double>(nss - 1));
    }
    return sc;
}

Result<MeasurementResult> WifiModule::evaluate_stitched_mask(
    const SpectrumTrace& trace,
    double center_freq_hz,
    const ParameterMap& params) const {
    wifi::WifiStandard std = wifi::WifiStandard::Dot11ac;
    if (auto it = params.find("mode"); it != params.end()) {
        auto r = wifi::parse_wifi_standard(it->second);
        if (!r) return std::unexpected(r.error());
        if (*r != wifi::WifiStandard::Auto) std = *r;
    } else if (auto it2 = params.find("std"); it2 != params.end()) {
        auto r = wifi::parse_wifi_standard(it2->second);
        if (!r) return std::unexpected(r.error());
        if (*r != wifi::WifiStandard::Auto) std = *r;
    }
    int bw_mhz = 80;
    if (auto it = params.find("bw"); it != params.end()) {
        auto b = parse_int(it->second);
        if (!b) return std::unexpected(b.error());
        bw_mhz = *b;
    }
    auto bw_res = wifi::parse_wifi_bandwidth(bw_mhz);
    if (!bw_res) return std::unexpected(bw_res.error());

    const auto eval = wifi::evaluate_wifi_spectral_mask(trace, center_freq_hz, std, *bw_res);
    MeasurementResult res;
    res.standard = "WIFI_" + wifi::wifi_standard_to_string(std) + "_MASK";
    res.pass = eval.pass;
    res.spectrum = trace;
    res.spectrum.mask_segments =
        wifi::build_wifi_spectral_mask_overlay(center_freq_hz, eval.reference_peak_dbm, std, *bw_res);
    res.metrics = {
        MetricEntry{"MASK_PASS", eval.pass ? 1.0 : 0.0, ""},
        MetricEntry{"MASK_MARGIN", eval.worst_margin_db, "dB"},
        MetricEntry{"MASK_WORST_OFFSET", eval.worst_offset_hz, "Hz"},
        MetricEntry{"MASK_REF_PEAK", eval.reference_peak_dbm, "dBm"},
        MetricEntry{"STITCHED_SEGMENTS", static_cast<double>(trace.stitched_segments), ""},
    };
    return res;
}

std::shared_ptr<IStandardModule> create_wifi_module() {
    return std::make_shared<WifiModule>();
}

} // namespace astrolabe::standards
