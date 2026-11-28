#include <astrolabe/dsp/fft.hpp>
#include <astrolabe/standards/wifi/wifi_module.hpp>

#include "wifi_11b.hpp"
#include "wifi_ofdm.hpp"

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

    // OFDM signal characteristics (PAPR ~ 10-12 dB, BW 20..320 MHz, up to 4096-QAM)
    sc.papr_db = 10.5;
    sc.occupied_bw_hz = vsa.bandwidth_hz > 0.0 ? vsa.bandwidth_hz : 20e6;
    sc.min_required_snr_db = 20.0;
    sc.required_evm_floor_db = -30.0;
    if (auto it = params.find("mcs"); it != params.end()) {
        const int m = std::stoi(it->second);
        if (m >= 12) {
            sc.min_required_snr_db = 43.0;
            sc.required_evm_floor_db = -44.0; // 11be 4096-QAM requires X410-class EVM floor
        } else if (m >= 10) {
            sc.min_required_snr_db = 38.0;
            sc.required_evm_floor_db = -40.0; // 11ax/11be 1024-QAM
        } else if (m >= 8) {
            sc.min_required_snr_db = 32.0;
            sc.required_evm_floor_db = -36.0; // 256-QAM
        } else if (m >= 5) {
            sc.min_required_snr_db = 25.0;
            sc.required_evm_floor_db = -32.0;
        }
    }
    return sc;
}

Result<MeasurementResult> WifiModule::evaluate_stitched_mask(
    const SpectrumTrace& trace,
    double center_freq_hz,
    const ParameterMap& params) const {
    wifi::WifiStandard std = wifi::WifiStandard::Dot11ac;
    if (auto it = params.find("mode"); it != params.end()) {
        if (auto r = wifi::parse_wifi_standard(it->second); r && *r != wifi::WifiStandard::Auto) {
            std = *r;
        }
    } else if (auto it2 = params.find("std"); it2 != params.end()) {
        if (auto r = wifi::parse_wifi_standard(it2->second); r && *r != wifi::WifiStandard::Auto) {
            std = *r;
        }
    }
    int bw_mhz = 80;
    if (auto it = params.find("bw"); it != params.end()) {
        bw_mhz = std::stoi(it->second);
    }
    auto bw_res = wifi::parse_wifi_bandwidth(bw_mhz);
    if (!bw_res) return std::unexpected(bw_res.error());

    const auto eval = wifi::evaluate_wifi_spectral_mask(trace, center_freq_hz, std, *bw_res);
    MeasurementResult res;
    res.standard = "WIFI_" + wifi::wifi_standard_to_string(std) + "_MASK";
    res.pass = eval.pass;
    res.spectrum = trace;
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
