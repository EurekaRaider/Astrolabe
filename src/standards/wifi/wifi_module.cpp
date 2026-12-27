#include <astrolabe/core/string_utils.hpp>
#include <astrolabe/dsp/fft.hpp>
#include <astrolabe/standards/wifi/wifi_module.hpp>

#include "wifi_11b.hpp"
#include "wifi_ofdm.hpp"

#include <algorithm>
#include <array>
#include <bit>
#include <cmath>

namespace astrolabe::standards {

namespace {

constexpr std::array<ScpiParamRule, 19> kWifiScpiRules{{
    {"MODe", "mode", "", "AUTO", "", ScpiParamArity::Single},
    {"STD", "std", "", "AUTO", "", ScpiParamArity::Single},
    {"BANDwidth", "bw", "", "20", "", ScpiParamArity::Single},
    {"BW", "bw", "", "20", "", ScpiParamArity::Single},
    {"MCS", "mcs", "", "7", "", ScpiParamArity::Single},
    {"RATE", "rate", "", "11", "", ScpiParamArity::Single},
    {"NSS", "nss", "", "1", "", ScpiParamArity::Single},
    {"GI", "gi", "", "0.8", "", ScpiParamArity::Single},
    {"LTF", "ltf", "", "2", "", ScpiParamArity::Single},
    {"CODing", "coding", "", "LDPC", "", ScpiParamArity::Single},
    {"FEC", "coding", "", "LDPC", "", ScpiParamArity::Single},
    {"PPDU", "ppdu", "", "SU", "", ScpiParamArity::Single},
    {"RU", "ru", "", "0", "", ScpiParamArity::Single},
    {"RU:SIZE", "ru", "", "0", "", ScpiParamArity::Single},
    {"RU:INDex", "ru_idx", "", "0", "", ScpiParamArity::Single},
    {"PAID", "paid", "", "0", "", ScpiParamArity::Single},
    {"LENgth", "len", "", "256", "", ScpiParamArity::Single},
    {"IDLE", "idle_us", "", "20", "", ScpiParamArity::Single},
    {"SRATe", "srate", "", "20e6", "", ScpiParamArity::Single},
}};

[[nodiscard]] Result<wifi::WifiStandard> resolve_wifi_std_from_params(
    const ParameterMap& params,
    wifi::WifiStandard fallback) {
    wifi::WifiStandard mode_std = wifi::WifiStandard::Auto;
    if (auto it = params.find("mode"); it != params.end()) {
        auto r = wifi::parse_wifi_standard(it->second);
        if (!r) return std::unexpected(r.error());
        mode_std = *r;
    }
    wifi::WifiStandard explicit_std = wifi::WifiStandard::Auto;
    if (auto it = params.find("std"); it != params.end()) {
        auto r = wifi::parse_wifi_standard(it->second);
        if (!r) return std::unexpected(r.error());
        explicit_std = *r;
    }
    if (explicit_std != wifi::WifiStandard::Auto) return explicit_std;
    if (mode_std != wifi::WifiStandard::Auto) return mode_std;
    return fallback;
}

class WifiDemodulator final : public IDemodulator {
public:
    WifiDemodulator() : fft_(dsp::create_default_fft_backend()) {}

    Result<MeasurementResult> analyze(const CalibratedIqBurst& burst,
                                      const ParameterMap& params) override {
        auto std_res = resolve_wifi_std_from_params(params, wifi::WifiStandard::Auto);
        if (!std_res) return std::unexpected(std_res.error());
        const wifi::WifiStandard std = *std_res;

        if (std == wifi::WifiStandard::Dot11b) {
            return wifi::demodulate_11b_burst(burst, params, *fft_);
        }
        if (std == wifi::WifiStandard::Auto) {
            const double fs_hz = burst.meta.sample_rate_hz;
            if (!std::isfinite(fs_hz) || fs_hz <= 0.0 || fs_hz > 1.28e9) {
                return make_error(ErrorCode::InvalidArgument,
                                  "Wi-Fi demod requires finite positive sample rate <= 1.28 GSps");
            }
            const bool is_11m_grid =
                (fs_hz >= 22.0e6 && std::abs(std::remainder(fs_hz, 11.0e6)) <= 10.0);
            const auto n_fft_cand = static_cast<std::size_t>(std::round(fs_hz / 312.5e3));
            const bool is_ofdm_grid =
                (fs_hz >= 20.0e6 && n_fft_cand >= 64 && std::has_single_bit(n_fft_cand) &&
                 std::abs(fs_hz - static_cast<double>(n_fft_cand) * 312.5e3) <= 1.0e3);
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
        auto std_res = resolve_wifi_std_from_params(params, wifi::WifiStandard::Dot11ac);
        if (!std_res) return std::unexpected(std_res.error());
        if (*std_res == wifi::WifiStandard::Dot11b) {
            return wifi::generate_11b_waveform(params);
        }
        return wifi::generate_ofdm_waveform(params, *fft_);
    }

private:
    std::unique_ptr<dsp::IFftBackend> fft_;
};

void apply_ofdm_mcs_and_nss_characteristics(wifi::WifiStandard std,
                                            const ParameterMap& params,
                                            SignalCharacteristics& sc) {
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
        if (auto n = parse_size(it->second); n && *n >= 1 && *n <= 4) nss = *n;
    } else if (std == wifi::WifiStandard::Dot11n && params.contains("mcs")) {
        if (auto m = parse_int(params.at("mcs")); m && *m >= 0 && *m <= 31) {
            nss = static_cast<std::size_t>(*m / 8 + 1);
        }
    }
    if (nss > 1) {
        sc.papr_db = std::min(12.0, sc.papr_db + 0.5 * static_cast<double>(nss - 1));
    }
}

} // namespace

std::unique_ptr<IDemodulator> WifiModule::create_demodulator() const {
    return std::make_unique<WifiDemodulator>();
}

std::unique_ptr<IWaveformGenerator> WifiModule::create_waveform_generator() const {
    return std::make_unique<WifiWaveformGenerator>();
}

SignalCharacteristics WifiModule::signal_characteristics(const VsaConfig& vsa,
                                                         const ParameterMap& params) const {
    const auto std_res = resolve_wifi_std_from_params(params, wifi::WifiStandard::Auto);
    const wifi::WifiStandard std = std_res ? *std_res : wifi::WifiStandard::Auto;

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
        (std::isfinite(vsa.bandwidth_hz) && vsa.bandwidth_hz > 0.0) ? vsa.bandwidth_hz : 20.0e6;
    const auto bw_it = params.contains("bw") ? params.find("bw") : params.find("bandwidth");
    if (bw_it != params.end()) {
        if (auto bw_mhz = parse_double(bw_it->second);
            bw_mhz && std::isfinite(*bw_mhz) && *bw_mhz >= 20.0 && *bw_mhz <= 320.0) {
            sc.occupied_bw_hz = *bw_mhz * 1.0e6;
        }
    }

    const bool can_have_ru = (std == wifi::WifiStandard::Auto ||
                              std == wifi::WifiStandard::Dot11ax ||
                              std == wifi::WifiStandard::Dot11be);
    const auto ru_it = params.contains("ru") ? params.find("ru") : params.find("ru_size");
    if (can_have_ru && ru_it != params.end()) {
        if (auto ru_tones = parse_int(ru_it->second);
            ru_tones && (*ru_tones == 26 || *ru_tones == 52 || *ru_tones == 106 ||
                         *ru_tones == 242 || *ru_tones == 484 || *ru_tones == 996 ||
                         *ru_tones == 1992 || *ru_tones == 3984)) {
            const double ru_bw_hz = static_cast<double>(*ru_tones) * 78.125e3;
            if (ru_bw_hz < sc.occupied_bw_hz) {
                sc.occupied_bw_hz = ru_bw_hz;
            }
        }
    }
    apply_ofdm_mcs_and_nss_characteristics(std, params, sc);
    return sc;
}

Result<MeasurementResult> WifiModule::evaluate_stitched_mask(
    const SpectrumTrace& trace,
    double center_freq_hz,
    const ParameterMap& params) const {
    if (trace.power_dbm.empty() || !std::isfinite(center_freq_hz) ||
        !std::isfinite(trace.start_freq_hz) || !std::isfinite(trace.bin_spacing_hz) ||
        trace.bin_spacing_hz <= 0.0 || !std::isfinite(trace.rbw_hz) || trace.rbw_hz <= 0.0 ||
        !std::isfinite(trace.start_freq_hz +
                       static_cast<double>(trace.power_dbm.size() - 1) * trace.bin_spacing_hz)) {
        return make_error(ErrorCode::InvalidArgument,
                          "Invalid or empty SpectrumTrace for Wi-Fi stitched spectral mask");
    }
    for (float p_dbm : trace.power_dbm) {
        if (!std::isfinite(p_dbm)) {
            return make_error(ErrorCode::InvalidArgument,
                              "Wi-Fi stitched SpectrumTrace contains non-finite PSD bin");
        }
    }
    auto std_res = resolve_wifi_std_from_params(params, wifi::WifiStandard::Dot11ac);
    if (!std_res) return std::unexpected(std_res.error());
    const wifi::WifiStandard std =
        (*std_res == wifi::WifiStandard::Auto) ? wifi::WifiStandard::Dot11ac : *std_res;

    int bw_mhz = (std == wifi::WifiStandard::Dot11b || std == wifi::WifiStandard::Dot11ag ||
                  std == wifi::WifiStandard::Dot11n)
                     ? 20
                     : 80;
    const auto bw_it = params.contains("bw") ? params.find("bw") : params.find("bandwidth");
    if (bw_it != params.end()) {
        auto b = parse_int(bw_it->second);
        if (!b) return std::unexpected(b.error());
        bw_mhz = *b;
    }
    auto bw_res = wifi::parse_wifi_bandwidth(bw_mhz);
    if (!bw_res) return std::unexpected(bw_res.error());
    if (std == wifi::WifiStandard::Dot11b) {
        if (*bw_res != wifi::WifiBandwidth::Bw20) {
            return make_error(ErrorCode::InvalidArgument, "802.11b spectral mask only supports 20 MHz");
        }
    } else if (auto lr = wifi::get_ofdm_layout(std, *bw_res); !lr) {
        return std::unexpected(lr.error());
    }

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

std::span<const ScpiParamRule> WifiModule::scpi_param_rules() const noexcept {
    return kWifiScpiRules;
}

std::shared_ptr<IStandardModule> create_wifi_module() {
    return std::make_shared<WifiModule>();
}

} // namespace astrolabe::standards
