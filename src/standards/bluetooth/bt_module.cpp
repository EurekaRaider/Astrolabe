#include "bt_internal.hpp"

#include <astrolabe/core/string_utils.hpp>
#include <astrolabe/dsp/fft.hpp>
#include <astrolabe/dsp/simd_ops.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <memory>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace astrolabe::standards {

namespace {

constexpr std::array<ScpiParamRule, 7> kBtScpiRules{{
    {"MODe", "mode", "", "BLE1M", "", ScpiParamArity::Single},
    {"PAYLoad", "payload", "", "PRBS9", "", ScpiParamArity::Single},
    {"LENgth", "len", "", "37", "", ScpiParamArity::Single},
    {"IDLE", "idle_us", "", "150", "", ScpiParamArity::Single},
    {"SRATe", "srate", "", "8e6", "", ScpiParamArity::Single},
    {"WHITen", "whiten", "", "0", "", ScpiParamArity::Single},
    {"WHITening", "whiten", "", "0", "", ScpiParamArity::Single},
}};

struct BtModeAlias {
    std::string_view alias;
    BtMode mode;
};

constexpr std::array<BtModeAlias, 32> kBtModeAliases{{
    {"BR", BtMode::Br},
    {"DH1", BtMode::Br},
    {"DH3", BtMode::Br},
    {"DH5", BtMode::Br},
    {"1M", BtMode::Br},
    {"GFSK", BtMode::Br},
    {"EDR2", BtMode::Edr2},
    {"EDR", BtMode::Edr2},
    {"2DH1", BtMode::Edr2},
    {"2DH3", BtMode::Edr2},
    {"2DH5", BtMode::Edr2},
    {"2-DH1", BtMode::Edr2},
    {"2-DH3", BtMode::Edr2},
    {"2-DH5", BtMode::Edr2},
    {"2M_EDR", BtMode::Edr2},
    {"EDR3", BtMode::Edr3},
    {"3DH1", BtMode::Edr3},
    {"3DH3", BtMode::Edr3},
    {"3DH5", BtMode::Edr3},
    {"3-DH1", BtMode::Edr3},
    {"3-DH3", BtMode::Edr3},
    {"3-DH5", BtMode::Edr3},
    {"3M_EDR", BtMode::Edr3},
    {"BLE", BtMode::Ble1M},
    {"BLE1M", BtMode::Ble1M},
    {"LE1M", BtMode::Ble1M},
    {"BLE2M", BtMode::Ble2M},
    {"LE2M", BtMode::Ble2M},
    {"BLE_CODED_S2", BtMode::BleCodedS2},
    {"CODEDS2", BtMode::BleCodedS2},
    {"BLE_CODED_S8", BtMode::BleCodedS8},
    {"CODEDS8", BtMode::BleCodedS8},
}};

class BtWaveformGenerator final : public IWaveformGenerator {
public:
    Result<IdealBasebandWaveform> generate(const ParameterMap& params) override {
        return bt_detail::generate_bt_waveform(params);
    }
};

[[nodiscard]] Result<std::span<const ComplexF>> validate_and_gate_bt_burst(
    const CalibratedIqBurst& burst,
    double sym_rate_hz) {
    const auto full_iq = burst.channel_view(0);
    const double fs_hz = burst.meta.sample_rate_hz;
    if (full_iq.size() < 128 || !std::isfinite(fs_hz) || fs_hz < sym_rate_hz * 4.0 ||
        fs_hz > 128.0e6) {
        return make_error(
            ErrorCode::InvalidArgument,
            "Bluetooth demod requires >= 128 samples and finite sample rate in [4x symbol rate, 128 MSps]");
    }
    if (!dsp::all_finite_iq(full_iq)) {
        return make_error(ErrorCode::InvalidArgument, "Non-finite samples in Bluetooth burst");
    }
    const auto bounds = bt_detail::detect_active_burst(full_iq, fs_hz);
    const auto burst_iq = full_iq.subspan(bounds.start, bounds.end - bounds.start);
    if (burst_iq.size() < 64) {
        return make_error(ErrorCode::InvalidArgument, "No active Bluetooth burst detected");
    }
    return burst_iq;
}

class BtDemodulator final : public IDemodulator {
public:
    BtDemodulator() : fft_(dsp::create_default_fft_backend()) {}

    Result<MeasurementResult> analyze(const CalibratedIqBurst& burst,
                                      const ParameterMap& params) override {
        BtMode mode = BtMode::Ble1M;
        if (auto it = params.find("mode"); it != params.end()) {
            auto m = parse_bt_mode(it->second);
            if (!m) return std::unexpected(m.error());
            mode = *m;
        }
        const double sym_rate_hz = (mode == BtMode::Ble2M) ? 2.0e6 : 1.0e6;
        auto burst_res = validate_and_gate_bt_burst(burst, sym_rate_hz);
        if (!burst_res) return std::unexpected(burst_res.error());
        const auto burst_iq = *burst_res;
        const double fs_hz = burst.meta.sample_rate_hz;

        const std::size_t p_lo = burst_iq.size() / 5;
        const std::size_t p_len = std::max<std::size_t>(16, (burst_iq.size() * 3) / 5);
        const auto pstats_mid = dsp::compute_power_stats_mw(burst_iq.subspan(p_lo, p_len));
        const auto pstats_all = dsp::compute_power_stats_mw(burst_iq);
        const double avg_power_dbm = 10.0 * std::log10(std::max(1e-20, pstats_mid.mean_mw));
        const double peak_power_dbm = 10.0 * std::log10(std::max(1e-20, pstats_all.peak_mw));
        const auto spec = bt_detail::compute_bt_spectral_metrics(burst_iq, fs_hz, *fft_, mode);

        const double raw_sps = fs_hz / sym_rate_hz;
        std::vector<ComplexF> resampled_iq;
        std::span<const ComplexF> demod_iq = burst_iq;
        double demod_fs_hz = fs_hz;
        if (std::abs(raw_sps - std::round(raw_sps)) > 1e-4) {
            const auto target_sps = std::max<std::size_t>(
                8, static_cast<std::size_t>(std::round(raw_sps)));
            demod_fs_hz = static_cast<double>(target_sps) * sym_rate_hz;
            resampled_iq = bt_detail::resample_iq_cubic(burst_iq, fs_hz, demod_fs_hz);
            demod_iq = resampled_iq;
        }

        if (mode == BtMode::Edr2 || mode == BtMode::Edr3) {
            return bt_detail::analyze_bt_edr(mode, demod_iq, demod_fs_hz,
                                             burst.meta.calibration_version,
                                             avg_power_dbm, peak_power_dbm, spec);
        }
        return bt_detail::analyze_bt_gfsk(mode, demod_iq, demod_fs_hz, sym_rate_hz,
                                          burst.meta.calibration_version,
                                          avg_power_dbm, peak_power_dbm, spec);
    }

private:
    std::unique_ptr<dsp::IFftBackend> fft_;
};

} // namespace

Result<BtMode> parse_bt_mode(std::string_view text) {
    const std::string up = to_upper(trim_view(text));
    for (const auto& entry : kBtModeAliases) {
        if (up == entry.alias) return entry.mode;
    }
    return make_error(ErrorCode::InvalidArgument, "Unknown Bluetooth mode: " + std::string(text));
}

std::string bt_mode_to_string(BtMode mode) {
    switch (mode) {
    case BtMode::Br: return "BR";
    case BtMode::Edr2: return "EDR2";
    case BtMode::Edr3: return "EDR3";
    case BtMode::Ble1M: return "BLE1M";
    case BtMode::Ble2M: return "BLE2M";
    case BtMode::BleCodedS2: return "BLE_CODED_S2";
    case BtMode::BleCodedS8: return "BLE_CODED_S8";
    }
    return "BLE1M";
}

std::unique_ptr<IDemodulator> BluetoothModule::create_demodulator() const {
    return std::make_unique<BtDemodulator>();
}

std::unique_ptr<IWaveformGenerator> BluetoothModule::create_waveform_generator() const {
    return std::make_unique<BtWaveformGenerator>();
}

SignalCharacteristics BluetoothModule::signal_characteristics(const VsaConfig& /*vsa*/,
                                                              const ParameterMap& params) const {
    BtMode mode = BtMode::Ble1M;
    if (auto it = params.find("mode"); it != params.end()) {
        if (auto m = parse_bt_mode(it->second)) mode = *m;
    }

    SignalCharacteristics sc;
    switch (mode) {
    case BtMode::Br:
    case BtMode::Ble1M:
    case BtMode::BleCodedS2:
    case BtMode::BleCodedS8:
        sc.papr_db = 0.0;
        sc.occupied_bw_hz = 1.0e6;
        sc.min_required_snr_db = 14.0;
        sc.required_evm_floor_db = -20.0;
        break;
    case BtMode::Ble2M:
        sc.papr_db = 0.0;
        sc.occupied_bw_hz = 2.0e6;
        sc.min_required_snr_db = 14.0;
        sc.required_evm_floor_db = -20.0;
        break;
    case BtMode::Edr2:
        sc.papr_db = 3.5;
        sc.occupied_bw_hz = 1.0e6;
        sc.min_required_snr_db = 18.0;
        sc.required_evm_floor_db = -24.0;
        break;
    case BtMode::Edr3:
        sc.papr_db = 3.5;
        sc.occupied_bw_hz = 1.0e6;
        sc.min_required_snr_db = 21.0;
        sc.required_evm_floor_db = -28.0;
        break;
    }
    return sc;
}

std::span<const ScpiParamRule> BluetoothModule::scpi_param_rules() const noexcept {
    return kBtScpiRules;
}

std::shared_ptr<IStandardModule> create_bluetooth_module() {
    return std::make_shared<BluetoothModule>();
}

} // namespace astrolabe::standards
