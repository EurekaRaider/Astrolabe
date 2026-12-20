#include "gprf_internal.hpp"

#include <astrolabe/standards/gprf/gprf_module.hpp>

#include <algorithm>
#include <array>
#include <memory>
#include <span>

namespace astrolabe::standards {

namespace {

constexpr std::array<ScpiParamRule, 12> kGprfScpiRules{{
    {"MODe", "mode", "", "CW", "", ScpiParamArity::Single},
    {"GATE", "gate_dbm", "", "-30.0", "", ScpiParamArity::Single},
    {"CHANnel:BW", "chan_bw_hz", "", "1e6", "", ScpiParamArity::Single},
    {"BW", "chan_bw_hz", "", "1e6", "", ScpiParamArity::Single},
    {"SRATe", "srate", "", "10e6", "", ScpiParamArity::Single},
    {"OFFSet", "offset_hz", "", "0.0", "", ScpiParamArity::Single},
    {"OFFSet2", "offset2_hz", "", "1e6", "", ScpiParamArity::Single},
    {"SPACing", "spacing_hz", "", "1e6", "", ScpiParamArity::Single},
    {"TONes", "tones", "", "1", "", ScpiParamArity::Single},
    {"DURation", "duration_s", "", "0.001", "", ScpiParamArity::Single},
    {"PAPR", "papr_db", "", "0.0", "", ScpiParamArity::Single},
    {"EVM:REQ", "req_evm_db", "", "-15.0", "", ScpiParamArity::Single},
}};

} // namespace

std::unique_ptr<IDemodulator> GprfModule::create_demodulator() const {
    return gprf_detail::create_gprf_demodulator();
}

std::unique_ptr<IWaveformGenerator> GprfModule::create_waveform_generator() const {
    return gprf_detail::create_gprf_waveform_generator();
}

SignalCharacteristics GprfModule::signal_characteristics(const VsaConfig& vsa,
                                                         const ParameterMap& params) const {
    SignalCharacteristics sc;
    sc.papr_db = 0.0;
    const double vsa_bw_hz =
        (std::isfinite(vsa.bandwidth_hz) && vsa.bandwidth_hz > 0.0) ? vsa.bandwidth_hz : 1.0e6;
    sc.occupied_bw_hz = std::min(vsa_bw_hz, 1.0e6);
    if (auto cbw = gprf_detail::parse_ranged_double(params, "chan_bw_hz", 1.0, 1.28e9, "");
        cbw && *cbw) {
        sc.occupied_bw_hz = std::min(vsa_bw_hz, **cbw);
    }
    sc.min_required_snr_db = 10.0;
    sc.required_evm_floor_db = -15.0;
    if (auto v = gprf_detail::parse_ranged_double(params, "papr_db", 0.0, 40.0, ""); v && *v) {
        sc.papr_db = **v;
    }
    if (auto v = gprf_detail::parse_ranged_double(params, "min_snr_db", -20.0, 100.0, "");
        v && *v) {
        sc.min_required_snr_db = **v;
    }
    if (auto v = gprf_detail::parse_ranged_double(params, "req_evm_db", -100.0, 0.0, "");
        v && *v) {
        sc.required_evm_floor_db = **v;
    }
    return sc;
}

std::span<const ScpiParamRule> GprfModule::scpi_param_rules() const noexcept {
    return kGprfScpiRules;
}

std::shared_ptr<IStandardModule> create_gprf_module() {
    return std::make_shared<GprfModule>();
}

} // namespace astrolabe::standards
