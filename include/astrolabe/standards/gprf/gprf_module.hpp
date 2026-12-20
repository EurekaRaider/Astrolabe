#pragma once

#include <astrolabe/plugin/standard_module.hpp>

#include <memory>
#include <span>
#include <string>

namespace astrolabe::standards {

// Pure-baseband General Purpose RF (GPRF) standard module:
//   - RX: RMS Power (dBm), Peak Power (dBm), PAPR (dB), sub-Hz CW Frequency Error (Hz)
//   - TX: Unit-RMS Single-Tone CW / Dual-Tone / Multi-Tone IdealBasebandWaveform generator
// Zero coupling to RF hardware or calibration implementations!
class GprfModule final : public IStandardModule {
public:
    [[nodiscard]] std::string name() const override { return "GPRF"; }
    [[nodiscard]] std::string scpi_prefix() const override { return "GPRF"; }
    [[nodiscard]] std::string version() const override { return "1.0.0"; }

    [[nodiscard]] std::unique_ptr<IDemodulator> create_demodulator() const override;
    [[nodiscard]] std::unique_ptr<IWaveformGenerator> create_waveform_generator() const override;
    [[nodiscard]] SignalCharacteristics signal_characteristics(
        const VsaConfig& vsa,
        const ParameterMap& params) const override;
    [[nodiscard]] std::span<const ScpiParamRule> scpi_param_rules() const noexcept override;
};

[[nodiscard]] std::shared_ptr<IStandardModule> create_gprf_module();

} // namespace astrolabe::standards
