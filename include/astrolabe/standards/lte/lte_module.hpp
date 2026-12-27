#pragma once

#include <astrolabe/plugin/standard_module.hpp>

#include <memory>
#include <span>
#include <string>
#include <string_view>

namespace astrolabe::standards {

class LteModule final : public IStandardModule {
public:
    [[nodiscard]] std::string name() const override { return "LTE"; }
    [[nodiscard]] std::string scpi_prefix() const override { return "LTE"; }
    [[nodiscard]] std::string version() const override { return "3GPP-Rel15.0"; }

    [[nodiscard]] std::unique_ptr<IDemodulator> create_demodulator() const override;
    [[nodiscard]] std::unique_ptr<IWaveformGenerator> create_waveform_generator() const override;

    [[nodiscard]] SignalCharacteristics signal_characteristics(
        const VsaConfig& vsa,
        const ParameterMap& params) const override;

    [[nodiscard]] bool supports_stitched_mask() const noexcept override { return true; }

    [[nodiscard]] Result<MeasurementResult> evaluate_stitched_mask(
        const SpectrumTrace& trace,
        double center_freq_hz,
        const ParameterMap& params) const override;

    [[nodiscard]] std::span<const ScpiParamRule> scpi_param_rules() const noexcept override;

    void merge_param_entry(ParameterMap& params,
                           std::string_view key,
                           std::string_view value) const override;

    void merge_param_map(ParameterMap& dst, const ParameterMap& incoming) const override;
};

[[nodiscard]] std::shared_ptr<IStandardModule> create_lte_module();

} // namespace astrolabe::standards
