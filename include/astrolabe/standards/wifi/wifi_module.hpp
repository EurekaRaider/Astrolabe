#pragma once

#include <astrolabe/plugin/standard_module.hpp>
#include <astrolabe/standards/wifi/wifi_types.hpp>

#include <memory>
#include <span>

namespace astrolabe::standards {

// Pure-baseband IEEE 802.11 Wi-Fi standard module (zero hardware/calibration coupling).
// Supports:
//   - 802.11b (DSSS Barker-11 / CCK 1, 2, 5.5, 11 Mbps)
//   - 802.11a/g (20 MHz OFDM)
//   - 802.11n HT (20/40 MHz OFDM, up to 4x4 coherent MIMO, BCC/LDPC)
//   - 802.11ac VHT (20/40/80/160 MHz OFDM, up to 4x4 coherent MIMO, up to 256-QAM)
//   - 802.11ax HE & 802.11be EHT (20..320 MHz 4x OFDM, up to 4096-QAM MCS13, Single-RU TB)
//   - IEEE 802.11 Spectral Emission Mask (single-shot & stitched multi-segment traces)
class WifiModule final : public IStandardModule {
public:
    [[nodiscard]] std::string name() const override { return "WIFI"; }
    [[nodiscard]] std::string scpi_prefix() const override { return "WIFI"; }
    [[nodiscard]] std::string version() const override { return "1.0.0"; }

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
};

[[nodiscard]] std::shared_ptr<IStandardModule> create_wifi_module();

} // namespace astrolabe::standards
