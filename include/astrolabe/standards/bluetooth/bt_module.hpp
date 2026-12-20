#pragma once

#include <astrolabe/plugin/standard_module.hpp>

#include <memory>
#include <span>
#include <string>
#include <string_view>

namespace astrolabe::standards {

enum class BtMode {
    Br,          // Classic Bluetooth Basic Rate 1 Mbps GFSK (BT=0.5, h=0.32)
    Edr2,        // Classic Bluetooth EDR 2 Mbps pi/4-DQPSK (RRC alpha=0.4)
    Edr3,        // Classic Bluetooth EDR 3 Mbps 8DPSK (RRC alpha=0.4)
    Ble1M,       // Bluetooth Low Energy 1M PHY GFSK (BT=0.5, h=0.50)
    Ble2M,       // Bluetooth Low Energy 2M PHY GFSK (BT=0.5, h=0.50)
    BleCodedS2,  // Bluetooth 5 LE Coded PHY S=2 (500 kbps, 1 MSym/s GFSK, FEC K=4)
    BleCodedS8,  // Bluetooth 5 LE Coded PHY S=8 (125 kbps, 1 MSym/s GFSK, FEC K=4 + 4x mapper)
};

enum class BtPayloadPattern {
    Prbs9,       // ITU-T O.150 PRBS9 (x^9 + x^5 + 1)
    Alt1010,     // 10101010 alternating (Delta f2 test pattern)
    Rep11110000, // 11110000 repeated (Delta f1 test pattern)
};

[[nodiscard]] Result<BtMode> parse_bt_mode(std::string_view text);
[[nodiscard]] std::string bt_mode_to_string(BtMode mode);

// Pure-baseband Bluetooth SIG RF-PHY standard module (zero hardware/calibration coupling).
// Implements from scratch in C++23:
//   - TX compliant waveform generation: BR, EDR2, EDR3, BLE 1M, BLE 2M, and BLE Coded S=2/S=8
//     (with valid access address, CRC-24/CRC-16, Core v5.4 whitening, BT=0.5 Gaussian / RRC
//     alpha=0.4 shaping, and configurable idle slot gap).
//   - RX RF-PHY demodulation: Avg/Peak Power, Power Density (dBm/100kHz), 20 dB BW, ACP / In-Band
//     Emissions, Delta f1/f2 & f2/f1 ratio, ICFT, Carrier Frequency Drift & Drift Rate, LE Coded
//     FEC Block 1 CI Viterbi decode, EDR Relative Power, sync-locked RF.TS §4.6.2 50-symbol block
//     omega_i / omega_0 / omega_i+omega_0, RMS / Peak / 99% DEVM, and differential constellation.
class BluetoothModule final : public IStandardModule {
public:
    [[nodiscard]] std::string name() const override { return "BLUETOOTH"; }
    [[nodiscard]] std::string scpi_prefix() const override { return "BT"; }
    [[nodiscard]] std::string version() const override { return "1.0.0"; }

    [[nodiscard]] std::unique_ptr<IDemodulator> create_demodulator() const override;
    [[nodiscard]] std::unique_ptr<IWaveformGenerator> create_waveform_generator() const override;
    [[nodiscard]] SignalCharacteristics signal_characteristics(
        const VsaConfig& vsa,
        const ParameterMap& params) const override;
    [[nodiscard]] std::span<const ScpiParamRule> scpi_param_rules() const noexcept override;
};

[[nodiscard]] std::shared_ptr<IStandardModule> create_bluetooth_module();

} // namespace astrolabe::standards
