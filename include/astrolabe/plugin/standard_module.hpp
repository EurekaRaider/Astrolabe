#pragma once

#include <astrolabe/core/types.hpp>

#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

namespace astrolabe {

// Pure software demodulator interface — depends ONLY on CalibratedIqBurst!
class IDemodulator {
public:
    virtual ~IDemodulator() = default;
    [[nodiscard]] virtual Result<MeasurementResult> analyze(
        const CalibratedIqBurst& burst,
        const ParameterMap& params) = 0;
};

// Pure software waveform generator interface — emits unit-RMS IdealBasebandWaveform!
class IWaveformGenerator {
public:
    virtual ~IWaveformGenerator() = default;
    [[nodiscard]] virtual Result<IdealBasebandWaveform> generate(
        const ParameterMap& params) = 0;
};

// Self-contained communication standard module (GPRF, BT, Wi-Fi, or C-ABI external plugin).
class IStandardModule {
public:
    virtual ~IStandardModule() = default;

    [[nodiscard]] virtual std::string name() const = 0;
    [[nodiscard]] virtual std::string scpi_prefix() const = 0;
    [[nodiscard]] virtual std::string version() const = 0;

    [[nodiscard]] virtual std::unique_ptr<IDemodulator> create_demodulator() const = 0;
    [[nodiscard]] virtual std::unique_ptr<IWaveformGenerator> create_waveform_generator() const = 0;

    // Declare signal-side characteristics (PAPR, occupied BW, min SNR, EVM floor requirement)
    // so HostEngine can verify hardware dynamic-range compatibility without coupling!
    [[nodiscard]] virtual SignalCharacteristics signal_characteristics(
        const VsaConfig& vsa,
        const ParameterMap& /*params*/) const {
        return SignalCharacteristics{
            .papr_db = 0.0,
            .occupied_bw_hz = vsa.bandwidth_hz > 0.0 ? vsa.bandwidth_hz : 1e6,
            .min_required_snr_db = 10.0,
            .required_evm_floor_db = -20.0,
        };
    }

    // Optional hook: evaluate standard-specific Spectral Emission Mask on a stitched
    // multi-segment SpectrumTrace (enables <STD>:MASK:STITch? with zero SCPI coupling!).
    [[nodiscard]] virtual Result<MeasurementResult> evaluate_stitched_mask(
        const SpectrumTrace& /*trace*/,
        double /*center_freq_hz*/,
        const ParameterMap& /*params*/) const {
        return make_error(ErrorCode::NotSupported,
                          "Standard does not implement stitched spectral mask evaluation");
    }
};

class StandardRegistry {
public:
    Result<void> register_module(std::shared_ptr<IStandardModule> module) {
        if (!module) {
            return make_error(ErrorCode::InvalidArgument, "Null standard module");
        }
        std::string key = normalize_key(module->scpi_prefix());
        if (key.empty()) {
            return make_error(ErrorCode::InvalidArgument, "Empty SCPI prefix for standard");
        }
        modules_[key] = std::move(module);
        return {};
    }

    [[nodiscard]] std::shared_ptr<IStandardModule> find_by_prefix(
        const std::string& prefix) const {
        auto it = modules_.find(normalize_key(prefix));
        if (it == modules_.end()) {
            return nullptr;
        }
        return it->second;
    }

    [[nodiscard]] std::vector<std::string> list_prefixes() const {
        std::vector<std::string> out;
        out.reserve(modules_.size());
        for (const auto& [k, _] : modules_) {
            out.push_back(k);
        }
        return out;
    }

    // Load all external .so / .dylib / .dll plugins implementing plugin_abi.h in a directory.
    Result<std::size_t> load_external_plugins_from_dir(const std::string& dir_path);

private:
    static std::string normalize_key(std::string s) {
        for (char& c : s) {
            if (c >= 'a' && c <= 'z') {
                c = static_cast<char>(c - 'a' + 'A');
            }
        }
        return s;
    }

    std::unordered_map<std::string, std::shared_ptr<IStandardModule>> modules_;
    std::vector<void*> loaded_handles_;
};

} // namespace astrolabe
