#pragma once

#include <astrolabe/core/rf_config.hpp>
#include <astrolabe/core/string_utils.hpp>
#include <astrolabe/core/types.hpp>
#include <astrolabe/plugin/scpi_param_rule.hpp>

#include <memory>
#include <mutex>
#include <span>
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

    // O(1) capability query avoiding transient generator/FFT allocation on status endpoints.
    [[nodiscard]] virtual bool supports_waveform_generation() const noexcept { return true; }

    // True only for external C-ABI shared-library plugins loaded dynamically at runtime.
    [[nodiscard]] virtual bool is_external_plugin() const noexcept { return false; }

    // Declare signal-side characteristics (PAPR, occupied BW, min SNR, EVM floor requirement)
    // so HostEngine can verify hardware dynamic-range compatibility without coupling!
    [[nodiscard]] virtual SignalCharacteristics signal_characteristics(
        const VsaConfig& vsa,
        const ParameterMap& /*params*/) const {
        return SignalCharacteristics{
            .papr_db = 0.0,
            .occupied_bw_hz =
                (std::isfinite(vsa.bandwidth_hz) && vsa.bandwidth_hz > 0.0) ? vsa.bandwidth_hz : 1e6,
            .min_required_snr_db = 10.0,
            .required_evm_floor_db = -20.0,
        };
    }

    // Indicates whether evaluate_stitched_mask() is implemented by this standard.
    [[nodiscard]] virtual bool supports_stitched_mask() const noexcept { return false; }

    // Optional hook: evaluate standard-specific Spectral Emission Mask on a stitched
    // multi-segment SpectrumTrace (enables <STD>:MASK:STITch? with zero SCPI coupling!).
    [[nodiscard]] virtual Result<MeasurementResult> evaluate_stitched_mask(
        const SpectrumTrace& /*trace*/,
        double /*center_freq_hz*/,
        const ParameterMap& /*params*/) const {
        return make_error(ErrorCode::NotSupported,
                          "Standard does not implement stitched spectral mask evaluation");
    }

    // Optional hook: declarative table of hierarchical SCPI sub-command aliases mapped
    // directly onto ParameterMap keys without coupling astrolabe_scpi to concrete standards.
    [[nodiscard]] virtual std::span<const ScpiParamRule> scpi_param_rules() const noexcept {
        return {};
    }

    // Standard-specific parameter normalization hook (default is standard-agnostic trimmed
    // lowercase key assignment; 3GPP modules override for 1CC/2CC/preset/channel transitions).
    virtual void merge_param_entry(ParameterMap& params,
                                   std::string_view key,
                                   std::string_view value) const {
        const std::string k = to_lower(trim(key));
        if (!k.empty()) {
            params[k] = trim(value);
        }
    }

    void merge_param_map(ParameterMap& dst, const ParameterMap& incoming) const {
        for (const auto& [k, v] : incoming) {
            if (to_lower(trim(k)) == "ca") merge_param_entry(dst, k, v);
        }
        for (const auto& [k, v] : incoming) {
            if (to_lower(trim(k)) == "preset") merge_param_entry(dst, k, v);
        }
        for (const auto& [k, v] : incoming) {
            const std::string kl = to_lower(trim(k));
            if (kl == "ca" || kl == "preset") continue;
            merge_param_entry(dst, k, v);
        }
    }
};

class StandardRegistry {
public:
    StandardRegistry() = default;
    ~StandardRegistry();

    StandardRegistry(const StandardRegistry&) = delete;
    StandardRegistry& operator=(const StandardRegistry&) = delete;

    [[nodiscard]] Result<void> register_module(std::shared_ptr<IStandardModule> module) {
        if (!module) {
            return make_error(ErrorCode::InvalidArgument, "Null standard module");
        }
        std::string key = to_upper(module->scpi_prefix());
        if (key.empty()) {
            return make_error(ErrorCode::InvalidArgument, "Empty SCPI prefix for standard");
        }
        std::lock_guard<std::mutex> lock(mu_);
        modules_[key] = std::move(module);
        return {};
    }

    [[nodiscard]] std::shared_ptr<IStandardModule> find_by_prefix(
        const std::string& prefix) const {
        const std::string key = to_upper(prefix);
        std::lock_guard<std::mutex> lock(mu_);
        auto it = modules_.find(key);
        if (it == modules_.end()) {
            return nullptr;
        }
        return it->second;
    }

    [[nodiscard]] std::vector<std::string> list_prefixes() const {
        std::lock_guard<std::mutex> lock(mu_);
        std::vector<std::string> out;
        out.reserve(modules_.size());
        for (const auto& [k, _] : modules_) {
            out.push_back(k);
        }
        return out;
    }

    // Load all external .so / .dylib / .dll plugins implementing plugin_abi.h in a directory.
    [[nodiscard]] Result<std::size_t> load_external_plugins_from_dir(const std::string& dir_path);

private:
    mutable std::mutex mu_; // Guards modules_ and loaded_handles_.
    std::unordered_map<std::string, std::shared_ptr<IStandardModule>> modules_;
    std::unordered_map<std::string, std::shared_ptr<void>> loaded_handles_;
};

} // namespace astrolabe
