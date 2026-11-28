#pragma once

#include <astrolabe/cal/calibration_store.hpp>
#include <astrolabe/core/thread_pool.hpp>
#include <astrolabe/core/types.hpp>
#include <astrolabe/hal/rf_device.hpp>
#include <astrolabe/plugin/standard_module.hpp>

#include <memory>
#include <mutex>
#include <optional>
#include <string>

namespace astrolabe {

struct StationBinding {
    std::string name;
    std::vector<std::size_t> channels;
    std::string standard_prefix{"GPRF"};
    double center_freq_hz{5.18e9};
    ParameterMap params;
};

struct MultiDutRunReport {
    bool executed_in_parallel{false};
    std::string arbitration_note;
    std::vector<std::pair<std::string, MeasurementResult>> station_results;
};

// Core Host Orchestrator:
// Wires IRfDevice, ICalibrationStore, StandardRegistry, and VSA/VSG pipelines.
// Strictly decoupled: NEVER imports concrete hardware or concrete standard modules!
class HostEngine {
public:
    HostEngine(std::unique_ptr<IRfDevice> device,
               std::shared_ptr<ICalibrationStore> cal_store,
               std::size_t worker_threads = 0);

    // Load active calibration + fixture losses from store and publish initial RCU snapshot.
    Result<void> initialize();

    // Accessors
    [[nodiscard]] IRfDevice& device() noexcept { return *device_; }
    [[nodiscard]] const IRfDevice& device() const noexcept { return *device_; }
    [[nodiscard]] StandardRegistry& standards() noexcept { return standards_; }
    [[nodiscard]] const StandardRegistry& standards() const noexcept { return standards_; }
    [[nodiscard]] ICalibrationStore& calibration_store() noexcept { return *cal_store_; }

    // VSA & VSG configuration
    VsaConfig vsa_config() const;
    void set_vsa_config(const VsaConfig& cfg);
    VsgConfig vsg_config() const;
    void set_vsg_config(const VsgConfig& cfg);
    void reset();

    // Calibration orchestration & zero-restart atomic hot-reload
    Result<void> record_calibration_point(const CalibrationPoint& pt);
    Result<void> clear_staged_calibration();
    Result<std::uint64_t> commit_calibration();
    Result<std::uint64_t> activate_calibration_version(std::uint64_t version);

    // Fixture path loss (immediately recompiles & hot-swaps active snapshot!)
    Result<void> upsert_fixture_loss(const FixturePathLossPoint& pt);
    Result<void> clear_fixture_losses(const std::string& port_id = "",
                                      const std::string& fixture_id = "");

    // Execute a standard measurement (e.g. "GPRF", "BT", "WIFI", or external C-ABI plugin)
    Result<MeasurementResult> initiate_measurement(const std::string& standard_prefix,
                                                   const ParameterMap& params = {});

    [[nodiscard]] std::optional<MeasurementResult> last_result(
        const std::string& standard_prefix) const;

    // Adaptive segmented spectrum capture (automatically splits into 2 halves or N segments
    // when requested span exceeds hardware usable flat bandwidth).
    Result<SpectrumTrace> capture_stitched_spectrum(double center_freq_hz,
                                                    double total_span_hz,
                                                    double rbw_hz = 100e3);

    // Capture a stitched spectrum and evaluate standard-specific Spectral Mask (e.g. WIFI)
    Result<MeasurementResult> run_stitched_mask(const std::string& standard_prefix,
                                                double total_span_hz,
                                                double rbw_hz,
                                                const ParameterMap& params);

    // Waveform generation, SigMF file management & TX playback via any registered standard module
    Result<std::string> generate_waveform_file(const std::string& path_or_stem,
                                               const std::string& standard_prefix,
                                               const ParameterMap& gen_params);
    Result<void> load_waveform_file(const std::string& path_or_stem);
    Result<void> play_loaded_waveform();
    Result<void> generate_and_play(const std::string& standard_prefix,
                                   const ParameterMap& gen_params);
    Result<void> stop_tx();
    [[nodiscard]] std::optional<IdealBasebandWaveform> loaded_waveform() const;

    // Multi-DUT virtual station bindings & LO-conflict-aware parallel execution
    Result<void> bind_station(const std::string& station_name,
                              const std::vector<std::size_t>& channels);
    Result<void> configure_station(const std::string& station_name,
                                   const std::string& standard_prefix,
                                   double center_freq_hz,
                                   const ParameterMap& params = {});
    [[nodiscard]] std::vector<StationBinding> list_stations() const;
    Result<MultiDutRunReport> run_parallel_stations();

private:
    Result<void> reload_active_snapshot_from_store();

    std::unique_ptr<IRfDevice> device_;
    std::shared_ptr<ICalibrationStore> cal_store_;
    StandardRegistry standards_;
    ThreadPool pool_;

    mutable std::mutex state_mu_;
    VsaConfig vsa_cfg_;
    VsgConfig vsg_cfg_;
    std::optional<IdealBasebandWaveform> loaded_waveform_;
    std::map<std::string, MeasurementResult> last_results_;
    std::map<std::string, StationBinding> stations_;
};

} // namespace astrolabe
