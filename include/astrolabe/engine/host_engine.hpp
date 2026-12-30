#pragma once

#include <astrolabe/cal/calibration_store.hpp>
#include <astrolabe/core/aligned_pool.hpp>
#include <astrolabe/core/thread_pool.hpp>
#include <astrolabe/core/types.hpp>
#include <astrolabe/hal/rf_device.hpp>
#include <astrolabe/plugin/standard_module.hpp>

#include <atomic>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <span>
#include <string>
#include <utility>
#include <vector>

namespace astrolabe {

namespace engine_detail {
struct StationPlan;
struct ParallelSchedulePlan;
} // namespace engine_detail

struct StationBinding {
    std::string name;
    std::vector<std::size_t> channels;
    std::string standard_prefix{"GPRF"};
    double center_freq_hz{5.18e9};
    ParameterMap params;
    std::string fixture_id;
    std::optional<VsaConfig> vsa_override;
    ParameterMap inst_default_params;
};

struct MultiDutRunReport {
    bool executed_in_parallel{false};
    std::string arbitration_note;
    std::vector<std::pair<std::string, MeasurementResult>> station_results;
};

struct VsaCalMeasureReport {
    std::size_t channel{0};
    double freq_hz{0.0};
    double gain_db{0.0};
    double sg_power_dbm{0.0};
    double ext_loss_db{0.0};
    double port_ref_dbm{0.0};     // sg_power_dbm - ext_loss_db
    double raw_measured_dbm{0.0}; // uncalibrated SDR reading
    double offset_db{0.0};        // port_ref_dbm - raw_measured_dbm
    bool gain_saturated{false};   // True = usable linear gain sweep on this band is complete
    std::optional<double> max_linear_gain_db;
};

struct VsgCalMeasureReport {
    std::size_t channel{0};
    double freq_hz{0.0};
    double gain_db{0.0};
    double target_power_dbm{0.0}; // VSG:POW or nominal power at locked gain_db
    double ext_loss_db{0.0};
    double sa_measured_dbm{0.0};  // external spectrum analyzer / power meter reading
    double port_actual_dbm{0.0};  // sa_measured_dbm + ext_loss_db
    double offset_db{0.0};        // target_power_dbm - port_actual_dbm
    bool gain_saturated{false};   // True = usable linear gain sweep on this band is complete
    std::optional<double> max_linear_gain_db;
};

struct FreqCalMeasureReport {
    std::size_t channel{0};
    double freq_hz{0.0};
    double expected_offset_hz{0.0};
    double measured_bb_hz{0.0};
    double freq_ppm{0.0};         // (expected_offset_hz - measured_bb_hz) / freq_hz * 1e6
};

// Core Host Orchestrator:
// Wires IRfDevice, ICalibrationStore, StandardRegistry, and VSA/VSG pipelines.
// Strictly decoupled: NEVER imports concrete hardware or concrete standard modules!
class HostEngine {
public:
    HostEngine(std::unique_ptr<IRfDevice> device,
               std::shared_ptr<ICalibrationStore> cal_store,
               std::size_t worker_threads = 0);
    ~HostEngine();

    HostEngine(const HostEngine&) = delete;
    HostEngine& operator=(const HostEngine&) = delete;

    // Load active calibration + fixture losses from store and publish initial RCU snapshot.
    [[nodiscard]] Result<void> initialize();

    // Accessors
    [[nodiscard]] IRfDevice& device() noexcept { return *device_; }
    [[nodiscard]] const IRfDevice& device() const noexcept { return *device_; }
    [[nodiscard]] StandardRegistry& standards() noexcept { return standards_; }
    [[nodiscard]] const StandardRegistry& standards() const noexcept { return standards_; }
    [[nodiscard]] ICalibrationStore& calibration_store() noexcept { return *cal_store_; }
    [[nodiscard]] const ICalibrationStore& calibration_store() const noexcept { return *cal_store_; }
    [[nodiscard]] static const char* dsp_fft_backend_name() noexcept;
    [[nodiscard]] static const char* dsp_simd_arch_name() noexcept;

    // VSA & VSG configuration (pure value-type atomic patchers; never invoke external callbacks under lock)
    struct TxStopEpochs {
        std::uint64_t global_epoch{0};
        std::vector<std::uint64_t> channel_epochs;
        const std::atomic<std::uint64_t>* ctx_abort_epoch{nullptr};
        std::uint64_t expected_ctx_abort_epoch{0};
    };

    struct TxLaunchOutcome {
        std::vector<std::size_t> launched_channels;
        bool hw_committed{false};
        bool hw_rolled_back{false};
        std::uint64_t hw_launch_seq{0};
    };

    [[nodiscard]] VsaConfig vsa_config() const;
    void set_vsa_config(const VsaConfig& cfg);
    void patch_vsa_config(const VsaConfigPatch& patch);

    [[nodiscard]] VsgConfig vsg_config() const;
    [[nodiscard]] VsgConfig vsg_config_snapshot() const;
    void set_vsg_config(const VsgConfig& cfg);
    void patch_vsg_config(const VsgConfigPatch& patch);
    struct GlobalTxOwnershipSnapshot {
        std::vector<std::size_t> global_active_channels;
        std::vector<std::size_t> global_engine_channels;
        std::vector<std::uint64_t> channel_launch_seqs;
        bool engine_originated{false};
    };

    [[nodiscard]] std::vector<std::size_t> global_active_tx_channels() const;
    [[nodiscard]] std::vector<std::size_t> global_engine_tx_channels() const;
    [[nodiscard]] GlobalTxOwnershipSnapshot snapshot_global_tx_ownership() const;
    [[nodiscard]] bool global_tx_is_engine_originated() const;
    [[nodiscard]] bool global_tx_is_engine_originated_snapshot() const;
    [[nodiscard]] TxStopEpochs snapshot_tx_stop_epochs() const;
    [[nodiscard]] bool tx_stop_epochs_advanced(const TxStopEpochs& snap,
                                               std::span<const std::size_t> target_chs) const;
    [[nodiscard]] std::vector<std::pair<std::size_t, std::uint64_t>> tx_channel_launch_seqs(
        std::span<const std::size_t> channels) const;

    void reset();

    // Calibration orchestration & zero-restart atomic hot-reload
    [[nodiscard]] Result<void> record_calibration_point(const CalibrationPoint& pt);
    [[nodiscard]] Result<CalRecordStatus> record_calibration_point_with_status(
        const CalibrationPoint& pt);
    [[nodiscard]] Result<void> clear_staged_calibration();
    [[nodiscard]] Result<std::uint64_t> commit_calibration();
    [[nodiscard]] Result<std::uint64_t> activate_calibration_version(std::uint64_t version);
    [[nodiscard]] std::size_t staged_calibration_point_count() const noexcept {
        return staged_cal_points_.load(std::memory_order_acquire);
    }

    // Host-driven automatic hardware calibration (with external cable/fixture loss compensation):
    // - VSA: external signal generator power -> Host captures raw IQ, subtracts external loss,
    //        computes & stages VSA hardware offset automatically.
    // - VSG: Host transmits raw uncalibrated CW -> external spectrum analyzer reading fed back ->
    //        Host adds external loss, compares against VSG:POW, computes & stages VSG offset.
    // - FREQ: Host captures raw uncalibrated CW -> measures sub-Hz frequency offset -> stages PPM.
    [[nodiscard]] std::optional<double> cal_vsa_loss_override() const;
    void set_cal_vsa_loss_override(std::optional<double> loss_db);
    [[nodiscard]] std::optional<double> cal_vsg_loss_override() const;
    void set_cal_vsg_loss_override(std::optional<double> loss_db);
    [[nodiscard]] double effective_cal_vsa_loss_db_for(
        const VsaConfig& cfg,
        std::optional<double> cal_override_db = std::nullopt) const;
    [[nodiscard]] double effective_cal_vsg_loss_db_for(
        const VsgConfig& cfg,
        std::optional<double> cal_override_db = std::nullopt) const;

    [[nodiscard]] Result<VsaCalMeasureReport> calibrate_vsa_measure_with_config(
        VsaConfig cfg,
        double sg_power_dbm,
        std::optional<double> ext_loss_override_db = std::nullopt,
        std::optional<double> hw_gain_override_db = std::nullopt);
    [[nodiscard]] Result<VsaCalMeasureReport> calibrate_vsa_measure(
        double sg_power_dbm,
        std::optional<double> ext_loss_override_db = std::nullopt,
        std::optional<double> hw_gain_override_db = std::nullopt);

    [[nodiscard]] Result<FreqCalMeasureReport> calibrate_freq_ppm_measure_with_config(
        VsaConfig cfg,
        double expected_tone_offset_hz = 0.0);
    [[nodiscard]] Result<FreqCalMeasureReport> calibrate_freq_ppm_measure(
        double expected_tone_offset_hz = 0.0);

    [[nodiscard]] Result<void> start_vsg_cal_cw_with_config(
        VsgConfig cfg,
        double tone_offset_hz = 0.0,
        std::optional<double> hw_gain_override_db = std::nullopt,
        const TxStopEpochs* external_stop_epochs = nullptr,
        bool update_global_playing = false,
        TxLaunchOutcome* outcome_out = nullptr);
    [[nodiscard]] Result<void> start_vsg_cal_cw(
        double tone_offset_hz = 0.0,
        std::optional<double> hw_gain_override_db = std::nullopt,
        const TxStopEpochs* external_stop_epochs = nullptr);
    [[nodiscard]] Result<VsgCalMeasureReport> calibrate_vsg_measure_with_config(
        VsgConfig cfg,
        double sa_measured_dbm,
        std::optional<double> ext_loss_override_db = std::nullopt,
        std::optional<double> hw_gain_override_db = std::nullopt);
    [[nodiscard]] Result<VsgCalMeasureReport> calibrate_vsg_measure(
        double sa_measured_dbm,
        std::optional<double> ext_loss_override_db = std::nullopt,
        std::optional<double> hw_gain_override_db = std::nullopt);

    // Fixture path loss & multi-fixture switching (immediately recompiles & hot-swaps active snapshot!)
    [[nodiscard]] std::string active_fixture() const;
    [[nodiscard]] Result<void> set_active_fixture(const std::string& fixture_id);
    [[nodiscard]] Result<std::vector<std::string>> list_fixtures() const;

    [[nodiscard]] Result<void> upsert_fixture_loss(const FixturePathLossPoint& pt);
    [[nodiscard]] Result<void> upsert_fixture_losses(const std::vector<FixturePathLossPoint>& pts);
    [[nodiscard]] Result<void> replace_fixture_losses(
        const std::string& port_id,
        const std::string& fixture_id,
        const std::vector<FixturePathLossPoint>& pts);
    [[nodiscard]] Result<void> clear_fixture_losses(const std::string& port_id = "",
                                                    const std::string& fixture_id = "");
    [[nodiscard]] Result<std::vector<FixturePathLossPoint>> load_fixture_losses(
        const std::string& port_id = "",
        const std::string& fixture_id = "") const;

    // Query effective RX/TX path loss (dB) considering per-test override -> active fixture loss table.
    [[nodiscard]] double effective_vsa_loss_db(std::size_t channel_pos = 0) const;
    [[nodiscard]] double effective_vsg_loss_db(std::size_t channel_pos = 0) const;
    [[nodiscard]] double effective_vsa_loss_db_for(const VsaConfig& cfg,
                                                   std::size_t channel_pos = 0) const;
    [[nodiscard]] double effective_vsg_loss_db_for(const VsgConfig& cfg,
                                                   std::size_t channel_pos = 0) const;

    // Execute a standard measurement (e.g. "GPRF", "BT", "WIFI", or external C-ABI plugin)
    [[nodiscard]] Result<MeasurementResult> initiate_measurement(const std::string& standard_prefix,
                                                                 const ParameterMap& params = {});
    // Isolated per-INST execution using an explicit VsaConfig (does not mutate global state).
    [[nodiscard]] Result<MeasurementResult> initiate_measurement_with_config(
        VsaConfig cfg,
        const std::string& standard_prefix,
        const ParameterMap& params = {});

    [[nodiscard]] std::optional<MeasurementResult> last_result(
        const std::string& standard_prefix) const;
    [[nodiscard]] std::shared_ptr<const MeasurementResult> last_result_ptr(
        const std::string& standard_prefix) const;
    [[nodiscard]] std::vector<std::pair<std::string, std::shared_ptr<const MeasurementResult>>>
    all_last_results_ptrs() const;

    // Adaptive segmented spectrum capture
    [[nodiscard]] Result<SpectrumTrace> capture_stitched_spectrum(
        double center_freq_hz,
        double total_span_hz,
        double rbw_hz = 100e3,
        const std::optional<double>& loss_override_db = std::nullopt);
    [[nodiscard]] Result<SpectrumTrace> capture_stitched_spectrum_with_config(
        const VsaConfig& base_cfg,
        double center_freq_hz,
        double total_span_hz,
        double rbw_hz = 100e3,
        const std::optional<double>& loss_override_db = std::nullopt);

    // Capture a stitched spectrum and evaluate standard-specific Spectral Mask (e.g. WIFI)
    [[nodiscard]] Result<MeasurementResult> run_stitched_mask(const std::string& standard_prefix,
                                                              double total_span_hz,
                                                              double rbw_hz,
                                                              const ParameterMap& params);
    [[nodiscard]] Result<MeasurementResult> run_stitched_mask_with_config(
        const VsaConfig& base_cfg,
        const std::string& standard_prefix,
        double total_span_hz,
        double rbw_hz,
        const ParameterMap& params);

    // Waveform generation, SigMF file management & zero-copy TX playback
    [[nodiscard]] Result<std::string> generate_waveform_file(const std::string& path_or_stem,
                                                             const std::string& standard_prefix,
                                                             const ParameterMap& gen_params);
    [[nodiscard]] Result<std::pair<std::string, std::shared_ptr<const IdealBasebandWaveform>>>
    generate_waveform_file_isolated(const std::string& path_or_stem,
                                    const std::string& standard_prefix,
                                    const ParameterMap& gen_params);
    [[nodiscard]] Result<void> load_waveform_file(const std::string& path_or_stem);
    [[nodiscard]] Result<std::shared_ptr<const IdealBasebandWaveform>> load_waveform_file_isolated(
        const std::string& path_or_stem);
    [[nodiscard]] Result<void> play_loaded_waveform(
        const ParameterMap& play_params = {},
        const TxStopEpochs* external_stop_epochs = nullptr);
    [[nodiscard]] Result<void> start_tx_with_config(
        std::shared_ptr<const IdealBasebandWaveform> waveform,
        VsgConfig cfg,
        const ParameterMap& play_params = {},
        const TxStopEpochs* external_stop_epochs = nullptr,
        bool update_global_playing = false,
        TxLaunchOutcome* outcome_out = nullptr);
    [[nodiscard]] Result<void> generate_and_play(
        const std::string& standard_prefix,
        const ParameterMap& gen_params,
        const TxStopEpochs* external_stop_epochs = nullptr);
    [[nodiscard]] Result<std::shared_ptr<const IdealBasebandWaveform>> generate_and_play_with_config(
        VsgConfig cfg,
        const std::string& standard_prefix,
        const ParameterMap& gen_params,
        const TxStopEpochs* external_stop_epochs = nullptr,
        bool update_global_playing = false,
        TxLaunchOutcome* outcome_out = nullptr);
    [[nodiscard]] Result<void> stop_tx();
    [[nodiscard]] Result<void> stop_tx_channels(std::span<const std::size_t> channels);
    [[nodiscard]] Result<void> stop_tx_channels_if_owned(
        std::span<const std::pair<std::size_t, std::uint64_t>> expected_ch_seqs);
    [[nodiscard]] bool has_loaded_waveform() const;
    [[nodiscard]] std::optional<IdealBasebandWaveform> loaded_waveform() const;
    [[nodiscard]] std::shared_ptr<const IdealBasebandWaveform> loaded_waveform_ptr() const;
    void set_loaded_waveform_ptr(std::shared_ptr<const IdealBasebandWaveform> wf);

    // Multi-DUT virtual station bindings & LO-conflict-aware parallel execution
    static constexpr std::size_t kMaxStations = 64;
    [[nodiscard]] Result<void> bind_station(const std::string& station_name,
                                            const std::vector<std::size_t>& channels);
    [[nodiscard]] Result<void> unbind_station(const std::string& station_name);
    void clear_stations();
    [[nodiscard]] Result<void> configure_station(const std::string& station_name,
                                                 const std::string& standard_prefix,
                                                 double center_freq_hz,
                                                 const ParameterMap& params = {});
    void sync_station_inst_context(const std::string& station_name,
                                   std::optional<VsaConfig> vsa_override,
                                   std::string fixture_id,
                                   ParameterMap inst_default_params);
    [[nodiscard]] std::vector<StationBinding> list_stations() const;
    [[nodiscard]] Result<MultiDutRunReport> run_parallel_stations();

private:
    struct ActiveRxLease {
        std::uint64_t id{0};
        std::vector<std::size_t> channels;
        double center_freq_hz{0.0};
        double sample_rate_hz{0.0};
        double bandwidth_hz{0.0};
    };

    [[nodiscard]] Result<void> reload_active_snapshot_from_store_locked(
        bool hydrate_calibrator = false);
    [[nodiscard]] Result<CalibratedIqBurst> capture_burst_arbitrated(const VsaConfig& cfg,
                                                                     bool raw_uncalibrated);
    [[nodiscard]] Result<CalibratedIqBurst> capture_calibrated_burst_arbitrated(
        const VsaConfig& cfg);
    [[nodiscard]] Result<MeasurementResult> run_single_burst_measurement(
        const VsaConfig& cfg,
        const IStandardModule& mod,
        const std::string& std_key,
        const SignalCharacteristics& sig_char,
        const ParameterMap& params);
    [[nodiscard]] Result<MeasurementResult> run_multi_burst_measurement(
        const VsaConfig& cfg,
        const std::shared_ptr<IStandardModule>& mod,
        const std::string& std_key,
        const SignalCharacteristics& sig_char,
        const ParameterMap& params,
        std::size_t count);
    [[nodiscard]] Result<SpectrumTrace> capture_stitched_spectrum_impl(
        const VsaConfig& base_cfg,
        double center_freq_hz,
        double total_span_hz,
        double rbw_hz,
        const std::optional<double>& loss_override_db,
        double* primary_hw_gain_db_out,
        std::uint64_t* primary_cal_ver_out = nullptr);
    [[nodiscard]] TxStopEpochs snapshot_tx_stop_epochs_locked() const;
    [[nodiscard]] bool is_global_tx_active_on_hw(
        const VsgConfig& cfg,
        std::span<const std::size_t> active_chs) const;
    [[nodiscard]] std::vector<std::pair<std::size_t, std::uint64_t>> snapshot_ch_seqs_locked(
        std::span<const std::size_t> channels) const;
    void reconcile_global_tx_liveness(
        std::span<const std::pair<std::size_t, std::uint64_t>> rem_ch_seqs,
        std::uint64_t start_seq,
        bool had_tracked_chs,
        const VsgConfig& cfg_copy);
    void reconcile_global_tx_after_channel_stop(
        std::span<const std::size_t> stopped_chs);
    void reconcile_global_tx_after_failed_start(
        std::span<const std::size_t> target_chs,
        bool update_global_playing);
    void finish_tx_stop_fence() noexcept;
    [[nodiscard]] Result<std::shared_ptr<const IdealBasebandWaveform>> generate_tx_waveform_for_std(
        const std::string& standard_prefix,
        const ParameterMap& gen_params,
        VsgConfig& cfg);
    void clear_global_tx_state_locked() noexcept;
    std::size_t erase_global_tx_channels_locked(std::span<const std::size_t> chs);
    [[nodiscard]] bool global_tx_is_engine_originated_locked() const noexcept;
    [[nodiscard]] bool tx_stop_epochs_advanced_locked(
        const TxStopEpochs& snap,
        std::span<const std::size_t> target_chs,
        bool& global_stopped_out) const noexcept;
    [[nodiscard]] std::vector<std::size_t> expand_target_tx_channels(
        const IdealBasebandWaveform* wf,
        const VsgConfig& cfg) const;
    [[nodiscard]] bool commit_tx_launch_state_locked(
        std::shared_ptr<const IdealBasebandWaveform> wf,
        const std::vector<std::size_t>& target_chs,
        const TxStopEpochs& start_epochs,
        bool update_global_playing,
        bool store_loaded_wf,
        bool engine_originated,
        TxLaunchOutcome* outcome_out,
        bool& global_stopped_out,
        std::vector<std::pair<std::size_t, std::uint64_t>>& takeover_rem_out,
        std::uint64_t& takeover_start_seq_out);
    [[nodiscard]] Result<void> launch_tx_waveform_checked(
        std::shared_ptr<const IdealBasebandWaveform> wf,
        const VsgConfig& cfg,
        const TxStopEpochs& start_epochs,
        bool update_global_playing,
        bool store_loaded_wf,
        bool engine_originated = false,
        TxLaunchOutcome* outcome_out = nullptr);
    [[nodiscard]] Result<std::vector<std::pair<std::string, MeasurementResult>>>
    run_parallel_wideband_stations(engine_detail::ParallelSchedulePlan& sched,
                                   const VsaConfig& base_cfg);
    [[nodiscard]] Result<std::vector<std::pair<std::string, MeasurementResult>>>
    run_serialized_stations(std::span<engine_detail::StationPlan> plans);

    // Owned/shared runtime subsystems (thread-safe internally; lifetime outlives pool_).
    std::unique_ptr<IRfDevice> device_;
    std::shared_ptr<ICalibrationStore> cal_store_;
    StandardRegistry standards_;
    AlignedSlabPool<ComplexF> ddc_slab_pool_;

    // RX RF hardware arbiter: permits concurrent captures on non-conflicting channels/LO banks
    // while transparently serializing overlapping physical channels or conflicting LO/rate retunes.
    mutable std::mutex rx_arb_mu_;
    std::condition_variable rx_arb_cv_;
    std::vector<ActiveRxLease> active_rx_leases_; // Guarded by rx_arb_mu_.
    std::uint64_t next_rx_lease_id_{1};           // Guarded by rx_arb_mu_.

    // Outer operation mutexes (strict lock hierarchy: {tx_op_mu_, cal_op_mu_} -> state_mu_).
    // tx_op_mu_ serializes concurrent TX start calls; stop_tx / stop_tx_channels / reset bypass
    // tx_op_mu_ via tx_global_stop_epoch_ & tx_channel_stop_epoch_ so emergency RF halts never block!
    mutable std::mutex tx_op_mu_;
    mutable std::mutex cal_op_mu_;
    mutable std::mutex state_mu_;
    std::condition_variable tx_stop_cv_;
    VsaConfig vsa_cfg_;                                              // Guarded by state_mu_.
    VsgConfig vsg_cfg_;                                              // Guarded by state_mu_.
    std::vector<std::size_t> global_active_tx_channels_;             // Guarded by state_mu_.
    std::vector<std::size_t> global_engine_tx_channels_;             // Subset of global_active_tx_channels_; guarded by state_mu_.
    bool global_tx_engine_untracked_{false};                         // Fallback when playing=true with empty tracked channels; guarded by state_mu_.
    std::uint64_t tx_global_start_seq_{0};                           // Guarded by state_mu_.
    std::uint64_t tx_hw_launch_seq_{0};                              // Guarded by state_mu_.
    std::vector<std::uint64_t> tx_channel_launch_seq_;               // Guarded by state_mu_.
    std::size_t tx_stops_in_flight_{0};                              // Guarded by state_mu_.
    std::uint64_t tx_global_stop_epoch_{0};                          // Guarded by state_mu_.
    std::vector<std::uint64_t> tx_channel_stop_epoch_;               // Guarded by state_mu_.
    std::optional<double> cal_vsa_loss_override_db_;                 // Guarded by state_mu_.
    std::optional<double> cal_vsg_loss_override_db_;                 // Guarded by state_mu_.
    std::shared_ptr<const IdealBasebandWaveform> loaded_waveform_;   // Guarded by state_mu_.
    std::map<std::string, std::shared_ptr<const MeasurementResult>> last_results_; // Guarded by state_mu_.
    std::map<std::string, std::shared_ptr<const MeasurementResult>>
        last_station_results_;                                       // Guarded by state_mu_.
    std::map<std::string, StationBinding> stations_;                 // Guarded by state_mu_.
    std::string active_fixture_id_{"DEFAULT"};                       // Guarded by state_mu_.
    std::atomic<std::size_t> staged_cal_points_{0};                  // Acq/rel atomic counter.

    // Declared LAST so C++ destroys ThreadPool FIRST, joining all workers before
    // ddc_slab_pool_, standards_, cal_store_, or device_ are torn down!
    ThreadPool pool_;
};

} // namespace astrolabe
