#pragma once

#include <astrolabe/engine/host_engine.hpp>
#include <astrolabe/scpi/scpi_parser.hpp>

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace astrolabe::scpi {

// Endpoint binding configuration mapping a TCP port / HiSLIP subaddress to an isolated INST context.
struct InstEndpointConfig {
    std::string inst_id{"GLOBAL"};              // e.g. "GLOBAL", "INST1", "INST2", "INST3", "INST4"
    std::vector<std::size_t> physical_channels; // Empty = unrestricted (GLOBAL); e.g. {0}, {1}, {2,3}
    std::uint16_t bound_port{0};                // Bound TCP port (informational for SYST:INST?)
};

struct InstResultSummary {
    std::string standard;
    bool pass{true};
    std::uint64_t timestamp_ms{0};
    double center_freq_hz{0.0};
    std::string headline_metric;
};

struct InstStateSnapshot {
    std::string inst_id{"GLOBAL"};
    bool is_global{true};
    std::vector<std::size_t> physical_channels;
    std::uint16_t bound_port{0};
    VsaConfig vsa_cfg;
    VsgConfig vsg_cfg;
    std::string effective_fixture{"DEFAULT"};
    double effective_vsa_loss_db{0.0};
    double effective_vsg_loss_db{0.0};
    bool tx_active{false};
    bool cal_vsg_cw_active{false};
    std::optional<double> cal_vsa_loss_override_db;
    std::optional<double> cal_vsg_loss_override_db;
    std::optional<double> cal_vsg_cw_gain_override_db;
    bool has_loaded_waveform{false};
    std::string loaded_waveform_standard;
    std::string loaded_waveform_desc;
    double loaded_waveform_sample_rate_hz{0.0};
    double loaded_waveform_bw_hz{0.0};
    double loaded_waveform_papr_db{0.0};
    bool has_stitched_spectrum{false};
    std::map<std::string, ParameterMap> standard_params;
    std::vector<std::string> error_queue;
    std::vector<InstResultSummary> available_results;
};

struct MeasurementHistoryEntry {
    std::uint64_t id{0};
    std::uint64_t timestamp_ms{0};
    std::string inst_id;
    std::string standard;
    bool pass{true};
    double center_freq_hz{0.0};
    std::string headline_metric;
    std::shared_ptr<const MeasurementResult> result;
};

struct RouterChangeEvent {
    std::uint64_t seq{0};
    std::string kind;
    std::string inst_id;
    std::string standard;
};

// Thread-safe SCPI-1999 command router delegating to HostEngine and StandardRegistry.
// Supports both the default GLOBAL endpoint and isolated per-INST endpoints (each bound to its
// own TCP port or HiSLIP subaddress with independent VSA/VSG config, fixture, waveforms,
// standard params, results, and error queue).
class ScpiRouter {
public:
    explicit ScpiRouter(HostEngine& engine);

    [[nodiscard]] HostEngine& engine() noexcept { return engine_; }
    [[nodiscard]] const HostEngine& engine() const noexcept { return engine_; }

    // Register or update an isolated INST endpoint (e.g. INST1 -> ch 0 on port 5101).
    [[nodiscard]] Result<void> register_inst(const InstEndpointConfig& cfg);
    [[nodiscard]] bool has_inst(std::string_view inst_id) const;
    [[nodiscard]] std::vector<InstEndpointConfig> list_inst_endpoints() const;

    // Process one SCPI command line on the default GLOBAL context.
    [[nodiscard]] std::optional<std::string> execute_line(std::string_view line);

    // Process one SCPI command line on a specific isolated INST context (empty = GLOBAL).
    [[nodiscard]] std::optional<std::string> execute_line(std::string_view line,
                                                          std::string_view inst_id);

    // Check whether every command in a SCPI line is strictly read-only and safe to run
    // without mutating engine/hardware state or popping the live ATE error queue.
    [[nodiscard]] bool is_read_only_line(std::string_view line) const;

    // Process a strictly read-only SCPI query line without mutating the live ATE error queue.
    // Rejects any non-read-only line and returns std::nullopt without executing it.
    [[nodiscard]] std::optional<std::string> execute_read_only_line(std::string_view line,
                                                                    std::string_view inst_id);

    // Thread-safe structured inspection & control APIs for embedded Web UI / telemetry monitors.
    [[nodiscard]] Result<InstStateSnapshot> snapshot_inst(std::string_view inst_id) const;
    [[nodiscard]] std::shared_ptr<const MeasurementResult> last_result_for(
        std::string_view inst_id,
        std::string_view std_prefix) const;
    [[nodiscard]] std::optional<SpectrumTrace> last_spectrum_for(std::string_view inst_id) const;
    [[nodiscard]] std::vector<MeasurementHistoryEntry> recent_history(
        std::string_view inst_id = "",
        std::size_t limit = 30) const;
    [[nodiscard]] std::shared_ptr<const MeasurementResult> history_result_by_id(
        std::uint64_t id,
        std::string_view inst_id = "") const;
    [[nodiscard]] bool has_errors(std::string_view inst_id = "GLOBAL") const;
    [[nodiscard]] std::uint8_t status_byte(std::string_view inst_id = "GLOBAL") const;

    [[nodiscard]] Result<void> patch_inst_vsa(std::string_view inst_id,
                                              const VsaConfigPatch& patch);
    [[nodiscard]] Result<void> patch_inst_vsg(std::string_view inst_id,
                                              const VsgConfigPatch& patch);
    [[nodiscard]] Result<void> set_inst_fixture(std::string_view inst_id,
                                                const std::string& fixture_id);
    [[nodiscard]] Result<void> set_inst_standard_params(std::string_view inst_id,
                                                        std::string_view std_prefix,
                                                        const ParameterMap& params,
                                                        bool replace = false);
    [[nodiscard]] Result<MeasurementResult> initiate_inst_measurement(
        std::string_view inst_id,
        std::string_view std_prefix,
        const ParameterMap& extra_params = {});
    [[nodiscard]] Result<MeasurementResult> run_inst_stitched_mask(
        std::string_view inst_id,
        std::string_view std_prefix,
        double total_span_hz,
        double rbw_hz,
        const ParameterMap& extra_params = {});
    [[nodiscard]] Result<SpectrumTrace> capture_inst_stitched_spectrum(
        std::string_view inst_id,
        double total_span_hz,
        double rbw_hz,
        const std::optional<double>& loss_override_db = std::nullopt);
    [[nodiscard]] Result<void> start_inst_vsg(std::string_view inst_id,
                                              std::string_view std_prefix = "",
                                              const ParameterMap& params = {});
    [[nodiscard]] Result<void> stop_inst_vsg(std::string_view inst_id);
    [[nodiscard]] Result<void> set_inst_cal_cw(
        std::string_view inst_id,
        bool enable,
        double tone_offset_hz = 0.0,
        std::optional<double> hw_gain_override_db = std::nullopt);
    [[nodiscard]] Result<void> load_inst_waveform(std::string_view inst_id,
                                                  const std::string& path);
    [[nodiscard]] Result<void> clear_inst_errors(std::string_view inst_id);
    [[nodiscard]] Result<void> reset_inst(std::string_view inst_id);
    [[nodiscard]] Result<void> emergency_stop_all_rf();
    [[nodiscard]] Result<MultiDutRunReport> run_parallel_stations_and_record();

    // Lightweight change event stream (for Web SSE without polling DSP hot paths)
    void notify_change(std::string kind,
                       std::string inst_id = "GLOBAL",
                       std::string standard = "");
    void wake_event_waiters();
    [[nodiscard]] std::uint64_t event_seq() const noexcept;
    [[nodiscard]] bool wait_for_event(std::uint64_t last_seq,
                                      std::chrono::milliseconds timeout,
                                      const std::atomic<bool>& running,
                                      RouterChangeEvent& out,
                                      const std::atomic<bool>* stop_flag = nullptr) const;

private:
    struct InstContext {
        std::string inst_id{"GLOBAL"};
        bool is_global{false};
        // Guarded by state_mu.
        std::vector<std::size_t> physical_channels;
        std::uint16_t bound_port{0};

        // Lock hierarchy: never acquire err_mu or HostEngine locks while holding state_mu.
        mutable std::mutex state_mu;
        // Guards error_queue, esr, ese, and sre.
        mutable std::mutex err_mu;
        VsaConfig vsa_cfg;
        bool vsa_explicitly_modified{false};
        VsgConfig vsg_cfg;
        std::vector<std::size_t> active_tx_channels;
        std::string active_tx_standard;
        ParameterMap active_tx_params;
        std::uint64_t tx_stop_seq{0}; // Incremented on stop/reset to reject stale TX-start flags.
        std::optional<double> cal_vsa_loss_override_db;
        std::optional<double> cal_vsg_loss_override_db;
        std::optional<double> cal_vsg_cw_gain_override_db;
        double cal_vsg_cw_tone_offset_hz{0.0};
        bool cal_vsg_cw_active{false};
        std::string fixture_id; // Empty = follow global active fixture
        std::shared_ptr<const IdealBasebandWaveform> loaded_waveform;
        std::map<std::string, ParameterMap> standard_params;
        std::map<std::string, std::shared_ptr<const MeasurementResult>> last_results;
        std::optional<SpectrumTrace> last_spectrum;
        std::deque<std::string> error_queue;
        std::uint8_t esr{0};
        std::uint8_t ese{0};
        std::uint8_t sre{0};
    };

    [[nodiscard]] std::shared_ptr<InstContext> resolve_context(std::string_view inst_id) const;
    [[nodiscard]] static std::uint8_t compute_status_byte(const InstContext& ctx);
    [[nodiscard]] bool is_ctx_tx_active(const InstContext& ctx) const;
    [[nodiscard]] std::vector<std::size_t> expand_inst_tx_channels(
        const IdealBasebandWaveform* wf,
        const VsgConfig& cfg) const;
    [[nodiscard]] ParameterMap seed_inst_standard_params(const InstContext& ctx,
                                                         const std::string& std_key,
                                                         const ParameterMap& extra_params) const;
    [[nodiscard]] Result<void> launch_ctx_tx_source(
        const InstContext& ctx,
        const VsgConfig& cfg,
        std::shared_ptr<const IdealBasebandWaveform>& wf,
        const std::string& target_std,
        const ParameterMap& params,
        std::shared_ptr<const IdealBasebandWaveform>& gen_wf_out);
    void finalize_tx_launch(InstContext& ctx,
                            std::uint64_t seq_before,
                            const VsgConfig& cfg,
                            const std::vector<std::size_t>& launched_chs,
                            std::shared_ptr<const IdealBasebandWaveform> generated_wf);
    [[nodiscard]] Result<void> retune_active_tx_if_needed(InstContext& ctx,
                                                          bool clear_loss_params = false,
                                                          bool clear_fixture_param = false,
                                                          bool sync_cw_gain = false);
    [[nodiscard]] Result<void> retune_after_fixture_change(InstContext& ctx);
    [[nodiscard]] Result<void> stop_ctx_tx(InstContext& ctx);
    [[nodiscard]] bool resolve_cal_channel_arg(InstContext& ctx,
                                               std::string_view raw_arg,
                                               bool is_tx,
                                               const char* cmd_label,
                                               std::size_t& ch_out);
    void sync_stations_from_contexts();

    // Context-aware state accessors (GLOBAL delegates to HostEngine; INST<n> uses private state).
    [[nodiscard]] VsaConfig get_vsa_config(const InstContext& ctx) const;
    void patch_vsa_config(InstContext& ctx, const VsaConfigPatch& patch);
    [[nodiscard]] VsgConfig get_vsg_config(const InstContext& ctx) const;
    void patch_vsg_config(InstContext& ctx, const VsgConfigPatch& patch);
    [[nodiscard]] std::string effective_fixture(const InstContext& ctx) const;
    [[nodiscard]] std::string format_inst_summary(const InstContext& ctx) const;
    [[nodiscard]] Result<std::vector<std::size_t>> resolve_inst_channels(
        const InstContext& ctx,
        const std::vector<std::size_t>& requested,
        bool is_tx) const;
    [[nodiscard]] std::shared_ptr<const MeasurementResult> get_last_result_ptr(
        const InstContext& ctx,
        const std::string& std_prefix) const;

    // Modular SCPI subtree handlers (split across scpi_*_commands.cpp)
    void dispatch_resolved_command(InstContext& ctx,
                                   const ScpiCommand& resolved,
                                   std::vector<std::string>& responses,
                                   bool& mutated);
    bool handle_system_and_hw(InstContext& ctx,
                              const ScpiCommand& cmd,
                              std::optional<std::string>& out);
    bool handle_ieee488_common(InstContext& ctx,
                               const ScpiCommand& cmd,
                               std::optional<std::string>& out);
    bool handle_enable_register_cmd(InstContext& ctx,
                                    const ScpiCommand& cmd,
                                    bool is_ese,
                                    std::optional<std::string>& out);
    void reset_all_contexts_global();
    void reset_isolated_context(InstContext& ctx);
    bool handle_system_log(InstContext& ctx,
                           const ScpiCommand& cmd,
                           std::optional<std::string>& out);
    bool handle_hw_queries(const ScpiCommand& cmd, std::optional<std::string>& out);

    bool handle_route(InstContext& ctx, const ScpiCommand& cmd, std::optional<std::string>& out);
    bool handle_route_fixture_select(InstContext& ctx,
                                     const ScpiCommand& cmd,
                                     std::optional<std::string>& out);
    bool handle_route_fixture(InstContext& ctx,
                              const ScpiCommand& cmd,
                              std::optional<std::string>& out);
    bool handle_route_port_loss_mutate(InstContext& ctx,
                                       const ScpiCommand& cmd,
                                       const std::string& port_id,
                                       const std::string& active_fix);
    bool handle_route_port_loss(InstContext& ctx,
                                const ScpiCommand& cmd,
                                std::optional<std::string>& out);
    bool handle_route_inst(InstContext& ctx,
                           const ScpiCommand& cmd,
                           std::optional<std::string>& out);
    bool handle_route_inst_bind(InstContext& ctx,
                                const std::string& inst_tok,
                                const ScpiCommand& cmd);
    bool handle_route_inst_conf(InstContext& ctx,
                                const std::string& inst_tok,
                                const ScpiCommand& cmd);

    bool handle_calibration(InstContext& ctx,
                            const ScpiCommand& cmd,
                            std::optional<std::string>& out);
    bool handle_cal_vsa(InstContext& ctx, const ScpiCommand& cmd, std::optional<std::string>& out);
    bool handle_cal_vsa_loss(InstContext& ctx,
                             const ScpiCommand& cmd,
                             std::optional<std::string>& out);
    bool handle_cal_vsa_measure(InstContext& ctx,
                                const ScpiCommand& cmd,
                                std::optional<std::string>& out);
    bool handle_cal_vsa_point(InstContext& ctx, const ScpiCommand& cmd, bool is_offs);

    bool handle_cal_vsg(InstContext& ctx, const ScpiCommand& cmd, std::optional<std::string>& out);
    bool handle_cal_vsg_loss(InstContext& ctx,
                             const ScpiCommand& cmd,
                             std::optional<std::string>& out);
    bool handle_cal_vsg_cw(InstContext& ctx,
                           const ScpiCommand& cmd,
                           std::optional<std::string>& out);
    bool handle_cal_vsg_measure(InstContext& ctx,
                                const ScpiCommand& cmd,
                                std::optional<std::string>& out);
    bool handle_cal_vsg_point(InstContext& ctx, const ScpiCommand& cmd, bool is_offs);

    bool handle_cal_freq(InstContext& ctx, const ScpiCommand& cmd, std::optional<std::string>& out);
    bool handle_cal_iqdc(InstContext& ctx, const ScpiCommand& cmd, bool is_tx);

    bool handle_vsa(InstContext& ctx, const ScpiCommand& cmd, std::optional<std::string>& out);
    bool handle_vsa_basic_rf(InstContext& ctx,
                             const ScpiCommand& cmd,
                             std::optional<std::string>& out);
    bool handle_vsa_gain(InstContext& ctx, const ScpiCommand& cmd, std::optional<std::string>& out);
    bool handle_vsa_capture(InstContext& ctx,
                            const ScpiCommand& cmd,
                            std::optional<std::string>& out);
    bool handle_vsa_channels(InstContext& ctx,
                             const ScpiCommand& cmd,
                             std::optional<std::string>& out);
    bool handle_vsa_loss(InstContext& ctx, const ScpiCommand& cmd, std::optional<std::string>& out);
    bool handle_vsa_trigger(InstContext& ctx,
                            const ScpiCommand& cmd,
                            std::optional<std::string>& out);
    bool handle_vsa_mask(InstContext& ctx, const ScpiCommand& cmd, std::optional<std::string>& out);
    bool handle_vsa_spec_stitch(InstContext& ctx,
                                const ScpiCommand& cmd,
                                std::optional<std::string>& out);

    bool handle_vsg(InstContext& ctx, const ScpiCommand& cmd, std::optional<std::string>& out);
    bool handle_vsg_basic_rf(InstContext& ctx,
                             const ScpiCommand& cmd,
                             std::optional<std::string>& out);
    bool handle_vsg_gain(InstContext& ctx, const ScpiCommand& cmd, std::optional<std::string>& out);
    bool handle_vsg_channels(InstContext& ctx,
                             const ScpiCommand& cmd,
                             std::optional<std::string>& out);
    bool handle_vsg_loss(InstContext& ctx, const ScpiCommand& cmd, std::optional<std::string>& out);
    bool handle_vsg_waveform(InstContext& ctx,
                             const ScpiCommand& cmd,
                             std::optional<std::string>& out);
    bool handle_vsg_play(InstContext& ctx, const ScpiCommand& cmd, std::optional<std::string>& out);

    bool handle_standard(InstContext& ctx, const ScpiCommand& cmd, std::optional<std::string>& out);
    bool handle_standard_mode_or_conf(InstContext& ctx,
                                      const IStandardModule& mod,
                                      const std::string& std_key,
                                      const ScpiCommand& cmd,
                                      std::optional<std::string>& out);
    bool handle_standard_mask_stitch(InstContext& ctx,
                                     const IStandardModule& mod,
                                     const std::string& std_key,
                                     const ScpiCommand& cmd,
                                     std::optional<std::string>& out);
    bool handle_standard_initiate(InstContext& ctx,
                                  const IStandardModule& mod,
                                  const std::string& std_key,
                                  const ScpiCommand& cmd);

    bool handle_fetch(InstContext& ctx, const ScpiCommand& cmd, std::optional<std::string>& out);
    bool handle_fetch_spectrum_bin(InstContext& ctx, std::optional<std::string>& out);

    void push_error(InstContext& ctx, int scpi_code, const std::string& msg);
    [[nodiscard]] std::string pop_error(InstContext& ctx);
    void record_history(const std::string& inst_id,
                        const std::string& std_key,
                        std::shared_ptr<const MeasurementResult> result);
    [[nodiscard]] static std::string summarize_result_headline(const MeasurementResult& res);

    HostEngine& engine_;
    // Guards contexts_ map. Lock order: contexts_mu_ -> InstContext::state_mu.
    mutable std::mutex contexts_mu_;
    std::map<std::string, std::shared_ptr<InstContext>> contexts_;
    std::shared_ptr<InstContext> global_ctx_;

    // Guards next_history_id_ and history_.
    mutable std::mutex history_mu_;
    std::uint64_t next_history_id_{1};
    std::deque<MeasurementHistoryEntry> history_;

    // Guards event_ring_ and synchronizes event_cv_ waiters.
    mutable std::mutex event_mu_;
    mutable std::condition_variable event_cv_;
    std::atomic<std::uint64_t> event_seq_{0};
    std::deque<RouterChangeEvent> event_ring_;
};

} // namespace astrolabe::scpi
