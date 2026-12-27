#pragma once

#include <astrolabe/engine/host_engine.hpp>
#include <astrolabe/scpi/scpi_parser.hpp>

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <functional>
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

// Validate and canonicalize a fixture port mnemonic ("PORT1", "VSA1", "VSG1", ... up to max_ports).
[[nodiscard]] std::optional<std::string> validate_fixture_port_id(std::string_view raw_port_id,
                                                                  std::size_t max_ports = 64);

// Thread-safe SCPI-1999 command router delegating to HostEngine and StandardRegistry.
class ScpiRouter {
public:
    explicit ScpiRouter(HostEngine& engine);
    ~ScpiRouter();

    [[nodiscard]] HostEngine& engine() noexcept { return engine_; }
    [[nodiscard]] const HostEngine& engine() const noexcept { return engine_; }

    [[nodiscard]] Result<void> register_inst(const InstEndpointConfig& cfg);
    [[nodiscard]] bool has_inst(std::string_view inst_id) const;
    [[nodiscard]] std::vector<InstEndpointConfig> list_inst_endpoints() const;

    [[nodiscard]] std::optional<std::string> execute_line(std::string_view line);
    [[nodiscard]] std::optional<std::string> execute_line(std::string_view line,
                                                          std::string_view inst_id);
    [[nodiscard]] bool is_read_only_line(std::string_view line) const;
    [[nodiscard]] std::optional<std::string> execute_read_only_line(std::string_view line,
                                                                    std::string_view inst_id);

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
    [[nodiscard]] std::uint8_t read_serial_poll_stb(std::string_view inst_id = "GLOBAL");

    using SrqCallback = std::function<void(std::string_view inst_id, std::uint8_t stb)>;
    [[nodiscard]] std::uint64_t add_srq_listener(SrqCallback cb);
    void remove_srq_listener(std::uint64_t listener_id);
    void report_protocol_error(std::string_view inst_id, int scpi_code, std::string_view msg);

    [[nodiscard]] Result<void> patch_inst_vsa(std::string_view inst_id,
                                              const VsaConfigPatch& patch);
    [[nodiscard]] Result<void> patch_inst_vsg(std::string_view inst_id,
                                              const VsgConfigPatch& patch);
    [[nodiscard]] Result<void> set_inst_fixture(std::string_view inst_id,
                                                const std::string& fixture_id);
    [[nodiscard]] Result<void> notify_global_fixture_loss_changed(
        std::string_view fixture_id = "");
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
    struct InstContext;
    struct TxLaunchMeta;
    struct ScopedTxStopFence;
    struct ScopedTxInflightGuard;

    [[nodiscard]] std::shared_ptr<InstContext> resolve_context(std::string_view inst_id) const;
    [[nodiscard]] static std::uint8_t compute_base_stb_locked(const InstContext& ctx) noexcept;
    [[nodiscard]] static std::optional<std::uint8_t> update_rqs_locked(
        InstContext& ctx,
        bool force_new_event) noexcept;
    [[nodiscard]] static std::uint8_t compute_status_byte(const InstContext& ctx);
    void notify_srq(std::string_view inst_id, std::uint8_t stb);
    [[nodiscard]] bool is_ctx_tx_active(const InstContext& ctx) const;
    [[nodiscard]] std::vector<std::size_t> expand_inst_tx_channels(
        const IdealBasebandWaveform* wf,
        const VsgConfig& cfg) const;
    [[nodiscard]] ParameterMap seed_inst_standard_params(const InstContext& ctx,
                                                         const std::string& std_key,
                                                         const ParameterMap& extra_params) const;
    [[nodiscard]] std::uint64_t begin_tx_launch(InstContext& ctx,
                                                HostEngine::TxStopEpochs& eng_ep_out,
                                                VsgConfig* cfg_out = nullptr,
                                                std::shared_ptr<const IdealBasebandWaveform>* wf_out =
                                                    nullptr,
                                                bool is_cw = false);
    void clear_all_contexts_tx_state();
    void prune_other_contexts_tx_channels_locked(const InstContext* exclude,
                                                 std::span<const std::size_t> chs,
                                                 std::optional<std::uint64_t> owner_hw_seq);
    void prune_other_contexts_tx_channels(const InstContext* exclude,
                                          std::span<const std::size_t> chs,
                                          std::optional<std::uint64_t> owner_hw_seq = std::nullopt);
    [[nodiscard]] Result<void> launch_ctx_tx_source(
        const InstContext& ctx,
        const VsgConfig& cfg,
        std::shared_ptr<const IdealBasebandWaveform>& wf,
        const std::string& target_std,
        const ParameterMap& params,
        const HostEngine::TxStopEpochs& start_ep,
        std::shared_ptr<const IdealBasebandWaveform>& gen_wf_out,
        HostEngine::TxLaunchOutcome& outcome_out);
    enum class PostLaunchRetune : std::uint8_t { None, Deferred, Forced };

    [[nodiscard]] PostLaunchRetune finalize_tx_launch_once(
        InstContext& ctx,
        std::uint64_t gen_seq_before,
        const HostEngine::TxStopEpochs& start_ep,
        const HostEngine::TxLaunchOutcome& outcome,
        TxLaunchMeta meta,
        std::shared_ptr<const IdealBasebandWaveform> active_wf,
        std::shared_ptr<const IdealBasebandWaveform> generated_wf,
        std::span<const std::pair<std::size_t, std::uint64_t>> fallback_prev_ch_seqs = {});
    void finalize_tx_launch(InstContext& ctx,
                            std::uint64_t gen_seq_before,
                            const HostEngine::TxStopEpochs& start_ep,
                            const HostEngine::TxLaunchOutcome& outcome,
                            TxLaunchMeta meta,
                            std::shared_ptr<const IdealBasebandWaveform> active_wf,
                            std::shared_ptr<const IdealBasebandWaveform> generated_wf);
    void abort_tx_launch(InstContext& ctx,
                         std::uint64_t gen_seq_before,
                         bool allow_recovery = false);
    [[nodiscard]] bool is_compound_error_safe_query(const ScpiCommand& cmd) const;
    [[nodiscard]] Result<PostLaunchRetune> retune_active_tx_step(InstContext& ctx,
                                                                 bool is_recovery,
                                                                 bool clear_loss_params,
                                                                 bool clear_fixture_param,
                                                                 bool sync_cw_gain);
    [[nodiscard]] Result<void> retune_active_tx_if_needed(InstContext& ctx,
                                                          bool clear_loss_params = false,
                                                          bool clear_fixture_param = false,
                                                          bool sync_cw_gain = false);
    void stop_retune_owner_if_unchanged(
        InstContext& ctx,
        std::uint64_t gen_seq_before,
        std::span<const std::pair<std::size_t, std::uint64_t>> fallback_prev_ch_seqs);
    [[nodiscard]] Result<void> retune_after_fixture_change(InstContext& ctx);
    [[nodiscard]] Result<void> retune_contexts_for_fixture_loss(std::string_view target_fixture,
                                                                bool all_fixtures);
    [[nodiscard]] Result<void> stop_ctx_tx(InstContext& ctx);
    [[nodiscard]] bool reject_extra_args(InstContext& ctx,
                                         const ScpiCommand& cmd,
                                         std::size_t max_args,
                                         std::optional<std::string>* out = nullptr);
    [[nodiscard]] bool resolve_cal_channel_arg(InstContext& ctx,
                                               std::string_view raw_arg,
                                               bool is_tx,
                                               const char* cmd_label,
                                               std::size_t& ch_out);
    void sync_stations_from_contexts();

    [[nodiscard]] VsaConfig get_vsa_config(const InstContext& ctx) const;
    void patch_vsa_config(InstContext& ctx, const VsaConfigPatch& patch);
    [[nodiscard]] VsgConfig get_vsg_config(const InstContext& ctx) const;
    void patch_vsg_config(InstContext& ctx, const VsgConfigPatch& patch);
    [[nodiscard]] bool is_ctx_cal_cw_live(const InstContext& ctx,
                                          std::optional<double>* gain_ov_out = nullptr) const;
    [[nodiscard]] std::string effective_fixture(const InstContext& ctx) const;
    [[nodiscard]] std::string format_inst_summary(const InstContext& ctx) const;
    [[nodiscard]] Result<std::vector<std::size_t>> resolve_inst_channels(
        const InstContext& ctx,
        const std::vector<std::size_t>& requested,
        bool is_tx) const;
    [[nodiscard]] std::shared_ptr<const MeasurementResult> get_last_result_ptr(
        const InstContext& ctx,
        const std::string& std_prefix) const;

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
    bool handle_hw_queries(InstContext& ctx,
                           const ScpiCommand& cmd,
                           std::optional<std::string>& out);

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
    mutable std::mutex contexts_mu_;
    std::map<std::string, std::shared_ptr<InstContext>> contexts_;
    std::shared_ptr<InstContext> global_ctx_;

    mutable std::mutex history_mu_;
    std::uint64_t next_history_id_{1};
    std::deque<MeasurementHistoryEntry> history_;

    mutable std::mutex event_mu_;
    mutable std::condition_variable event_cv_;
    std::atomic<std::uint64_t> event_seq_{0};
    std::deque<RouterChangeEvent> event_ring_;

    mutable std::mutex srq_mu_;
    std::condition_variable srq_cv_;
    std::uint64_t next_srq_listener_id_{1};
    std::size_t active_srq_callbacks_{0};
    std::vector<std::pair<std::uint64_t, SrqCallback>> srq_listeners_;

    // Lock hierarchy: tx_fence_mu_ -> {HostEngine::state_mu_, contexts_mu_ -> InstContext::state_mu};
    // never reversed and never held across DSP, waveform synthesis, or hardware TX start/stop calls.
    mutable std::mutex tx_fence_mu_;
    std::condition_variable tx_fence_cv_;
    std::uint32_t tx_stops_in_flight_{0}; // Guarded by tx_fence_mu_.
};

} // namespace astrolabe::scpi
