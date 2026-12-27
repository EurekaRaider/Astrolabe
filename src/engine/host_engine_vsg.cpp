#include "host_engine_internal.hpp"

#include <astrolabe/core/string_utils.hpp>
#include <astrolabe/engine/host_engine.hpp>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <mutex>
#include <optional>
#include <span>
#include <string>
#include <utility>
#include <vector>

namespace astrolabe {

std::vector<std::size_t> HostEngine::expand_target_tx_channels(
    const IdealBasebandWaveform* wf,
    const VsgConfig& cfg) const {
    const std::size_t wf_ch = wf ? std::max<std::size_t>(1, wf->num_channels) : 1;
    const std::size_t num_tx = device_->capabilities().num_tx_channels;

    std::vector<std::size_t> target_chs;
    if (cfg.channels.empty()) {
        const std::size_t cnt = (num_tx > 0) ? std::min(wf_ch, num_tx) : 1;
        target_chs.reserve(cnt);
        for (std::size_t i = 0; i < cnt; ++i) target_chs.push_back(i);
        return target_chs;
    }
    if (cfg.channels.size() == 1 && !cfg.channels_explicit && wf_ch > 1 && cfg.channels[0] < num_tx) {
        const std::size_t base = cfg.channels[0];
        const std::size_t cnt = std::min(wf_ch, num_tx - base);
        target_chs.reserve(cnt);
        for (std::size_t i = 0; i < cnt; ++i) target_chs.push_back(base + i);
        return target_chs;
    }
    return cfg.channels;
}

HostEngine::TxStopEpochs HostEngine::snapshot_tx_stop_epochs_locked() const {
    return TxStopEpochs{tx_global_stop_epoch_, tx_channel_stop_epoch_};
}

HostEngine::TxStopEpochs HostEngine::snapshot_tx_stop_epochs() const {
    std::lock_guard<std::mutex> lock(state_mu_);
    return snapshot_tx_stop_epochs_locked();
}

bool HostEngine::is_global_tx_active_on_hw(const VsgConfig& cfg,
                                           std::span<const std::size_t> active_chs) const {
    if (!device_) return false;
    if (!active_chs.empty()) return device_->is_tx_active_on_channels(active_chs);
    if (cfg.channels_explicit && !cfg.channels.empty()) {
        return device_->is_tx_active_on_channels(cfg.channels);
    }
    return device_->is_tx_active();
}

bool HostEngine::tx_stop_epochs_advanced(const TxStopEpochs& snap,
                                         std::span<const std::size_t> target_chs) const {
    std::lock_guard<std::mutex> lock(state_mu_);
    bool global_stopped = false;
    return tx_stop_epochs_advanced_locked(snap, target_chs, global_stopped);
}

bool HostEngine::tx_stop_epochs_advanced_locked(const TxStopEpochs& snap,
                                                std::span<const std::size_t> target_chs,
                                                bool& global_stopped_out) const noexcept {
    global_stopped_out = (tx_global_stop_epoch_ != snap.global_epoch);
    if (global_stopped_out) return true;
    if (snap.ctx_abort_epoch &&
        snap.ctx_abort_epoch->load(std::memory_order_acquire) != snap.expected_ctx_abort_epoch) {
        return true;
    }
    for (std::size_t ch : target_chs) {
        if (ch < tx_channel_stop_epoch_.size()) {
            const std::uint64_t snap_ep =
                (ch < snap.channel_epochs.size()) ? snap.channel_epochs[ch] : 0;
            if (tx_channel_stop_epoch_[ch] != snap_ep) return true;
        }
    }
    return false;
}

std::vector<std::pair<std::size_t, std::uint64_t>> HostEngine::snapshot_ch_seqs_locked(
    std::span<const std::size_t> channels) const {
    std::vector<std::pair<std::size_t, std::uint64_t>> out;
    out.reserve(channels.size());
    for (std::size_t ch : channels) {
        const std::uint64_t seq =
            (ch < tx_channel_launch_seq_.size()) ? tx_channel_launch_seq_[ch] : 0;
        out.emplace_back(ch, seq);
    }
    return out;
}

std::vector<std::pair<std::size_t, std::uint64_t>> HostEngine::tx_channel_launch_seqs(
    std::span<const std::size_t> channels) const {
    std::lock_guard<std::mutex> lock(state_mu_);
    return snapshot_ch_seqs_locked(channels);
}

void HostEngine::reconcile_global_tx_liveness(
    std::span<const std::pair<std::size_t, std::uint64_t>> rem_ch_seqs,
    std::uint64_t start_seq,
    bool had_tracked_chs,
    const VsgConfig& cfg_copy) {
    if (had_tracked_chs) {
        std::vector<std::pair<std::size_t, std::uint64_t>> dead_ch_seqs;
        for (const auto& [ch, seq] : rem_ch_seqs) {
            const std::size_t one[1] = {ch};
            if (!device_->is_tx_active_on_channels(one)) dead_ch_seqs.emplace_back(ch, seq);
        }
        if (dead_ch_seqs.empty()) return;
        std::lock_guard<std::mutex> st_lock(state_mu_);
        std::vector<std::size_t> confirmed_dead_chs;
        std::vector<std::size_t> unseq_dead_chs;
        for (const auto& [ch, seq] : dead_ch_seqs) {
            if (seq != 0) {
                if (ch < tx_channel_launch_seq_.size() && tx_channel_launch_seq_[ch] == seq) {
                    tx_channel_launch_seq_[ch] = 0;
                    confirmed_dead_chs.push_back(ch);
                }
            } else {
                unseq_dead_chs.push_back(ch);
            }
        }
        if (!confirmed_dead_chs.empty()) (void)erase_global_tx_channels_locked(confirmed_dead_chs);
        if (tx_global_start_seq_ == start_seq && !unseq_dead_chs.empty()) {
            (void)erase_global_tx_channels_locked(unseq_dead_chs);
        }
        return;
    }
    if (is_global_tx_active_on_hw(cfg_copy, {})) return;
    std::lock_guard<std::mutex> st_lock(state_mu_);
    if (tx_global_start_seq_ == start_seq) clear_global_tx_state_locked();
}

void HostEngine::reconcile_global_tx_after_channel_stop(std::span<const std::size_t> stopped_chs) {
    std::vector<std::pair<std::size_t, std::uint64_t>> rem_ch_seqs;
    VsgConfig cfg_copy;
    std::uint64_t start_seq = 0;
    bool had_tracked_chs = false;
    {
        std::lock_guard<std::mutex> st_lock(state_mu_);
        (void)erase_global_tx_channels_locked(stopped_chs);
        start_seq = tx_global_start_seq_;
        if (!global_active_tx_channels_.empty()) {
            had_tracked_chs = true;
            rem_ch_seqs = snapshot_ch_seqs_locked(global_active_tx_channels_);
        } else if (vsg_cfg_.playing) {
            cfg_copy = vsg_cfg_;
        } else {
            return;
        }
    }
    reconcile_global_tx_liveness(rem_ch_seqs, start_seq, had_tracked_chs, cfg_copy);
}

void HostEngine::reconcile_global_tx_after_failed_start(
    std::span<const std::size_t> target_chs,
    bool update_global_playing) {
    bool had_tracked_chs = false;
    std::vector<std::pair<std::size_t, std::uint64_t>> rem_ch_seqs;
    VsgConfig cfg_copy;
    std::uint64_t start_seq = 0;
    {
        std::lock_guard<std::mutex> st_lock(state_mu_);
        if (!vsg_cfg_.playing && global_active_tx_channels_.empty()) return;
        had_tracked_chs = !global_active_tx_channels_.empty();
        const auto& check_chs =
            had_tracked_chs ? global_active_tx_channels_ : vsg_cfg_.channels;
        const bool overlaps = (!had_tracked_chs && !vsg_cfg_.channels_explicit) ||
                              std::any_of(check_chs.begin(), check_chs.end(), [&](std::size_t ch) {
                                  return std::find(target_chs.begin(), target_chs.end(), ch) !=
                                         target_chs.end();
                              });
        if (!update_global_playing && !overlaps) return;
        start_seq = tx_global_start_seq_;
        if (had_tracked_chs) rem_ch_seqs = snapshot_ch_seqs_locked(global_active_tx_channels_);
        else cfg_copy = vsg_cfg_;
    }
    reconcile_global_tx_liveness(rem_ch_seqs, start_seq, had_tracked_chs, cfg_copy);
}

bool HostEngine::commit_tx_launch_state_locked(
    std::shared_ptr<const IdealBasebandWaveform> wf,
    const std::vector<std::size_t>& target_chs,
    const TxStopEpochs& start_epochs,
    bool update_global_playing, bool store_loaded_wf, bool engine_originated,
    TxLaunchOutcome* outcome_out, bool& global_stopped_out,
    std::vector<std::pair<std::size_t, std::uint64_t>>& takeover_rem_out,
    std::uint64_t& takeover_start_seq_out) {
    const bool ch_stopped =
        tx_stop_epochs_advanced_locked(start_epochs, target_chs, global_stopped_out);
    if (ch_stopped) {
        if (global_stopped_out) {
            clear_global_tx_state_locked();
        } else {
            const std::uint64_t rollback_seq = ++tx_hw_launch_seq_;
            for (std::size_t ch : target_chs) {
                if (ch < tx_channel_launch_seq_.size()) tx_channel_launch_seq_[ch] = 0;
                if (ch < tx_channel_stop_epoch_.size()) ++tx_channel_stop_epoch_[ch];
            }
            (void)erase_global_tx_channels_locked(target_chs);
            if (outcome_out) { outcome_out->hw_rolled_back = true; outcome_out->hw_launch_seq = rollback_seq; }
        }
        return true;
    }
    const std::uint64_t launch_seq = ++tx_hw_launch_seq_;
    for (std::size_t ch : target_chs) {
        if (ch >= tx_channel_launch_seq_.size()) tx_channel_launch_seq_.resize(ch + 1, 0);
        tx_channel_launch_seq_[ch] = launch_seq;
    }
    if (outcome_out) { outcome_out->hw_committed = true; outcome_out->hw_launch_seq = launch_seq; }
    if (store_loaded_wf) loaded_waveform_ = std::move(wf);
    if (update_global_playing) {
        vsg_cfg_.playing = true;
        global_tx_engine_untracked_ = false;
        std::vector<std::size_t> merged = target_chs;
        std::vector<std::size_t> carried_chs;
        for (std::size_t old_ch : global_active_tx_channels_) {
            if (old_ch < tx_channel_launch_seq_.size() && tx_channel_launch_seq_[old_ch] != 0 &&
                std::find(merged.begin(), merged.end(), old_ch) == merged.end()) {
                merged.push_back(old_ch);
                carried_chs.push_back(old_ch);
            }
        }
        std::vector<std::size_t> merged_eng = engine_originated ? target_chs : std::vector<std::size_t>{};
        for (std::size_t old_ch : global_engine_tx_channels_) {
            if (std::find(target_chs.begin(), target_chs.end(), old_ch) == target_chs.end() &&
                std::find(merged.begin(), merged.end(), old_ch) != merged.end() &&
                std::find(merged_eng.begin(), merged_eng.end(), old_ch) == merged_eng.end()) {
                merged_eng.push_back(old_ch);
            }
        }
        global_active_tx_channels_ = std::move(merged);
        global_engine_tx_channels_ = std::move(merged_eng);
        ++tx_global_start_seq_;
        if (!carried_chs.empty()) {
            takeover_rem_out = snapshot_ch_seqs_locked(carried_chs);
            takeover_start_seq_out = tx_global_start_seq_;
        }
    } else if (!global_active_tx_channels_.empty()) {
        if (erase_global_tx_channels_locked(target_chs) > 0 && !global_active_tx_channels_.empty()) {
            takeover_rem_out = snapshot_ch_seqs_locked(global_active_tx_channels_);
            takeover_start_seq_out = tx_global_start_seq_;
        }
    }
    return false;
}

Result<void> HostEngine::launch_tx_waveform_checked(
    std::shared_ptr<const IdealBasebandWaveform> wf, const VsgConfig& cfg,
    const TxStopEpochs& start_epochs, bool update_global_playing, bool store_loaded_wf,
    bool engine_originated, TxLaunchOutcome* outcome_out) {
    std::lock_guard<std::mutex> tx_lock(tx_op_mu_);
    const std::vector<std::size_t> target_chs = expand_target_tx_channels(wf.get(), cfg);
    if (outcome_out) *outcome_out = TxLaunchOutcome{target_chs, false, false, 0};
    VsgConfig norm_cfg = cfg;
    norm_cfg.channels = target_chs;
    norm_cfg.channels_explicit = true;

    {
        std::unique_lock<std::mutex> st_lock(state_mu_);
        tx_stop_cv_.wait(st_lock, [this]() { return tx_stops_in_flight_ == 0; });
        bool pre_global_stopped = false;
        if (tx_stop_epochs_advanced_locked(start_epochs, target_chs, pre_global_stopped)) return {};
    }

    auto res = device_->start_tx_waveform_shared(wf, norm_cfg);
    if (!res) {
        reconcile_global_tx_after_failed_start(target_chs, update_global_playing);
        return res;
    }
    bool global_stopped = false;
    bool ch_stopped = false;
    std::vector<std::pair<std::size_t, std::uint64_t>> takeover_rem_ch_seqs;
    std::uint64_t takeover_start_seq = 0;
    {
        std::lock_guard<std::mutex> st_lock(state_mu_);
        ch_stopped = commit_tx_launch_state_locked(
            std::move(wf), target_chs, start_epochs, update_global_playing, store_loaded_wf,
            engine_originated, outcome_out, global_stopped, takeover_rem_ch_seqs, takeover_start_seq);
    }
    if (!ch_stopped) {
        if (!takeover_rem_ch_seqs.empty()) {
            reconcile_global_tx_liveness(takeover_rem_ch_seqs, takeover_start_seq, true, {});
        }
        return res;
    }
    if (global_stopped) {
        (void)device_->stop_tx();
        return res;
    }
    (void)device_->stop_tx_channels(target_chs);
    reconcile_global_tx_after_channel_stop(target_chs);
    return res;
}

Result<void> HostEngine::start_tx_with_config(
    std::shared_ptr<const IdealBasebandWaveform> waveform,
    VsgConfig cfg,
    const ParameterMap& play_params,
    const TxStopEpochs* external_stop_epochs,
    bool update_global_playing,
    TxLaunchOutcome* outcome_out) {
    const TxStopEpochs start_ep =
        external_stop_epochs ? *external_stop_epochs : snapshot_tx_stop_epochs();
    if (!waveform) {
        return make_error(ErrorCode::InvalidArgument, "No waveform loaded; call VSG:WAVE:LOAD or VSG:WAVE:GEN first");
    }
    if (auto ov = engine_detail::apply_loss_override_from_params(
            play_params, RfDirection::Tx, cfg.path_loss_override_db, cfg.channel_loss_override_db); !ov) {
        return ov;
    }
    engine_detail::apply_fixture_override_from_params(play_params, cfg.fixture_id);
    cfg.playing = true;
    const bool eng_orig = !external_stop_epochs || external_stop_epochs->ctx_abort_epoch == nullptr;
    return launch_tx_waveform_checked(std::move(waveform), cfg, start_ep, update_global_playing,
                                      false, eng_orig, outcome_out);
}

Result<void> HostEngine::play_loaded_waveform(const ParameterMap& play_params,
                                              const TxStopEpochs* external_stop_epochs) {
    std::shared_ptr<const IdealBasebandWaveform> wf;
    VsgConfig cfg;
    TxStopEpochs start_ep;
    {
        std::lock_guard<std::mutex> lock(state_mu_);
        start_ep = external_stop_epochs ? *external_stop_epochs : snapshot_tx_stop_epochs_locked();
        if (!loaded_waveform_) {
            return make_error(ErrorCode::InvalidArgument,
                              "No waveform loaded; call VSG:WAVE:LOAD or VSG:WAVE:GEN first");
        }
        wf = loaded_waveform_;
        cfg = vsg_cfg_;
        cfg.playing = true;
    }
    if (auto ov = engine_detail::apply_loss_override_from_params(
            play_params, RfDirection::Tx, cfg.path_loss_override_db, cfg.channel_loss_override_db);
        !ov) {
        return ov;
    }
    engine_detail::apply_fixture_override_from_params(play_params, cfg.fixture_id);
    const bool eng_orig = !external_stop_epochs || external_stop_epochs->ctx_abort_epoch == nullptr;
    return launch_tx_waveform_checked(std::move(wf), cfg, start_ep, true, false, eng_orig);
}

Result<std::shared_ptr<const IdealBasebandWaveform>> HostEngine::generate_tx_waveform_for_std(
    const std::string& standard_prefix,
    const ParameterMap& gen_params,
    VsgConfig& cfg) {
    const std::string key = to_upper(standard_prefix);
    auto mod = standards_.find_by_prefix(key);
    if (!mod) return make_error(ErrorCode::StandardNotFound, "Unknown standard prefix: " + key);
    auto gen = mod->create_waveform_generator();
    if (!gen) {
        return make_error(ErrorCode::NotSupported, "Standard does not provide waveform generator: " + key);
    }
    if (auto ov = engine_detail::apply_loss_override_from_params(
            gen_params, RfDirection::Tx, cfg.path_loss_override_db, cfg.channel_loss_override_db); !ov) {
        return std::unexpected(ov.error());
    }
    engine_detail::apply_fixture_override_from_params(gen_params, cfg.fixture_id);
    auto wf_res = gen->generate(gen_params);
    if (!wf_res) return std::unexpected(wf_res.error());
    return std::make_shared<const IdealBasebandWaveform>(std::move(*wf_res));
}

Result<std::shared_ptr<const IdealBasebandWaveform>> HostEngine::generate_and_play_with_config(
    VsgConfig cfg,
    const std::string& standard_prefix,
    const ParameterMap& gen_params,
    const TxStopEpochs* external_stop_epochs,
    bool update_global_playing,
    TxLaunchOutcome* outcome_out) {
    const TxStopEpochs start_ep =
        external_stop_epochs ? *external_stop_epochs : snapshot_tx_stop_epochs();
    auto shared_wf = generate_tx_waveform_for_std(standard_prefix, gen_params, cfg);
    if (!shared_wf) return std::unexpected(shared_wf.error());
    cfg.playing = true;
    const bool eng_orig = !external_stop_epochs || external_stop_epochs->ctx_abort_epoch == nullptr;
    if (auto res = launch_tx_waveform_checked(*shared_wf, cfg, start_ep, update_global_playing,
                                              false, eng_orig, outcome_out);
        !res) {
        return std::unexpected(res.error());
    }
    return std::move(*shared_wf);
}

Result<void> HostEngine::generate_and_play(const std::string& standard_prefix,
                                           const ParameterMap& gen_params,
                                           const TxStopEpochs* external_stop_epochs) {
    TxStopEpochs start_ep;
    VsgConfig cfg;
    {
        std::lock_guard<std::mutex> lock(state_mu_);
        start_ep = external_stop_epochs ? *external_stop_epochs : snapshot_tx_stop_epochs_locked();
        cfg = vsg_cfg_;
    }
    auto shared_wf = generate_tx_waveform_for_std(standard_prefix, gen_params, cfg);
    if (!shared_wf) return std::unexpected(shared_wf.error());
    cfg.playing = true;
    const bool eng_orig = !external_stop_epochs || external_stop_epochs->ctx_abort_epoch == nullptr;
    return launch_tx_waveform_checked(std::move(*shared_wf), cfg, start_ep, true, true, eng_orig);
}

Result<void> HostEngine::stop_tx() {
    {
        std::lock_guard<std::mutex> lock(state_mu_);
        clear_global_tx_state_locked();
        std::fill(tx_channel_launch_seq_.begin(), tx_channel_launch_seq_.end(), 0);
        ++tx_global_stop_epoch_;
        for (auto& ep : tx_channel_stop_epoch_) ++ep;
        ++tx_stops_in_flight_;
    }
    struct StopGuard {
        HostEngine* self;
        ~StopGuard() { self->finish_tx_stop_fence(); }
    } stop_guard{this};
    return device_->stop_tx();
}

Result<void> HostEngine::stop_tx_channels(std::span<const std::size_t> channels) {
    if (channels.empty()) return stop_tx();
    bool had_tracked_chs = false;
    bool was_playing = false;
    std::uint64_t start_seq = 0;
    std::vector<std::pair<std::size_t, std::uint64_t>> rem_ch_seqs;
    VsgConfig cfg_copy;
    {
        std::lock_guard<std::mutex> lock(state_mu_);
        had_tracked_chs = !global_active_tx_channels_.empty();
        was_playing = vsg_cfg_.playing;
        start_seq = tx_global_start_seq_;
        if (had_tracked_chs) {
            if (erase_global_tx_channels_locked(channels) > 0 && !global_active_tx_channels_.empty()) {
                rem_ch_seqs = snapshot_ch_seqs_locked(global_active_tx_channels_);
            }
        } else if (was_playing) {
            cfg_copy = vsg_cfg_;
        }
        for (std::size_t ch : channels) {
            if (ch < tx_channel_launch_seq_.size()) tx_channel_launch_seq_[ch] = 0;
            if (ch < tx_channel_stop_epoch_.size()) ++tx_channel_stop_epoch_[ch];
        }
        ++tx_stops_in_flight_;
    }
    struct StopGuard {
        HostEngine* self;
        ~StopGuard() { self->finish_tx_stop_fence(); }
    } stop_guard{this};
    auto res = device_->stop_tx_channels(channels);
    if ((had_tracked_chs && !rem_ch_seqs.empty()) || (!had_tracked_chs && was_playing)) {
        reconcile_global_tx_liveness(rem_ch_seqs, start_seq, had_tracked_chs, cfg_copy);
    }
    return res;
}

Result<void> HostEngine::stop_tx_channels_if_owned(
    std::span<const std::pair<std::size_t, std::uint64_t>> expected_ch_seqs) {
    if (expected_ch_seqs.empty()) return {};
    std::lock_guard<std::mutex> tx_lock(tx_op_mu_);
    std::vector<std::size_t> owned_chs;
    std::vector<std::pair<std::size_t, std::uint64_t>> rem_ch_seqs;
    std::uint64_t start_seq = 0;
    {
        std::unique_lock<std::mutex> st_lock(state_mu_);
        tx_stop_cv_.wait(st_lock, [this]() { return tx_stops_in_flight_ == 0; });
        for (const auto& [ch, expected_seq] : expected_ch_seqs) {
            if (expected_seq != 0 && ch < tx_channel_launch_seq_.size() &&
                tx_channel_launch_seq_[ch] == expected_seq &&
                std::find(owned_chs.begin(), owned_chs.end(), ch) == owned_chs.end()) {
                owned_chs.push_back(ch);
                tx_channel_launch_seq_[ch] = 0;
            }
        }
        if (owned_chs.empty()) return {};
        if (erase_global_tx_channels_locked(owned_chs) > 0 && !global_active_tx_channels_.empty()) {
            rem_ch_seqs = snapshot_ch_seqs_locked(global_active_tx_channels_);
            start_seq = tx_global_start_seq_;
        }
    }
    auto res = device_->stop_tx_channels(owned_chs);
    if (!rem_ch_seqs.empty()) reconcile_global_tx_liveness(rem_ch_seqs, start_seq, true, {});
    return res;
}

} // namespace astrolabe
