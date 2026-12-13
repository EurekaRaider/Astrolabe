#include "host_engine_internal.hpp"

#include <astrolabe/core/string_utils.hpp>
#include <astrolabe/engine/host_engine.hpp>
#include <astrolabe/waveform/sigmf.hpp>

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

Result<std::pair<std::string, std::shared_ptr<const IdealBasebandWaveform>>>
HostEngine::generate_waveform_file_isolated(const std::string& path_or_stem,
                                            const std::string& standard_prefix,
                                            const ParameterMap& gen_params) {
    const std::string key = to_upper(standard_prefix);
    auto mod = standards_.find_by_prefix(key);
    if (!mod) {
        return make_error(ErrorCode::StandardNotFound, "Unknown standard prefix: " + key);
    }
    auto gen = mod->create_waveform_generator();
    if (!gen) {
        return make_error(ErrorCode::NotSupported,
                          "Standard does not provide waveform generator: " + key);
    }
    auto wf_res = gen->generate(gen_params);
    if (!wf_res) {
        return std::unexpected(wf_res.error());
    }
    auto saved = waveform::SigMfCodec::save(path_or_stem, *wf_res);
    if (!saved) {
        return std::unexpected(saved.error());
    }
    auto shared_wf = std::make_shared<const IdealBasebandWaveform>(std::move(*wf_res));
    return std::make_pair(std::move(*saved), std::move(shared_wf));
}

Result<std::string> HostEngine::generate_waveform_file(const std::string& path_or_stem,
                                                       const std::string& standard_prefix,
                                                       const ParameterMap& gen_params) {
    auto res = generate_waveform_file_isolated(path_or_stem, standard_prefix, gen_params);
    if (!res) {
        return std::unexpected(res.error());
    }
    {
        std::lock_guard<std::mutex> lock(state_mu_);
        loaded_waveform_ = std::move(res->second);
    }
    return std::move(res->first);
}

Result<std::shared_ptr<const IdealBasebandWaveform>> HostEngine::load_waveform_file_isolated(
    const std::string& path_or_stem) {
    auto wf_res = waveform::SigMfCodec::load(path_or_stem);
    if (!wf_res) {
        return std::unexpected(wf_res.error());
    }
    return std::make_shared<const IdealBasebandWaveform>(std::move(*wf_res));
}

Result<void> HostEngine::load_waveform_file(const std::string& path_or_stem) {
    auto wf_res = load_waveform_file_isolated(path_or_stem);
    if (!wf_res) {
        return std::unexpected(wf_res.error());
    }
    std::lock_guard<std::mutex> lock(state_mu_);
    loaded_waveform_ = std::move(*wf_res);
    return {};
}

std::vector<std::size_t> HostEngine::expand_target_tx_channels(
    const IdealBasebandWaveform* wf,
    const VsgConfig& cfg) const {
    const std::size_t wf_ch = wf ? std::max<std::size_t>(1, wf->num_channels) : 1;
    const std::size_t num_tx = device_->capabilities().num_tx_channels;

    std::vector<std::size_t> target_chs;
    if (cfg.channels.empty()) {
        const std::size_t cnt = (num_tx > 0) ? std::min(wf_ch, num_tx) : 1;
        target_chs.reserve(cnt);
        for (std::size_t i = 0; i < cnt; ++i) {
            target_chs.push_back(i);
        }
        return target_chs;
    }
    if (cfg.channels.size() == 1 && !cfg.channels_explicit && wf_ch > 1) {
        const std::size_t base = cfg.channels[0];
        if (base < num_tx) {
            const std::size_t cnt = std::min(wf_ch, num_tx - base);
            target_chs.reserve(cnt);
            for (std::size_t i = 0; i < cnt; ++i) {
                target_chs.push_back(base + i);
            }
            return target_chs;
        }
    }
    return cfg.channels;
}

Result<void> HostEngine::launch_tx_waveform_checked(
    std::shared_ptr<const IdealBasebandWaveform> wf,
    const VsgConfig& cfg,
    bool update_global_playing,
    bool store_loaded_wf) {
    std::lock_guard<std::mutex> tx_lock(tx_op_mu_);
    const std::vector<std::size_t> target_chs = expand_target_tx_channels(wf.get(), cfg);
    VsgConfig norm_cfg = cfg;
    norm_cfg.channels = target_chs;
    norm_cfg.channels_explicit = true;

    std::uint64_t start_global_ep = 0;
    std::vector<std::uint64_t> start_ch_eps(target_chs.size(), 0);
    {
        std::lock_guard<std::mutex> st_lock(state_mu_);
        start_global_ep = tx_global_stop_epoch_;
        for (std::size_t i = 0; i < target_chs.size(); ++i) {
            if (target_chs[i] < tx_channel_stop_epoch_.size()) {
                start_ch_eps[i] = tx_channel_stop_epoch_[target_chs[i]];
            }
        }
    }

    auto res = device_->start_tx_waveform_shared(wf, norm_cfg);
    const bool fallback_active = res.has_value() ? true : device_->is_tx_active();

    bool global_stopped = false;
    bool ch_stopped = false;
    {
        std::lock_guard<std::mutex> st_lock(state_mu_);
        global_stopped = (tx_global_stop_epoch_ != start_global_ep);
        ch_stopped = global_stopped;
        for (std::size_t i = 0; !ch_stopped && i < target_chs.size(); ++i) {
            if (target_chs[i] < tx_channel_stop_epoch_.size() &&
                tx_channel_stop_epoch_[target_chs[i]] != start_ch_eps[i]) {
                ch_stopped = true;
            }
        }
        if (!ch_stopped) {
            if (res && store_loaded_wf) {
                loaded_waveform_ = std::move(wf);
            }
            if (update_global_playing) {
                vsg_cfg_.playing = fallback_active;
            }
        } else if (update_global_playing && global_stopped) {
            vsg_cfg_.playing = false;
        }
    }

    if (res && ch_stopped) {
        if (global_stopped) {
            (void)device_->stop_tx();
        } else {
            (void)device_->stop_tx_channels(target_chs);
            if (update_global_playing) {
                const bool now_active = device_->is_tx_active();
                std::lock_guard<std::mutex> st_lock(state_mu_);
                if (tx_global_stop_epoch_ == start_global_ep) {
                    vsg_cfg_.playing = now_active;
                }
            }
        }
    }
    return res;
}

Result<void> HostEngine::start_tx_with_config(
    std::shared_ptr<const IdealBasebandWaveform> waveform,
    VsgConfig cfg,
    const ParameterMap& play_params) {
    if (!waveform) {
        return make_error(ErrorCode::InvalidArgument,
                          "No waveform loaded; call VSG:WAVE:LOAD or VSG:WAVE:GEN first");
    }
    if (auto ov = engine_detail::apply_loss_override_from_params(
            play_params, RfDirection::Tx, cfg.path_loss_override_db, cfg.channel_loss_override_db);
        !ov) {
        return ov;
    }
    engine_detail::apply_fixture_override_from_params(play_params, cfg.fixture_id);
    cfg.playing = true;
    return launch_tx_waveform_checked(std::move(waveform), cfg, false, false);
}

Result<void> HostEngine::play_loaded_waveform(const ParameterMap& play_params) {
    std::shared_ptr<const IdealBasebandWaveform> wf;
    VsgConfig cfg;
    {
        std::lock_guard<std::mutex> lock(state_mu_);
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
    return launch_tx_waveform_checked(std::move(wf), cfg, true, false);
}

bool HostEngine::has_loaded_waveform() const {
    std::lock_guard<std::mutex> lock(state_mu_);
    return loaded_waveform_ != nullptr;
}

std::shared_ptr<const IdealBasebandWaveform> HostEngine::loaded_waveform_ptr() const {
    std::lock_guard<std::mutex> lock(state_mu_);
    return loaded_waveform_;
}

std::optional<IdealBasebandWaveform> HostEngine::loaded_waveform() const {
    auto ptr = loaded_waveform_ptr();
    if (!ptr) {
        return std::nullopt;
    }
    return *ptr;
}

Result<std::shared_ptr<const IdealBasebandWaveform>> HostEngine::generate_and_play_with_config(
    VsgConfig cfg,
    const std::string& standard_prefix,
    const ParameterMap& gen_params) {
    const std::string key = to_upper(standard_prefix);
    auto mod = standards_.find_by_prefix(key);
    if (!mod) {
        return make_error(ErrorCode::StandardNotFound, "Unknown standard prefix: " + key);
    }
    auto gen = mod->create_waveform_generator();
    if (!gen) {
        return make_error(ErrorCode::NotSupported,
                          "Standard does not provide waveform generator: " + key);
    }
    if (auto ov = engine_detail::apply_loss_override_from_params(
            gen_params, RfDirection::Tx, cfg.path_loss_override_db, cfg.channel_loss_override_db);
        !ov) {
        return std::unexpected(ov.error());
    }
    engine_detail::apply_fixture_override_from_params(gen_params, cfg.fixture_id);
    auto wf_res = gen->generate(gen_params);
    if (!wf_res) {
        return std::unexpected(wf_res.error());
    }
    auto shared_wf = std::make_shared<const IdealBasebandWaveform>(std::move(*wf_res));
    cfg.playing = true;
    if (auto res = launch_tx_waveform_checked(shared_wf, cfg, false, false); !res) {
        return std::unexpected(res.error());
    }
    return shared_wf;
}

Result<void> HostEngine::generate_and_play(const std::string& standard_prefix,
                                           const ParameterMap& gen_params) {
    const std::string key = to_upper(standard_prefix);
    auto mod = standards_.find_by_prefix(key);
    if (!mod) {
        return make_error(ErrorCode::StandardNotFound, "Unknown standard prefix: " + key);
    }
    auto gen = mod->create_waveform_generator();
    if (!gen) {
        return make_error(ErrorCode::NotSupported,
                          "Standard does not provide waveform generator: " + key);
    }
    VsgConfig cfg = vsg_config();
    if (auto ov = engine_detail::apply_loss_override_from_params(
            gen_params, RfDirection::Tx, cfg.path_loss_override_db, cfg.channel_loss_override_db);
        !ov) {
        return ov;
    }
    engine_detail::apply_fixture_override_from_params(gen_params, cfg.fixture_id);
    auto wf_res = gen->generate(gen_params);
    if (!wf_res) {
        return std::unexpected(wf_res.error());
    }
    auto shared_wf = std::make_shared<const IdealBasebandWaveform>(std::move(*wf_res));
    cfg.playing = true;
    return launch_tx_waveform_checked(std::move(shared_wf), cfg, true, true);
}

Result<void> HostEngine::stop_tx() {
    {
        std::lock_guard<std::mutex> lock(state_mu_);
        ++tx_global_stop_epoch_;
        for (auto& ep : tx_channel_stop_epoch_) {
            ++ep;
        }
        vsg_cfg_.playing = false;
    }
    return device_->stop_tx();
}

Result<void> HostEngine::stop_tx_channels(std::span<const std::size_t> channels) {
    std::uint64_t global_ep = 0;
    {
        std::lock_guard<std::mutex> lock(state_mu_);
        global_ep = tx_global_stop_epoch_;
        for (std::size_t ch : channels) {
            if (ch < tx_channel_stop_epoch_.size()) {
                ++tx_channel_stop_epoch_[ch];
            }
        }
    }
    auto res = device_->stop_tx_channels(channels);
    const bool tx_now_active = device_->is_tx_active();
    {
        std::lock_guard<std::mutex> lock(state_mu_);
        if (tx_global_stop_epoch_ == global_ep) {
            vsg_cfg_.playing = tx_now_active;
        }
    }
    return res;
}

} // namespace astrolabe
