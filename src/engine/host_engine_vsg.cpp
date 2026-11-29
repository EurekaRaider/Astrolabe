#include "host_engine_internal.hpp"

#include <astrolabe/core/string_utils.hpp>
#include <astrolabe/engine/host_engine.hpp>
#include <astrolabe/waveform/sigmf.hpp>

#include <utility>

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
    cfg.playing = true;
    std::lock_guard<std::mutex> tx_lock(tx_op_mu_);
    return device_->start_tx_waveform_shared(std::move(waveform), cfg);
}

Result<void> HostEngine::play_loaded_waveform(const ParameterMap& play_params) {
    std::lock_guard<std::mutex> tx_lock(tx_op_mu_);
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
    auto res = device_->start_tx_waveform_shared(std::move(wf), cfg);
    const bool tx_now_active = res.has_value() ? true : device_->is_tx_active();
    {
        std::lock_guard<std::mutex> lock(state_mu_);
        vsg_cfg_.playing = tx_now_active;
    }
    return res;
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
    // Synthesize pure baseband samples outside tx_op_mu_ so an urgent stop_tx()
    // never waits on waveform math; then serialize the TX hardware transition.
    auto wf_res = gen->generate(gen_params);
    if (!wf_res) {
        return std::unexpected(wf_res.error());
    }
    auto shared_wf = std::make_shared<const IdealBasebandWaveform>(std::move(*wf_res));
    cfg.playing = true;
    {
        std::lock_guard<std::mutex> tx_lock(tx_op_mu_);
        auto res = device_->start_tx_waveform_shared(shared_wf, cfg);
        if (!res) {
            return std::unexpected(res.error());
        }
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
    // Synthesize outside tx_op_mu_ so stop_tx() stays instant; then hold tx_op_mu_ across
    // hardware start + state_mu_ update so stop_tx() cannot be clobbered by a stale flag.
    auto wf_res = gen->generate(gen_params);
    if (!wf_res) {
        return std::unexpected(wf_res.error());
    }
    auto shared_wf = std::make_shared<const IdealBasebandWaveform>(std::move(*wf_res));
    cfg.playing = true;

    std::lock_guard<std::mutex> tx_lock(tx_op_mu_);
    auto start_res = device_->start_tx_waveform_shared(shared_wf, cfg);
    const bool tx_now_active = start_res.has_value() ? true : device_->is_tx_active();
    {
        std::lock_guard<std::mutex> lock(state_mu_);
        if (start_res) {
            loaded_waveform_ = std::move(shared_wf);
        }
        vsg_cfg_.playing = tx_now_active;
    }
    return start_res;
}

Result<void> HostEngine::stop_tx() {
    std::lock_guard<std::mutex> tx_lock(tx_op_mu_);
    auto res = device_->stop_tx();
    {
        std::lock_guard<std::mutex> lock(state_mu_);
        vsg_cfg_.playing = false;
    }
    return res;
}

Result<void> HostEngine::stop_tx_channels(std::span<const std::size_t> channels) {
    std::lock_guard<std::mutex> tx_lock(tx_op_mu_);
    auto res = device_->stop_tx_channels(channels);
    const bool tx_now_active = device_->is_tx_active();
    {
        std::lock_guard<std::mutex> lock(state_mu_);
        vsg_cfg_.playing = tx_now_active;
    }
    return res;
}

} // namespace astrolabe
