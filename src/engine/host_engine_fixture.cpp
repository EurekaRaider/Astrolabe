#include "host_engine_internal.hpp"

#include <astrolabe/core/string_utils.hpp>
#include <astrolabe/engine/host_engine.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <mutex>
#include <string>
#include <utility>
#include <vector>

namespace astrolabe {

std::string HostEngine::active_fixture() const {
    std::lock_guard<std::mutex> lock(state_mu_);
    return active_fixture_id_;
}

Result<void> HostEngine::set_active_fixture(const std::string& fixture_id) {
    const std::string norm = to_upper(trim(fixture_id));
    if (norm.empty()) {
        return make_error(ErrorCode::InvalidArgument, "Fixture ID cannot be empty");
    }
    std::lock_guard<std::mutex> cal_lock(cal_op_mu_);
    std::string prev_fixture = active_fixture();
    if (auto r = cal_store_->set_active_fixture(norm); !r) {
        return r;
    }
    {
        std::lock_guard<std::mutex> st_lock(state_mu_);
        active_fixture_id_ = norm;
    }
    if (auto r = reload_active_snapshot_from_store_locked(false); !r) {
        (void)cal_store_->set_active_fixture(prev_fixture);
        std::lock_guard<std::mutex> st_lock(state_mu_);
        active_fixture_id_ = std::move(prev_fixture);
        return r;
    }
    return {};
}

Result<std::vector<std::string>> HostEngine::list_fixtures() const {
    auto res = cal_store_->list_fixtures();
    if (!res) {
        return std::unexpected(res.error());
    }
    const std::string cur = active_fixture();
    if (std::find(res->begin(), res->end(), cur) == res->end()) {
        res->push_back(cur);
        std::sort(res->begin(), res->end());
    }
    return res;
}

Result<void> HostEngine::upsert_fixture_loss(const FixturePathLossPoint& pt) {
    std::vector<FixturePathLossPoint> one{pt};
    return upsert_fixture_losses(one);
}

Result<void> HostEngine::upsert_fixture_losses(const std::vector<FixturePathLossPoint>& pts) {
    if (pts.empty()) {
        return {};
    }
    std::lock_guard<std::mutex> cal_lock(cal_op_mu_);
    const std::string cur = active_fixture();
    std::vector<FixturePathLossPoint> normalized;
    normalized.reserve(pts.size());
    for (auto pt : pts) {
        pt.port_id = to_upper(trim(pt.port_id));
        pt.fixture_id = pt.fixture_id.empty() ? cur : to_upper(trim(pt.fixture_id));
        if (pt.port_id.empty() || !std::isfinite(pt.freq_hz) || pt.freq_hz < 0.0 ||
            !std::isfinite(pt.loss_db) || std::abs(pt.loss_db) > 200.0) {
            return make_error(ErrorCode::InvalidArgument,
                              "Invalid fixture path loss point (port/freq/loss in [-200, 200] dB)");
        }
        normalized.push_back(std::move(pt));
    }
    if (auto r = cal_store_->upsert_fixture_losses(normalized); !r) {
        return r;
    }
    return reload_active_snapshot_from_store_locked(false);
}

Result<void> HostEngine::replace_fixture_losses(const std::string& port_id,
                                                const std::string& fixture_id,
                                                const std::vector<FixturePathLossPoint>& pts) {
    const std::string norm_port = to_upper(trim(port_id));
    if (norm_port.empty()) {
        return make_error(ErrorCode::InvalidArgument, "Port ID cannot be empty");
    }
    std::lock_guard<std::mutex> cal_lock(cal_op_mu_);
    const std::string norm_fix =
        fixture_id.empty() ? active_fixture() : to_upper(trim(fixture_id));
    std::vector<FixturePathLossPoint> normalized;
    normalized.reserve(pts.size());
    for (auto pt : pts) {
        pt.port_id = norm_port;
        pt.fixture_id = norm_fix;
        if (!std::isfinite(pt.freq_hz) || pt.freq_hz < 0.0 || !std::isfinite(pt.loss_db) ||
            std::abs(pt.loss_db) > 200.0) {
            return make_error(ErrorCode::InvalidArgument,
                              "Invalid numeric value in fixture loss table (loss in [-200, 200] dB)");
        }
        normalized.push_back(std::move(pt));
    }
    if (auto r = cal_store_->replace_fixture_losses(norm_port, norm_fix, normalized); !r) {
        return r;
    }
    return reload_active_snapshot_from_store_locked(false);
}

Result<void> HostEngine::clear_fixture_losses(const std::string& port_id,
                                              const std::string& fixture_id) {
    const std::string norm_port = to_upper(trim(port_id));
    const std::string norm_fix = to_upper(trim(fixture_id));
    std::lock_guard<std::mutex> cal_lock(cal_op_mu_);
    if (auto r = cal_store_->clear_fixture_losses(norm_port, norm_fix); !r) {
        return r;
    }
    return reload_active_snapshot_from_store_locked(false);
}

Result<std::vector<FixturePathLossPoint>> HostEngine::load_fixture_losses(
    const std::string& port_id,
    const std::string& fixture_id) const {
    return cal_store_->load_fixture_losses(to_upper(trim(port_id)), to_upper(trim(fixture_id)));
}

double HostEngine::effective_vsa_loss_db_for(const VsaConfig& cfg,
                                             std::size_t channel_pos) const {
    const std::size_t phys_ch =
        (channel_pos < cfg.channels.size()) ? cfg.channels[channel_pos] : channel_pos;
    return resolve_channel_loss_db(cfg, channel_pos, phys_ch, [&](std::size_t p) {
        return device_->lookup_fixture_loss_db(cfg.center_freq_hz, p, RfDirection::Rx,
                                               cfg.fixture_id);
    });
}

double HostEngine::effective_vsg_loss_db_for(const VsgConfig& cfg,
                                             std::size_t channel_pos) const {
    const std::size_t phys_ch =
        (channel_pos < cfg.channels.size()) ? cfg.channels[channel_pos] : channel_pos;
    return resolve_channel_loss_db(cfg, channel_pos, phys_ch, [&](std::size_t p) {
        return device_->lookup_fixture_loss_db(cfg.center_freq_hz, p, RfDirection::Tx,
                                               cfg.fixture_id);
    });
}

double HostEngine::effective_vsa_loss_db(std::size_t channel_pos) const {
    return effective_vsa_loss_db_for(vsa_config(), channel_pos);
}

double HostEngine::effective_vsg_loss_db(std::size_t channel_pos) const {
    return effective_vsg_loss_db_for(vsg_config(), channel_pos);
}

Result<void> HostEngine::reload_active_snapshot_from_store_locked(bool hydrate_calibrator) {
    const auto& caps = device_->capabilities();
    const std::string cur_fixture = active_fixture();
    auto losses_res = cal_store_->load_fixture_losses();
    if (!losses_res) {
        return std::unexpected(losses_res.error());
    }

    auto rec_res = cal_store_->load_active(caps.backend_type, caps.serial);
    if (!rec_res) {
        return std::unexpected(rec_res.error());
    }

    if (rec_res->has_value()) {
        const auto& rec = **rec_res;
        auto snap_res = device_->calibrator().compile_snapshot(
            rec.version, rec.payload_blob, *losses_res, cur_fixture);
        if (!snap_res) {
            return std::unexpected(snap_res.error());
        }
        if (hydrate_calibrator) {
            if (auto hyd = device_->calibrator().load_baseline_payload(rec.payload_blob); !hyd) {
                return std::unexpected(hyd.error());
            }
            staged_cal_points_.store(0, std::memory_order_release);
        }
        device_->publish_calibration_snapshot(std::move(*snap_res));
    } else {
        if (hydrate_calibrator) {
            (void)device_->calibrator().clear_staged();
            staged_cal_points_.store(0, std::memory_order_release);
        }
        device_->publish_calibration_snapshot(
            device_->calibrator().make_default_snapshot(*losses_res, cur_fixture));
    }
    return {};
}

} // namespace astrolabe
