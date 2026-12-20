#include "virtual_rf_internal.hpp"

#include <astrolabe/hal/hal_common.hpp>
#include <astrolabe/hal/virtual/virtual_rf_device.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <mutex>
#include <optional>
#include <span>
#include <vector>

namespace astrolabe::hal {

namespace {

[[nodiscard]] Result<void> check_tx_dynamic_range(const HardwareCapabilities& caps,
                                                  const LinearCalibrationSnapshot* vcal,
                                                  const VsgConfig& cfg,
                                                  const std::vector<std::size_t>& target_chs) {
    for (std::size_t i = 0; i < target_chs.size(); ++i) {
        const std::size_t phys_ch = target_chs[i];
        const double tx_loss_db = resolve_channel_loss_db(cfg, i, phys_ch, [&](std::size_t p) noexcept {
            return vcal ? vcal->lookup_fixture_loss_db(cfg.center_freq_hz, p, RfDirection::Tx,
                                                       cfg.fixture_id)
                        : 0.0;
        });
        const double base_gain_db = cfg.hw_gain_override_db
                                        ? *cfg.hw_gain_override_db
                                        : (caps.tx_zero_dbm_gain_db + cfg.power_dbm + tx_loss_db);
        const double tx_cal_db =
            (!cfg.hw_gain_override_db && vcal)
                ? vcal->resolve_tx_offset_db(cfg.center_freq_hz, base_gain_db, caps.tx_min_gain_db,
                                             caps.tx_max_gain_db, phys_ch)
                : 0.0;
        const double target_gain_db = base_gain_db + tx_cal_db;
        const auto cal_ceil =
            vcal ? vcal->tx_ceiling_index.lookup(cfg.center_freq_hz, phys_ch) : std::nullopt;
        const double eff_max_gain_db =
            cal_ceil ? std::min(caps.tx_max_gain_db, *cal_ceil) : (caps.tx_max_gain_db + 1.2);

        if (target_gain_db > eff_max_gain_db + 1e-3) {
            return std::unexpected(make_hal_tx_overload_error(
                caps, cfg, phys_ch, target_gain_db, eff_max_gain_db, 0.0, tx_loss_db, tx_cal_db));
        }
        if (target_gain_db < caps.tx_min_gain_db - 30.0) {
            return std::unexpected(
                make_hal_tx_underload_error(caps, cfg, target_gain_db, 0.0, tx_loss_db, tx_cal_db));
        }
    }
    return {};
}

[[nodiscard]] std::chrono::steady_clock::time_point compute_tx_end_deadline(
    std::size_t samps_per_ch,
    double sample_rate_hz,
    std::uint64_t repeat_count) noexcept {
    if (repeat_count == 0) {
        return std::chrono::steady_clock::time_point::max();
    }
    const double tx_fs_hz =
        (std::isfinite(sample_rate_hz) && sample_rate_hz > 0.0) ? sample_rate_hz : 1e6;
    constexpr double kMaxFiniteTxSeconds = 3.15e9;
    const double total_s =
        (static_cast<double>(samps_per_ch) * static_cast<double>(repeat_count)) / tx_fs_hz;
    if (!std::isfinite(total_s) || total_s < 0.0 || total_s >= kMaxFiniteTxSeconds) {
        return std::chrono::steady_clock::time_point::max();
    }
    return std::chrono::steady_clock::now() +
           std::chrono::duration_cast<std::chrono::steady_clock::duration>(
               std::chrono::duration<double>(total_s));
}

} // namespace

double VirtualRfDevice::effective_tx_power_dbm(std::size_t phys_ch) const {
    ActiveTxChannel ch_state;
    VirtualHwImpairments imp;
    {
        std::lock_guard<std::mutex> lock(sim_mu_);
        imp = impairments_;
        if (phys_ch < tx_channels_.size()) {
            ch_state = tx_channels_[phys_ch];
        }
    }
    auto cal_guard = active_cal_.acquire();
    const auto* vcal =
        cal_guard ? dynamic_cast<const LinearCalibrationSnapshot*>(cal_guard.get()) : nullptr;
    return virtual_detail::compute_effective_tx_power_dbm(
        caps_, imp, vcal, ch_state.cfg, ch_state.cfg_channel_pos, phys_ch);
}

Result<void> VirtualRfDevice::start_tx_waveform(const IdealBasebandWaveform& waveform,
                                                const VsgConfig& cfg) {
    return start_tx_waveform_shared(std::make_shared<const IdealBasebandWaveform>(waveform), cfg);
}

Result<void> VirtualRfDevice::start_tx_waveform_shared(
    std::shared_ptr<const IdealBasebandWaveform> waveform,
    const VsgConfig& cfg) {
    if (auto v = validate_common_vsg_config(caps_, waveform, cfg, /*check_sample_rate=*/false); !v) {
        return v;
    }

    const std::size_t wf_ch = std::max<std::size_t>(1, waveform->num_channels);
    const std::size_t samps_per_ch = waveform->samples.size() / wf_ch;
    const auto deadline =
        compute_tx_end_deadline(samps_per_ch, waveform->sample_rate_hz, cfg.repeat_count);
    const auto target_chs = resolve_hal_tx_channels(caps_, cfg, wf_ch);

    if (!cfg.raw_uncalibrated) {
        auto cal_g = active_cal_.acquire();
        const auto* vcal =
            cal_g ? dynamic_cast<const LinearCalibrationSnapshot*>(cal_g.get()) : nullptr;
        if (auto dr = check_tx_dynamic_range(caps_, vcal, cfg, target_chs); !dr) {
            return dr;
        }
    }

    std::lock_guard<std::mutex> lock(sim_mu_);
    for (std::size_t i = 0; i < target_chs.size(); ++i) {
        const std::size_t phys_ch = target_chs[i];
        if (phys_ch < tx_channels_.size()) {
            tx_channels_[phys_ch].active = true;
            tx_channels_[phys_ch].waveform = waveform;
            tx_channels_[phys_ch].waveform_stream_idx = std::min(i, wf_ch - 1);
            tx_channels_[phys_ch].cfg_channel_pos = i;
            tx_channels_[phys_ch].remaining_repeats = cfg.repeat_count;
            tx_channels_[phys_ch].end_deadline = deadline;
            tx_channels_[phys_ch].cfg = cfg;
        }
    }
    tx_active_.store(true, std::memory_order_release);
    return {};
}

void VirtualRfDevice::refresh_wall_clock_tx_expiry_locked() const noexcept {
    if (tx_loopback_) {
        return;
    }
    const auto now = std::chrono::steady_clock::now();
    bool any_active = false;
    for (auto& ch : tx_channels_) {
        if (!ch.active) continue;
        if (ch.cfg.repeat_count > 0 && now >= ch.end_deadline) {
            ch.active = false;
            ch.remaining_repeats = 0;
            ch.waveform.reset();
        } else {
            any_active = true;
        }
    }
    tx_active_.store(any_active, std::memory_order_release);
}

Result<void> VirtualRfDevice::stop_tx() {
    std::lock_guard<std::mutex> lock(sim_mu_);
    for (auto& ch : tx_channels_) {
        ch.active = false;
        ch.waveform.reset();
    }
    tx_active_.store(false, std::memory_order_release);
    return {};
}

Result<void> VirtualRfDevice::stop_tx_channels(std::span<const std::size_t> channels) {
    if (channels.empty()) return stop_tx();
    std::lock_guard<std::mutex> lock(sim_mu_);
    for (std::size_t phys_ch : channels) {
        if (phys_ch < tx_channels_.size()) {
            tx_channels_[phys_ch].active = false;
            tx_channels_[phys_ch].waveform.reset();
        }
    }
    const bool any_active =
        std::any_of(tx_channels_.begin(), tx_channels_.end(),
                    [](const ActiveTxChannel& ch) { return ch.active; });
    tx_active_.store(any_active, std::memory_order_release);
    return {};
}

bool VirtualRfDevice::is_tx_active() const noexcept {
    if (!tx_active_.load(std::memory_order_acquire)) return false;
    std::lock_guard<std::mutex> lock(sim_mu_);
    refresh_wall_clock_tx_expiry_locked();
    return tx_active_.load(std::memory_order_relaxed);
}

bool VirtualRfDevice::is_tx_active_on_channels(
    std::span<const std::size_t> channels) const noexcept {
    if (channels.empty()) return is_tx_active();
    if (!tx_active_.load(std::memory_order_acquire)) return false;
    std::lock_guard<std::mutex> lock(sim_mu_);
    refresh_wall_clock_tx_expiry_locked();
    for (std::size_t phys_ch : channels) {
        if (phys_ch < tx_channels_.size() && tx_channels_[phys_ch].active) return true;
    }
    return false;
}

} // namespace astrolabe::hal
