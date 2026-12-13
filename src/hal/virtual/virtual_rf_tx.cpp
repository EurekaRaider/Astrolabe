#include "virtual_rf_internal.hpp"

#include <astrolabe/hal/linear_cal_table.hpp>
#include <astrolabe/hal/virtual/virtual_rf_device.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <iomanip>
#include <memory>
#include <mutex>
#include <optional>
#include <span>
#include <sstream>
#include <vector>

namespace astrolabe::hal {

namespace {

[[nodiscard]] Result<void> validate_tx_waveform_and_config(
    const HardwareCapabilities& caps,
    const std::shared_ptr<const IdealBasebandWaveform>& wf,
    const VsgConfig& cfg) {
    if (!wf || wf->samples.empty() || wf->num_channels == 0 || wf->num_channels > 16 ||
        (wf->samples.size() % wf->num_channels != 0)) {
        return make_error(ErrorCode::InvalidArgument, "Null, empty, or misaligned TX waveform");
    }
    if (!std::isfinite(cfg.center_freq_hz) || cfg.center_freq_hz < caps.min_freq_hz ||
        cfg.center_freq_hz > caps.max_freq_hz) {
        return make_error(ErrorCode::HardwareCapabilityExceeded,
                          "VSG frequency outside " + caps.model_name + " range");
    }
    if (!std::isfinite(cfg.power_dbm)) {
        return make_error(ErrorCode::InvalidArgument, "Non-finite VSG power_dbm");
    }
    if (cfg.path_loss_override_db && !std::isfinite(*cfg.path_loss_override_db)) {
        return make_error(ErrorCode::InvalidArgument, "Non-finite VSG path_loss_override_db");
    }
    for (const auto& ov : cfg.channel_loss_override_db) {
        if (ov && !std::isfinite(*ov)) {
            return make_error(ErrorCode::InvalidArgument,
                              "Non-finite VSG channel_loss_override_db");
        }
    }
    if (cfg.hw_gain_override_db) {
        if (!std::isfinite(*cfg.hw_gain_override_db)) {
            return make_error(ErrorCode::InvalidArgument, "Non-finite VSG hw_gain_override_db");
        }
        if (*cfg.hw_gain_override_db < caps.tx_min_gain_db ||
            *cfg.hw_gain_override_db > caps.tx_max_gain_db) {
            return make_error(ErrorCode::HardwareCapabilityExceeded,
                              "Requested VSG hardware gain outside " + caps.model_name + " range");
        }
    }
    std::vector<bool> seen_tx_ch(caps.num_tx_channels, false);
    for (std::size_t ch : cfg.channels) {
        if (ch >= caps.num_tx_channels || seen_tx_ch[ch]) {
            return make_error(ErrorCode::HardwareCapabilityExceeded,
                              "Invalid or duplicate TX channel index for " + caps.model_name);
        }
        seen_tx_ch[ch] = true;
    }
    return {};
}

[[nodiscard]] Error make_virtual_tx_overload_error(const HardwareCapabilities& caps,
                                                   const VsgConfig& cfg,
                                                   std::size_t phys_ch,
                                                   double target_gain_db,
                                                   double eff_max_gain_db,
                                                   double tx_loss_db,
                                                   double tx_cal_db) {
    std::ostringstream oss;
    oss << std::fixed << std::setprecision(2)
        << "Signal overdriven (dynamic range overload / VSG TX saturation): ";
    if (cfg.hw_gain_override_db) {
        oss << "requested VSG hardware gain " << target_gain_db
            << " dB exceeds calibrated linear ceiling " << eff_max_gain_db
            << " dB on channel " << phys_ch << ". How to fix: lower VSG:GAIN to <= "
            << eff_max_gain_db << " dB (or set VSG:GAIN AUTO), or add an external linear PA.";
    } else {
        const double max_pow_dbm =
            eff_max_gain_db - caps.tx_zero_dbm_gain_db - tx_loss_db - tx_cal_db;
        oss << "requested VSG power " << cfg.power_dbm << " dBm (+ path loss "
            << tx_loss_db << " dB + cal " << tx_cal_db << " dB) requires TX gain "
            << target_gain_db << " dB, exceeding linear ceiling " << eff_max_gain_db
            << " dB. How to fix: lower VSG:POW to <= " << max_pow_dbm
            << " dBm, reduce external fixture/splitter loss, or add an external linear PA.";
    }
    return Error{ErrorCode::DynamicRangeOverload, oss.str()};
}

[[nodiscard]] Error make_virtual_tx_underload_error(const HardwareCapabilities& caps,
                                                    const VsgConfig& cfg,
                                                    double target_gain_db,
                                                    double tx_loss_db,
                                                    double tx_cal_db) {
    const double min_pow_dbm =
        (caps.tx_min_gain_db - 30.0) - caps.tx_zero_dbm_gain_db - tx_loss_db - tx_cal_db;
    std::ostringstream oss;
    oss << std::fixed << std::setprecision(2)
        << "Signal underdriven (dynamic range underload / VSG DAC floor): requested "
        << "VSG power " << cfg.power_dbm << " dBm requires "
        << (caps.tx_min_gain_db - target_gain_db)
        << " dB of digital DAC backoff below minimum TX gain (" << caps.tx_min_gain_db
        << " dB), degrading SNR/EVM via DAC quantization & LO leakage. How to fix: "
        << "insert an external RF attenuator (e.g. 20-40 dB), configure it in "
        << "ROUT:VSG:LOSS, and raise VSG:POW to >= " << min_pow_dbm << " dBm.";
    return Error{ErrorCode::DynamicRangeUnderload, oss.str()};
}

[[nodiscard]] Result<void> check_tx_dynamic_range(const HardwareCapabilities& caps,
                                                  const VirtualCalibrationSnapshot* vcal,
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
            return std::unexpected(make_virtual_tx_overload_error(
                caps, cfg, phys_ch, target_gain_db, eff_max_gain_db, tx_loss_db, tx_cal_db));
        }
        if (target_gain_db < caps.tx_min_gain_db - 30.0) {
            return std::unexpected(
                make_virtual_tx_underload_error(caps, cfg, target_gain_db, tx_loss_db, tx_cal_db));
        }
    }
    return {};
}

[[nodiscard]] std::vector<std::size_t> resolve_virtual_tx_channels(
    const HardwareCapabilities& caps,
    const VsgConfig& cfg,
    std::size_t wf_ch) {
    std::vector<std::size_t> target_chs;
    if (cfg.channels.empty()) {
        const std::size_t cnt = std::min(wf_ch, caps.num_tx_channels);
        for (std::size_t i = 0; i < cnt; ++i) {
            target_chs.push_back(i);
        }
    } else if (!cfg.channels_explicit && cfg.channels.size() == 1 && wf_ch > 1) {
        const std::size_t base = cfg.channels[0];
        const std::size_t cnt = std::min(wf_ch, caps.num_tx_channels - base);
        for (std::size_t i = 0; i < cnt; ++i) {
            target_chs.push_back(base + i);
        }
    } else {
        target_chs = cfg.channels;
    }
    return target_chs;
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
    // Clamp finite duration in double BEFORE duration_cast to prevent signed int64 overflow UB.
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
        cal_guard ? dynamic_cast<const VirtualCalibrationSnapshot*>(cal_guard.get()) : nullptr;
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
    if (auto v = validate_tx_waveform_and_config(caps_, waveform, cfg); !v) {
        return v;
    }

    const std::size_t wf_ch = std::max<std::size_t>(1, waveform->num_channels);
    const std::size_t samps_per_ch = waveform->samples.size() / wf_ch;
    const auto deadline =
        compute_tx_end_deadline(samps_per_ch, waveform->sample_rate_hz, cfg.repeat_count);
    const auto target_chs = resolve_virtual_tx_channels(caps_, cfg, wf_ch);

    if (!cfg.raw_uncalibrated) {
        auto cal_g = active_cal_.acquire();
        const auto* vcal =
            cal_g ? dynamic_cast<const VirtualCalibrationSnapshot*>(cal_g.get()) : nullptr;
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
        return; // Loopback tests consume finite repeats deterministically on VSA capture.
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
    if (channels.empty()) {
        return stop_tx();
    }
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
    if (!tx_active_.load(std::memory_order_acquire)) {
        return false;
    }
    std::lock_guard<std::mutex> lock(sim_mu_);
    refresh_wall_clock_tx_expiry_locked();
    return tx_active_.load(std::memory_order_relaxed);
}

bool VirtualRfDevice::is_tx_active_on_channels(
    std::span<const std::size_t> channels) const noexcept {
    if (channels.empty()) {
        return is_tx_active();
    }
    if (!tx_active_.load(std::memory_order_acquire)) {
        return false;
    }
    std::lock_guard<std::mutex> lock(sim_mu_);
    refresh_wall_clock_tx_expiry_locked();
    for (std::size_t phys_ch : channels) {
        if (phys_ch < tx_channels_.size() && tx_channels_[phys_ch].active) {
            return true;
        }
    }
    return false;
}

} // namespace astrolabe::hal
