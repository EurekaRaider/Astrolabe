#include <astrolabe/dsp/simd_ops.hpp>
#include <astrolabe/hal/linear_cal_table.hpp>
#include <astrolabe/hal/virtual/virtual_rf_device.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <iomanip>
#include <memory>
#include <mutex>
#include <numbers>
#include <optional>
#include <sstream>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace astrolabe::hal {

namespace {

[[nodiscard]] HardwareCapabilities build_b200_capabilities(const std::string& serial) {
    HardwareCapabilities c;
    c.serial = serial;
    c.backend_type = "virtual_b200";
    c.model_name = "Virtual USRP B200";
    c.num_rx_channels = 1;
    c.num_tx_channels = 1;
    c.min_freq_hz = 70e6;
    c.max_freq_hz = 6.0e9;
    c.max_instantaneous_bw_hz = 56e6;
    c.usable_flat_bw_hz = 40e6;
    c.max_sample_rate_hz = 61.44e6;
    c.supports_mimo_coherent = false;
    c.supports_multi_dut = false;
    c.supports_hw_replay = false;
    c.typical_evm_floor_db = -38.0;
    c.rx_min_ref_level_dbm = -70.0;
    c.rx_max_ref_level_dbm = -5.0;
    c.rx_max_peak_input_dbm = 0.0;
    c.rx_noise_figure_db = 8.0;
    c.rx_instantaneous_dr_db = 62.0;
    c.rx_min_gain_db = 0.0;
    c.rx_max_gain_db = 76.0;
    c.tx_min_gain_db = 0.0;
    c.tx_max_gain_db = 89.75;
    c.tx_zero_dbm_gain_db = 60.0;
    return c;
}

[[nodiscard]] HardwareCapabilities build_x410_capabilities(const std::string& serial) {
    HardwareCapabilities c;
    c.serial = serial;
    c.backend_type = "virtual_x410";
    c.model_name = "Virtual USRP X410 (ZBX)";
    c.num_rx_channels = 4;
    c.num_tx_channels = 4;
    c.min_freq_hz = 1e6;
    c.max_freq_hz = 7.2e9;
    c.max_instantaneous_bw_hz = 400e6;
    c.usable_flat_bw_hz = 320e6;
    c.max_sample_rate_hz = 491.52e6;
    c.supports_mimo_coherent = true;
    c.supports_multi_dut = true;
    c.supports_hw_replay = false;
    c.typical_evm_floor_db = -50.0;
    c.rx_min_ref_level_dbm = -75.0;
    c.rx_max_ref_level_dbm = 15.0;
    c.rx_max_peak_input_dbm = 20.0;
    c.rx_noise_figure_db = 6.0;
    c.rx_instantaneous_dr_db = 76.0;
    c.rx_min_gain_db = 0.0;
    c.rx_max_gain_db = 60.0;
    c.tx_min_gain_db = 0.0;
    c.tx_max_gain_db = 80.0;
    c.tx_zero_dbm_gain_db = 60.0;
    return c;
}

[[nodiscard]] Result<void> validate_vsa_channels_and_overrides(const HardwareCapabilities& caps,
                                                               const VsaConfig& cfg) {
    if (cfg.channels.empty() || cfg.channels.size() > caps.num_rx_channels) {
        return make_error(ErrorCode::HardwareCapabilityExceeded,
                          "Requested RX channel count exceeds " + caps.model_name + " channels");
    }
    std::vector<bool> seen_ch(caps.num_rx_channels, false);
    for (std::size_t ch : cfg.channels) {
        if (ch >= caps.num_rx_channels || seen_ch[ch]) {
            return make_error(ErrorCode::HardwareCapabilityExceeded,
                              "Invalid or duplicate RX channel index for " + caps.model_name);
        }
        seen_ch[ch] = true;
    }
    if (cfg.path_loss_override_db && !std::isfinite(*cfg.path_loss_override_db)) {
        return make_error(ErrorCode::InvalidArgument, "Non-finite VSA path_loss_override_db");
    }
    for (const auto& ov : cfg.channel_loss_override_db) {
        if (ov && !std::isfinite(*ov)) {
            return make_error(ErrorCode::InvalidArgument,
                              "Non-finite VSA channel_loss_override_db");
        }
    }
    if (cfg.hw_gain_override_db) {
        if (!std::isfinite(*cfg.hw_gain_override_db)) {
            return make_error(ErrorCode::InvalidArgument, "Non-finite VSA hw_gain_override_db");
        }
        if (*cfg.hw_gain_override_db < caps.rx_min_gain_db ||
            *cfg.hw_gain_override_db > caps.rx_max_gain_db) {
            return make_error(ErrorCode::HardwareCapabilityExceeded,
                              "Requested VSA hardware gain outside " + caps.model_name + " range");
        }
    }
    return {};
}

[[nodiscard]] Error make_rx_ceiling_overload_error(const IRfDevice& dev,
                                                   double rx_gain_db,
                                                   double ceil_gain_db,
                                                   std::size_t phys_ch) {
    std::ostringstream oss;
    oss << std::fixed << std::setprecision(2)
        << "Signal overdriven (dynamic range overload): requested VSA hardware gain "
        << rx_gain_db << " dB exceeds calibrated linear ceiling " << ceil_gain_db
        << " dB on channel " << phys_ch << ". How to fix: raise VSA:REFL to >= "
        << dev.nominal_rx_ref_level_dbm_for_gain(ceil_gain_db)
        << " dBm, or lower VSA:GAIN to <= " << ceil_gain_db
        << " dB, or add external attenuation.";
    return Error{ErrorCode::DynamicRangeOverload, oss.str()};
}

[[nodiscard]] Result<double> apply_virtual_rx_channel_cal(
    const IRfDevice& dev,
    CalibratedIqBurst& burst,
    const VsaConfig& cfg,
    const VirtualCalibrationSnapshot* vcal,
    std::size_t ch,
    double rx_gain_db,
    double dphi_ppm_rad) {
    const std::size_t phys_ch = ch < cfg.channels.size() ? cfg.channels[ch] : ch;
    if (vcal) {
        if (auto ceil_g = vcal->rx_ceiling_index.lookup(cfg.center_freq_hz, phys_ch);
            ceil_g && rx_gain_db > *ceil_g + 1e-3) {
            return std::unexpected(
                make_rx_ceiling_overload_error(dev, rx_gain_db, *ceil_g, phys_ch));
        }
    }
    const double rx_cal_db =
        vcal ? vcal->lookup_rx_offset_db(cfg.center_freq_hz, rx_gain_db, phys_ch) : 0.0;
    const double fixture_loss_db =
        resolve_channel_loss_db(cfg, ch, phys_ch, [&](std::size_t p) noexcept {
            return vcal ? vcal->lookup_fixture_loss_db(cfg.center_freq_hz, p, RfDirection::Rx,
                                                       cfg.fixture_id)
                        : 0.0;
        });
    const auto amp_scale =
        static_cast<float>(std::pow(10.0, (rx_cal_db + fixture_loss_db) / 20.0));

    ComplexF ch_dc = vcal ? vcal->rx_dc_offset : ComplexF{0.0f, 0.0f};
    const float iq00 = vcal ? vcal->iq_m00 : 1.0f;
    const float iq01 = vcal ? vcal->iq_m01 : 0.0f;
    float ch_iq10 = vcal ? vcal->iq_m10 : 0.0f;
    float ch_iq11 = vcal ? vcal->iq_m11 : 1.0f;
    if (vcal && !vcal->rx_iq_channels.empty()) {
        const auto ch_iq = lookup_channel_iq_dc(
            vcal->rx_iq_channels, vcal->rx_dc_offset, vcal->rx_iq_gain, vcal->rx_iq_phase, phys_ch);
        ch_dc = ch_iq.dc_offset;
        compute_iq_compensation_matrix(ch_iq.iq_phase, ch_iq.iq_gain, ch_iq10, ch_iq11);
    }
    auto ch_view = burst.channel_mutable_view(ch);
    dsp::apply_rx_linear_cal_inplace(ch_view, ch_dc, amp_scale * iq00, amp_scale * iq01,
                                     amp_scale * ch_iq10, amp_scale * ch_iq11);
    if (std::abs(dphi_ppm_rad) > 0.0) {
        dsp::frequency_shift_inplace(ch_view, dphi_ppm_rad);
    }
    return fixture_loss_db;
}

} // namespace

HardwareCapabilities VirtualRfDevice::build_capabilities(VirtualUsrpProfile profile,
                                                         const std::string& serial) {
    return (profile == VirtualUsrpProfile::B200) ? build_b200_capabilities(serial)
                                                 : build_x410_capabilities(serial);
}

VirtualRfDevice::VirtualRfDevice(VirtualUsrpProfile profile,
                                 std::string serial,
                                 VirtualHwImpairments impairments)
    : caps_(build_capabilities(profile, serial)),
      calibrator_(caps_.backend_type),
      active_cal_(calibrator_.make_default_snapshot({})),
      impairments_(impairments),
      tx_channels_(caps_.num_tx_channels) {
    dut_tones_.push_back(VirtualRfTone{5.18000125e9, -10.0, 0.25});
}

void VirtualRfDevice::publish_calibration_snapshot(
    std::unique_ptr<const ICalibrationSnapshot> snapshot) {
    active_cal_.publish(std::move(snapshot));
}

std::uint64_t VirtualRfDevice::active_calibration_version() const noexcept {
    auto guard = active_cal_.acquire();
    return guard ? guard->version() : 0;
}

std::string VirtualRfDevice::active_calibration_summary() const {
    auto guard = active_cal_.acquire();
    return guard ? guard->summary() : "uncalibrated";
}

double VirtualRfDevice::lookup_fixture_loss_db(double freq_hz,
                                               std::size_t channel,
                                               RfDirection dir,
                                               std::string_view fixture_id) const {
    auto guard = active_cal_.acquire();
    return guard ? guard->lookup_fixture_loss_db(freq_hz, channel, dir, fixture_id) : 0.0;
}

double VirtualRfDevice::lookup_port_fixture_loss_db(double freq_hz,
                                                    std::string_view port_id,
                                                    std::string_view fixture_id) const {
    auto guard = active_cal_.acquire();
    return guard ? guard->lookup_port_fixture_loss_db(freq_hz, port_id, fixture_id) : 0.0;
}

void VirtualRfDevice::set_virtual_dut_tones(std::vector<VirtualRfTone> tones) {
    std::lock_guard<std::mutex> lock(sim_mu_);
    dut_tones_ = std::move(tones);
}

void VirtualRfDevice::set_impairments(VirtualHwImpairments imp) {
    std::lock_guard<std::mutex> lock(sim_mu_);
    impairments_ = imp;
}

void VirtualRfDevice::set_tx_loopback(bool enabled) {
    std::lock_guard<std::mutex> lock(sim_mu_);
    tx_loopback_ = enabled;
}

void VirtualRfDevice::set_mimo_channel_matrix(std::size_t n_rx,
                                              std::size_t n_tx,
                                              std::vector<ComplexF> matrix_row_major) {
    std::lock_guard<std::mutex> lock(sim_mu_);
    mimo_h_rx_ = n_rx;
    mimo_h_tx_ = n_tx;
    mimo_h_ = std::move(matrix_row_major);
}

VirtualHwImpairments VirtualRfDevice::impairments() const {
    std::lock_guard<std::mutex> lock(sim_mu_);
    return impairments_;
}

double VirtualRfDevice::select_rx_gain_db(double ref_level_dbm) const noexcept {
    return std::clamp((caps_.rx_zero_dbfs_gain_db - 6.0) - ref_level_dbm,
                      caps_.rx_min_gain_db, caps_.rx_max_gain_db);
}

std::optional<double> VirtualRfDevice::calibrated_max_rx_gain_db(
    double freq_hz,
    std::size_t channel) const noexcept {
    auto cal_guard = active_cal_.acquire();
    const auto* vcal =
        cal_guard ? dynamic_cast<const VirtualCalibrationSnapshot*>(cal_guard.get()) : nullptr;
    if (!vcal) {
        return std::nullopt;
    }
    return vcal->rx_ceiling_index.lookup(freq_hz, channel);
}

Result<void> VirtualRfDevice::validate_vsa_config(const VsaConfig& cfg) const {
    if (!std::isfinite(cfg.center_freq_hz) || !std::isfinite(cfg.bandwidth_hz) ||
        !std::isfinite(cfg.sample_rate_hz) || !std::isfinite(cfg.ref_level_dbm) ||
        !std::isfinite(cfg.capture_time_s) || !std::isfinite(cfg.trigger_level_dbm)) {
        return make_error(ErrorCode::InvalidArgument, "Non-finite VSA numeric parameter");
    }
    if (cfg.center_freq_hz < caps_.min_freq_hz || cfg.center_freq_hz > caps_.max_freq_hz) {
        return make_error(ErrorCode::HardwareCapabilityExceeded,
                          "Requested center frequency outside " + caps_.model_name + " range");
    }
    if (cfg.bandwidth_hz <= 0.0 || cfg.bandwidth_hz > caps_.max_instantaneous_bw_hz) {
        return make_error(ErrorCode::HardwareCapabilityExceeded,
                          "Requested single-shot bandwidth exceeds " + caps_.model_name +
                              " instantaneous limit (" +
                              std::to_string(caps_.max_instantaneous_bw_hz / 1e6) + " MHz)");
    }
    if (cfg.sample_rate_hz <= 0.0 || cfg.sample_rate_hz > caps_.max_sample_rate_hz) {
        return make_error(ErrorCode::HardwareCapabilityExceeded,
                          "Requested sample rate exceeds " + caps_.model_name + " limit");
    }
    if (cfg.capture_time_s <= 0.0 || cfg.capture_time_s > 1.0 ||
        (cfg.sample_rate_hz * cfg.capture_time_s) > 67108864.0) {
        return make_error(ErrorCode::InvalidArgument,
                          "capture_time_s out of range (max 1.0 s / 64M samples per burst)");
    }
    if (cfg.trigger_source == TriggerSource::External) {
        return make_error(ErrorCode::NotSupported,
                          "Hardware EXTERNAL trigger input is not supported on Virtual USRP");
    }
    return validate_vsa_channels_and_overrides(caps_, cfg);
}

Result<CalibratedIqBurst> VirtualRfDevice::capture_raw_uncalibrated_burst(const VsaConfig& cfg) {
    if (auto v = validate_vsa_config(cfg); !v) {
        return std::unexpected(v.error());
    }
    const double rx_gain_db =
        cfg.hw_gain_override_db ? *cfg.hw_gain_override_db : select_rx_gain_db(cfg.ref_level_dbm);
    return synthesize_raw_burst(cfg, rx_gain_db);
}

Result<CalibratedIqBurst> VirtualRfDevice::capture_calibrated_burst(const VsaConfig& cfg) {
    auto burst_res = capture_raw_uncalibrated_burst(cfg);
    if (!burst_res) {
        return std::unexpected(burst_res.error());
    }
    auto burst = std::move(*burst_res);
    const double rx_gain_db = burst.meta.hw_gain_db;

    auto cal_guard = active_cal_.acquire();
    const auto* vcal =
        cal_guard ? dynamic_cast<const VirtualCalibrationSnapshot*>(cal_guard.get()) : nullptr;
    const double dphi_ppm_rad =
        (vcal && std::abs(vcal->freq_ppm) > 1e-12)
            ? (2.0 * std::numbers::pi * (cfg.center_freq_hz * vcal->freq_ppm * 1e-6) /
               burst.meta.sample_rate_hz)
            : 0.0;
    if (vcal) {
        burst.meta.calibration_version = vcal->version();
    }

    double applied_loss_db = 0.0;
    burst.meta.channel_fixture_loss_db.assign(burst.meta.num_channels, 0.0);
    for (std::size_t ch = 0; ch < burst.meta.num_channels; ++ch) {
        auto loss_res = apply_virtual_rx_channel_cal(*this, burst, cfg, vcal, ch, rx_gain_db,
                                                     dphi_ppm_rad);
        if (!loss_res) {
            return std::unexpected(loss_res.error());
        }
        burst.meta.channel_fixture_loss_db[ch] = *loss_res;
        applied_loss_db = (ch == 0) ? *loss_res : std::max(applied_loss_db, *loss_res);
    }
    burst.meta.applied_fixture_loss_db = applied_loss_db;
    return burst;
}

} // namespace astrolabe::hal
