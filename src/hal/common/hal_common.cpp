#include <astrolabe/hal/hal_common.hpp>

#include <astrolabe/dsp/simd_ops.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <iomanip>
#include <memory>
#include <mutex>
#include <optional>
#include <sstream>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace astrolabe::hal {

std::string LinearCalibrationSnapshot::summary() const {
    return format_linear_cal_summary(ver, backend, model, rx_power_table.size(),
                                     tx_power_table.size(), rx_gain_ceilings.size(),
                                     tx_gain_ceilings.size(), fixture_id, fixture_losses.size(),
                                     freq_ppm);
}

double LinearCalibrationSnapshot::lookup_rx_offset_db(double freq_hz,
                                                      double gain_db,
                                                      std::size_t channel) const noexcept {
    return rx_index.interpolate(freq_hz, gain_db, channel);
}

double LinearCalibrationSnapshot::resolve_tx_offset_db(double freq_hz,
                                                       double base_gain_db,
                                                       double min_gain_db,
                                                       double max_gain_db,
                                                       std::size_t channel) const noexcept {
    return tx_index.resolve_tx_gain_offset(freq_hz, base_gain_db, min_gain_db, max_gain_db, channel);
}

double LinearCalibrationSnapshot::lookup_fixture_loss_db(
    double freq_hz,
    std::size_t channel,
    RfDirection dir,
    std::string_view req_fixture_id) const noexcept {
    const std::string_view eff_fix =
        req_fixture_id.empty() ? std::string_view(fixture_id) : req_fixture_id;
    return fixture_loss_index.lookup_channel_db(freq_hz, channel, dir, eff_fix);
}

double LinearCalibrationSnapshot::lookup_port_fixture_loss_db(
    double freq_hz,
    std::string_view port_id,
    std::string_view req_fixture_id) const noexcept {
    const std::string_view eff_fix =
        req_fixture_id.empty() ? std::string_view(fixture_id) : req_fixture_id;
    return fixture_loss_index.lookup_port_db(freq_hz, port_id, eff_fix);
}

LinearHardwareCalibrator::LinearHardwareCalibrator(std::string backend_type,
                                                   std::string model_type)
    : backend_type_(std::move(backend_type)), model_type_(std::move(model_type)) {}

Result<void> LinearHardwareCalibrator::record_point(const CalibrationPoint& pt) {
    std::lock_guard<std::mutex> lock(mu_);
    return apply_cal_point_to_state(staged_, pt);
}

Result<CalRecordStatus> LinearHardwareCalibrator::record_point_with_status(
    const CalibrationPoint& pt) {
    std::lock_guard<std::mutex> lock(mu_);
    return apply_cal_point_to_state_with_status(staged_, pt);
}

std::optional<double> LinearHardwareCalibrator::mark_gain_saturated(RfDirection dir,
                                                                    std::size_t channel,
                                                                    double freq_hz,
                                                                    double saturated_gain_db) {
    std::lock_guard<std::mutex> lock(mu_);
    if (dir == RfDirection::Rx) {
        return lock_ceiling_from_lower_points(staged_.rx_table, staged_.rx_gain_ceilings, channel,
                                              freq_hz, saturated_gain_db);
    }
    return lock_ceiling_from_lower_points(staged_.tx_table, staged_.tx_gain_ceilings, channel,
                                          freq_hz, saturated_gain_db);
}

Result<void> LinearHardwareCalibrator::clear_staged() {
    std::lock_guard<std::mutex> lock(mu_);
    staged_ = LinearIqCalState{};
    return {};
}

Result<void> LinearHardwareCalibrator::load_baseline_payload(const std::string& payload_blob) {
    auto parsed = parse_linear_iq_cal_state(payload_blob);
    if (!parsed) return std::unexpected(parsed.error());
    std::lock_guard<std::mutex> lock(mu_);
    staged_ = std::move(*parsed);
    return {};
}

Result<std::string> LinearHardwareCalibrator::serialize_payload() const {
    std::lock_guard<std::mutex> lock(mu_);
    return serialize_linear_iq_cal_state(staged_);
}

namespace {

void populate_finite_sorted_fixture_losses(LinearCalibrationSnapshot& snap,
                                           const std::vector<FixturePathLossPoint>& raw_losses) {
    snap.fixture_losses.clear();
    snap.fixture_losses.reserve(raw_losses.size());
    for (const auto& pt : raw_losses) {
        // Filter non-finite rows before std::stable_sort to guarantee strict weak ordering.
        if (std::isfinite(pt.freq_hz) && std::isfinite(pt.loss_db)) {
            snap.fixture_losses.push_back(pt);
        }
    }
    std::stable_sort(snap.fixture_losses.begin(), snap.fixture_losses.end(),
                     [](const auto& a, const auto& b) { return a.freq_hz < b.freq_hz; });
    snap.fixture_loss_index.build(snap.fixture_losses);
}

} // namespace

Result<std::unique_ptr<const ICalibrationSnapshot>> LinearHardwareCalibrator::compile_snapshot(
    std::uint64_t version,
    const std::string& payload_blob,
    const std::vector<FixturePathLossPoint>& fixture_losses,
    const std::string& active_fixture) const {
    auto parsed = parse_linear_iq_cal_state(payload_blob);
    if (!parsed) return std::unexpected(parsed.error());

    auto snap = std::make_unique<LinearCalibrationSnapshot>();
    snap->ver = version;
    snap->backend = backend_type_;
    snap->model = model_type_;
    snap->fixture_id = active_fixture.empty() ? "DEFAULT" : active_fixture;
    populate_finite_sorted_fixture_losses(*snap, fixture_losses);

    snap->freq_ppm = parsed->freq_ppm;
    snap->rx_dc_offset = parsed->rx_dc_offset;
    snap->rx_iq_gain = parsed->rx_iq_gain;
    snap->rx_iq_phase = parsed->rx_iq_phase;
    snap->tx_dc_offset = parsed->tx_dc_offset;
    snap->tx_iq_gain = parsed->tx_iq_gain;
    snap->tx_iq_phase = parsed->tx_iq_phase;
    snap->rx_iq_channels = std::move(parsed->rx_iq_channels);
    snap->tx_iq_channels = std::move(parsed->tx_iq_channels);
    snap->rx_power_table = std::move(parsed->rx_table);
    snap->tx_power_table = std::move(parsed->tx_table);
    snap->rx_gain_ceilings = std::move(parsed->rx_gain_ceilings);
    snap->tx_gain_ceilings = std::move(parsed->tx_gain_ceilings);
    snap->rx_index = IndexedCalTable2D::build(snap->rx_power_table);
    snap->tx_index = IndexedCalTable2D::build(snap->tx_power_table);
    snap->rx_ceiling_index = IndexedGainCeilingTable::build(snap->rx_gain_ceilings, &snap->rx_index);
    snap->tx_ceiling_index = IndexedGainCeilingTable::build(snap->tx_gain_ceilings, &snap->tx_index);
    compute_iq_compensation_matrix(snap->rx_iq_phase, snap->rx_iq_gain, snap->iq_m10, snap->iq_m11);
    return std::unique_ptr<const ICalibrationSnapshot>(std::move(snap));
}

std::unique_ptr<const ICalibrationSnapshot> LinearHardwareCalibrator::make_default_snapshot(
    const std::vector<FixturePathLossPoint>& fixture_losses,
    const std::string& active_fixture) const {
    auto snap = std::make_unique<LinearCalibrationSnapshot>();
    snap->ver = 0;
    snap->backend = backend_type_;
    snap->model = model_type_;
    snap->fixture_id = active_fixture.empty() ? "DEFAULT" : active_fixture;
    populate_finite_sorted_fixture_losses(*snap, fixture_losses);
    return snap;
}

Result<void> validate_hal_unique_channels(std::span<const std::size_t> channels,
                                          std::size_t max_channels,
                                          bool allow_empty,
                                          std::string_view dir_label,
                                          std::string_view model_name) {
    if ((!allow_empty && channels.empty()) || channels.size() > max_channels) {
        return make_error(ErrorCode::HardwareCapabilityExceeded,
                          "Requested " + std::string(dir_label) + " channel count exceeds " +
                              std::string(model_name) + " channels");
    }
    std::vector<bool> seen(max_channels, false);
    for (std::size_t ch : channels) {
        if (ch >= max_channels || seen[ch]) {
            return make_error(ErrorCode::HardwareCapabilityExceeded,
                              "Invalid or duplicate " + std::string(dir_label) +
                                  " channel index for " + std::string(model_name));
        }
        seen[ch] = true;
    }
    return {};
}

Result<void> validate_hal_loss_and_gain_overrides(
    const std::optional<double>& path_loss_override_db,
    std::span<const std::optional<double>> channel_loss_override_db,
    const std::optional<double>& hw_gain_override_db,
    double min_gain_db,
    double max_gain_db,
    std::string_view role_label,
    std::string_view model_name) {
    constexpr double kMaxAbsLossDb = 200.0;
    if (path_loss_override_db &&
        (!std::isfinite(*path_loss_override_db) || std::abs(*path_loss_override_db) > kMaxAbsLossDb)) {
        return make_error(ErrorCode::InvalidArgument,
                          std::string(role_label) + " path_loss_override_db must be in [-200, 200] dB");
    }
    for (const auto& ov : channel_loss_override_db) {
        if (ov && (!std::isfinite(*ov) || std::abs(*ov) > kMaxAbsLossDb)) {
            return make_error(ErrorCode::InvalidArgument,
                              std::string(role_label) +
                                  " channel_loss_override_db must be in [-200, 200] dB");
        }
    }
    if (hw_gain_override_db) {
        if (!std::isfinite(*hw_gain_override_db)) {
            return make_error(ErrorCode::InvalidArgument,
                              "Non-finite " + std::string(role_label) + " hw_gain_override_db");
        }
        if (*hw_gain_override_db < min_gain_db || *hw_gain_override_db > max_gain_db) {
            return make_error(ErrorCode::HardwareCapabilityExceeded,
                              "Requested " + std::string(role_label) + " hardware gain outside " +
                                  std::string(model_name) + " range");
        }
    }
    return {};
}

Result<void> validate_common_vsa_config(const HardwareCapabilities& caps, const VsaConfig& cfg) {
    if (!std::isfinite(cfg.center_freq_hz) || !std::isfinite(cfg.bandwidth_hz) ||
        !std::isfinite(cfg.sample_rate_hz) || !std::isfinite(cfg.ref_level_dbm) ||
        !std::isfinite(cfg.capture_time_s) || !std::isfinite(cfg.trigger_level_dbm)) {
        return make_error(ErrorCode::InvalidArgument, "Non-finite VSA numeric parameter");
    }
    if (cfg.center_freq_hz < caps.min_freq_hz || cfg.center_freq_hz > caps.max_freq_hz) {
        return make_error(ErrorCode::HardwareCapabilityExceeded,
                          "Requested center frequency outside " + caps.model_name + " range");
    }
    if (cfg.bandwidth_hz < 1.0 || cfg.bandwidth_hz > caps.max_instantaneous_bw_hz) {
        return make_error(ErrorCode::HardwareCapabilityExceeded,
                          "Requested single-shot bandwidth outside " + caps.model_name +
                              " range (min 1 Hz)");
    }
    if (cfg.sample_rate_hz < 1.0e3 || cfg.sample_rate_hz > caps.max_sample_rate_hz) {
        return make_error(ErrorCode::HardwareCapabilityExceeded,
                          "Requested sample rate outside " + caps.model_name +
                              " range (min 1 kHz)");
    }
    if (cfg.capture_time_s <= 0.0 || cfg.capture_time_s > 1.0 ||
        (cfg.sample_rate_hz * cfg.capture_time_s) > 67108864.0) {
        return make_error(ErrorCode::InvalidArgument,
                          "capture_time_s out of range (max 1.0 s / 64M samples per burst)");
    }
    if (cfg.trigger_source == TriggerSource::External) {
        return make_error(ErrorCode::NotSupported,
                          "Hardware EXTERNAL trigger input is not supported on " + caps.model_name);
    }
    if (auto ch_ok = validate_hal_unique_channels(cfg.channels, caps.num_rx_channels,
                                                  /*allow_empty=*/false, "RX", caps.model_name);
        !ch_ok) {
        return ch_ok;
    }
    return validate_hal_loss_and_gain_overrides(
        cfg.path_loss_override_db, cfg.channel_loss_override_db, cfg.hw_gain_override_db,
        caps.rx_min_gain_db, caps.rx_max_gain_db, "VSA", caps.model_name);
}

Result<void> validate_common_vsg_config(
    const HardwareCapabilities& caps,
    const std::shared_ptr<const IdealBasebandWaveform>& wf,
    const VsgConfig& cfg,
    bool check_sample_rate) {
    if (!wf || wf->samples.empty() || wf->num_channels == 0 || wf->num_channels > 16 ||
        (wf->samples.size() % wf->num_channels != 0)) {
        return make_error(ErrorCode::InvalidArgument, "Null, empty, or misaligned TX waveform");
    }
    if (!dsp::all_finite_iq(wf->samples)) {
        return make_error(ErrorCode::InvalidArgument,
                          "TX waveform contains non-finite (NaN/Inf) IQ samples");
    }
    if (!std::isfinite(wf->sample_rate_hz) || wf->sample_rate_hz < 0.0 ||
        wf->sample_rate_hz > 1e11) {
        return make_error(ErrorCode::InvalidArgument,
                          "TX waveform sample_rate_hz must be finite and within [0, 1e11] Hz");
    }
    if (check_sample_rate &&
        (wf->sample_rate_hz <= 0.0 || wf->sample_rate_hz > caps.max_sample_rate_hz)) {
        return make_error(ErrorCode::HardwareCapabilityExceeded,
                          "TX waveform sample rate outside " + caps.model_name + " limit");
    }
    if (!std::isfinite(cfg.center_freq_hz) || cfg.center_freq_hz < caps.min_freq_hz ||
        cfg.center_freq_hz > caps.max_freq_hz) {
        return make_error(ErrorCode::HardwareCapabilityExceeded,
                          "VSG frequency outside " + caps.model_name + " range");
    }
    if (!std::isfinite(cfg.power_dbm)) {
        return make_error(ErrorCode::InvalidArgument, "Non-finite VSG power_dbm");
    }
    if (auto ov_ok = validate_hal_loss_and_gain_overrides(
            cfg.path_loss_override_db, cfg.channel_loss_override_db, cfg.hw_gain_override_db,
            caps.tx_min_gain_db, caps.tx_max_gain_db, "VSG", caps.model_name);
        !ov_ok) {
        return ov_ok;
    }
    return validate_hal_unique_channels(cfg.channels, caps.num_tx_channels,
                                        /*allow_empty=*/true, "TX", caps.model_name);
}

std::vector<std::size_t> resolve_hal_tx_channels(const HardwareCapabilities& caps,
                                                 const VsgConfig& cfg,
                                                 std::size_t wf_ch) {
    std::vector<std::size_t> target_chs;
    if (cfg.channels.empty()) {
        const std::size_t cnt = std::min(wf_ch, caps.num_tx_channels);
        for (std::size_t i = 0; i < cnt; ++i) target_chs.push_back(i);
    } else if (!cfg.channels_explicit && cfg.channels.size() == 1 && wf_ch > 1) {
        const std::size_t base = cfg.channels[0];
        const std::size_t cnt = std::min(wf_ch, caps.num_tx_channels - base);
        for (std::size_t i = 0; i < cnt; ++i) target_chs.push_back(base + i);
    } else {
        target_chs = cfg.channels;
    }
    return target_chs;
}

Error make_hal_rx_ceiling_error(const IRfDevice& dev,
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

Error make_hal_tx_overload_error(const HardwareCapabilities& caps,
                                 const VsgConfig& cfg,
                                 std::size_t phys_ch,
                                 double target_gain_db,
                                 double eff_max_gain_db,
                                 double dig_backoff_db,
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
            eff_max_gain_db - caps.tx_zero_dbm_gain_db - dig_backoff_db - tx_loss_db - tx_cal_db;
        oss << "requested VSG power " << cfg.power_dbm << " dBm (+ path loss "
            << tx_loss_db << " dB) requires TX gain " << target_gain_db
            << " dB, exceeding linear ceiling " << eff_max_gain_db
            << " dB. How to fix: lower VSG:POW to <= " << max_pow_dbm
            << " dBm, reduce external fixture/splitter loss, or add an external linear PA.";
    }
    return Error{ErrorCode::DynamicRangeOverload, oss.str()};
}

Error make_hal_tx_underload_error(const HardwareCapabilities& caps,
                                  const VsgConfig& cfg,
                                  double target_gain_db,
                                  double dig_backoff_db,
                                  double tx_loss_db,
                                  double tx_cal_db) {
    const double min_pow_dbm =
        (caps.tx_min_gain_db - 30.0) - caps.tx_zero_dbm_gain_db - dig_backoff_db - tx_loss_db - tx_cal_db;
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

Result<double> apply_hal_rx_channel_cal(const IRfDevice& dev,
                                        CalibratedIqBurst& burst,
                                        const VsaConfig& cfg,
                                        const LinearCalibrationSnapshot* cal,
                                        std::size_t ch_pos,
                                        double fallback_gain_db,
                                        double dphi_rad,
                                        double ceiling_tol_db,
                                        float extra_amp_scale) {
    const std::size_t phys_ch = ch_pos < cfg.channels.size() ? cfg.channels[ch_pos] : ch_pos;
    const double ch_rx_gain_db = (ch_pos < burst.meta.channel_hw_gains_db.size())
                                     ? burst.meta.channel_hw_gains_db[ch_pos]
                                     : fallback_gain_db;
    if (cal) {
        if (auto ceil_g = cal->rx_ceiling_index.lookup(cfg.center_freq_hz, phys_ch);
            ceil_g && ch_rx_gain_db > *ceil_g + ceiling_tol_db) {
            return std::unexpected(
                make_hal_rx_ceiling_error(dev, ch_rx_gain_db, *ceil_g, phys_ch));
        }
    }
    const double rx_cal_db =
        cal ? cal->lookup_rx_offset_db(cfg.center_freq_hz, ch_rx_gain_db, phys_ch) : 0.0;
    const double fixture_loss_db =
        resolve_channel_loss_db(cfg, ch_pos, phys_ch, [&](std::size_t p) noexcept {
            return cal ? cal->lookup_fixture_loss_db(cfg.center_freq_hz, p, RfDirection::Rx,
                                                     cfg.fixture_id)
                       : 0.0;
        });
    const auto amp_scale =
        extra_amp_scale * static_cast<float>(std::pow(10.0, (rx_cal_db + fixture_loss_db) / 20.0));
    if (!std::isfinite(amp_scale) || amp_scale <= 0.0f) {
        return make_error(ErrorCode::CalibrationError,
                          "Combined RX calibration and fixture path loss overflowed scale factor");
    }

    ComplexF ch_dc = cal ? cal->rx_dc_offset : ComplexF{0.0f, 0.0f};
    const float iq00 = cal ? cal->iq_m00 : 1.0f;
    const float iq01 = cal ? cal->iq_m01 : 0.0f;
    float ch_iq10 = cal ? cal->iq_m10 : 0.0f;
    float ch_iq11 = cal ? cal->iq_m11 : 1.0f;
    if (cal && !cal->rx_iq_channels.empty()) {
        const auto ch_iq = lookup_channel_iq_dc(
            cal->rx_iq_channels, cal->rx_dc_offset, cal->rx_iq_gain, cal->rx_iq_phase, phys_ch,
            cfg.center_freq_hz);
        ch_dc = ch_iq.dc_offset;
        compute_iq_compensation_matrix(ch_iq.iq_phase, ch_iq.iq_gain, ch_iq10, ch_iq11);
    }
    if (extra_amp_scale > 0.0f && std::abs(extra_amp_scale - 1.0f) > 1e-6f) {
        // When raw samples are still in unscaled fc32 units, convert sqrt(mW) ch_dc into fc32 units.
        ch_dc /= extra_amp_scale;
    }

    auto ch_view = burst.channel_mutable_view(ch_pos);
    dsp::apply_rx_linear_cal_inplace(ch_view, ch_dc, amp_scale * iq00, amp_scale * iq01,
                                     amp_scale * ch_iq10, amp_scale * ch_iq11);
    if (std::abs(dphi_rad) > 0.0) {
        dsp::frequency_shift_inplace(ch_view, dphi_rad);
    }
    return fixture_loss_db;
}

void compute_iq_compensation_matrix(double iq_phase_rad,
                                    double iq_gain,
                                    float& out_m10,
                                    float& out_m11) noexcept {
    const double cos_p = std::cos(iq_phase_rad);
    const double raw_denom = (1.0 + iq_gain) * (std::abs(cos_p) > 1e-6 ? cos_p : 1.0);
    const double denom = std::abs(raw_denom) > 1e-6 ? raw_denom : 1.0;
    out_m10 = static_cast<float>(std::abs(cos_p) > 1e-6 ? std::tan(iq_phase_rad) : 0.0);
    out_m11 = static_cast<float>(1.0 / denom);
}

const CalPoint2D* find_nearest_lower_gain_point(const std::vector<CalPoint2D>& table,
                                                std::size_t channel,
                                                double freq_hz,
                                                double upper_gain_db) noexcept {
    const CalPoint2D* nearest_lower = nullptr;
    for (const auto& p : table) {
        if (p.channel != channel || std::abs(p.freq_hz - freq_hz) > 1.0e6) continue;
        if (upper_gain_db - p.gain_db >= 0.5 && (!nearest_lower || p.gain_db > nearest_lower->gain_db)) {
            nearest_lower = &p;
        }
    }
    return nearest_lower;
}

std::optional<double> lock_ceiling_from_lower_points(const std::vector<CalPoint2D>& table,
                                                     std::vector<CalGainCeiling>& ceilings,
                                                     std::size_t channel,
                                                     double freq_hz,
                                                     double saturated_gain_db) {
    const CalPoint2D* nearest_lower =
        find_nearest_lower_gain_point(table, channel, freq_hz, saturated_gain_db);
    if (!nearest_lower) return std::nullopt;
    upsert_gain_ceiling(ceilings, CalGainCeiling{freq_hz, nearest_lower->gain_db, channel});
    return nearest_lower->gain_db;
}

} // namespace astrolabe::hal
