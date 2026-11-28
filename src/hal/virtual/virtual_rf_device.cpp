#include <astrolabe/dsp/simd_ops.hpp>
#include <astrolabe/hal/virtual/virtual_rf_device.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <iomanip>
#include <numbers>
#include <random>
#include <sstream>

namespace astrolabe::hal {

namespace {

double interpolate_2d_table(const std::vector<VirtualCalPoint2D>& table,
                            double freq_hz,
                            double gain_db) noexcept {
    if (table.empty()) {
        return 0.0;
    }
    if (table.size() == 1) {
        return table[0].offset_db;
    }

    // Collect distinct frequency entries closest in gain, or inverse-distance weighted
    // when points span multiple gains; reduces to exact piecewise linear interpolation
    // along frequency when points share gain!
    double exact_gain_tol = 1e-3;
    std::vector<const VirtualCalPoint2D*> same_gain;
    for (const auto& pt : table) {
        if (std::abs(pt.gain_db - gain_db) <= exact_gain_tol) {
            same_gain.push_back(&pt);
        }
    }

    const auto interp_freq = [&](const std::vector<const VirtualCalPoint2D*>& pts) -> double {
        if (pts.size() == 1) {
            return pts[0]->offset_db;
        }
        if (freq_hz <= pts.front()->freq_hz) {
            return pts.front()->offset_db;
        }
        if (freq_hz >= pts.back()->freq_hz) {
            return pts.back()->offset_db;
        }
        for (std::size_t i = 0; i + 1 < pts.size(); ++i) {
            const double f0 = pts[i]->freq_hz;
            const double f1 = pts[i + 1]->freq_hz;
            if (freq_hz >= f0 && freq_hz <= f1) {
                const double span = f1 - f0;
                if (span <= 0.0) {
                    return pts[i]->offset_db;
                }
                const double t = (freq_hz - f0) / span;
                return pts[i]->offset_db + t * (pts[i + 1]->offset_db - pts[i]->offset_db);
            }
        }
        return pts.back()->offset_db;
    };

    if (!same_gain.empty()) {
        return interp_freq(same_gain);
    }

    // Fall back to frequency-sorted nearest/linear interpolation across all points
    std::vector<const VirtualCalPoint2D*> all_pts;
    all_pts.reserve(table.size());
    for (const auto& pt : table) {
        all_pts.push_back(&pt);
    }
    return interp_freq(all_pts);
}

double interpolate_fixture_loss(const std::vector<FixturePathLossPoint>& losses,
                                double freq_hz) noexcept {
    if (losses.empty()) {
        return 0.0;
    }
    if (losses.size() == 1 || freq_hz <= losses.front().freq_hz) {
        return losses.front().loss_db;
    }
    if (freq_hz >= losses.back().freq_hz) {
        return losses.back().loss_db;
    }
    for (std::size_t i = 0; i + 1 < losses.size(); ++i) {
        const double f0 = losses[i].freq_hz;
        const double f1 = losses[i + 1].freq_hz;
        if (freq_hz >= f0 && freq_hz <= f1) {
            const double span = f1 - f0;
            if (span <= 0.0) {
                return losses[i].loss_db;
            }
            const double t = (freq_hz - f0) / span;
            return losses[i].loss_db + t * (losses[i + 1].loss_db - losses[i].loss_db);
        }
    }
    return losses.back().loss_db;
}

} // namespace

// ---------------------------------------------------------------------------
// VirtualCalibrationSnapshot
// ---------------------------------------------------------------------------

std::string VirtualCalibrationSnapshot::summary() const {
    std::ostringstream oss;
    oss << std::fixed << std::setprecision(4)
        << "ver=" << ver
        << ",backend=" << backend
        << ",model=" << model
        << ",rx_pts=" << rx_power_table.size()
        << ",tx_pts=" << tx_power_table.size()
        << ",fixture_pts=" << fixture_losses.size()
        << ",freq_ppm=" << freq_ppm;
    return oss.str();
}

double VirtualCalibrationSnapshot::lookup_rx_offset_db(double freq_hz,
                                                       double gain_db) const noexcept {
    return interpolate_2d_table(rx_power_table, freq_hz, gain_db);
}

double VirtualCalibrationSnapshot::lookup_tx_offset_db(double freq_hz,
                                                       double gain_db) const noexcept {
    return interpolate_2d_table(tx_power_table, freq_hz, gain_db);
}

double VirtualCalibrationSnapshot::lookup_fixture_loss_db(double freq_hz) const noexcept {
    return interpolate_fixture_loss(fixture_losses, freq_hz);
}

// ---------------------------------------------------------------------------
// VirtualHardwareCalibrator
// ---------------------------------------------------------------------------

VirtualHardwareCalibrator::VirtualHardwareCalibrator(std::string backend_type)
    : backend_type_(std::move(backend_type)) {}

Result<void> VirtualHardwareCalibrator::record_point(const CalibrationPoint& pt) {
    std::lock_guard<std::mutex> lock(mu_);
    switch (pt.type) {
    case CalEntryType::RxPower: {
        // offset_db = golden_dbm - measured_uncal_dbm (if measured_value is provided as raw reading)
        // Convention: reference_value holds golden_dbm, measured_value holds raw uncal_dbm.
        const double offset_db = pt.reference_value - pt.measured_value;
        auto it = std::find_if(staged_rx_.begin(), staged_rx_.end(), [&](const auto& p) {
            return std::abs(p.freq_hz - pt.freq_hz) < 1.0 &&
                   std::abs(p.gain_db - pt.gain_db) < 1e-3;
        });
        if (it != staged_rx_.end()) {
            it->offset_db = offset_db;
        } else {
            staged_rx_.push_back(VirtualCalPoint2D{pt.freq_hz, pt.gain_db, offset_db});
        }
        return {};
    }
    case CalEntryType::TxPower: {
        const double offset_db = pt.reference_value - pt.measured_value;
        auto it = std::find_if(staged_tx_.begin(), staged_tx_.end(), [&](const auto& p) {
            return std::abs(p.freq_hz - pt.freq_hz) < 1.0 &&
                   std::abs(p.gain_db - pt.gain_db) < 1e-3;
        });
        if (it != staged_tx_.end()) {
            it->offset_db = offset_db;
        } else {
            staged_tx_.push_back(VirtualCalPoint2D{pt.freq_hz, pt.gain_db, offset_db});
        }
        return {};
    }
    case CalEntryType::FreqPpm:
        staged_freq_ppm_ = pt.reference_value;
        return {};
    case CalEntryType::RxIqDc:
        staged_dc_ = ComplexF(static_cast<float>(pt.reference_value),
                              static_cast<float>(pt.measured_value));
        staged_iq_gain_ = pt.extra_b;
        staged_iq_phase_ = pt.extra_a;
        return {};
    case CalEntryType::TxIqDc:
        return {};
    }
    return make_error(ErrorCode::InvalidArgument, "Unsupported CalibrationPoint type");
}

Result<void> VirtualHardwareCalibrator::clear_staged() {
    std::lock_guard<std::mutex> lock(mu_);
    staged_rx_.clear();
    staged_tx_.clear();
    staged_freq_ppm_ = 0.0;
    staged_dc_ = ComplexF{0.0f, 0.0f};
    staged_iq_gain_ = 0.0;
    staged_iq_phase_ = 0.0;
    return {};
}

Result<std::string> VirtualHardwareCalibrator::serialize_payload() const {
    std::lock_guard<std::mutex> lock(mu_);
    std::ostringstream oss;
    oss << std::setprecision(12);
    oss << "freq_ppm=" << staged_freq_ppm_ << "\n";
    oss << "dc_i=" << staged_dc_.real() << "\n";
    oss << "dc_q=" << staged_dc_.imag() << "\n";
    oss << "iq_gain=" << staged_iq_gain_ << "\n";
    oss << "iq_phase=" << staged_iq_phase_ << "\n";
    for (const auto& p : staged_rx_) {
        oss << "rx=" << p.freq_hz << "," << p.gain_db << "," << p.offset_db << "\n";
    }
    for (const auto& p : staged_tx_) {
        oss << "tx=" << p.freq_hz << "," << p.gain_db << "," << p.offset_db << "\n";
    }
    return oss.str();
}

Result<std::unique_ptr<const ICalibrationSnapshot>> VirtualHardwareCalibrator::compile_snapshot(
    std::uint64_t version,
    const std::string& payload_blob,
    const std::vector<FixturePathLossPoint>& fixture_losses) const {
    auto snap = std::make_unique<VirtualCalibrationSnapshot>();
    snap->ver = version;
    snap->backend = backend_type_;
    snap->fixture_losses = fixture_losses;
    std::sort(snap->fixture_losses.begin(), snap->fixture_losses.end(),
              [](const auto& a, const auto& b) { return a.freq_hz < b.freq_hz; });

    double iq_gain = 0.0;
    double iq_phase = 0.0;
    float dc_i = 0.0f;
    float dc_q = 0.0f;

    std::istringstream iss(payload_blob);
    std::string line;
    while (std::getline(iss, line)) {
        if (line.empty()) continue;
        const auto eq = line.find('=');
        if (eq == std::string::npos) continue;
        const std::string key = line.substr(0, eq);
        const std::string val = line.substr(eq + 1);
        try {
            if (key == "freq_ppm") {
                snap->freq_ppm = std::stod(val);
            } else if (key == "dc_i") {
                dc_i = std::stof(val);
            } else if (key == "dc_q") {
                dc_q = std::stof(val);
            } else if (key == "iq_gain") {
                iq_gain = std::stod(val);
            } else if (key == "iq_phase") {
                iq_phase = std::stod(val);
            } else if (key == "rx" || key == "tx") {
                std::istringstream csv(val);
                std::string f_s, g_s, o_s;
                if (std::getline(csv, f_s, ',') && std::getline(csv, g_s, ',') &&
                    std::getline(csv, o_s, ',')) {
                    VirtualCalPoint2D pt{std::stod(f_s), std::stod(g_s), std::stod(o_s)};
                    if (key == "rx") {
                        snap->rx_power_table.push_back(pt);
                    } else {
                        snap->tx_power_table.push_back(pt);
                    }
                }
            }
        } catch (...) {
            return make_error(ErrorCode::CalibrationError,
                              "Malformed VirtualHardwareCalibrator payload line: " + line);
        }
    }

    auto sort_pts = [](std::vector<VirtualCalPoint2D>& vec) {
        std::sort(vec.begin(), vec.end(), [](const auto& a, const auto& b) {
            if (a.freq_hz != b.freq_hz) return a.freq_hz < b.freq_hz;
            return a.gain_db < b.gain_db;
        });
    };
    sort_pts(snap->rx_power_table);
    sort_pts(snap->tx_power_table);

    snap->rx_dc_offset = ComplexF(dc_i, dc_q);
    // Compute inverse of forward IQ impairment matrix:
    // Forward model: I' = I, Q' = (1 + g) * (-sin(phi)*I + cos(phi)*Q)
    // Inverse matrix:
    //   I = I'
    //   Q = tan(phi)*I' + 1/((1 + g)*cos(phi)) * Q'
    const double cos_p = std::cos(iq_phase);
    const double denom = (1.0 + iq_gain) * (std::abs(cos_p) > 1e-6 ? cos_p : 1.0);
    snap->iq_m00 = 1.0f;
    snap->iq_m01 = 0.0f;
    snap->iq_m10 = static_cast<float>(std::tan(iq_phase));
    snap->iq_m11 = static_cast<float>(1.0 / denom);

    return std::unique_ptr<const ICalibrationSnapshot>(std::move(snap));
}

std::unique_ptr<const ICalibrationSnapshot> VirtualHardwareCalibrator::make_default_snapshot(
    const std::vector<FixturePathLossPoint>& fixture_losses) const {
    auto snap = std::make_unique<VirtualCalibrationSnapshot>();
    snap->ver = 0;
    snap->backend = backend_type_;
    snap->fixture_losses = fixture_losses;
    std::sort(snap->fixture_losses.begin(), snap->fixture_losses.end(),
              [](const auto& a, const auto& b) { return a.freq_hz < b.freq_hz; });
    return snap;
}

// ---------------------------------------------------------------------------
// VirtualRfDevice
// ---------------------------------------------------------------------------

HardwareCapabilities VirtualRfDevice::build_capabilities(VirtualUsrpProfile profile,
                                                         const std::string& serial) {
    HardwareCapabilities c;
    c.serial = serial;
    if (profile == VirtualUsrpProfile::B200) {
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
        c.rx_max_peak_input_dbm = 0.0; // B200 front-end compression ceiling without external atten
        c.rx_noise_figure_db = 8.0;
        c.rx_instantaneous_dr_db = 62.0; // 12-bit ADC effective dynamic range
    } else {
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
        c.supports_hw_replay = true;
        c.typical_evm_floor_db = -50.0;
        c.rx_min_ref_level_dbm = -75.0;
        c.rx_max_ref_level_dbm = 15.0;
        c.rx_max_peak_input_dbm = 20.0; // X410 ZBX with internal DSA attenuation
        c.rx_noise_figure_db = 6.0;
        c.rx_instantaneous_dr_db = 76.0; // 14-bit RFSoC ADC effective dynamic range
    }
    return c;
}

VirtualRfDevice::VirtualRfDevice(VirtualUsrpProfile profile,
                                 std::string serial,
                                 VirtualHwImpairments impairments)
    : caps_(build_capabilities(profile, serial)),
      calibrator_(caps_.backend_type),
      active_cal_(calibrator_.make_default_snapshot({})),
      impairments_(impairments) {
    // Default virtual DUT CW tone at 5180 MHz + 1250 Hz, -10.0 dBm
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
    // Deterministic mapping from reference level to simulated analog RX gain (0..60 dB)
    return std::clamp(30.0 - ref_level_dbm, 0.0, 60.0);
}

Result<void> VirtualRfDevice::validate_vsa_config(const VsaConfig& cfg) const {
    if (cfg.center_freq_hz < caps_.min_freq_hz || cfg.center_freq_hz > caps_.max_freq_hz) {
        return make_error(ErrorCode::HardwareCapabilityExceeded,
                          "Requested center frequency outside " + caps_.model_name + " range");
    }
    if (cfg.bandwidth_hz > caps_.max_instantaneous_bw_hz) {
        return make_error(ErrorCode::HardwareCapabilityExceeded,
                          "Requested single-shot bandwidth exceeds " + caps_.model_name +
                              " instantaneous limit (" +
                              std::to_string(caps_.max_instantaneous_bw_hz / 1e6) + " MHz)");
    }
    if (cfg.sample_rate_hz <= 0.0 || cfg.sample_rate_hz > caps_.max_sample_rate_hz) {
        return make_error(ErrorCode::HardwareCapabilityExceeded,
                          "Requested sample rate exceeds " + caps_.model_name + " limit");
    }
    if (cfg.channels.empty() || cfg.channels.size() > caps_.num_rx_channels) {
        return make_error(ErrorCode::HardwareCapabilityExceeded,
                          "Requested RX channel count exceeds " + caps_.model_name + " channels");
    }
    for (std::size_t ch : cfg.channels) {
        if (ch >= caps_.num_rx_channels) {
            return make_error(ErrorCode::HardwareCapabilityExceeded,
                              "Invalid RX channel index for " + caps_.model_name);
        }
    }
    if (cfg.capture_time_s <= 0.0) {
        return make_error(ErrorCode::InvalidArgument, "capture_time_s must be positive");
    }
    return {};
}

Result<CalibratedIqBurst> VirtualRfDevice::synthesize_raw_burst(const VsaConfig& cfg,
                                                                double /*rx_gain_db*/) {
    const auto num_ch = cfg.channels.size();
    const auto n_samp = static_cast<std::size_t>(
        std::max<double>(64.0, std::round(cfg.sample_rate_hz * cfg.capture_time_s)));

    VirtualHwImpairments imp;
    std::vector<VirtualRfTone> tones;
    bool loopback = false;
    IdealBasebandWaveform tx_wf;
    VsgConfig tx_c;
    std::size_t h_rx = 0;
    std::size_t h_tx = 0;
    std::vector<ComplexF> h_mat;
    {
        std::lock_guard<std::mutex> lock(sim_mu_);
        imp = impairments_;
        tones = dut_tones_;
        loopback = tx_loopback_ && tx_active_.load(std::memory_order_acquire);
        if (loopback) {
            tx_wf = tx_waveform_;
            tx_c = tx_cfg_;
            h_rx = mimo_h_rx_;
            h_tx = mimo_h_tx_;
            h_mat = mimo_h_;
        }
    }

    CalibratedIqBurst burst;
    burst.meta.center_freq_hz = cfg.center_freq_hz;
    burst.meta.sample_rate_hz = cfg.sample_rate_hz;
    burst.meta.bandwidth_hz = cfg.bandwidth_hz;
    burst.meta.num_channels = num_ch;
    burst.meta.samples_per_channel = n_samp;
    burst.meta.timestamp_ns = static_cast<std::uint64_t>(
        std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::steady_clock::now().time_since_epoch())
            .count());
    burst.meta.noise_floor_dbm_hz = -174.0 + caps_.rx_noise_figure_db;
    // Simulated ADC full-scale input power for the current VSA reference level (+6 dB headroom,
    // capped by hardware physical compression ceiling rx_max_peak_input_dbm).
    const double adc_fs_dbm = std::min(caps_.rx_max_peak_input_dbm, cfg.ref_level_dbm + 6.0);
    burst.meta.adc_full_scale_dbm = adc_fs_dbm;
    const float adc_clip_amp = static_cast<float>(std::pow(10.0, adc_fs_dbm / 20.0));
    burst.samples.assign(num_ch * n_samp, ComplexF{0.0f, 0.0f});

    // Effective LO frequency with simulated hardware crystal error (ppm)
    const double actual_lo_hz = cfg.center_freq_hz * (1.0 + imp.lo_freq_error_ppm * 1e-6);

    // Hardware uncalibrated amplitude error (dB -> linear sqrt(mW) multiplier)
    const double hw_gain_err_db =
        imp.rx_gain_error_db + imp.rx_gain_slope_db_per_ghz * (cfg.center_freq_hz / 1e9);
    const double hw_gain_lin = std::pow(10.0, hw_gain_err_db / 20.0);

    // Noise standard deviation per I/Q component in sqrt(mW)
    const double noise_power_mw =
        std::pow(10.0, (imp.noise_floor_dbm_hz + 10.0 * std::log10(cfg.sample_rate_hz)) / 10.0);
    const float noise_sigma = static_cast<float>(std::sqrt(0.5 * noise_power_mw));

    const std::uint64_t seed = 0xA5701ABEu ^ capture_seq_.fetch_add(1, std::memory_order_relaxed);
    std::mt19937 rng(static_cast<std::uint32_t>(seed));
    std::normal_distribution<float> gauss(0.0f, noise_sigma);

    const double half_fs = 0.5 * cfg.sample_rate_hz;
    const double flat_half_bw = 0.5 * caps_.usable_flat_bw_hz;

    for (std::size_t ch = 0; ch < num_ch; ++ch) {
        auto out = burst.channel_mutable_view(ch);

        if (loopback && !tx_wf.samples.empty()) {
            const std::size_t tx_ch_cnt = std::max<std::size_t>(1, tx_wf.num_channels);
            const std::size_t tx_ch_len = tx_wf.samples.size() / tx_ch_cnt;
            const double tx_amp_mw = std::pow(10.0, tx_c.power_dbm / 20.0) * hw_gain_lin;
            const double freq_diff = tx_c.center_freq_hz - actual_lo_hz;
            const double dphi = 2.0 * std::numbers::pi * freq_diff / cfg.sample_rate_hz;
            const double rate_ratio =
                (tx_wf.sample_rate_hz > 0.0) ? (tx_wf.sample_rate_hz / cfg.sample_rate_hz) : 1.0;
            const bool exact_rate = std::abs(rate_ratio - 1.0) < 1e-6;
            const bool has_custom_h = (h_rx >= num_ch && h_tx >= tx_ch_cnt && h_mat.size() >= h_rx * h_tx);

            // When downsampling a wideband TX waveform onto a narrower RX segment rate
            // (e.g. B200 50 MSps capturing a 160 MSps 80 MHz Wi-Fi signal), apply an
            // anti-aliasing windowed-sinc decimation filter after LO mixing (like a real USRP DDC!).
            const double tx_fs = (tx_wf.sample_rate_hz > 0.0) ? tx_wf.sample_rate_hz : cfg.sample_rate_hz;
            // Analog TX DAC reconstruction filter suppresses digital periodic alias images
            // when the RX segment LO tunes outside the TX waveform's Nyquist band (+/- tx_fs/2).
            const double tx_occ_half =
                (tx_wf.occupied_bw_hz > 0.0) ? (0.5 * tx_wf.occupied_bw_hz) : (0.5 * tx_fs);
            const bool rx_outside_tx_nyquist =
                (std::abs(freq_diff) >= 0.5 * tx_fs) &&
                (std::abs(freq_diff) - 0.5 * caps_.usable_flat_bw_hz >= tx_occ_half - 1e6);
            const double dac_image_atten = rx_outside_tx_nyquist ? 1e-3 : 1.0; // -60 dB analog filter rejection
            const double tx_amp_eff = tx_amp_mw * dac_image_atten;
            const double dphi_tx = 2.0 * std::numbers::pi * freq_diff / tx_fs;
            const int aa_half = exact_rate ? 0 : static_cast<int>(std::clamp(std::ceil(rate_ratio * 6.0), 8.0, 48.0));
            const double cutoff_norm = exact_rate ? 0.5 : std::min(0.45, 0.42 * cfg.sample_rate_hz / tx_fs);
            std::vector<float> aa_taps;
            if (!exact_rate) {
                aa_taps.resize(static_cast<std::size_t>(2 * aa_half + 1));
                double wsum = 0.0;
                for (int m = -aa_half; m <= aa_half; ++m) {
                    const double sinc = (m == 0) ? (2.0 * cutoff_norm)
                                                 : (std::sin(2.0 * std::numbers::pi * cutoff_norm * m) /
                                                    (std::numbers::pi * m));
                    const double w = 0.54 + 0.46 * std::cos(std::numbers::pi * m / aa_half);
                    aa_taps[static_cast<std::size_t>(m + aa_half)] = static_cast<float>(sinc * w);
                    wsum += sinc * w;
                }
                if (std::abs(wsum) > 1e-12) {
                    for (float& t : aa_taps) t /= static_cast<float>(wsum);
                }
            }

            for (std::size_t n = 0; n < n_samp; ++n) {
                ComplexF mixed{0.0f, 0.0f};
                if (exact_rate) {
                    for (std::size_t s = 0; s < tx_ch_cnt; ++s) {
                        const ComplexF h_rs = has_custom_h
                                                  ? h_mat[ch * h_tx + s]
                                                  : ((ch == s) ? ComplexF{1.0f, 0.0f} : ComplexF{0.0f, 0.0f});
                        if (h_rs == ComplexF{0.0f, 0.0f}) continue;
                        mixed += h_rs * tx_wf.samples[s * tx_ch_len + (n % tx_ch_len)];
                    }
                    const double ph = dphi * static_cast<double>(n);
                    const ComplexF rot(static_cast<float>(std::cos(ph)),
                                       static_cast<float>(std::sin(ph)));
                    out[n] = mixed * rot * static_cast<float>(tx_amp_eff);
                } else {
                    const double center_pos = static_cast<double>(n) * rate_ratio;
                    const auto c_idx = static_cast<std::int64_t>(std::llround(center_pos));
                    for (int m = -aa_half; m <= aa_half; ++m) {
                        const std::int64_t tx_i = c_idx + m;
                        const std::size_t wrapped =
                            static_cast<std::size_t>((tx_i % static_cast<std::int64_t>(tx_ch_len) +
                                                      static_cast<std::int64_t>(tx_ch_len)) %
                                                     static_cast<std::int64_t>(tx_ch_len));
                        ComplexF samp_m{0.0f, 0.0f};
                        for (std::size_t s = 0; s < tx_ch_cnt; ++s) {
                            const ComplexF h_rs = has_custom_h
                                                      ? h_mat[ch * h_tx + s]
                                                      : ((ch == s) ? ComplexF{1.0f, 0.0f} : ComplexF{0.0f, 0.0f});
                            if (h_rs == ComplexF{0.0f, 0.0f}) continue;
                            samp_m += h_rs * tx_wf.samples[s * tx_ch_len + wrapped];
                        }
                        const double ph = dphi_tx * static_cast<double>(tx_i);
                        const ComplexF rot(static_cast<float>(std::cos(ph)),
                                           static_cast<float>(std::sin(ph)));
                        mixed += samp_m * rot * aa_taps[static_cast<std::size_t>(m + aa_half)];
                    }
                    out[n] = mixed * static_cast<float>(tx_amp_eff);
                }
            }
        } else {
            for (const auto& tone : tones) {
                const double f_bb = tone.rf_freq_hz - actual_lo_hz;
                if (std::abs(f_bb) >= half_fs * 0.98) {
                    continue; // Rejected by analog anti-aliasing filter
                }
                // Simulate realistic passband edge roll-off outside usable_flat_bw_hz
                double edge_atten_db = 0.0;
                if (imp.simulate_edge_rolloff && std::abs(f_bb) > flat_half_bw) {
                    const double frac = (std::abs(f_bb) - flat_half_bw) /
                                        std::max(1.0, half_fs - flat_half_bw);
                    edge_atten_db = -12.0 * frac * frac;
                }
                // Linear amplitude in sqrt(mW)
                const double amp =
                    std::pow(10.0, (tone.power_dbm + edge_atten_db) / 20.0) * hw_gain_lin;
                const double omega = 2.0 * std::numbers::pi * f_bb / cfg.sample_rate_hz;
                const double ph0 = tone.initial_phase_rad + 0.1 * static_cast<double>(ch);
                for (std::size_t n = 0; n < n_samp; ++n) {
                    const double ph = ph0 + omega * static_cast<double>(n);
                    out[n] += ComplexF(static_cast<float>(amp * std::cos(ph)),
                                       static_cast<float>(amp * std::sin(ph)));
                }
            }
        }

        // Apply simulated hardware IQ imbalance, DC offset, and thermal AWGN
        const double g_imbal = imp.rx_iq_gain_imbal;
        const double cos_p = std::cos(imp.rx_iq_phase_imbal_rad);
        const double sin_p = std::sin(imp.rx_iq_phase_imbal_rad);

        for (std::size_t n = 0; n < n_samp; ++n) {
            const float i_val = out[n].real();
            const float q_val = out[n].imag();
            float i_imp = i_val + imp.rx_dc_offset.real() + gauss(rng);
            float q_imp =
                static_cast<float>((1.0 + g_imbal) * (-sin_p * i_val + cos_p * q_val)) +
                imp.rx_dc_offset.imag() + gauss(rng);
            // Detect & simulate physical ADC clipping when input exceeds ADC full scale
            if (std::abs(i_imp) > adc_clip_amp || std::abs(q_imp) > adc_clip_amp) {
                burst.meta.is_saturated = true;
                i_imp = std::clamp(i_imp, -adc_clip_amp, adc_clip_amp);
                q_imp = std::clamp(q_imp, -adc_clip_amp, adc_clip_amp);
            }
            out[n] = ComplexF(i_imp, q_imp);
        }
    }

    return burst;
}

Result<double> VirtualRfDevice::measure_raw_uncalibrated_power_dbm(const VsaConfig& cfg) {
    if (auto v = validate_vsa_config(cfg); !v) {
        return std::unexpected(v.error());
    }
    const double rx_gain_db = select_rx_gain_db(cfg.ref_level_dbm);
    auto raw = synthesize_raw_burst(cfg, rx_gain_db);
    if (!raw) {
        return std::unexpected(raw.error());
    }
    const auto stats = dsp::compute_power_stats_mw(raw->channel_view(0));
    return 10.0 * std::log10(std::max(1e-20, stats.mean_mw));
}

Result<CalibratedIqBurst> VirtualRfDevice::capture_calibrated_burst(const VsaConfig& cfg) {
    if (auto v = validate_vsa_config(cfg); !v) {
        return std::unexpected(v.error());
    }

    const double rx_gain_db = select_rx_gain_db(cfg.ref_level_dbm);
    auto burst_res = synthesize_raw_burst(cfg, rx_gain_db);
    if (!burst_res) {
        return std::unexpected(burst_res.error());
    }
    auto burst = std::move(*burst_res);

    // Wait-free Epoch-RCU pin of the active immutable calibration snapshot!
    auto cal_guard = active_cal_.acquire();
    const auto* vcal =
        cal_guard ? dynamic_cast<const VirtualCalibrationSnapshot*>(cal_guard.get()) : nullptr;

    if (vcal) {
        burst.meta.calibration_version = vcal->version();

        const double rx_cal_db = vcal->lookup_rx_offset_db(cfg.center_freq_hz, rx_gain_db);
        const double fixture_loss_db = vcal->lookup_fixture_loss_db(cfg.center_freq_hz);
        // Total amplitude multiplier in sqrt(mW): compensates hardware RX cal + external cable loss
        const float amp_scale =
            static_cast<float>(std::pow(10.0, (rx_cal_db + fixture_loss_db) / 20.0));

        const float m00 = amp_scale * vcal->iq_m00;
        const float m01 = amp_scale * vcal->iq_m01;
        const float m10 = amp_scale * vcal->iq_m10;
        const float m11 = amp_scale * vcal->iq_m11;

        // Apply fused SIMD linear calibration (DC removal + 2x2 IQ correction + power scaling)
        for (std::size_t ch = 0; ch < burst.meta.num_channels; ++ch) {
            auto ch_view = burst.channel_mutable_view(ch);
            dsp::apply_rx_linear_cal_inplace(ch_view, vcal->rx_dc_offset, m00, m01, m10, m11);

            // Apply calibrated frequency PPM digital frequency shift so pure baseband algorithms
            // receive exact calibrated frequency without knowing hardware TCXO offset!
            if (std::abs(vcal->freq_ppm) > 1e-12) {
                const double df_corr_hz = cfg.center_freq_hz * vcal->freq_ppm * 1e-6;
                const double dphi = 2.0 * std::numbers::pi * df_corr_hz / burst.meta.sample_rate_hz;
                for (std::size_t n = 0; n < ch_view.size(); ++n) {
                    const double ph = dphi * static_cast<double>(n);
                    const ComplexF rot(static_cast<float>(std::cos(ph)),
                                       static_cast<float>(std::sin(ph)));
                    ch_view[n] *= rot;
                }
            }
        }
    }

    return burst;
}

Result<void> VirtualRfDevice::start_tx_waveform(const IdealBasebandWaveform& waveform,
                                                const VsgConfig& cfg) {
    if (cfg.center_freq_hz < caps_.min_freq_hz || cfg.center_freq_hz > caps_.max_freq_hz) {
        return make_error(ErrorCode::HardwareCapabilityExceeded,
                          "VSG frequency outside " + caps_.model_name + " range");
    }
    std::lock_guard<std::mutex> lock(sim_mu_);
    tx_waveform_ = waveform;
    tx_cfg_ = cfg;
    tx_active_.store(true, std::memory_order_release);
    return {};
}

Result<void> VirtualRfDevice::stop_tx() {
    tx_active_.store(false, std::memory_order_release);
    return {};
}

} // namespace astrolabe::hal
