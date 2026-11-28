#include <astrolabe/core/host_engine.hpp>
#include <astrolabe/dsp/fft.hpp>
#include <astrolabe/dsp/simd_ops.hpp>
#include <astrolabe/dsp/spectrum_stitcher.hpp>
#include <astrolabe/waveform/sigmf.hpp>

#include <algorithm>
#include <cctype>
#include <cmath>
#include <future>
#include <iomanip>
#include <sstream>

namespace astrolabe {

namespace {

std::string to_upper(std::string s) {
    for (char& c : s) {
        c = static_cast<char>(std::toupper(static_cast<unsigned char>(c)));
    }
    return s;
}

std::string fmt_db(double v) {
    std::ostringstream oss;
    oss << std::fixed << std::setprecision(2) << v;
    return oss.str();
}

// Stage A: Pre-capture dynamic range & hardware suitability check combining
// HardwareCapabilities (HAL) and SignalCharacteristics (Standard).
Result<void> check_pre_capture_dynamic_range(const HardwareCapabilities& caps,
                                             const VsaConfig& cfg,
                                             const SignalCharacteristics& sig) {
    if (cfg.ref_level_dbm > caps.rx_max_ref_level_dbm) {
        return make_error(ErrorCode::DynamicRangeOverload,
                          "Dynamic range overload: VSA:REFL (" + fmt_db(cfg.ref_level_dbm) +
                              " dBm) exceeds " + caps.model_name + " max reference level (" +
                              fmt_db(caps.rx_max_ref_level_dbm) + " dBm)");
    }
    if (cfg.ref_level_dbm < caps.rx_min_ref_level_dbm) {
        return make_error(ErrorCode::DynamicRangeUnderload,
                          "Dynamic range underload: VSA:REFL (" + fmt_db(cfg.ref_level_dbm) +
                              " dBm) below " + caps.model_name + " min reference level (" +
                              fmt_db(caps.rx_min_ref_level_dbm) + " dBm)");
    }
    const double expected_peak_dbm = cfg.ref_level_dbm + sig.papr_db;
    if (expected_peak_dbm > caps.rx_max_peak_input_dbm) {
        return make_error(ErrorCode::DynamicRangeOverload,
                          "Dynamic range overload: expected signal peak (REFL " +
                              fmt_db(cfg.ref_level_dbm) + " + PAPR " + fmt_db(sig.papr_db) +
                              " = " + fmt_db(expected_peak_dbm) + " dBm) exceeds " +
                              caps.model_name + " peak ceiling (" +
                              fmt_db(caps.rx_max_peak_input_dbm) +
                              " dBm); add external attenuation or lower DUT power");
    }
    if (sig.required_evm_floor_db < caps.typical_evm_floor_db) {
        return make_error(ErrorCode::DynamicRangeUnderload,
                          "Dynamic range insufficient: signal requires residual EVM floor <= " +
                              fmt_db(sig.required_evm_floor_db) + " dB, but " + caps.model_name +
                              " hardware floor is " + fmt_db(caps.typical_evm_floor_db) + " dB");
    }
    return {};
}

// Stage B: Post-capture live dynamic range check against actual captured IQ burst.
Result<void> check_post_capture_dynamic_range(const HardwareCapabilities& caps,
                                              const VsaConfig& cfg,
                                              const SignalCharacteristics& sig,
                                              const CalibratedIqBurst& burst) {
    const auto pstats = dsp::compute_power_stats_mw(burst.channel_view(0));
    const double meas_rms_dbm = 10.0 * std::log10(std::max(1e-20, pstats.mean_mw));
    const double meas_peak_dbm = 10.0 * std::log10(std::max(1e-20, pstats.peak_mw));

    if (burst.meta.is_saturated || meas_peak_dbm > caps.rx_max_peak_input_dbm) {
        return make_error(ErrorCode::DynamicRangeOverload,
                          "Dynamic range overload (ADC clipping/saturation): measured peak " +
                              fmt_db(meas_peak_dbm) + " dBm exceeded ADC/RF ceiling " +
                              fmt_db(burst.meta.adc_full_scale_dbm) +
                              " dBm; increase VSA:REFL or add external attenuation");
    }

    // Thermal noise floor inside signal occupied bandwidth
    const double bw_hz = std::max(1.0, sig.occupied_bw_hz);
    const double thermal_inband_dbm =
        burst.meta.noise_floor_dbm_hz + 10.0 * std::log10(bw_hz);
    const double thermal_min_signal_dbm = thermal_inband_dbm + sig.min_required_snr_db;

    // ADC instantaneous dynamic range floor relative to current reference level
    const double adc_dr_floor_dbm =
        burst.meta.adc_full_scale_dbm - caps.rx_instantaneous_dr_db + sig.min_required_snr_db;

    const double effective_min_dbm = std::max(thermal_min_signal_dbm, adc_dr_floor_dbm);
    if (meas_rms_dbm < effective_min_dbm) {
        return make_error(ErrorCode::DynamicRangeUnderload,
                          "Dynamic range underload: measured signal " + fmt_db(meas_rms_dbm) +
                              " dBm is below minimum usable floor " + fmt_db(effective_min_dbm) +
                              " dBm (required SNR " + fmt_db(sig.min_required_snr_db) +
                              " dB at BW " + fmt_db(bw_hz / 1e6) +
                              " MHz, REFL=" + fmt_db(cfg.ref_level_dbm) +
                              " dBm); lower VSA:REFL or increase DUT power");
    }
    return {};
}

} // namespace

HostEngine::HostEngine(std::unique_ptr<IRfDevice> device,
                       std::shared_ptr<ICalibrationStore> cal_store,
                       std::size_t worker_threads)
    : device_(std::move(device)),
      cal_store_(std::move(cal_store)),
      pool_(worker_threads) {}

Result<void> HostEngine::initialize() {
    if (!device_ || !cal_store_) {
        return make_error(ErrorCode::InvalidArgument, "HostEngine requires device and cal_store");
    }
    return reload_active_snapshot_from_store();
}

VsaConfig HostEngine::vsa_config() const {
    std::lock_guard<std::mutex> lock(state_mu_);
    return vsa_cfg_;
}

void HostEngine::set_vsa_config(const VsaConfig& cfg) {
    std::lock_guard<std::mutex> lock(state_mu_);
    vsa_cfg_ = cfg;
}

VsgConfig HostEngine::vsg_config() const {
    std::lock_guard<std::mutex> lock(state_mu_);
    return vsg_cfg_;
}

void HostEngine::set_vsg_config(const VsgConfig& cfg) {
    std::lock_guard<std::mutex> lock(state_mu_);
    vsg_cfg_ = cfg;
}

void HostEngine::reset() {
    (void)device_->stop_tx();
    std::lock_guard<std::mutex> lock(state_mu_);
    vsa_cfg_ = VsaConfig{};
    vsg_cfg_ = VsgConfig{};
    last_results_.clear();
}

Result<void> HostEngine::record_calibration_point(const CalibrationPoint& pt) {
    return device_->calibrator().record_point(pt);
}

Result<void> HostEngine::clear_staged_calibration() {
    return device_->calibrator().clear_staged();
}

Result<std::uint64_t> HostEngine::commit_calibration() {
    auto& cal = device_->calibrator();
    const auto& caps = device_->capabilities();

    auto payload_res = cal.serialize_payload();
    if (!payload_res) {
        return std::unexpected(payload_res.error());
    }

    auto ver_res = cal_store_->save_and_activate(
        caps.backend_type, caps.serial, cal.model_type(), "kv_v1", *payload_res);
    if (!ver_res) {
        return std::unexpected(ver_res.error());
    }

    auto losses_res = cal_store_->load_fixture_losses();
    if (!losses_res) {
        return std::unexpected(losses_res.error());
    }

    auto snap_res = cal.compile_snapshot(*ver_res, *payload_res, *losses_res);
    if (!snap_res) {
        return std::unexpected(snap_res.error());
    }

    // Atomic zero-restart hot swap into device RCU snapshot!
    device_->publish_calibration_snapshot(std::move(*snap_res));
    return *ver_res;
}

Result<std::uint64_t> HostEngine::activate_calibration_version(std::uint64_t version) {
    const auto& caps = device_->capabilities();
    auto rec_res = cal_store_->activate_version(caps.backend_type, caps.serial, version);
    if (!rec_res) {
        return std::unexpected(rec_res.error());
    }
    auto losses_res = cal_store_->load_fixture_losses();
    if (!losses_res) {
        return std::unexpected(losses_res.error());
    }
    auto snap_res = device_->calibrator().compile_snapshot(
        rec_res->version, rec_res->payload_blob, *losses_res);
    if (!snap_res) {
        return std::unexpected(snap_res.error());
    }
    device_->publish_calibration_snapshot(std::move(*snap_res));
    return rec_res->version;
}

Result<void> HostEngine::upsert_fixture_loss(const FixturePathLossPoint& pt) {
    if (auto r = cal_store_->upsert_fixture_loss(pt); !r) {
        return r;
    }
    return reload_active_snapshot_from_store();
}

Result<void> HostEngine::clear_fixture_losses(const std::string& port_id,
                                              const std::string& fixture_id) {
    if (auto r = cal_store_->clear_fixture_losses(port_id, fixture_id); !r) {
        return r;
    }
    return reload_active_snapshot_from_store();
}

Result<void> HostEngine::reload_active_snapshot_from_store() {
    const auto& caps = device_->capabilities();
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
            rec.version, rec.payload_blob, *losses_res);
        if (!snap_res) {
            return std::unexpected(snap_res.error());
        }
        device_->publish_calibration_snapshot(std::move(*snap_res));
    } else {
        device_->publish_calibration_snapshot(
            device_->calibrator().make_default_snapshot(*losses_res));
    }
    return {};
}

Result<MeasurementResult> HostEngine::initiate_measurement(const std::string& standard_prefix,
                                                           const ParameterMap& params) {
    const std::string key = to_upper(standard_prefix);
    auto mod = standards_.find_by_prefix(key);
    if (!mod) {
        return make_error(ErrorCode::StandardNotFound, "Unknown standard prefix: " + key);
    }

    const VsaConfig cfg = vsa_config();
    if (auto valid = device_->validate_vsa_config(cfg); !valid) {
        return std::unexpected(valid.error());
    }

    const SignalCharacteristics sig_char = mod->signal_characteristics(cfg, params);
    const auto& caps = device_->capabilities();
    if (auto dr_pre = check_pre_capture_dynamic_range(caps, cfg, sig_char); !dr_pre) {
        return std::unexpected(dr_pre.error());
    }

    const std::size_t count = std::max<std::size_t>(1, cfg.capture_count);
    if (count == 1) {
        auto burst_res = device_->capture_calibrated_burst(cfg);
        if (!burst_res) {
            return std::unexpected(burst_res.error());
        }
        if (auto dr_post = check_post_capture_dynamic_range(caps, cfg, sig_char, *burst_res);
            !dr_post) {
            return std::unexpected(dr_post.error());
        }
        auto demod = mod->create_demodulator();
        auto meas_res = demod->analyze(*burst_res, params);
        if (!meas_res) {
            return std::unexpected(meas_res.error());
        }
        {
            std::lock_guard<std::mutex> lock(state_mu_);
            last_results_[key] = *meas_res;
        }
        return meas_res;
    }

    // Overlapped pipelined multi-burst capture & parallel demodulation!
    std::vector<std::future<Result<MeasurementResult>>> futures;
    futures.reserve(count);
    for (std::size_t i = 0; i < count; ++i) {
        auto burst_res = device_->capture_calibrated_burst(cfg);
        if (!burst_res) {
            return std::unexpected(burst_res.error());
        }
        if (auto dr_post = check_post_capture_dynamic_range(caps, cfg, sig_char, *burst_res);
            !dr_post) {
            return std::unexpected(dr_post.error());
        }
        futures.push_back(pool_.submit(
            [mod, burst = std::move(*burst_res), params]() mutable -> Result<MeasurementResult> {
                auto demod = mod->create_demodulator();
                return demod->analyze(burst, params);
            }));
    }

    MeasurementResult agg;
    agg.standard = mod->name();
    agg.pass = true;
    std::vector<double> metric_sums;
    bool initialized = false;

    for (auto& fut : futures) {
        auto res = fut.get();
        if (!res) {
            return std::unexpected(res.error());
        }
        if (!initialized) {
            agg = *res;
            metric_sums.resize(agg.metrics.size(), 0.0);
            initialized = true;
        }
        agg.pass = agg.pass && res->pass;
        agg.calibration_version = res->calibration_version;
        const std::size_t mcount = std::min(metric_sums.size(), res->metrics.size());
        for (std::size_t m = 0; m < mcount; ++m) {
            metric_sums[m] += res->metrics[m].value;
        }
    }

    for (std::size_t m = 0; m < metric_sums.size(); ++m) {
        agg.metrics[m].value = metric_sums[m] / static_cast<double>(count);
    }

    {
        std::lock_guard<std::mutex> lock(state_mu_);
        last_results_[key] = agg;
    }
    return agg;
}

std::optional<MeasurementResult> HostEngine::last_result(
    const std::string& standard_prefix) const {
    const std::string key = to_upper(standard_prefix);
    std::lock_guard<std::mutex> lock(state_mu_);
    auto it = last_results_.find(key);
    if (it == last_results_.end()) {
        return std::nullopt;
    }
    return it->second;
}

Result<SpectrumTrace> HostEngine::capture_stitched_spectrum(double center_freq_hz,
                                                            double total_span_hz,
                                                            double rbw_hz) {
    const VsaConfig base_cfg = vsa_config();
    const auto& caps = device_->capabilities();

    if (base_cfg.stitch_mode == StitchMode::Off && total_span_hz > caps.usable_flat_bw_hz) {
        return make_error(ErrorCode::HardwareCapabilityExceeded,
                          "Requested spectrum span exceeds single-shot usable bandwidth and "
                          "VSA:MASK:STITCH is OFF");
    }

    auto plan_res = dsp::SegmentedSpectrumStitcher::plan_segments(
        center_freq_hz, total_span_hz, caps.usable_flat_bw_hz, caps.max_sample_rate_hz, rbw_hz);
    if (!plan_res) {
        return std::unexpected(plan_res.error());
    }

    auto fft = dsp::create_default_fft_backend();
    std::vector<dsp::SegmentPsd> seg_psds;
    seg_psds.reserve(plan_res->segments.size());

    for (const auto& seg : plan_res->segments) {
        VsaConfig seg_cfg = base_cfg;
        seg_cfg.center_freq_hz = seg.center_freq_hz;
        seg_cfg.sample_rate_hz = seg.sample_rate_hz;
        seg_cfg.bandwidth_hz = std::min(caps.max_instantaneous_bw_hz, seg.sample_rate_hz);
        // Optional Segment Auto-Gain: lower ref level on outer shoulders to reduce noise floor
        if (base_cfg.mask_auto_gain && seg.is_outer_shoulder) {
            seg_cfg.ref_level_dbm = base_cfg.ref_level_dbm - 20.0;
        }

        auto burst_res = device_->capture_calibrated_burst(seg_cfg);
        if (!burst_res) {
            return std::unexpected(burst_res.error());
        }
        auto psd_res = dsp::SegmentedSpectrumStitcher::compute_segment_psd_dbm(
            burst_res->channel_view(0), seg.center_freq_hz, burst_res->meta.sample_rate_hz,
            plan_res->fft_size, *fft);
        if (!psd_res) {
            return std::unexpected(psd_res.error());
        }
        seg_psds.push_back(std::move(*psd_res));
    }

    return dsp::SegmentedSpectrumStitcher::stitch(*plan_res, seg_psds);
}

Result<MeasurementResult> HostEngine::run_stitched_mask(const std::string& standard_prefix,
                                                        double total_span_hz,
                                                        double rbw_hz,
                                                        const ParameterMap& params) {
    const std::string key = to_upper(standard_prefix);
    auto mod = standards_.find_by_prefix(key);
    if (!mod) {
        return make_error(ErrorCode::StandardNotFound, "Unknown standard prefix: " + key);
    }
    const VsaConfig cfg = vsa_config();
    auto trace_res = capture_stitched_spectrum(cfg.center_freq_hz, total_span_hz, rbw_hz);
    if (!trace_res) {
        return std::unexpected(trace_res.error());
    }
    auto eval_res = mod->evaluate_stitched_mask(*trace_res, cfg.center_freq_hz, params);
    if (!eval_res) {
        return std::unexpected(eval_res.error());
    }
    {
        std::lock_guard<std::mutex> lock(state_mu_);
        last_results_[key] = *eval_res;
    }
    return eval_res;
}

Result<std::string> HostEngine::generate_waveform_file(const std::string& path_or_stem,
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
    {
        std::lock_guard<std::mutex> lock(state_mu_);
        loaded_waveform_ = std::move(*wf_res);
    }
    return *saved;
}

Result<void> HostEngine::load_waveform_file(const std::string& path_or_stem) {
    auto wf_res = waveform::SigMfCodec::load(path_or_stem);
    if (!wf_res) {
        return std::unexpected(wf_res.error());
    }
    std::lock_guard<std::mutex> lock(state_mu_);
    loaded_waveform_ = std::move(*wf_res);
    return {};
}

Result<void> HostEngine::play_loaded_waveform() {
    IdealBasebandWaveform wf;
    VsgConfig cfg;
    {
        std::lock_guard<std::mutex> lock(state_mu_);
        if (!loaded_waveform_) {
            return make_error(ErrorCode::InvalidArgument,
                              "No waveform loaded; call VSG:WAVE:LOAD or VSG:WAVE:GEN first");
        }
        wf = *loaded_waveform_;
        vsg_cfg_.playing = true;
        cfg = vsg_cfg_;
    }
    return device_->start_tx_waveform(wf, cfg);
}

std::optional<IdealBasebandWaveform> HostEngine::loaded_waveform() const {
    std::lock_guard<std::mutex> lock(state_mu_);
    return loaded_waveform_;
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
    auto wf_res = gen->generate(gen_params);
    if (!wf_res) {
        return std::unexpected(wf_res.error());
    }
    {
        std::lock_guard<std::mutex> lock(state_mu_);
        loaded_waveform_ = *wf_res;
        vsg_cfg_.playing = true;
    }
    return device_->start_tx_waveform(*wf_res, vsg_config());
}

Result<void> HostEngine::stop_tx() {
    VsgConfig cfg = vsg_config();
    cfg.playing = false;
    set_vsg_config(cfg);
    return device_->stop_tx();
}

Result<void> HostEngine::bind_station(const std::string& station_name,
                                      const std::vector<std::size_t>& channels) {
    if (station_name.empty() || channels.empty()) {
        return make_error(ErrorCode::InvalidArgument, "Station name and channels cannot be empty");
    }
    const auto& caps = device_->capabilities();
    for (std::size_t ch : channels) {
        if (ch >= caps.num_rx_channels) {
            return make_error(ErrorCode::HardwareCapabilityExceeded,
                              "Channel " + std::to_string(ch) + " exceeds " + caps.model_name +
                                  " RX channel count (" + std::to_string(caps.num_rx_channels) + ")");
        }
    }

    std::lock_guard<std::mutex> lock(state_mu_);
    const std::string key = to_upper(station_name);
    auto& st = stations_[key];
    st.name = key;
    st.channels = channels;
    return {};
}

Result<void> HostEngine::configure_station(const std::string& station_name,
                                           const std::string& standard_prefix,
                                           double center_freq_hz,
                                           const ParameterMap& params) {
    std::lock_guard<std::mutex> lock(state_mu_);
    const std::string key = to_upper(station_name);
    auto it = stations_.find(key);
    if (it == stations_.end()) {
        return make_error(ErrorCode::InvalidArgument, "Station not bound: " + key);
    }
    it->second.standard_prefix = to_upper(standard_prefix);
    it->second.center_freq_hz = center_freq_hz;
    it->second.params = params;
    return {};
}

std::vector<StationBinding> HostEngine::list_stations() const {
    std::lock_guard<std::mutex> lock(state_mu_);
    std::vector<StationBinding> out;
    out.reserve(stations_.size());
    for (const auto& [_, st] : stations_) out.push_back(st);
    return out;
}

Result<MultiDutRunReport> HostEngine::run_parallel_stations() {
    const auto list = list_stations();
    if (list.empty()) {
        return make_error(ErrorCode::InvalidArgument, "No Multi-DUT stations bound");
    }

    const auto& caps = device_->capabilities();
    const VsaConfig base_cfg = vsa_config();

    // LO Conflict Arbitration:
    //   True parallel capture is permitted when hardware supports Multi-DUT,
    //   stations use disjoint physical channels, and their center frequencies fit
    //   inside the hardware's shared analog LO tuning window (usable_flat_bw_hz).
    //   Otherwise stations are automatically serialized safely!
    bool channels_disjoint = true;
    std::vector<bool> used_ch(caps.num_rx_channels, false);
    double min_f = list.front().center_freq_hz;
    double max_f = list.front().center_freq_hz;
    for (const auto& st : list) {
        min_f = std::min(min_f, st.center_freq_hz);
        max_f = std::max(max_f, st.center_freq_hz);
        for (std::size_t ch : st.channels) {
            if (ch >= used_ch.size() || used_ch[ch]) channels_disjoint = false;
            else used_ch[ch] = true;
        }
    }

    const double lo_span_hz = max_f - min_f;
    const bool can_parallel =
        caps.supports_multi_dut && list.size() > 1 && channels_disjoint &&
        (lo_span_hz <= caps.usable_flat_bw_hz);

    MultiDutRunReport report;
    report.executed_in_parallel = can_parallel;
    if (can_parallel) {
        report.arbitration_note = "Parallel Multi-DUT capture (shared LO window OK)";
    } else if (!caps.supports_multi_dut) {
        report.arbitration_note = "Serialized (hardware does not support Multi-DUT)";
    } else if (!channels_disjoint) {
        report.arbitration_note = "Serialized (overlapping physical RF channels)";
    } else if (lo_span_hz > caps.usable_flat_bw_hz) {
        report.arbitration_note =
            "Serialized (LO span " + fmt_db(lo_span_hz / 1e6) +
            " MHz exceeds shared analog LO window " + fmt_db(caps.usable_flat_bw_hz / 1e6) + " MHz)";
    } else {
        report.arbitration_note = "Single station execution";
    }

    auto run_one = [&](const StationBinding& st) -> Result<MeasurementResult> {
        auto mod = standards_.find_by_prefix(st.standard_prefix);
        if (!mod) {
            return make_error(ErrorCode::StandardNotFound,
                              "Unknown standard for station " + st.name + ": " + st.standard_prefix);
        }
        VsaConfig scfg = base_cfg;
        scfg.center_freq_hz = st.center_freq_hz;
        scfg.channels = st.channels;
        if (auto v = device_->validate_vsa_config(scfg); !v) return std::unexpected(v.error());
        const auto sig = mod->signal_characteristics(scfg, st.params);
        if (auto p = check_pre_capture_dynamic_range(caps, scfg, sig); !p) {
            return std::unexpected(p.error());
        }
        auto burst = device_->capture_calibrated_burst(scfg);
        if (!burst) return std::unexpected(burst.error());
        if (auto p2 = check_post_capture_dynamic_range(caps, scfg, sig, *burst); !p2) {
            return std::unexpected(p2.error());
        }
        auto demod = mod->create_demodulator();
        return demod->analyze(*burst, st.params);
    };

    if (can_parallel) {
        std::vector<std::future<Result<MeasurementResult>>> futs;
        futs.reserve(list.size());
        for (const auto& st : list) {
            futs.push_back(pool_.submit([&run_one, st]() { return run_one(st); }));
        }
        for (std::size_t i = 0; i < list.size(); ++i) {
            auto r = futs[i].get();
            if (!r) return std::unexpected(r.error());
            report.station_results.emplace_back(list[i].name, std::move(*r));
        }
    } else {
        for (const auto& st : list) {
            auto r = run_one(st);
            if (!r) return std::unexpected(r.error());
            report.station_results.emplace_back(st.name, std::move(*r));
        }
    }

    return report;
}

} // namespace astrolabe
