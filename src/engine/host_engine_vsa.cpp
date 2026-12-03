#include "host_engine_internal.hpp"

#include <astrolabe/core/string_utils.hpp>
#include <astrolabe/dsp/fft.hpp>
#include <astrolabe/dsp/spectrum_stitcher.hpp>
#include <astrolabe/engine/host_engine.hpp>

#include <algorithm>
#include <atomic>
#include <cmath>
#include <exception>
#include <future>
#include <semaphore>
#include <unordered_map>
#include <vector>

namespace astrolabe {

namespace {

bool is_peak_metric_name(std::string_view name) noexcept {
    return name.find("PEAK") != std::string_view::npos ||
           name.find("MAX") != std::string_view::npos;
}

enum class AggKind {
    ArithMean,
    LinearDbm,
    LinearRatioDb,
    RmsPct,
    MaxPeak,
    MinMargin,
    Discrete,
};

AggKind classify_metric(const MetricEntry& me) {
    const std::string nu = to_upper(me.name);
    if (is_peak_metric_name(nu)) return AggKind::MaxPeak;
    if (nu.find("MARGIN") != std::string::npos || nu == "MASK_PASS") return AggKind::MinMargin;
    if (nu.rfind("DETECTED_", 0) == 0 || nu == "STITCHED_SEGMENTS" || nu == "BURST_COUNT") {
        return AggKind::Discrete;
    }
    if (me.unit == "dBm") return AggKind::LinearDbm;
    if (me.unit == "dB" && nu.find("EVM") != std::string::npos) return AggKind::LinearRatioDb;
    if (me.unit == "%" && nu.find("EVM") != std::string::npos) return AggKind::RmsPct;
    return AggKind::ArithMean;
}

double init_metric_acc(AggKind k, double v) noexcept {
    if (k == AggKind::LinearDbm || k == AggKind::LinearRatioDb) {
        return std::pow(10.0, v / 10.0);
    }
    if (k == AggKind::RmsPct) {
        return v * v;
    }
    return v;
}

void accumulate_metric(AggKind k, double& acc, double v) noexcept {
    switch (k) {
    case AggKind::MaxPeak:
        acc = std::max(acc, v);
        break;
    case AggKind::MinMargin:
        acc = std::min(acc, v);
        break;
    case AggKind::Discrete:
        break;
    case AggKind::LinearDbm:
    case AggKind::LinearRatioDb:
        acc += std::pow(10.0, v / 10.0);
        break;
    case AggKind::RmsPct:
        acc += v * v;
        break;
    case AggKind::ArithMean:
        acc += v;
        break;
    }
}

Result<MeasurementResult> aggregate_burst_results(
    std::string standard_name,
    std::vector<std::future<Result<MeasurementResult>>>& futures) {
    engine_detail::FutureDrainGuard<Result<MeasurementResult>> drain_guard{futures};
    MeasurementResult agg;
    agg.standard = std::move(standard_name);
    agg.pass = true;
    std::vector<double> metric_acc;
    std::vector<std::size_t> metric_counts;
    std::vector<AggKind> metric_kinds;
    std::unordered_map<std::string, std::size_t> name_to_idx;
    bool initialized = false;

    for (std::size_t i = 0; i < futures.size(); ++i) {
        auto res = futures[i].get();
        if (!res) {
            return std::unexpected(res.error());
        }
        if (!initialized) {
            agg = *res;
            metric_acc.resize(agg.metrics.size(), 0.0);
            metric_counts.resize(agg.metrics.size(), 1);
            metric_kinds.resize(agg.metrics.size(), AggKind::ArithMean);
            name_to_idx.reserve(agg.metrics.size() * 2);
            for (std::size_t m = 0; m < agg.metrics.size(); ++m) {
                const AggKind k = classify_metric(agg.metrics[m]);
                metric_kinds[m] = k;
                metric_acc[m] = init_metric_acc(k, res->metrics[m].value);
                name_to_idx.emplace(to_upper(agg.metrics[m].name), m);
            }
            initialized = true;
            continue;
        }
        agg.pass = agg.pass && res->pass;
        agg.calibration_version = res->calibration_version;
        for (const auto& me : res->metrics) {
            const std::string key = to_upper(me.name);
            auto it = name_to_idx.find(key);
            if (it == name_to_idx.end()) {
                const std::size_t idx = agg.metrics.size();
                const AggKind k = classify_metric(me);
                agg.metrics.push_back(me);
                metric_kinds.push_back(k);
                metric_acc.push_back(init_metric_acc(k, me.value));
                metric_counts.push_back(1);
                name_to_idx.emplace(std::move(key), idx);
            } else {
                const std::size_t idx = it->second;
                accumulate_metric(metric_kinds[idx], metric_acc[idx], me.value);
                ++metric_counts[idx];
            }
        }
    }

    for (std::size_t m = 0; m < metric_acc.size(); ++m) {
        const double inv_n =
            1.0 / static_cast<double>(std::max<std::size_t>(1, metric_counts[m]));
        switch (metric_kinds[m]) {
        case AggKind::MaxPeak:
        case AggKind::MinMargin:
        case AggKind::Discrete:
            agg.metrics[m].value = metric_acc[m];
            break;
        case AggKind::LinearDbm:
        case AggKind::LinearRatioDb:
            agg.metrics[m].value = 10.0 * std::log10(std::max(1e-20, metric_acc[m] * inv_n));
            break;
        case AggKind::RmsPct:
            agg.metrics[m].value = std::sqrt(std::max(0.0, metric_acc[m] * inv_n));
            break;
        case AggKind::ArithMean:
            agg.metrics[m].value = metric_acc[m] * inv_n;
            break;
        }
    }
    return agg;
}

} // namespace

Result<MeasurementResult> HostEngine::initiate_measurement_with_config(
    VsaConfig cfg,
    const std::string& standard_prefix,
    const ParameterMap& params) {
    const std::string key = to_upper(standard_prefix);
    auto mod = standards_.find_by_prefix(key);
    if (!mod) {
        return make_error(ErrorCode::StandardNotFound, "Unknown standard prefix: " + key);
    }

    if (auto ov = engine_detail::apply_loss_override_from_params(
            params, RfDirection::Rx, cfg.path_loss_override_db, cfg.channel_loss_override_db);
        !ov) {
        return std::unexpected(ov.error());
    }
    if (auto valid = device_->validate_vsa_config(cfg); !valid) {
        return std::unexpected(valid.error());
    }

    const SignalCharacteristics sig_char = mod->signal_characteristics(cfg, params);
    const auto& caps = device_->capabilities();
    if (auto dr_pre = engine_detail::check_pre_capture_dynamic_range(caps, cfg, sig_char);
        !dr_pre) {
        return std::unexpected(dr_pre.error());
    }

    if (cfg.capture_count > 1024) {
        return make_error(ErrorCode::InvalidArgument,
                          "VSA:CAPT:COUN exceeds maximum burst average count (1024)");
    }
    const std::size_t count = std::max<std::size_t>(1, cfg.capture_count);
    if (count == 1) {
        auto burst_res = capture_calibrated_burst_arbitrated(cfg);
        if (!burst_res) {
            return std::unexpected(burst_res.error());
        }
        if (auto dr_post =
                engine_detail::check_post_capture_dynamic_range(caps, cfg, sig_char, *burst_res);
            !dr_post) {
            return std::unexpected(dr_post.error());
        }
        auto demod = mod->create_demodulator();
        if (!demod) {
            return make_error(ErrorCode::NotSupported,
                              "Standard does not provide demodulator: " + key);
        }
        auto res = demod->analyze(*burst_res, params);
        if (res) {
            engine_detail::attach_capture_visuals(*res, *burst_res, cfg);
        }
        return res;
    }

    // Bound in-flight captured bursts with an OS counting semaphore instead of a busy-spinning
    // consumer worker: zero CPU spin, bounded RAM (<= 2 * workers bursts), and safe on ThreadPool(1).
    struct InflightLimiter {
        explicit InflightLimiter(std::ptrdiff_t permits) : sem(permits) {}
        std::counting_semaphore<1024> sem;
        std::atomic<bool> demod_failed{false};
    };
    const auto max_inflight = static_cast<std::ptrdiff_t>(
        std::clamp<std::size_t>(pool_.worker_count() * 2, 2, 1024));
    auto limiter = std::make_shared<InflightLimiter>(max_inflight);
    std::vector<std::future<Result<MeasurementResult>>> demod_futs;
    demod_futs.reserve(count);
    engine_detail::FutureDrainGuard<Result<MeasurementResult>> drain_guard{demod_futs};

    std::optional<Error> capture_err;
    for (std::size_t i = 0; i < count; ++i) {
        if (limiter->demod_failed.load(std::memory_order_acquire)) {
            break;
        }
        auto burst_res = capture_calibrated_burst_arbitrated(cfg);
        if (!burst_res) {
            capture_err = burst_res.error();
            break;
        }
        if (auto dr_post =
                engine_detail::check_post_capture_dynamic_range(caps, cfg, sig_char, *burst_res);
            !dr_post) {
            capture_err = dr_post.error();
            break;
        }

        limiter->sem.acquire();
        const bool want_visuals = (i == 0);
        try {
            demod_futs.push_back(pool_.submit(
                [limiter, mod, key, burst = std::move(*burst_res), params, cfg,
                 want_visuals]() mutable -> Result<MeasurementResult> {
                    struct PermitRelease {
                        std::counting_semaphore<1024>& s;
                        ~PermitRelease() { s.release(); }
                    } release_guard{limiter->sem};
                    try {
                        auto demod = mod->create_demodulator();
                        if (!demod) {
                            limiter->demod_failed.store(true, std::memory_order_release);
                            return make_error(ErrorCode::NotSupported,
                                              "Standard does not provide demodulator: " + key);
                        }
                        auto r = demod->analyze(burst, params);
                        if (!r) {
                            limiter->demod_failed.store(true, std::memory_order_release);
                            return r;
                        }
                        if (want_visuals) {
                            engine_detail::attach_capture_visuals(*r, burst, cfg);
                        }
                        return r;
                    } catch (const std::exception& ex) {
                        limiter->demod_failed.store(true, std::memory_order_release);
                        return make_error(ErrorCode::InternalError, ex.what());
                    } catch (...) {
                        limiter->demod_failed.store(true, std::memory_order_release);
                        return make_error(ErrorCode::InternalError,
                                          "Unknown exception in VSA demodulation task");
                    }
                }));
        } catch (const std::exception& ex) {
            limiter->sem.release();
            capture_err = Error{ErrorCode::InternalError, ex.what()};
            break;
        } catch (...) {
            limiter->sem.release();
            capture_err = Error{ErrorCode::InternalError,
                                "Failed to submit VSA demodulation task"};
            break;
        }
    }

    if (capture_err) {
        engine_detail::drain_futures(demod_futs);
        return std::unexpected(*capture_err);
    }
    return aggregate_burst_results(mod->name(), demod_futs);
}

Result<MeasurementResult> HostEngine::initiate_measurement(const std::string& standard_prefix,
                                                           const ParameterMap& params) {
    const std::string key = to_upper(standard_prefix);
    auto res = initiate_measurement_with_config(vsa_config(), key, params);
    if (!res) {
        return res;
    }
    auto shared_res = std::make_shared<const MeasurementResult>(*res);
    {
        std::lock_guard<std::mutex> lock(state_mu_);
        last_results_[key] = std::move(shared_res);
    }
    return res;
}

std::shared_ptr<const MeasurementResult> HostEngine::last_result_ptr(
    const std::string& standard_prefix) const {
    const std::string key = to_upper(standard_prefix);
    std::lock_guard<std::mutex> lock(state_mu_);
    auto it = last_results_.find(key);
    if (it == last_results_.end()) {
        return nullptr;
    }
    return it->second;
}

std::vector<std::pair<std::string, std::shared_ptr<const MeasurementResult>>>
HostEngine::all_last_results_ptrs() const {
    std::lock_guard<std::mutex> lock(state_mu_);
    std::vector<std::pair<std::string, std::shared_ptr<const MeasurementResult>>> out;
    out.reserve(last_results_.size());
    for (const auto& [k, v] : last_results_) {
        if (v) {
            out.emplace_back(k, v);
        }
    }
    return out;
}

std::optional<MeasurementResult> HostEngine::last_result(
    const std::string& standard_prefix) const {
    auto ptr = last_result_ptr(standard_prefix);
    if (!ptr) {
        return std::nullopt;
    }
    return *ptr;
}

Result<SpectrumTrace> HostEngine::capture_stitched_spectrum_with_config(
    const VsaConfig& base_cfg,
    double center_freq_hz,
    double total_span_hz,
    double rbw_hz,
    const std::optional<double>& loss_override_db) {
    const auto& caps = device_->capabilities();

    if (loss_override_db && !std::isfinite(*loss_override_db)) {
        return make_error(ErrorCode::InvalidArgument, "Non-finite stitched spectrum loss override");
    }
    if (!std::isfinite(center_freq_hz) || !std::isfinite(total_span_hz) ||
        center_freq_hz - 0.5 * total_span_hz < caps.min_freq_hz ||
        center_freq_hz + 0.5 * total_span_hz > caps.max_freq_hz) {
        return make_error(ErrorCode::HardwareCapabilityExceeded,
                          "Requested stitched spectrum span falls outside hardware frequency range");
    }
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
        seg_cfg.trigger_source = TriggerSource::Immediate;
        const double max_seg_s =
            std::min(1.0, (67108864.0 * 0.999) / std::max(1.0, seg.sample_rate_hz));
        seg_cfg.capture_time_s = std::clamp(
            std::max(base_cfg.capture_time_s,
                     static_cast<double>(2 * plan_res->fft_size) / seg.sample_rate_hz),
            1e-6, max_seg_s);
        if (loss_override_db) {
            seg_cfg.path_loss_override_db = *loss_override_db;
            seg_cfg.channel_loss_override_db.clear();
        }
        if (base_cfg.mask_auto_gain && seg.is_outer_shoulder) {
            double max_safe_gain_db = caps.rx_max_gain_db;
            const auto ch_list = seg_cfg.channels.empty() ? std::vector<std::size_t>{0}
                                                          : seg_cfg.channels;
            for (std::size_t ch : ch_list) {
                if (auto ceil_g = device_->calibrated_max_rx_gain_db(seg.center_freq_hz, ch)) {
                    max_safe_gain_db = std::min(max_safe_gain_db, *ceil_g);
                }
            }
            if (seg_cfg.hw_gain_override_db) {
                const double base_g = *seg_cfg.hw_gain_override_db;
                seg_cfg.hw_gain_override_db =
                    std::clamp(base_g + 20.0, caps.rx_min_gain_db,
                               std::max(base_g, max_safe_gain_db));
            } else {
                // max_safe_gain_db was recorded from a quantized hardware DSA step; HAL ceiling
                // checks allow +0.25 dB rounding slack so REFL -> gain round-trip never trips -222.
                const double min_safe_refl =
                    device_->nominal_rx_ref_level_dbm_for_gain(max_safe_gain_db);
                seg_cfg.ref_level_dbm =
                    std::max(base_cfg.ref_level_dbm - 20.0,
                             std::min(base_cfg.ref_level_dbm, min_safe_refl));
            }
        }

        auto burst_res = capture_calibrated_burst_arbitrated(seg_cfg);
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

Result<SpectrumTrace> HostEngine::capture_stitched_spectrum(
    double center_freq_hz,
    double total_span_hz,
    double rbw_hz,
    const std::optional<double>& loss_override_db) {
    return capture_stitched_spectrum_with_config(vsa_config(), center_freq_hz, total_span_hz,
                                                 rbw_hz, loss_override_db);
}

Result<MeasurementResult> HostEngine::run_stitched_mask_with_config(
    const VsaConfig& base_cfg,
    const std::string& standard_prefix,
    double total_span_hz,
    double rbw_hz,
    const ParameterMap& params) {
    const std::string key = to_upper(standard_prefix);
    auto mod = standards_.find_by_prefix(key);
    if (!mod) return make_error(ErrorCode::StandardNotFound, "Unknown standard prefix: " + key);
    VsaConfig eff_cfg = base_cfg;
    if (auto r = engine_detail::apply_loss_override_from_params(
            params, RfDirection::Rx, eff_cfg.path_loss_override_db,
            eff_cfg.channel_loss_override_db);
        !r) {
        return std::unexpected(r.error());
    }
    auto trace_res = capture_stitched_spectrum_with_config(eff_cfg, eff_cfg.center_freq_hz,
                                                           total_span_hz, rbw_hz, std::nullopt);
    if (!trace_res) return std::unexpected(trace_res.error());
    auto res = mod->evaluate_stitched_mask(*trace_res, eff_cfg.center_freq_hz, params);
    if (res) {
        res->center_freq_hz = eff_cfg.center_freq_hz;
        res->calibration_version = device_->active_calibration_version();
        res->applied_fixture_loss_db = effective_vsa_loss_db_for(eff_cfg, 0);
        res->timestamp_ms = engine_detail::utc_now_epoch_ms();
    }
    return res;
}

Result<MeasurementResult> HostEngine::run_stitched_mask(const std::string& standard_prefix,
                                                        double total_span_hz,
                                                        double rbw_hz,
                                                        const ParameterMap& params) {
    const std::string key = to_upper(standard_prefix);
    auto eval_res = run_stitched_mask_with_config(vsa_config(), key, total_span_hz, rbw_hz, params);
    if (!eval_res) return eval_res;
    auto shared_eval = std::make_shared<const MeasurementResult>(*eval_res);
    {
        std::lock_guard<std::mutex> lock(state_mu_);
        last_results_[key] = std::move(shared_eval);
    }
    return eval_res;
}

} // namespace astrolabe
