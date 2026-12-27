#include "host_engine_internal.hpp"

#include <astrolabe/core/string_utils.hpp>
#include <astrolabe/engine/host_engine.hpp>

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstddef>
#include <exception>
#include <future>
#include <memory>
#include <mutex>
#include <optional>
#include <semaphore>
#include <string>
#include <string_view>
#include <unordered_map>
#include <utility>
#include <vector>

namespace astrolabe {

namespace {

[[nodiscard]] bool is_peak_metric_name(std::string_view name) noexcept {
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

[[nodiscard]] AggKind classify_unit_based_metric(std::string_view nu,
                                                 std::string_view unit) noexcept {
    if (unit == "dBm") return AggKind::LinearDbm;
    if (nu.find("EVM") != std::string_view::npos) {
        if (unit == "dB") return AggKind::LinearRatioDb;
        if (unit == "%") return AggKind::RmsPct;
    }
    return AggKind::ArithMean;
}

[[nodiscard]] AggKind classify_metric(const MetricEntry& me) {
    const std::string nu = to_upper(me.name);
    if (is_peak_metric_name(nu)) return AggKind::MaxPeak;
    if (nu.find("MARGIN") != std::string::npos || nu == "MASK_PASS" || nu.ends_with("_PASS")) {
        return AggKind::MinMargin;
    }
    if (nu.rfind("DETECTED_", 0) == 0 || nu == "STITCHED_SEGMENTS" || nu == "BURST_COUNT") {
        return AggKind::Discrete;
    }
    return classify_unit_based_metric(nu, me.unit);
}

[[nodiscard]] double init_metric_acc(AggKind k, double val) noexcept {
    if (k == AggKind::LinearDbm || k == AggKind::LinearRatioDb) {
        return std::pow(10.0, val / 10.0);
    }
    if (k == AggKind::RmsPct) {
        return val * val;
    }
    return val;
}

void accumulate_metric(AggKind k, double& acc, double val) noexcept {
    switch (k) {
    case AggKind::MaxPeak:
        acc = std::max(acc, val);
        break;
    case AggKind::MinMargin:
        acc = std::min(acc, val);
        break;
    case AggKind::Discrete:
        break;
    case AggKind::LinearDbm:
    case AggKind::LinearRatioDb:
        acc += std::pow(10.0, val / 10.0);
        break;
    case AggKind::RmsPct:
        acc += val * val;
        break;
    case AggKind::ArithMean:
        acc += val;
        break;
    }
}

void finalize_aggregated_metrics(MeasurementResult& agg,
                                 const std::vector<double>& metric_acc,
                                 const std::vector<std::size_t>& metric_counts,
                                 const std::vector<AggKind>& metric_kinds) noexcept {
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
}

[[nodiscard]] Result<MeasurementResult> aggregate_burst_results(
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

    for (auto& fut : futures) {
        auto res = fut.get();
        if (!res) {
            return std::unexpected(res.error());
        }
        if (!initialized) {
            agg = std::move(*res);
            metric_acc.resize(agg.metrics.size(), 0.0);
            metric_counts.resize(agg.metrics.size(), 1);
            metric_kinds.resize(agg.metrics.size(), AggKind::ArithMean);
            name_to_idx.reserve(agg.metrics.size() * 2);
            for (std::size_t m = 0; m < agg.metrics.size(); ++m) {
                const AggKind k = classify_metric(agg.metrics[m]);
                metric_kinds[m] = k;
                metric_acc[m] = init_metric_acc(k, agg.metrics[m].value);
                name_to_idx.emplace(to_upper(agg.metrics[m].name), m);
            }
            initialized = true;
            continue;
        }
        agg.pass = agg.pass && res->pass;
        agg.calibration_version = res->calibration_version;
        for (const auto& me : res->metrics) {
            const std::string key = to_upper(me.name);
            if (auto it = name_to_idx.find(key); it == name_to_idx.end()) {
                const std::size_t idx = agg.metrics.size();
                const AggKind k = classify_metric(me);
                agg.metrics.push_back(me);
                metric_kinds.push_back(k);
                metric_acc.push_back(init_metric_acc(k, me.value));
                metric_counts.push_back(1);
                name_to_idx.emplace(key, idx);
            } else {
                accumulate_metric(metric_kinds[it->second], metric_acc[it->second], me.value);
                ++metric_counts[it->second];
            }
        }
    }

    finalize_aggregated_metrics(agg, metric_acc, metric_counts, metric_kinds);
    return agg;
}

struct DemodBatchCtx {
    explicit DemodBatchCtx(std::ptrdiff_t permits,
                           std::shared_ptr<IStandardModule> module,
                           std::string key,
                           ParameterMap p,
                           VsaConfig c)
        : sem(permits),
          mod(std::move(module)),
          std_key(std::move(key)),
          params(std::move(p)),
          cfg(std::move(c)) {}

    std::counting_semaphore<1024> sem;
    std::atomic<bool> demod_failed{false};
    std::shared_ptr<IStandardModule> mod;
    std::string std_key;
    ParameterMap params;
    VsaConfig cfg;
};

[[nodiscard]] Result<MeasurementResult> execute_demod_task(
    const std::shared_ptr<DemodBatchCtx>& batch,
    const CalibratedIqBurst& burst,
    bool want_visuals) noexcept {
    struct PermitRelease {
        std::counting_semaphore<1024>& s;
        ~PermitRelease() { s.release(); }
    } release_guard{batch->sem};

    try {
        auto demod = batch->mod->create_demodulator();
        if (!demod) {
            batch->demod_failed.store(true, std::memory_order_release);
            return make_error(ErrorCode::NotSupported,
                              "Standard does not provide demodulator: " + batch->std_key);
        }
        auto r = demod->analyze(burst, batch->params);
        if (!r) {
            batch->demod_failed.store(true, std::memory_order_release);
            return r;
        }
        if (want_visuals) {
            engine_detail::attach_capture_visuals(*r, burst, batch->cfg);
        }
        return r;
    } catch (const std::exception& ex) {
        batch->demod_failed.store(true, std::memory_order_release);
        return make_error(ErrorCode::InternalError, ex.what());
    } catch (...) {
        batch->demod_failed.store(true, std::memory_order_release);
        return make_error(ErrorCode::InternalError,
                          "Unknown exception in VSA demodulation task");
    }
}

} // namespace

Result<MeasurementResult> HostEngine::run_single_burst_measurement(
    const VsaConfig& cfg,
    const IStandardModule& mod,
    const std::string& std_key,
    const SignalCharacteristics& sig_char,
    const ParameterMap& params) {
    auto burst_res = capture_calibrated_burst_arbitrated(cfg);
    if (!burst_res) {
        return std::unexpected(burst_res.error());
    }
    if (auto dr_post = engine_detail::check_post_capture_dynamic_range(
            device_->capabilities(), cfg, sig_char, *burst_res);
        !dr_post) {
        return std::unexpected(dr_post.error());
    }
    auto demod = mod.create_demodulator();
    if (!demod) {
        return make_error(ErrorCode::NotSupported,
                          "Standard does not provide demodulator: " + std_key);
    }
    auto res = demod->analyze(*burst_res, params);
    if (res) {
        engine_detail::attach_capture_visuals(*res, *burst_res, cfg);
    }
    return res;
}

Result<MeasurementResult> HostEngine::run_multi_burst_measurement(
    const VsaConfig& cfg,
    const std::shared_ptr<IStandardModule>& mod,
    const std::string& std_key,
    const SignalCharacteristics& sig_char,
    const ParameterMap& params,
    std::size_t count) {
    const auto& caps = device_->capabilities();
    const auto max_inflight =
        static_cast<std::ptrdiff_t>(std::clamp<std::size_t>(pool_.worker_count() * 2, 2, 1024));
    auto batch = std::make_shared<DemodBatchCtx>(max_inflight, mod, std_key, params, cfg);
    std::vector<std::future<Result<MeasurementResult>>> demod_futs;
    demod_futs.reserve(count);
    engine_detail::FutureDrainGuard<Result<MeasurementResult>> drain_guard{demod_futs};

    std::optional<Error> capture_err;
    for (std::size_t i = 0; i < count; ++i) {
        if (batch->demod_failed.load(std::memory_order_acquire)) {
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

        batch->sem.acquire();
        const bool want_visuals = (i == 0);
        try {
            demod_futs.push_back(pool_.submit(
                [batch, burst = std::move(*burst_res), want_visuals]() -> Result<MeasurementResult> {
                    return execute_demod_task(batch, burst, want_visuals);
                }));
        } catch (const std::exception& ex) {
            batch->sem.release();
            capture_err = Error{ErrorCode::InternalError, ex.what()};
            break;
        } catch (...) {
            batch->sem.release();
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
    engine_detail::apply_fixture_override_from_params(params, cfg.fixture_id);
    if (auto valid = device_->validate_vsa_config(cfg); !valid) {
        return std::unexpected(valid.error());
    }

    const SignalCharacteristics sig_char = mod->signal_characteristics(cfg, params);
    if (auto dr_pre =
            engine_detail::check_pre_capture_dynamic_range(device_->capabilities(), cfg, sig_char);
        !dr_pre) {
        return std::unexpected(dr_pre.error());
    }
    if (cfg.capture_count > 1024) {
        return make_error(ErrorCode::InvalidArgument,
                          "VSA:CAPT:COUN exceeds maximum burst average count (1024)");
    }
    const std::size_t count = std::max<std::size_t>(1, cfg.capture_count);
    if (count == 1) {
        return run_single_burst_measurement(cfg, *mod, key, sig_char, params);
    }
    return run_multi_burst_measurement(cfg, mod, key, sig_char, params, count);
}

Result<MeasurementResult> HostEngine::initiate_measurement(const std::string& standard_prefix,
                                                           const ParameterMap& params) {
    const std::string key = to_upper(standard_prefix);
    auto res = initiate_measurement_with_config(vsa_config(), key, params);
    if (!res) {
        return res;
    }
    auto shared_res = std::make_shared<MeasurementResult>(std::move(*res));
    {
        std::lock_guard<std::mutex> lock(state_mu_);
        last_results_[key] = shared_res;
    }
    return *shared_res;
}

std::shared_ptr<const MeasurementResult> HostEngine::last_result_ptr(
    const std::string& standard_prefix) const {
    const std::string key = to_upper(standard_prefix);
    std::lock_guard<std::mutex> lock(state_mu_);
    if (auto it = last_results_.find(key); it != last_results_.end()) {
        return it->second;
    }
    if (auto st_it = last_station_results_.find(key); st_it != last_station_results_.end()) {
        return st_it->second;
    }
    return nullptr;
}

std::vector<std::pair<std::string, std::shared_ptr<const MeasurementResult>>>
HostEngine::all_last_results_ptrs() const {
    std::lock_guard<std::mutex> lock(state_mu_);
    std::vector<std::pair<std::string, std::shared_ptr<const MeasurementResult>>> out;
    out.reserve(last_results_.size() + last_station_results_.size());
    for (const auto& [k, v] : last_results_) {
        if (v) {
            out.emplace_back(k, v);
        }
    }
    for (const auto& [k, v] : last_station_results_) {
        if (v && last_results_.find(k) == last_results_.end()) {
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

} // namespace astrolabe
