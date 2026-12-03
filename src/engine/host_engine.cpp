#include "host_engine_internal.hpp"

#include <astrolabe/core/string_utils.hpp>
#include <astrolabe/dsp/fft.hpp>
#include <astrolabe/dsp/spectrum_stitcher.hpp>
#include <astrolabe/engine/host_engine.hpp>

#include <algorithm>
#include <bit>
#include <cmath>
#include <limits>
#include <vector>

namespace astrolabe {

namespace {

// Single-pass O(N) peak-preserving Min/Avg/Max envelope in dBm across calibrated IQ (units = sqrt(mW)).
TimeDomainEnvelope compute_time_domain_envelope(std::span<const ComplexF> iq,
                                                const CalibratedBurstMeta& meta,
                                                double trigger_level_dbm,
                                                std::size_t max_buckets = 1024) {
    TimeDomainEnvelope env;
    env.sample_rate_hz = meta.sample_rate_hz;
    env.total_samples = iq.size();
    env.duration_s =
        (meta.sample_rate_hz > 0.0) ? (static_cast<double>(iq.size()) / meta.sample_rate_hz) : 0.0;
    env.trigger_level_dbm = trigger_level_dbm;
    env.adc_full_scale_dbm = meta.adc_full_scale_dbm;
    env.is_saturated = meta.is_saturated;

    if (iq.empty() || max_buckets == 0) {
        return env;
    }

    const std::size_t buckets = std::min(iq.size(), max_buckets);
    env.min_dbm.resize(buckets);
    env.avg_dbm.resize(buckets);
    env.max_dbm.resize(buckets);

    auto mw_to_dbm = [](double mw) noexcept -> float {
        return static_cast<float>(10.0 * std::log10(std::max(1e-18, mw)));
    };

    for (std::size_t b = 0; b < buckets; ++b) {
        const std::size_t start = (b * iq.size()) / buckets;
        const std::size_t end = std::max(start + 1, ((b + 1) * iq.size()) / buckets);
        double min_mw = std::numeric_limits<double>::infinity();
        double max_mw = 0.0;
        double sum_mw = 0.0;
        for (std::size_t i = start; i < end; ++i) {
            const double re = static_cast<double>(iq[i].real());
            const double im = static_cast<double>(iq[i].imag());
            const double mw = re * re + im * im;
            if (mw < min_mw) min_mw = mw;
            if (mw > max_mw) max_mw = mw;
            sum_mw += mw;
        }
        const double avg_mw = sum_mw / static_cast<double>(end - start);
        env.min_dbm[b] = mw_to_dbm(min_mw);
        env.avg_dbm[b] = mw_to_dbm(avg_mw);
        env.max_dbm[b] = mw_to_dbm(max_mw);
    }
    return env;
}

} // namespace

namespace engine_detail {

void attach_capture_visuals(MeasurementResult& res,
                            const CalibratedIqBurst& burst,
                            const VsaConfig& cfg) {
    res.center_freq_hz = burst.meta.center_freq_hz;
    res.applied_fixture_loss_db = burst.meta.applied_fixture_loss_db;
    res.hw_gain_db = burst.meta.hw_gain_db;
    if (res.calibration_version == 0) {
        res.calibration_version = burst.meta.calibration_version;
    }
    if (res.timestamp_ms == 0) {
        res.timestamp_ms = utc_now_epoch_ms();
    }

    const auto iq = burst.channel_view(0);
    if (iq.empty()) {
        return;
    }

    if (res.time_domain.avg_dbm.empty()) {
        res.time_domain = compute_time_domain_envelope(iq, burst.meta, cfg.trigger_level_dbm, 1024);
    }

    // Provide a lightweight Welch PSD trace for standards (GPRF / BT / external plugins) that
    // don't compute their own spectrum trace, capped to 16k samples for sub-ms execution.
    if (res.spectrum.power_dbm.empty() && iq.size() >= 64 && burst.meta.sample_rate_hz > 0.0) {
        const std::size_t slice_len = std::min<std::size_t>(iq.size(), 16384);
        const std::size_t n_fft = std::clamp<std::size_t>(std::bit_floor(slice_len), 64, 2048);
        auto fft = dsp::create_default_fft_backend();
        auto psd = dsp::SegmentedSpectrumStitcher::compute_segment_psd_dbm(
            iq.subspan(0, slice_len), burst.meta.center_freq_hz, burst.meta.sample_rate_hz, n_fft,
            *fft);
        if (psd && !psd->power_dbm.empty()) {
            res.spectrum.start_freq_hz =
                burst.meta.center_freq_hz - 0.5 * burst.meta.sample_rate_hz;
            res.spectrum.bin_spacing_hz = psd->bin_spacing_hz;
            res.spectrum.rbw_hz = psd->bin_spacing_hz * 1.5;
            res.spectrum.power_dbm = std::move(psd->power_dbm);
            res.spectrum.stitched_segments = 1;
        }
    }
}

} // namespace engine_detail

HostEngine::HostEngine(std::unique_ptr<IRfDevice> device,
                       std::shared_ptr<ICalibrationStore> cal_store,
                       std::size_t worker_threads)
    : device_(std::move(device)),
      cal_store_(std::move(cal_store)),
      ddc_slab_pool_(8, 262144),
      tx_channel_stop_epoch_(
          std::max<std::size_t>(1, device_ ? device_->capabilities().num_tx_channels : 1), 0),
      pool_(worker_threads) {}

HostEngine::~HostEngine() {
    if (device_) {
        (void)stop_tx();
    }
}

Result<void> HostEngine::initialize() {
    if (!device_ || !cal_store_) {
        return make_error(ErrorCode::InvalidArgument, "HostEngine requires device and cal_store");
    }
    std::lock_guard<std::mutex> cal_lock(cal_op_mu_);
    auto active_fix = cal_store_->get_active_fixture();
    if (!active_fix) {
        return std::unexpected(active_fix.error());
    }
    {
        std::lock_guard<std::mutex> st_lock(state_mu_);
        active_fixture_id_ = active_fix->empty() ? "DEFAULT" : to_upper(trim(*active_fix));
    }
    return reload_active_snapshot_from_store_locked(true);
}

VsaConfig HostEngine::vsa_config() const {
    std::lock_guard<std::mutex> lock(state_mu_);
    return vsa_cfg_;
}

void HostEngine::set_vsa_config(const VsaConfig& cfg) {
    std::lock_guard<std::mutex> lock(state_mu_);
    vsa_cfg_ = cfg;
}

void HostEngine::patch_vsa_config(const VsaConfigPatch& patch) {
    std::lock_guard<std::mutex> lock(state_mu_);
    apply_vsa_config_patch(vsa_cfg_, patch);
}

VsgConfig HostEngine::vsg_config() const {
    std::lock_guard<std::mutex> lock(state_mu_);
    return vsg_cfg_;
}

void HostEngine::set_vsg_config(const VsgConfig& cfg) {
    std::lock_guard<std::mutex> lock(state_mu_);
    vsg_cfg_ = cfg;
}

void HostEngine::patch_vsg_config(const VsgConfigPatch& patch) {
    std::lock_guard<std::mutex> lock(state_mu_);
    apply_vsg_config_patch(vsg_cfg_, patch);
}

void HostEngine::reset() {
    {
        std::lock_guard<std::mutex> lock(state_mu_);
        ++tx_global_stop_epoch_;
        for (auto& ep : tx_channel_stop_epoch_) {
            ++ep;
        }
        vsa_cfg_ = VsaConfig{};
        vsa_cfg_.fixture_id = active_fixture_id_;
        vsg_cfg_ = VsgConfig{};
        vsg_cfg_.fixture_id = active_fixture_id_;
        loaded_waveform_.reset();
        cal_vsa_loss_override_db_.reset();
        cal_vsg_loss_override_db_.reset();
        last_results_.clear();
    }
    (void)device_->stop_tx();
}

Result<CalibratedIqBurst> HostEngine::capture_burst_arbitrated(const VsaConfig& cfg,
                                                               bool raw_uncalibrated) {
    auto conflicts_with = [&](const ActiveRxLease& act) -> bool {
        for (std::size_t req_ch : cfg.channels) {
            for (std::size_t act_ch : act.channels) {
                if (req_ch == act_ch) {
                    return true; // Same physical RF channel
                }
                // Same 2-channel daughterboard LO/clock bank (e.g. X410 ZBX DB0={0,1}, DB1={2,3})
                // with a different center frequency, sample rate, or analog BW requires serialization.
                if ((req_ch / 2) == (act_ch / 2) &&
                    (std::abs(cfg.center_freq_hz - act.center_freq_hz) > 1.0 ||
                     std::abs(cfg.sample_rate_hz - act.sample_rate_hz) > 1.0 ||
                     std::abs(cfg.bandwidth_hz - act.bandwidth_hz) > 1.0)) {
                    return true;
                }
            }
        }
        return false;
    };

    std::uint64_t lease_id = 0;
    {
        std::unique_lock<std::mutex> lock(rx_arb_mu_);
        rx_arb_cv_.wait(lock, [&]() {
            for (const auto& act : active_rx_leases_) {
                if (conflicts_with(act)) {
                    return false;
                }
            }
            return true;
        });
        lease_id = next_rx_lease_id_++;
        active_rx_leases_.push_back(ActiveRxLease{
            lease_id, cfg.channels, cfg.center_freq_hz, cfg.sample_rate_hz, cfg.bandwidth_hz});
    }

    struct LeaseReleaser {
        HostEngine* self;
        std::uint64_t id;
        ~LeaseReleaser() {
            {
                std::lock_guard<std::mutex> lock(self->rx_arb_mu_);
                auto it = std::find_if(self->active_rx_leases_.begin(),
                                       self->active_rx_leases_.end(),
                                       [&](const ActiveRxLease& l) { return l.id == id; });
                if (it != self->active_rx_leases_.end()) {
                    self->active_rx_leases_.erase(it);
                }
            }
            self->rx_arb_cv_.notify_all();
        }
    } releaser{this, lease_id};

    return raw_uncalibrated ? device_->capture_raw_uncalibrated_burst(cfg)
                            : device_->capture_calibrated_burst(cfg);
}

Result<CalibratedIqBurst> HostEngine::capture_calibrated_burst_arbitrated(const VsaConfig& cfg) {
    if (cfg.trigger_source != TriggerSource::RfBurst) {
        return capture_burst_arbitrated(cfg, /*raw_uncalibrated=*/false);
    }

    // RF_BURST level trigger: acquire an extended capture window (up to 2x requested duration,
    // capped at 50 ms for short bursts without ever shrinking requests already >= 50 ms) so
    // mid-window bursts still yield a full post-trigger capture slice.
    VsaConfig acq_cfg = cfg;
    const double max_safe_s =
        (cfg.sample_rate_hz > 0.0) ? std::min(1.0, 67108864.0 / cfg.sample_rate_hz) : 1.0;
    const double doubled_s = std::min(max_safe_s, cfg.capture_time_s * 2.0);
    acq_cfg.capture_time_s =
        (cfg.capture_time_s >= 0.05) ? cfg.capture_time_s : std::min(0.05, doubled_s);
    auto raw_res = capture_burst_arbitrated(acq_cfg, /*raw_uncalibrated=*/false);
    if (!raw_res) {
        return raw_res;
    }

    auto& burst = *raw_res;
    const auto ch0 = burst.channel_view(0);
    if (ch0.empty()) {
        return raw_res;
    }

    const double trig_mw = std::pow(10.0, cfg.trigger_level_dbm / 10.0);
    const std::size_t win = std::min<std::size_t>(16, ch0.size());
    double win_sum_mw = 0.0;
    std::optional<std::size_t> trig_idx;
    for (std::size_t i = 0; i < ch0.size(); ++i) {
        const double re = static_cast<double>(ch0[i].real());
        const double im = static_cast<double>(ch0[i].imag());
        win_sum_mw += re * re + im * im;
        if (i >= win) {
            const double ore = static_cast<double>(ch0[i - win].real());
            const double oim = static_cast<double>(ch0[i - win].imag());
            win_sum_mw -= ore * ore + oim * oim;
        }
        const std::size_t cur_w = std::min(i + 1, win);
        if (win_sum_mw / static_cast<double>(cur_w) >= trig_mw) {
            trig_idx = (i + 1 >= cur_w) ? (i + 1 - cur_w) : 0;
            break;
        }
    }

    if (!trig_idx) {
        return make_error(ErrorCode::TriggerTimeout,
                          "VSA RF_BURST trigger timeout: signal never reached trigger level (" +
                              engine_detail::fmt_db(cfg.trigger_level_dbm) + " dBm)");
    }

    const double eff_fs =
        (burst.meta.sample_rate_hz > 0.0) ? burst.meta.sample_rate_hz : cfg.sample_rate_hz;
    const std::size_t target_len = static_cast<std::size_t>(
        std::max<double>(64.0, std::round(eff_fs * cfg.capture_time_s)));
    const std::size_t pre_guard = std::min<std::size_t>(*trig_idx, 16);
    const std::size_t start = *trig_idx - pre_guard;
    const std::size_t avail = burst.meta.samples_per_channel - start;
    if (avail < 64) {
        return make_error(ErrorCode::TriggerTimeout,
                          "VSA RF_BURST trigger fired too late in capture window (< 64 samples)");
    }
    const std::size_t keep_len = std::min(target_len, avail);
    if (start == 0 && keep_len == burst.meta.samples_per_channel) {
        return raw_res;
    }

    CalibratedIqBurst sliced;
    sliced.meta = burst.meta;
    sliced.meta.samples_per_channel = keep_len;
    sliced.samples.resize(sliced.meta.num_channels * keep_len);
    for (std::size_t c = 0; c < sliced.meta.num_channels; ++c) {
        const auto src_ch = burst.channel_view(c).subspan(start, keep_len);
        auto dst_ch = sliced.channel_mutable_view(c);
        std::copy(src_ch.begin(), src_ch.end(), dst_ch.begin());
    }
    return sliced;
}

} // namespace astrolabe
