#include "host_engine_internal.hpp"

#include <astrolabe/core/string_utils.hpp>
#include <astrolabe/dsp/fft.hpp>
#include <astrolabe/dsp/simd_ops.hpp>
#include <astrolabe/engine/host_engine.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace astrolabe::dsp {
struct SimdArchProbeTag {};
[[maybe_unused]] inline const char* active_simd_arch_name(SimdArchProbeTag) noexcept {
    return "";
}
[[maybe_unused]] inline const char* simd_backend_name(SimdArchProbeTag) noexcept {
    return "";
}
} // namespace astrolabe::dsp

namespace astrolabe {

namespace {

[[nodiscard]] constexpr std::string_view as_nonnull_sv(std::string_view sv) noexcept {
    return sv;
}

[[maybe_unused]] [[nodiscard]] constexpr std::string_view as_nonnull_sv(const char* s) noexcept {
    return s ? std::string_view(s) : std::string_view{};
}

template <std::size_t Cap = 64>
struct StaticCStrBuf {
    std::array<char, Cap> data{};
    constexpr explicit StaticCStrBuf(std::string_view sv) noexcept {
        const std::size_t n = std::min(sv.size(), Cap - 1);
        for (std::size_t i = 0; i < n; ++i) data[i] = sv[i];
        data[n] = '\0';
    }
};

template <typename... Empty>
[[nodiscard]] auto query_dsp_simd_name() noexcept {
    if constexpr (requires { dsp::active_simd_arch_name(std::declval<Empty>()...); }) {
        return dsp::active_simd_arch_name(std::declval<Empty>()...);
    } else {
        return dsp::simd_backend_name(std::declval<Empty>()...);
    }
}

[[nodiscard]] std::optional<std::size_t> find_rf_burst_trigger_index(
    const CalibratedIqBurst& burst,
    double trig_mw) noexcept {
    const std::size_t n_ch = std::max<std::size_t>(1, burst.meta.num_channels);
    std::optional<std::size_t> earliest_idx;

    for (std::size_t c = 0; c < n_ch; ++c) {
        const auto ch_iq = burst.channel_view(c);
        if (ch_iq.empty()) continue;
        const std::size_t win = std::min<std::size_t>(16, ch_iq.size());
        const double inv_win = 1.0 / static_cast<double>(win);
        double win_sum_mw = 0.0;
        for (std::size_t i = 0; i < ch_iq.size(); ++i) {
            const double re = static_cast<double>(ch_iq[i].real());
            const double im = static_cast<double>(ch_iq[i].imag());
            win_sum_mw += re * re + im * im;
            if (i >= win) {
                const double ore = static_cast<double>(ch_iq[i - win].real());
                const double oim = static_cast<double>(ch_iq[i - win].imag());
                win_sum_mw -= ore * ore + oim * oim;
            }
            if (i + 1 < win) continue;
            const std::size_t cand_idx = (i + 1) - win;
            if (earliest_idx && cand_idx >= *earliest_idx) break;
            if (win_sum_mw * inv_win >= trig_mw) {
                earliest_idx = cand_idx;
                break;
            }
        }
    }
    return earliest_idx;
}

[[nodiscard]] CalibratedIqBurst slice_triggered_burst(const CalibratedIqBurst& burst,
                                                      std::size_t start,
                                                      std::size_t keep_len,
                                                      double eff_fs_hz) {
    CalibratedIqBurst sliced;
    sliced.meta = burst.meta;
    sliced.meta.samples_per_channel = keep_len;
    if (eff_fs_hz > 0.0 && start > 0) {
        const long long delta_ns =
            std::llround((static_cast<double>(start) / eff_fs_hz) * 1e9);
        if (delta_ns > 0) {
            sliced.meta.timestamp_ns += static_cast<std::uint64_t>(delta_ns);
        }
    }
    sliced.samples.resize(sliced.meta.num_channels * keep_len);
    for (std::size_t c = 0; c < sliced.meta.num_channels; ++c) {
        const auto src_ch = burst.channel_view(c).subspan(start, keep_len);
        auto dst_ch = sliced.channel_mutable_view(c);
        std::copy(src_ch.begin(), src_ch.end(), dst_ch.begin());
    }
    return sliced;
}

} // namespace

const char* HostEngine::dsp_fft_backend_name() noexcept {
    static const StaticCStrBuf<64> kName{as_nonnull_sv(dsp::default_fft_backend_name())};
    return kName.data.data();
}

const char* HostEngine::dsp_simd_arch_name() noexcept {
    static const StaticCStrBuf<64> kName{as_nonnull_sv(query_dsp_simd_name<>())};
    return kName.data.data();
}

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
    if (device_) (void)stop_tx();
}

Result<void> HostEngine::initialize() {
    if (!device_ || !cal_store_) {
        return make_error(ErrorCode::InvalidArgument, "HostEngine requires device and cal_store");
    }
    std::lock_guard<std::mutex> cal_lock(cal_op_mu_);
    auto active_fix = cal_store_->get_active_fixture();
    if (!active_fix) return std::unexpected(active_fix.error());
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
    VsgConfig cfg;
    {
        std::lock_guard<std::mutex> lock(state_mu_);
        cfg = vsg_cfg_;
    }
    if (cfg.playing && device_ && !device_->is_tx_active()) cfg.playing = false;
    return cfg;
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
        for (auto& ep : tx_channel_stop_epoch_) ++ep;
        vsa_cfg_ = VsaConfig{};
        vsa_cfg_.fixture_id.clear();
        vsg_cfg_ = VsgConfig{};
        vsg_cfg_.fixture_id.clear();
        loaded_waveform_.reset();
        cal_vsa_loss_override_db_.reset();
        cal_vsg_loss_override_db_.reset();
        last_results_.clear();
    }
    (void)device_->stop_tx();
}

Result<CalibratedIqBurst> HostEngine::capture_burst_arbitrated(const VsaConfig& cfg,
                                                               bool raw_uncalibrated) {
    auto conflicts_with = [&](const ActiveRxLease& act) noexcept -> bool {
        for (std::size_t req_ch : cfg.channels) {
            for (std::size_t act_ch : act.channels) {
                if (req_ch == act_ch) return true;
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
            return std::none_of(active_rx_leases_.begin(), active_rx_leases_.end(), conflicts_with);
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
                if (it != self->active_rx_leases_.end()) self->active_rx_leases_.erase(it);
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

    VsaConfig acq_cfg = cfg;
    const double max_safe_s =
        (cfg.sample_rate_hz > 0.0) ? std::min(1.0, 67108864.0 / cfg.sample_rate_hz) : 1.0;
    const double doubled_s = std::min(max_safe_s, cfg.capture_time_s * 2.0);
    acq_cfg.capture_time_s =
        (cfg.capture_time_s >= 0.05) ? cfg.capture_time_s : std::min(0.05, doubled_s);
    auto raw_res = capture_burst_arbitrated(acq_cfg, /*raw_uncalibrated=*/false);
    if (!raw_res || raw_res->channel_view(0).empty()) return raw_res;

    const auto& burst = *raw_res;
    const auto trig_idx =
        find_rf_burst_trigger_index(burst, std::pow(10.0, cfg.trigger_level_dbm / 10.0));
    if (!trig_idx) {
        return make_error(ErrorCode::TriggerTimeout,
                          "VSA RF_BURST trigger timeout: signal never reached trigger level (" +
                              engine_detail::fmt_db(cfg.trigger_level_dbm) + " dBm)");
    }

    const double eff_fs_hz =
        (burst.meta.sample_rate_hz > 0.0) ? burst.meta.sample_rate_hz : cfg.sample_rate_hz;
    const auto target_len =
        static_cast<std::size_t>(std::max<double>(64.0, std::round(eff_fs_hz * cfg.capture_time_s)));
    const std::size_t start = *trig_idx - std::min<std::size_t>(*trig_idx, 16);
    const std::size_t avail = burst.meta.samples_per_channel - start;
    if (avail < 64) {
        return make_error(ErrorCode::TriggerTimeout,
                          "VSA RF_BURST trigger fired too late in capture window (< 64 samples)");
    }
    const std::size_t keep_len = std::min(target_len, avail);
    if (start == 0 && keep_len == burst.meta.samples_per_channel) return raw_res;
    return slice_triggered_burst(burst, start, keep_len, eff_fs_hz);
}

} // namespace astrolabe
