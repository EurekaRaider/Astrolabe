#include "host_engine_internal.hpp"

#include <astrolabe/core/string_utils.hpp>
#include <astrolabe/dsp/fft.hpp>
#include <astrolabe/dsp/simd_ops.hpp>
#include <astrolabe/engine/host_engine.hpp>
#include <astrolabe/waveform/sigmf.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace astrolabe {

namespace {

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
    if (eff_fs_hz > 0.0 && std::isfinite(eff_fs_hz) && start > 0) {
        const double delta_ns_f = (static_cast<double>(start) / eff_fs_hz) * 1e9;
        if (std::isfinite(delta_ns_f) && delta_ns_f > 0.0 && delta_ns_f < 9.0e18) {
            const long long delta_ns = std::llround(delta_ns_f);
            if (delta_ns > 0) {
                sliced.meta.timestamp_ns += static_cast<std::uint64_t>(delta_ns);
            }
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

[[nodiscard]] bool rx_lease_conflicts(const VsaConfig& cfg,
                                      std::span<const std::size_t> active_chs,
                                      double act_freq_hz,
                                      double act_rate_hz,
                                      double act_bw_hz) noexcept {
    for (std::size_t req_ch : cfg.channels) {
        for (std::size_t act_ch : active_chs) {
            if (req_ch == act_ch) return true;
            if ((req_ch / 2) == (act_ch / 2) &&
                (std::abs(cfg.center_freq_hz - act_freq_hz) > 1.0 ||
                 std::abs(cfg.sample_rate_hz - act_rate_hz) > 1.0 ||
                 std::abs(cfg.bandwidth_hz - act_bw_hz) > 1.0)) {
                return true;
            }
        }
    }
    return false;
}

} // namespace

const char* HostEngine::dsp_fft_backend_name() noexcept {
    static const std::string kName{dsp::default_fft_backend_name()};
    return kName.c_str();
}

const char* HostEngine::dsp_simd_arch_name() noexcept {
    static const std::string kName{dsp::simd_backend_name()};
    return kName.c_str();
}

HostEngine::HostEngine(std::unique_ptr<IRfDevice> device,
                       std::shared_ptr<ICalibrationStore> cal_store,
                       std::size_t worker_threads)
    : device_(std::move(device)),
      cal_store_(std::move(cal_store)),
      ddc_slab_pool_(
          (device_ && device_->capabilities().supports_multi_dut) ? 8 : 0, 262144),
      tx_channel_launch_seq_(
          std::max<std::size_t>(1, device_ ? device_->capabilities().num_tx_channels : 1), 0),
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
    std::vector<std::size_t> active_chs;
    {
        std::lock_guard<std::mutex> lock(state_mu_);
        cfg = vsg_cfg_;
        active_chs = global_active_tx_channels_;
    }
    if (cfg.playing && device_ && !is_global_tx_active_on_hw(cfg, active_chs)) cfg.playing = false;
    return cfg;
}

VsgConfig HostEngine::vsg_config_snapshot() const {
    std::lock_guard<std::mutex> lock(state_mu_);
    return vsg_cfg_;
}

std::vector<std::size_t> HostEngine::global_active_tx_channels() const {
    std::lock_guard<std::mutex> lock(state_mu_);
    return global_active_tx_channels_;
}

std::vector<std::size_t> HostEngine::global_engine_tx_channels() const {
    std::lock_guard<std::mutex> lock(state_mu_);
    return global_engine_tx_channels_;
}

HostEngine::GlobalTxOwnershipSnapshot HostEngine::snapshot_global_tx_ownership() const {
    std::lock_guard<std::mutex> lock(state_mu_);
    return GlobalTxOwnershipSnapshot{global_active_tx_channels_, global_engine_tx_channels_,
                                     tx_channel_launch_seq_,
                                     global_tx_is_engine_originated_locked()};
}

void HostEngine::clear_global_tx_state_locked() noexcept {
    vsg_cfg_.playing = false;
    global_active_tx_channels_.clear();
    global_engine_tx_channels_.clear();
    global_tx_engine_untracked_ = false;
}

std::size_t HostEngine::erase_global_tx_channels_locked(std::span<const std::size_t> chs) {
    const auto matches = [&](std::size_t ch) {
        return std::find(chs.begin(), chs.end(), ch) != chs.end();
    };
    std::erase_if(global_engine_tx_channels_, matches);
    const std::size_t erased = std::erase_if(global_active_tx_channels_, matches);
    if (erased > 0 && global_active_tx_channels_.empty()) {
        vsg_cfg_.playing = false;
        global_tx_engine_untracked_ = false;
    }
    return erased;
}

bool HostEngine::global_tx_is_engine_originated_locked() const noexcept {
    return vsg_cfg_.playing &&
           (!global_engine_tx_channels_.empty() ||
            (global_active_tx_channels_.empty() && global_tx_engine_untracked_));
}

bool HostEngine::global_tx_is_engine_originated_snapshot() const {
    std::lock_guard<std::mutex> lock(state_mu_);
    return global_tx_is_engine_originated_locked();
}

bool HostEngine::global_tx_is_engine_originated() const {
    VsgConfig cfg;
    std::vector<std::size_t> active_chs;
    std::vector<std::size_t> eng_chs;
    bool untracked = false;
    {
        std::lock_guard<std::mutex> lock(state_mu_);
        if (!global_tx_is_engine_originated_locked()) return false;
        cfg = vsg_cfg_;
        active_chs = global_active_tx_channels_;
        eng_chs = global_engine_tx_channels_;
        untracked = global_tx_engine_untracked_;
    }
    if (!device_) return true;
    if (!eng_chs.empty()) return device_->is_tx_active_on_channels(eng_chs);
    return active_chs.empty() && untracked && is_global_tx_active_on_hw(cfg, {});
}

void HostEngine::set_vsg_config(const VsgConfig& cfg) {
    std::lock_guard<std::mutex> lock(state_mu_);
    const bool was_playing = vsg_cfg_.playing;
    const bool ch_changed =
        (vsg_cfg_.channels != cfg.channels) || (vsg_cfg_.channels_explicit != cfg.channels_explicit);
    vsg_cfg_ = cfg;
    if (!vsg_cfg_.playing) {
        clear_global_tx_state_locked();
    } else if (!was_playing) {
        if (global_active_tx_channels_.empty()) global_tx_engine_untracked_ = true;
        ++tx_global_start_seq_;
    } else if (global_active_tx_channels_.empty() && ch_changed) {
        ++tx_global_start_seq_;
    }
}

void HostEngine::patch_vsg_config(const VsgConfigPatch& patch) {
    std::lock_guard<std::mutex> lock(state_mu_);
    const bool was_playing = vsg_cfg_.playing;
    const bool ch_changed = patch.channels.has_value() || patch.channels_explicit.has_value();
    apply_vsg_config_patch(vsg_cfg_, patch);
    if (!vsg_cfg_.playing) {
        clear_global_tx_state_locked();
    } else if (!was_playing) {
        if (global_active_tx_channels_.empty()) global_tx_engine_untracked_ = true;
        ++tx_global_start_seq_;
    } else if (global_active_tx_channels_.empty() && ch_changed) {
        ++tx_global_start_seq_;
    }
}

void HostEngine::finish_tx_stop_fence() noexcept {
    {
        std::lock_guard<std::mutex> lock(state_mu_);
        if (tx_stops_in_flight_ > 0) --tx_stops_in_flight_;
    }
    tx_stop_cv_.notify_all();
}

void HostEngine::reset() {
    VsaConfig fresh_vsa;
    fresh_vsa.fixture_id.clear();
    VsgConfig fresh_vsg;
    fresh_vsg.fixture_id.clear();
    {
        std::lock_guard<std::mutex> lock(state_mu_);
        vsa_cfg_ = std::move(fresh_vsa);
        vsg_cfg_ = std::move(fresh_vsg);
        clear_global_tx_state_locked();
        loaded_waveform_.reset();
        cal_vsa_loss_override_db_.reset();
        cal_vsg_loss_override_db_.reset();
        last_results_.clear();
        last_station_results_.clear();
        stations_.clear();
        std::fill(tx_channel_launch_seq_.begin(), tx_channel_launch_seq_.end(), 0);
        ++tx_global_stop_epoch_;
        for (auto& ep : tx_channel_stop_epoch_) ++ep;
        ++tx_stops_in_flight_;
    }
    struct StopGuard {
        HostEngine* self;
        ~StopGuard() { self->finish_tx_stop_fence(); }
    } stop_guard{this};
    (void)device_->stop_tx();
}

Result<CalibratedIqBurst> HostEngine::capture_burst_arbitrated(const VsaConfig& cfg,
                                                               bool raw_uncalibrated) {
    std::uint64_t lease_id = 0;
    {
        std::unique_lock<std::mutex> lock(rx_arb_mu_);
        rx_arb_cv_.wait(lock, [&]() {
            return std::none_of(active_rx_leases_.begin(), active_rx_leases_.end(),
                                [&](const ActiveRxLease& act) {
                                    return rx_lease_conflicts(cfg, act.channels, act.center_freq_hz,
                                                              act.sample_rate_hz, act.bandwidth_hz);
                                });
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

Result<std::pair<std::string, std::shared_ptr<const IdealBasebandWaveform>>>
HostEngine::generate_waveform_file_isolated(const std::string& path_or_stem,
                                            const std::string& standard_prefix,
                                            const ParameterMap& gen_params) {
    const std::string key = to_upper(standard_prefix);
    auto mod = standards_.find_by_prefix(key);
    if (!mod) return make_error(ErrorCode::StandardNotFound, "Unknown standard prefix: " + key);
    auto gen = mod->create_waveform_generator();
    if (!gen) {
        return make_error(ErrorCode::NotSupported,
                          "Standard does not provide waveform generator: " + key);
    }
    auto wf_res = gen->generate(gen_params);
    if (!wf_res) return std::unexpected(wf_res.error());
    auto saved = waveform::SigMfCodec::save(path_or_stem, *wf_res);
    if (!saved) return std::unexpected(saved.error());
    auto shared_wf = std::make_shared<const IdealBasebandWaveform>(std::move(*wf_res));
    return std::make_pair(std::move(*saved), std::move(shared_wf));
}

Result<std::string> HostEngine::generate_waveform_file(const std::string& path_or_stem,
                                                       const std::string& standard_prefix,
                                                       const ParameterMap& gen_params) {
    auto res = generate_waveform_file_isolated(path_or_stem, standard_prefix, gen_params);
    if (!res) return std::unexpected(res.error());
    {
        std::lock_guard<std::mutex> lock(state_mu_);
        loaded_waveform_ = std::move(res->second);
    }
    return std::move(res->first);
}

Result<std::shared_ptr<const IdealBasebandWaveform>> HostEngine::load_waveform_file_isolated(
    const std::string& path_or_stem) {
    auto wf_res = waveform::SigMfCodec::load(path_or_stem);
    if (!wf_res) return std::unexpected(wf_res.error());
    return std::make_shared<const IdealBasebandWaveform>(std::move(*wf_res));
}

Result<void> HostEngine::load_waveform_file(const std::string& path_or_stem) {
    auto wf_res = load_waveform_file_isolated(path_or_stem);
    if (!wf_res) return std::unexpected(wf_res.error());
    std::lock_guard<std::mutex> lock(state_mu_);
    loaded_waveform_ = std::move(*wf_res);
    return {};
}

bool HostEngine::has_loaded_waveform() const {
    std::lock_guard<std::mutex> lock(state_mu_);
    return loaded_waveform_ != nullptr;
}

std::shared_ptr<const IdealBasebandWaveform> HostEngine::loaded_waveform_ptr() const {
    std::lock_guard<std::mutex> lock(state_mu_);
    return loaded_waveform_;
}

void HostEngine::set_loaded_waveform_ptr(std::shared_ptr<const IdealBasebandWaveform> wf) {
    std::lock_guard<std::mutex> lock(state_mu_);
    loaded_waveform_ = std::move(wf);
}

std::optional<IdealBasebandWaveform> HostEngine::loaded_waveform() const {
    auto ptr = loaded_waveform_ptr();
    if (!ptr) return std::nullopt;
    return *ptr;
}

} // namespace astrolabe
