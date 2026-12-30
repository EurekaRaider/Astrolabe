#include "host_engine_internal.hpp"

#include <astrolabe/dsp/simd_ops.hpp>
#include <astrolabe/engine/host_engine.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <mutex>
#include <numbers>
#include <numeric>
#include <optional>
#include <span>
#include <string>
#include <utility>

namespace astrolabe {

namespace {

constexpr double kCalFsHz = 10e6;
constexpr std::size_t kMinCalSamples = 10'000;
constexpr std::size_t kMaxCalSamples = 1'000'000;

struct CoherentCwPlan {
    std::size_t num_samples{kMinCalSamples};
    double dphi_rad{0.0};
};

// Choose a coherent loop buffer length in [10,000, 1,000,000] containing an exact integer number
// of tone cycles so continuous VSG loop playback has zero wrap-around phase discontinuity.
[[nodiscard]] CoherentCwPlan choose_coherent_cw_plan(double tone_offset_hz) noexcept {
    if (std::abs(tone_offset_hz) < 1e-6) {
        return CoherentCwPlan{kMinCalSamples, 0.0};
    }

    // 0.01 Hz rational grid (10e6 * 100 = 1e9) resolves exact integer periods for 10 Hz, 12.5 Hz,
    // 500 Hz, 1250 Hz, 10 kHz, etc.
    constexpr std::uint64_t kCentiHzScale = 100ULL;
    constexpr std::uint64_t kScaledFs = 10'000'000ULL * kCentiHzScale;
    const double abs_scaled = std::abs(tone_offset_hz) * static_cast<double>(kCentiHzScale);
    const auto rounded_scaled = static_cast<std::uint64_t>(std::llround(abs_scaled));
    if (rounded_scaled > 0 &&
        std::abs(abs_scaled - static_cast<double>(rounded_scaled)) <= 1e-4) {
        const std::uint64_t g = std::gcd(rounded_scaled, kScaledFs);
        const std::uint64_t period_u64 = kScaledFs / g;
        if (period_u64 <= static_cast<std::uint64_t>(kMaxCalSamples)) {
            const auto period = static_cast<std::size_t>(period_u64);
            const std::size_t mult =
                (period < kMinCalSamples) ? ((kMinCalSamples + period - 1) / period) : 1;
            const std::size_t n_samp = period * mult;
            const double exact_cycles =
                std::round(tone_offset_hz * static_cast<double>(n_samp) / kCalFsHz);
            return CoherentCwPlan{
                n_samp,
                (2.0 * std::numbers::pi * exact_cycles) / static_cast<double>(n_samp),
            };
        }
    }

    // Arbitrary/non-terminating offsets: snap to the nearest integer cycle count over 100 ms
    // (10 Hz grid) and reduce by gcd while keeping n_samp >= 10,000.
    double snapped_cycles =
        std::round(tone_offset_hz * static_cast<double>(kMaxCalSamples) / kCalFsHz);
    if (snapped_cycles == 0.0) {
        snapped_cycles = (tone_offset_hz > 0.0) ? 1.0 : -1.0;
    }
    const auto abs_cycles = static_cast<std::uint64_t>(std::llround(std::abs(snapped_cycles)));
    const std::uint64_t g = std::gcd(abs_cycles, static_cast<std::uint64_t>(kMaxCalSamples));
    const auto reduced_period = static_cast<std::size_t>(kMaxCalSamples / g);
    const std::size_t mult = (reduced_period < kMinCalSamples)
                                 ? ((kMinCalSamples + reduced_period - 1) / reduced_period)
                                 : 1;
    const std::size_t n_samp = reduced_period * mult;
    const double cycles = std::round(
        snapped_cycles * (static_cast<double>(n_samp) / static_cast<double>(kMaxCalSamples)));
    return CoherentCwPlan{
        n_samp,
        (2.0 * std::numbers::pi * cycles) / static_cast<double>(n_samp),
    };
}

[[nodiscard]] Result<std::shared_ptr<const IdealBasebandWaveform>> build_cal_cw_waveform(
    const VsgConfig& cfg,
    double tone_offset_hz) {
    if (!std::isfinite(tone_offset_hz)) {
        return make_error(ErrorCode::InvalidArgument, "Non-finite CW tone offset");
    }
    if (std::abs(tone_offset_hz) >= 0.45 * kCalFsHz) {
        return make_error(ErrorCode::InvalidArgument,
                          "CAL:VSG:CW tone offset must be within +/-4.5 MHz");
    }

    const std::size_t n_ch = std::max<std::size_t>(1, cfg.channels.size());
    const CoherentCwPlan plan = choose_coherent_cw_plan(tone_offset_hz);
    const std::size_t n_samp = plan.num_samples;

    auto wf = std::make_shared<IdealBasebandWaveform>();
    wf->standard_name = "CAL_CW";
    wf->description = "Raw uncalibrated VSG calibration CW tone";
    wf->sample_rate_hz = kCalFsHz;
    // Keep analog TX LPF wider than off-center CW tone so UHD set_tx_bandwidth() never attenuates it.
    wf->occupied_bw_hz = std::min(kCalFsHz, std::max(1e3, 2.0 * std::abs(tone_offset_hz) + 200e3));
    wf->papr_db = 0.0;
    wf->num_channels = n_ch;
    wf->packet_samples = n_samp;
    wf->idle_samples = 0;
    wf->samples.assign(n_ch * n_samp, ComplexF{1.0f, 0.0f});

    if (std::abs(plan.dphi_rad) > 0.0) {
        std::span<ComplexF> ch0(wf->samples.data(), n_samp);
        dsp::frequency_shift_inplace(ch0, plan.dphi_rad, 0.0);
        for (std::size_t c = 1; c < n_ch; ++c) {
            std::copy_n(ch0.data(), n_samp, wf->samples.data() + c * n_samp);
        }
    }
    return std::shared_ptr<const IdealBasebandWaveform>(std::move(wf));
}

struct ResolvedVsgCalGain {
    double gain_db{0.0};
    double target_power_dbm{0.0};
};

[[nodiscard]] Result<ResolvedVsgCalGain> resolve_vsg_cal_gain_and_target(
    const IRfDevice& device,
    const VsgConfig& cfg,
    std::optional<double> hw_gain_override_db) {
    const auto& caps = device.capabilities();
    const auto eff_gain_lock_db =
        hw_gain_override_db ? hw_gain_override_db : cfg.hw_gain_override_db;
    if (eff_gain_lock_db) {
        if (!std::isfinite(*eff_gain_lock_db)) {
            return make_error(ErrorCode::InvalidArgument, "Non-finite VSG calibration gain_db");
        }
        if (*eff_gain_lock_db < caps.tx_min_gain_db || *eff_gain_lock_db > caps.tx_max_gain_db) {
            return make_error(ErrorCode::HardwareCapabilityExceeded,
                              "Requested VSG calibration gain outside " + caps.model_name +
                                  " range");
        }
        return ResolvedVsgCalGain{
            *eff_gain_lock_db,
            device.nominal_tx_power_dbm_for_gain(*eff_gain_lock_db),
        };
    }

    const double max_nom_pow_dbm = device.nominal_tx_power_dbm_for_gain(caps.tx_max_gain_db);
    const double min_nom_pow_dbm = device.nominal_tx_power_dbm_for_gain(caps.tx_min_gain_db);
    if (cfg.power_dbm > max_nom_pow_dbm + 1e-6 || cfg.power_dbm < min_nom_pow_dbm - 1e-6) {
        return make_error(
            ErrorCode::HardwareCapabilityExceeded,
            "Requested VSG calibration power (" + engine_detail::fmt_db(cfg.power_dbm) +
                " dBm) outside " + caps.model_name + " nominal hardware gain range [" +
                engine_detail::fmt_db(min_nom_pow_dbm) + ", " +
                engine_detail::fmt_db(max_nom_pow_dbm) + "] dBm");
    }
    return ResolvedVsgCalGain{
        device.nominal_tx_gain_db(cfg.power_dbm),
        cfg.power_dbm,
    };
}

} // namespace

Result<void> HostEngine::start_vsg_cal_cw_with_config(
    VsgConfig cfg,
    double tone_offset_hz,
    std::optional<double> hw_gain_override_db,
    const TxStopEpochs* external_stop_epochs,
    bool update_global_playing,
    TxLaunchOutcome* outcome_out) {
    const TxStopEpochs start_ep =
        external_stop_epochs ? *external_stop_epochs : snapshot_tx_stop_epochs();
    if (hw_gain_override_db) {
        cfg.hw_gain_override_db = hw_gain_override_db;
    }
    const auto& caps = device_->capabilities();
    for (std::size_t ch : cfg.channels) {
        if (ch >= caps.num_tx_channels) {
            return make_error(ErrorCode::HardwareCapabilityExceeded,
                              "Requested VSG calibration channel out of hardware range");
        }
    }
    if (auto g_ok = resolve_vsg_cal_gain_and_target(*device_, cfg, hw_gain_override_db); !g_ok) {
        return std::unexpected(g_ok.error());
    }
    auto wf_res = build_cal_cw_waveform(cfg, tone_offset_hz);
    if (!wf_res) {
        return std::unexpected(wf_res.error());
    }

    cfg.playing = true;
    cfg.raw_uncalibrated = true;
    cfg.repeat_count = 0;
    cfg.path_loss_override_db.reset();
    cfg.channel_loss_override_db.clear();

    const bool eng_orig = !external_stop_epochs || external_stop_epochs->ctx_abort_epoch == nullptr;
    return launch_tx_waveform_checked(std::move(*wf_res), cfg, start_ep, update_global_playing,
                                      false, eng_orig, outcome_out);
}

Result<void> HostEngine::start_vsg_cal_cw(double tone_offset_hz,
                                          std::optional<double> hw_gain_override_db,
                                          const TxStopEpochs* external_stop_epochs) {
    TxStopEpochs start_ep;
    VsgConfig cfg;
    {
        std::lock_guard<std::mutex> lock(state_mu_);
        start_ep = external_stop_epochs ? *external_stop_epochs : snapshot_tx_stop_epochs_locked();
        cfg = vsg_cfg_;
    }
    if (hw_gain_override_db) {
        cfg.hw_gain_override_db = hw_gain_override_db;
    }
    const auto& caps = device_->capabilities();
    for (std::size_t ch : cfg.channels) {
        if (ch >= caps.num_tx_channels) {
            return make_error(ErrorCode::HardwareCapabilityExceeded,
                              "Requested VSG calibration channel out of hardware range");
        }
    }
    if (auto g_ok = resolve_vsg_cal_gain_and_target(*device_, cfg, hw_gain_override_db); !g_ok) {
        return std::unexpected(g_ok.error());
    }
    auto wf_res = build_cal_cw_waveform(cfg, tone_offset_hz);
    if (!wf_res) {
        return std::unexpected(wf_res.error());
    }

    cfg.playing = true;
    cfg.raw_uncalibrated = true;
    cfg.repeat_count = 0;
    cfg.path_loss_override_db.reset();
    cfg.channel_loss_override_db.clear();

    const bool eng_orig = !external_stop_epochs || external_stop_epochs->ctx_abort_epoch == nullptr;
    return launch_tx_waveform_checked(std::move(*wf_res), cfg, start_ep, true, false, eng_orig);
}

Result<VsgCalMeasureReport> HostEngine::calibrate_vsg_measure_with_config(
    VsgConfig cfg,
    double sa_measured_dbm,
    std::optional<double> ext_loss_override_db,
    std::optional<double> hw_gain_override_db) {
    if (!std::isfinite(sa_measured_dbm) || (ext_loss_override_db && !std::isfinite(*ext_loss_override_db)) ||
        !std::isfinite(cfg.power_dbm)) {
        return make_error(ErrorCode::InvalidArgument,
                          "Non-finite VSG calibration power reading, target power, or external loss");
    }
    const auto& caps = device_->capabilities();
    const std::size_t phys_ch = cfg.channels.empty() ? 0 : cfg.channels[0];
    if (!std::isfinite(cfg.center_freq_hz) || cfg.center_freq_hz < caps.min_freq_hz ||
        cfg.center_freq_hz > caps.max_freq_hz || phys_ch >= caps.num_tx_channels) {
        return make_error(ErrorCode::HardwareCapabilityExceeded,
                          "VSG frequency or channel outside " + caps.model_name + " range");
    }
    auto resolved = resolve_vsg_cal_gain_and_target(*device_, cfg, hw_gain_override_db);
    if (!resolved) return std::unexpected(resolved.error());

    const double ext_loss_db = effective_cal_vsg_loss_db_for(cfg, ext_loss_override_db);
    const double port_actual_dbm = sa_measured_dbm + ext_loss_db;
    const double offset_db = resolved->target_power_dbm - port_actual_dbm;
    const CalibrationPoint pt{.type = CalEntryType::TxPower,
                              .channel = phys_ch,
                              .freq_hz = cfg.center_freq_hz,
                              .gain_db = resolved->gain_db,
                              .reference_value = resolved->target_power_dbm,
                              .measured_value = port_actual_dbm};
    auto rec_st = record_calibration_point_with_status(pt);
    if (!rec_st) return std::unexpected(rec_st.error());

    return VsgCalMeasureReport{phys_ch, cfg.center_freq_hz, resolved->gain_db,
                               resolved->target_power_dbm, ext_loss_db, sa_measured_dbm,
                               port_actual_dbm, offset_db, rec_st->gain_saturated,
                               rec_st->max_linear_gain_db};
}

Result<VsgCalMeasureReport> HostEngine::calibrate_vsg_measure(
    double sa_measured_dbm,
    std::optional<double> ext_loss_override_db,
    std::optional<double> hw_gain_override_db) {
    const auto ov = ext_loss_override_db ? ext_loss_override_db : cal_vsg_loss_override();
    return calibrate_vsg_measure_with_config(vsg_config(), sa_measured_dbm, ov,
                                             hw_gain_override_db);
}

} // namespace astrolabe
