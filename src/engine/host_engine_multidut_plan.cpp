#include "host_engine_internal.hpp"

#include <astrolabe/core/string_utils.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace astrolabe::engine_detail {

namespace {

constexpr double kMaxSharedAgcRefSpreadDb = 10.0;
constexpr double kMaxWidebandSamples = 67108864.0;
constexpr double kMaxDdcDecimation = 256.0;

struct ScheduleConstraints {
    bool channels_disjoint{true};
    bool uniform_fs_hz{true};
    bool uniform_gain_mode{true};
    bool single_capture_all{true};
    bool immediate_trigger_all{true};
    bool ref_level_compatible{true};
    bool wide_samples_fit{false};
};

enum class SerializationReason {
    NoneParallelOk,
    HardwareUnsupported,
    SingleStation,
    OverlappingChannels,
    HeterogeneousSampleRate,
    HeterogeneousGainMode,
    RefLevelSpread,
    MultiCaptureCount,
    NonImmediateTrigger,
    WidebandSamplesExceedCap,
    LoSpanExceedsFlatBw,
    CombinedRfSpanExceedsInstBw,
    WideSampleRateExceedsMax,
    DdcDecimationExceedsLimit,
};

[[nodiscard]] StationPlan build_station_plan(const StationBinding& st,
                                             const VsaConfig& base_cfg,
                                             const StandardRegistry& standards) {
    StationPlan plan;
    plan.st = st;
    plan.scfg = st.vsa_override.value_or(base_cfg);
    plan.scfg.center_freq_hz = st.center_freq_hz;
    plan.scfg.channels = st.channels;
    if (!st.fixture_id.empty()) plan.scfg.fixture_id = st.fixture_id;
    plan.merged_params = st.inst_default_params;
    if (auto mod = standards.find_by_prefix(st.standard_prefix)) {
        mod->merge_param_map(plan.merged_params, st.params);
    } else {
        for (const auto& [k, v] : st.params) {
            const std::string ku = to_upper(trim_view(k));
            std::erase_if(plan.merged_params,
                          [&](const auto& kv) { return to_upper(trim_view(kv.first)) == ku; });
            plan.merged_params[k] = v;
        }
    }
    apply_fixture_override_from_params(plan.merged_params, plan.scfg.fixture_id);
    return plan;
}

void accumulate_station_metrics(const StationPlan& plan,
                                std::size_t idx,
                                double& first_fs_hz,
                                double& max_cap_time_s,
                                std::vector<bool>& used_ch,
                                ParallelSchedulePlan& sp,
                                ScheduleConstraints& flags) {
    const double st_fs_hz = std::max(1e3, plan.scfg.sample_rate_hz);
    if (idx == 0) {
        first_fs_hz = st_fs_hz;
        sp.min_ref_level_dbm = plan.scfg.ref_level_dbm;
        sp.max_ref_level_dbm = plan.scfg.ref_level_dbm;
        sp.shared_gain_override_db = plan.scfg.hw_gain_override_db;
    } else {
        if (std::abs(st_fs_hz - first_fs_hz) > 1.0) flags.uniform_fs_hz = false;
        sp.min_ref_level_dbm = std::min(sp.min_ref_level_dbm, plan.scfg.ref_level_dbm);
        sp.max_ref_level_dbm = std::max(sp.max_ref_level_dbm, plan.scfg.ref_level_dbm);
        const bool gain_mismatch =
            plan.scfg.hw_gain_override_db.has_value() != sp.shared_gain_override_db.has_value() ||
            (sp.shared_gain_override_db &&
             std::abs(*plan.scfg.hw_gain_override_db - *sp.shared_gain_override_db) > 1e-3);
        if (gain_mismatch) flags.uniform_gain_mode = false;
    }
    if (plan.scfg.capture_count != 1) flags.single_capture_all = false;
    if (plan.scfg.trigger_source != TriggerSource::Immediate) flags.immediate_trigger_all = false;

    sp.fs_st_hz = std::max(sp.fs_st_hz, st_fs_hz);
    sp.bw_st_hz = std::max(sp.bw_st_hz, std::max(1e3, plan.scfg.bandwidth_hz));
    max_cap_time_s = std::max(max_cap_time_s, plan.scfg.capture_time_s);
    sp.min_freq_hz = std::min(sp.min_freq_hz, plan.st.center_freq_hz);
    sp.max_freq_hz = std::max(sp.max_freq_hz, plan.st.center_freq_hz);
    for (std::size_t ch : plan.st.channels) {
        if (ch >= used_ch.size() || used_ch[ch]) {
            flags.channels_disjoint = false;
        } else {
            used_ch[ch] = true;
            sp.all_channels.push_back(ch);
        }
    }
}

[[nodiscard]] SerializationReason classify_serialization_reason(const ParallelSchedulePlan& sp,
                                                                const ScheduleConstraints& flags,
                                                                const HardwareCapabilities& caps,
                                                                double lo_span_hz) noexcept {
    struct PredEntry {
        bool failed;
        SerializationReason reason;
    };
    const std::array<PredEntry, 13> checks{{
        {!caps.supports_multi_dut, SerializationReason::HardwareUnsupported},
        {sp.plans.size() <= 1, SerializationReason::SingleStation},
        {!flags.channels_disjoint, SerializationReason::OverlappingChannels},
        {!flags.uniform_fs_hz, SerializationReason::HeterogeneousSampleRate},
        {!flags.uniform_gain_mode, SerializationReason::HeterogeneousGainMode},
        {!flags.ref_level_compatible, SerializationReason::RefLevelSpread},
        {!flags.single_capture_all, SerializationReason::MultiCaptureCount},
        {!flags.immediate_trigger_all, SerializationReason::NonImmediateTrigger},
        {!flags.wide_samples_fit, SerializationReason::WidebandSamplesExceedCap},
        {!std::isfinite(lo_span_hz) || (lo_span_hz + sp.bw_st_hz) > caps.usable_flat_bw_hz,
         SerializationReason::LoSpanExceedsFlatBw},
        {(lo_span_hz + sp.bw_st_hz) > caps.max_instantaneous_bw_hz,
         SerializationReason::CombinedRfSpanExceedsInstBw},
        {sp.wide_fs_hz > caps.max_sample_rate_hz, SerializationReason::WideSampleRateExceedsMax},
        {sp.decim_f > kMaxDdcDecimation, SerializationReason::DdcDecimationExceedsLimit},
    }};
    for (const auto& c : checks) {
        if (c.failed) return c.reason;
    }
    return SerializationReason::NoneParallelOk;
}

[[nodiscard]] std::string format_arbitration_note(SerializationReason reason,
                                                  const ParallelSchedulePlan& sp,
                                                  const HardwareCapabilities& caps,
                                                  double lo_span_hz) {
    switch (reason) {
    case SerializationReason::NoneParallelOk:
        return "Parallel Multi-DUT capture (shared LO window OK)";
    case SerializationReason::HardwareUnsupported:
        return "Serialized (hardware does not support Multi-DUT)";
    case SerializationReason::SingleStation:
        return "Single station execution";
    case SerializationReason::OverlappingChannels:
        return "Serialized (overlapping or invalid physical RF channels)";
    case SerializationReason::HeterogeneousSampleRate:
        return "Serialized (stations have heterogeneous sample rates)";
    case SerializationReason::HeterogeneousGainMode:
        return "Serialized (stations have heterogeneous manual VSA:GAIN settings)";
    case SerializationReason::RefLevelSpread:
        return "Serialized (station VSA:REFL spread " +
               fmt_db(sp.max_ref_level_dbm - sp.min_ref_level_dbm) +
               " dB exceeds 10.00 dB shared-AGC limit)";
    case SerializationReason::MultiCaptureCount:
        return "Serialized (parallel capture requires VSA:CAPT:COUN == 1)";
    case SerializationReason::NonImmediateTrigger:
        return "Serialized (parallel capture requires IMMEDIATE trigger)";
    case SerializationReason::WidebandSamplesExceedCap:
        return "Serialized (wideband capture exceeds 64M sample or 1.0 s limit)";
    case SerializationReason::LoSpanExceedsFlatBw:
        return "Serialized (LO span " + fmt_db(lo_span_hz / 1e6) +
               " MHz exceeds shared analog LO window " + fmt_db(caps.usable_flat_bw_hz / 1e6) +
               " MHz)";
    case SerializationReason::CombinedRfSpanExceedsInstBw:
        return "Serialized (combined RF span " + fmt_db((lo_span_hz + sp.bw_st_hz) / 1e6) +
               " MHz exceeds instantaneous BW " + fmt_db(caps.max_instantaneous_bw_hz / 1e6) +
               " MHz)";
    case SerializationReason::WideSampleRateExceedsMax:
        return "Serialized (wideband sample rate " + fmt_db(sp.wide_fs_hz / 1e6) +
               " MS/s exceeds hardware max " + fmt_db(caps.max_sample_rate_hz / 1e6) + " MS/s)";
    case SerializationReason::DdcDecimationExceedsLimit:
        return "Serialized (DDC decimation factor " + fmt_db(sp.decim_f) + " exceeds 256x limit)";
    }
    return "Serialized";
}

void finalize_schedule_geometry(ParallelSchedulePlan& sp,
                                ScheduleConstraints& flags,
                                const HardwareCapabilities& caps,
                                double max_cap_time_s) {
    const double lo_span_hz = sp.max_freq_hz - sp.min_freq_hz;
    if (lo_span_hz <= 1.0) {
        sp.decim_f = 1.0;
        sp.wide_fs_hz = sp.fs_st_hz;
        sp.wide_bw_hz = std::min(caps.max_instantaneous_bw_hz, sp.bw_st_hz);
    } else {
        sp.decim_f = std::max(1.0, std::ceil(((lo_span_hz + sp.fs_st_hz) * 1.25) / sp.fs_st_hz));
        sp.wide_fs_hz = sp.decim_f * sp.fs_st_hz;
        sp.wide_bw_hz = std::min(caps.max_instantaneous_bw_hz,
                                 std::max(lo_span_hz + sp.bw_st_hz, sp.wide_fs_hz * 0.8));
    }
    sp.wide_cap_time_s = std::max(max_cap_time_s, 64.0 / sp.fs_st_hz);
    flags.ref_level_compatible =
        sp.shared_gain_override_db.has_value() ||
        (std::isfinite(sp.min_ref_level_dbm) && std::isfinite(sp.max_ref_level_dbm) &&
         (sp.max_ref_level_dbm - sp.min_ref_level_dbm) <= kMaxSharedAgcRefSpreadDb);
    flags.wide_samples_fit =
        (sp.wide_cap_time_s <= 1.0) && ((sp.wide_fs_hz * sp.wide_cap_time_s) <= kMaxWidebandSamples);

    const SerializationReason reason = classify_serialization_reason(sp, flags, caps, lo_span_hz);
    sp.can_parallel = (reason == SerializationReason::NoneParallelOk);
    sp.arbitration_note = format_arbitration_note(reason, sp, caps, lo_span_hz);
}

} // namespace

ParallelSchedulePlan build_multi_dut_schedule_plan(const std::vector<StationBinding>& list,
                                                   const VsaConfig& base_cfg,
                                                   const HardwareCapabilities& caps,
                                                   const StandardRegistry& standards) {
    ParallelSchedulePlan sp;
    sp.plans.reserve(list.size());
    sp.min_freq_hz = list.front().center_freq_hz;
    sp.max_freq_hz = list.front().center_freq_hz;
    sp.min_ref_level_dbm = base_cfg.ref_level_dbm;
    sp.max_ref_level_dbm = base_cfg.ref_level_dbm;

    ScheduleConstraints flags;
    double first_fs_hz = 0.0;
    double max_cap_time_s = 0.0;
    std::vector<bool> used_ch(caps.num_rx_channels, false);
    for (std::size_t idx = 0; idx < list.size(); ++idx) {
        auto plan = build_station_plan(list[idx], base_cfg, standards);
        accumulate_station_metrics(plan, idx, first_fs_hz, max_cap_time_s, used_ch, sp, flags);
        sp.plans.push_back(std::move(plan));
    }
    finalize_schedule_geometry(sp, flags, caps, max_cap_time_s);
    return sp;
}

} // namespace astrolabe::engine_detail
