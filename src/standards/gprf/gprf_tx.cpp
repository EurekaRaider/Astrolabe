#include "gprf_internal.hpp"

#include <astrolabe/dsp/simd_ops.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <complex>
#include <cstddef>
#include <memory>
#include <numbers>
#include <span>
#include <string>
#include <string_view>

namespace astrolabe::standards::gprf_detail {

namespace {

struct GprfTxParams {
    double fs_hz{10.0e6};
    double tone_offset_hz{0.0};
    double tone2_offset_hz{1.0e6};
    double spacing_hz{1.0e6};
    double duration_s{0.001};
    std::size_t num_tones{1};
    bool dual_tone{false};
};

enum class GprfGenKind : std::uint8_t { Single, Dual, Multi };

struct GprfGenModeAlias {
    std::string_view name;
    GprfGenKind kind;
};

constexpr std::array<GprfGenModeAlias, 16> kGenModeAliases{{
    {"", GprfGenKind::Single},
    {"CW", GprfGenKind::Single},
    {"SINGLE", GprfGenKind::Single},
    {"SINGLE_TONE", GprfGenKind::Single},
    {"SINGLETONE", GprfGenKind::Single},
    {"TONE", GprfGenKind::Single},
    {"CONT", GprfGenKind::Single},
    {"CONTINUOUS", GprfGenKind::Single},
    {"DUAL", GprfGenKind::Dual},
    {"TWO_TONE", GprfGenKind::Dual},
    {"TWOTONE", GprfGenKind::Dual},
    {"DUAL_TONE", GprfGenKind::Dual},
    {"DUALTONE", GprfGenKind::Dual},
    {"MULTI", GprfGenKind::Multi},
    {"MULTI_TONE", GprfGenKind::Multi},
    {"MULTITONE", GprfGenKind::Multi},
}};

[[nodiscard]] Result<void> validate_gprf_tx_nyquist(const GprfTxParams& p) {
    if (p.fs_hz <= 0.0 || p.fs_hz > 1.28e9 || p.duration_s <= 0.0 || p.duration_s > 1.0 ||
        (p.fs_hz * p.duration_s) > 33554432.0) {
        return make_error(ErrorCode::InvalidArgument, "Invalid GPRF waveform parameters");
    }
    if (std::abs(p.tone_offset_hz) >= 0.5 * p.fs_hz) {
        return make_error(ErrorCode::InvalidArgument,
                          "GPRF tone offset_hz exceeds Nyquist (+/-fs/2)");
    }
    if (p.num_tones > 2) {
        const double half_span_hz = 0.5 * static_cast<double>(p.num_tones - 1) * p.spacing_hz;
        if (std::abs(p.tone_offset_hz) + half_span_hz >= 0.5 * p.fs_hz) {
            return make_error(ErrorCode::InvalidArgument,
                              "GPRF multi-tone span exceeds Nyquist (+/-fs/2)");
        }
    } else if (p.dual_tone || p.num_tones == 2) {
        if (!std::isfinite(p.tone2_offset_hz) || std::abs(p.tone2_offset_hz) >= 0.5 * p.fs_hz) {
            return make_error(ErrorCode::InvalidArgument,
                              "GPRF second tone offset2_hz exceeds Nyquist (+/-fs/2)");
        }
    }
    return {};
}

[[nodiscard]] Result<void> apply_tx_mode_and_tones(const ParameterMap& params, GprfTxParams& p) {
    if (auto it = params.find("tones"); it != params.end()) {
        auto r = parse_size(it->second);
        if (!r || *r == 0 || *r > 64) {
            return make_error(ErrorCode::InvalidArgument, "GPRF tones must be in 1..64");
        }
        p.num_tones = *r;
        p.dual_tone = (p.num_tones == 2);
    }
    auto it = params.find("mode");
    if (it == params.end()) return {};
    const std::string up = to_upper(trim_view(it->second));
    for (const auto& entry : kGenModeAliases) {
        if (up != entry.name) continue;
        if (entry.kind == GprfGenKind::Single) {
            p.dual_tone = false;
            p.num_tones = 1;
        } else if (entry.kind == GprfGenKind::Dual) {
            p.dual_tone = true;
            p.num_tones = 2;
        } else if (entry.kind == GprfGenKind::Multi) {
            p.dual_tone = false;
            p.num_tones = std::max<std::size_t>(3, p.num_tones);
        }
        return {};
    }
    return make_error(ErrorCode::InvalidArgument, "Unknown GPRF generator mode: '" + up + "'");
}

[[nodiscard]] Result<GprfTxParams> parse_gprf_tx_params(const ParameterMap& params) {
    GprfTxParams p;
    if (auto r = assign_opt_double(params, "srate", p.fs_hz, "Invalid GPRF srate"); !r) {
        return std::unexpected(r.error());
    }
    if (auto r = assign_opt_double(params, "offset_hz", p.tone_offset_hz,
                                   "Invalid GPRF offset_hz");
        !r) {
        return std::unexpected(r.error());
    }
    auto has_off2 =
        assign_opt_double(params, "offset2_hz", p.tone2_offset_hz, "Invalid GPRF offset2_hz");
    if (!has_off2) return std::unexpected(has_off2.error());
    if (*has_off2) {
        p.dual_tone = true;
        p.num_tones = 2;
    }
    if (auto r = assign_opt_double(params, "duration_s", p.duration_s, "Invalid GPRF duration_s");
        !r) {
        return std::unexpected(r.error());
    }
    if (auto r = assign_opt_double(params, "spacing_hz", p.spacing_hz, "Invalid GPRF spacing_hz");
        !r) {
        return std::unexpected(r.error());
    } else if (*r && p.spacing_hz <= 0.0) {
        return make_error(ErrorCode::InvalidArgument, "GPRF spacing_hz must be positive");
    }
    if (auto r = apply_tx_mode_and_tones(params, p); !r) return std::unexpected(r.error());
    if ((p.dual_tone || p.num_tones == 2) && !*has_off2) {
        p.tone2_offset_hz = p.tone_offset_hz + p.spacing_hz;
    }
    if (auto v = validate_gprf_tx_nyquist(p); !v) return std::unexpected(v.error());
    return p;
}

void accumulate_tone_phasor(std::span<ComplexF> out,
                            double freq_hz,
                            double fs_hz,
                            double init_phase_rad) noexcept {
    const double omega_rad = 2.0 * std::numbers::pi * freq_hz / fs_hz;
    const std::complex<double> step(std::cos(omega_rad), std::sin(omega_rad));
    std::complex<double> phasor{std::cos(init_phase_rad), std::sin(init_phase_rad)};
    for (std::size_t i = 0; i < out.size(); ++i) {
        if ((i & 255u) == 0u) {
            const double ph_rad = init_phase_rad + omega_rad * static_cast<double>(i);
            phasor = {std::cos(ph_rad), std::sin(ph_rad)};
        }
        out[i] += ComplexF(static_cast<float>(phasor.real()), static_cast<float>(phasor.imag()));
        phasor *= step;
    }
}

void normalize_gprf_unit_rms(IdealBasebandWaveform& wf) noexcept {
    const auto st = dsp::compute_power_stats_mw(wf.samples);
    if (st.mean_mw > 1e-12) {
        const auto inv_rms = static_cast<float>(1.0 / std::sqrt(st.mean_mw));
        for (auto& s : wf.samples) s *= inv_rms;
        wf.papr_db = 10.0 * std::log10(std::max(1.0, st.peak_mw / st.mean_mw));
    }
}

class GprfWaveformGenerator final : public IWaveformGenerator {
public:
    Result<IdealBasebandWaveform> generate(const ParameterMap& params) override {
        auto p = parse_gprf_tx_params(params);
        if (!p) return std::unexpected(p.error());
        const auto n =
            static_cast<std::size_t>(std::max<double>(64.0, std::round(p->fs_hz * p->duration_s)));

        IdealBasebandWaveform wf;
        wf.standard_name = "GPRF";
        wf.sample_rate_hz = p->fs_hz;
        wf.num_channels = 1;
        wf.packet_samples = n;
        const double min_rbw_hz = std::max(1.0, p->fs_hz / static_cast<double>(n));
        if (p->num_tones <= 1 && !p->dual_tone) {
            wf.description = "CW single-tone waveform";
            wf.occupied_bw_hz = std::max(min_rbw_hz, 2.0 * std::abs(p->tone_offset_hz));
            wf.samples.assign(n, ComplexF{1.0f, 0.0f});
            dsp::frequency_shift_inplace(wf.samples,
                                         2.0 * std::numbers::pi * p->tone_offset_hz / p->fs_hz);
            return wf;
        }
        wf.samples.assign(n, ComplexF{0.0f, 0.0f});
        if (p->num_tones <= 2) {
            wf.description = "CW dual-tone waveform";
            const double max_off_hz =
                std::max(std::abs(p->tone_offset_hz), std::abs(p->tone2_offset_hz));
            wf.occupied_bw_hz = std::max(min_rbw_hz, 2.0 * max_off_hz);
            accumulate_tone_phasor(wf.samples, p->tone_offset_hz, p->fs_hz, 0.0);
            accumulate_tone_phasor(wf.samples, p->tone2_offset_hz, p->fs_hz, 0.0);
        } else {
            wf.description = "CW multi-tone (" + std::to_string(p->num_tones) + ") waveform";
            const double half_span_hz =
                std::abs(p->tone_offset_hz) +
                0.5 * static_cast<double>(p->num_tones - 1) * p->spacing_hz;
            wf.occupied_bw_hz = std::max(min_rbw_hz, 2.0 * half_span_hz);
            const double center_idx = 0.5 * static_cast<double>(p->num_tones - 1);
            for (std::size_t t = 0; t < p->num_tones; ++t) {
                const double f_hz =
                    p->tone_offset_hz + (static_cast<double>(t) - center_idx) * p->spacing_hz;
                const double phi0_rad = (std::numbers::pi * static_cast<double>(t * t)) /
                                        static_cast<double>(p->num_tones);
                accumulate_tone_phasor(wf.samples, f_hz, p->fs_hz, phi0_rad);
            }
        }
        normalize_gprf_unit_rms(wf);
        return wf;
    }
};

} // namespace

std::unique_ptr<IWaveformGenerator> create_gprf_waveform_generator() {
    return std::make_unique<GprfWaveformGenerator>();
}

} // namespace astrolabe::standards::gprf_detail
