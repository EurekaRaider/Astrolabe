#include "bt_internal.hpp"

#include <astrolabe/dsp/fir_filter.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <numbers>
#include <optional>
#include <span>
#include <vector>

namespace astrolabe::standards::bt_detail {

namespace {

[[nodiscard]] std::vector<double> compute_instantaneous_freq_hz(std::span<const ComplexF> iq,
                                                                double fs_hz) {
    if (iq.size() < 2) return {};
    std::vector<double> f_inst_hz(iq.size() - 1);
    const double freq_scale_hz = fs_hz / (2.0 * std::numbers::pi);
    for (std::size_t n = 1; n < iq.size(); ++n) {
        const ComplexF prod = iq[n] * std::conj(iq[n - 1]);
        f_inst_hz[n - 1] = freq_scale_hz * std::atan2(static_cast<double>(prod.imag()),
                                                      static_cast<double>(prod.real()));
    }
    return f_inst_hz;
}

[[nodiscard]] double estimate_coarse_cfo_nth_hz(std::span<const double> f_inst_hz) {
    if (f_inst_hz.empty()) return 0.0;
    std::vector<double> scratch(f_inst_hz.begin(), f_inst_hz.end());
    const std::size_t idx05 = scratch.size() / 20;
    const std::size_t idx95 = (scratch.size() * 19) / 20;
    std::nth_element(scratch.begin(), scratch.begin() + static_cast<std::ptrdiff_t>(idx05),
                     scratch.end());
    const double f_p05 = scratch[idx05];
    const std::size_t right_lo = std::min(idx05 + 1, idx95);
    std::nth_element(scratch.begin() + static_cast<std::ptrdiff_t>(right_lo),
                     scratch.begin() + static_cast<std::ptrdiff_t>(idx95),
                     scratch.end());
    const double f_p95 = scratch[idx95];
    return 0.5 * (f_p05 + f_p95);
}

[[nodiscard]] std::size_t select_best_eye_phase(std::span<const double> f_inst_hz,
                                                std::size_t sps,
                                                double coarse_cfo_hz) noexcept {
    std::size_t best_phase = 0;
    double best_eye = -1.0;
    for (std::size_t ph = 0; ph < sps; ++ph) {
        double eye = 0.0;
        std::size_t cnt = 0;
        for (std::size_t i = ph; i < f_inst_hz.size(); i += sps) {
            eye += std::abs(f_inst_hz[i] - coarse_cfo_hz);
            ++cnt;
        }
        if (cnt > 0 && eye / static_cast<double>(cnt) > best_eye) {
            best_eye = eye / static_cast<double>(cnt);
            best_phase = ph;
        }
    }
    return best_phase;
}

struct PreambleRef {
    std::vector<double> sync_ref;
    std::size_t preamble_syms{8};
};

[[nodiscard]] PreambleRef build_mode_preamble_ref(BtMode mode) {
    PreambleRef pr;
    std::vector<std::uint8_t> ref_bits;
    if (mode == BtMode::Br) {
        pr.preamble_syms = 4;
        append_bits_lsb(ref_bits, 0xAu, 4);
        append_bits_lsb(ref_bits, 0x9E8B33C9A55A6B2DuLL, 64);
    } else if (mode == BtMode::Ble1M || mode == BtMode::Ble2M) {
        pr.preamble_syms = (mode == BtMode::Ble2M) ? 16 : 8;
        append_bits_lsb(ref_bits, 0x55u, 8);
        if (mode == BtMode::Ble2M) append_bits_lsb(ref_bits, 0x55u, 8);
        append_bits_lsb(ref_bits, 0x71764129u, 32);
    } else {
        pr.preamble_syms = 80;
        static constexpr std::array<std::uint8_t, 8> kPre8 = {0, 0, 1, 1, 1, 1, 0, 0};
        for (int rep = 0; rep < 10; ++rep) {
            ref_bits.insert(ref_bits.end(), kPre8.begin(), kPre8.end());
        }
    }
    pr.sync_ref.reserve(ref_bits.size());
    for (std::uint8_t b : ref_bits) pr.sync_ref.push_back(b ? 1.0 : -1.0);
    return pr;
}

[[nodiscard]] double estimate_gfsk_icft_hz(BtMode mode,
                                           std::span<const double> sym_freq_hz,
                                           std::span<const std::uint8_t> bits,
                                           double coarse_cfo_hz) {
    const auto pr = build_mode_preamble_ref(mode);
    const std::size_t n_syms = sym_freq_hz.size();
    if (n_syms >= pr.sync_ref.size()) {
        const std::size_t max_off = std::min<std::size_t>(16, n_syms - pr.sync_ref.size());
        std::size_t best_off = 0;
        double best_corr = -1.0;
        for (std::size_t off = 0; off <= max_off; ++off) {
            double dot = 0.0, e_rx = 0.0;
            for (std::size_t k = 0; k < pr.sync_ref.size(); ++k) {
                const double x = sym_freq_hz[off + k] - coarse_cfo_hz;
                dot += x * pr.sync_ref[k];
                e_rx += x * x;
            }
            const double norm_c =
                dot / std::sqrt(std::max(1e-18, e_rx * static_cast<double>(pr.sync_ref.size())));
            if (norm_c > best_corr) {
                best_corr = norm_c;
                best_off = off;
            }
        }
        if (best_corr >= 0.65 && best_off + pr.preamble_syms <= n_syms) {
            double sum_f = 0.0;
            for (std::size_t k = 0; k < pr.preamble_syms; ++k) sum_f += sym_freq_hz[best_off + k];
            return sum_f / static_cast<double>(pr.preamble_syms);
        }
    }

    // Graceful fallback for unframed raw test bursts (e.g. raw 10101010 GFSK bursts).
    const std::size_t pre_syms = std::min<std::size_t>(n_syms, pr.preamble_syms);
    if (pre_syms >= 4) {
        std::size_t ones = 0;
        double sum_f = 0.0;
        for (std::size_t k = 0; k < pre_syms; ++k) {
            ones += bits[k];
            sum_f += sym_freq_hz[k];
        }
        if (ones * 2 == pre_syms) return sum_f / static_cast<double>(pre_syms);
    }
    return coarse_cfo_hz;
}

} // namespace

Result<MeasurementResult> analyze_bt_gfsk(BtMode mode,
                                          std::span<const ComplexF> burst_iq,
                                          double fs_hz,
                                          double sym_rate_hz,
                                          std::uint64_t cal_ver,
                                          double avg_power_dbm,
                                          double peak_power_dbm,
                                          const SpectralMetrics& spec) {
    const auto sps = static_cast<std::size_t>(std::round(fs_hz / sym_rate_hz));
    if (sps < 2 || burst_iq.size() < sps * 12) {
        return make_error(ErrorCode::InvalidArgument, "Bluetooth GFSK burst too short");
    }

    const double lpf_cutoff = std::min(0.45, (1.15 * sym_rate_hz) / fs_hz);
    const auto lpf = dsp::build_lowpass_fir(lpf_cutoff, std::max<std::size_t>(21, sps * 3 + 1));
    const auto filt = dsp::convolve_same_real_fir(burst_iq, lpf);
    const auto f_inst_hz = compute_instantaneous_freq_hz(filt, fs_hz);
    if (f_inst_hz.size() < sps * 8) {
        return make_error(ErrorCode::InvalidArgument, "Bluetooth GFSK burst too short");
    }

    const double coarse_cfo_hz = estimate_coarse_cfo_nth_hz(f_inst_hz);
    const std::size_t best_phase = select_best_eye_phase(f_inst_hz, sps, coarse_cfo_hz);
    const std::size_t n_syms = (f_inst_hz.size() - best_phase) / sps;
    std::vector<double> sym_freq_hz(n_syms);
    std::vector<std::uint8_t> bits(n_syms);
    for (std::size_t k = 0; k < n_syms; ++k) {
        const double fk_hz = f_inst_hz[best_phase + k * sps];
        sym_freq_hz[k] = fk_hz;
        bits[k] = (fk_hz >= coarse_cfo_hz) ? 1u : 0u;
    }

    const double icft_hz = estimate_gfsk_icft_hz(mode, sym_freq_hz, bits, coarse_cfo_hz);
    const auto dev = compute_gfsk_deviation_metrics(mode, sym_freq_hz, bits, icft_hz);
    const auto drift =
        compute_gfsk_drift_metrics(mode, sym_freq_hz, bits, sps, sym_rate_hz, dev.delta_f1_avg_hz);

    int decoded_coding_scheme = 0;
    if (mode == BtMode::BleCodedS2 || mode == BtMode::BleCodedS8) {
        if (auto ci = decode_ble_coded_ci(sym_freq_hz, icft_hz)) decoded_coding_scheme = *ci;
    }
    return build_bt_gfsk_result(mode, cal_ver, avg_power_dbm, peak_power_dbm, spec, icft_hz, dev,
                                drift, decoded_coding_scheme);
}

} // namespace astrolabe::standards::bt_detail
