#include <astrolabe/dsp/simd_ops.hpp>
#include <astrolabe/standards/3gpp/ofdm_grid.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <complex>
#include <cstddef>
#include <numbers>
#include <span>
#include <vector>

namespace astrolabe::standards::threegpp {

namespace {

// Map logical subcarrier index sc in [0, total_sc) to signed baseband bin k in [-n_fft/2, n_fft/2).
[[nodiscard]] int logical_sc_to_signed_bin(std::size_t sc,
                                           std::size_t total_sc,
                                           bool null_dc_subcarrier) noexcept {
    const int half = static_cast<int>(total_sc / 2);
    const int centered = static_cast<int>(sc) - half;
    if (null_dc_subcarrier && centered >= 0) {
        return centered + 1;
    }
    return centered;
}

[[nodiscard]] std::size_t signed_bin_to_fft_index(int k, std::size_t n_fft) noexcept {
    const int n_i = static_cast<int>(n_fft);
    if (k >= 0 && k < n_i) return static_cast<std::size_t>(k);
    if (k < 0 && k + n_i >= 0) return static_cast<std::size_t>(k + n_i);
    return static_cast<std::size_t>(((k % n_i) + n_i) % n_i);
}

// True cyclic-postfix WOLA overlap into the first 2 early-CP samples of symbol (l + 1).
// Never modifies symbol l's useful IFFT body or any sample inside Annex F low/center/high windows.
void apply_cyclic_postfix_wola(std::span<ComplexF> out,
                               const SlotGridSpec& spec,
                               const std::array<std::size_t, 14>& cps) noexcept {
    const float postfix_sign = spec.half_subcarrier_shift ? -1.0f : 1.0f;
    std::size_t prev_sym_pos = 0;
    for (std::size_t l = 0; l + 1 < spec.symbols_per_slot; ++l) {
        const std::size_t prev_fft_pos = prev_sym_pos + cps[l];
        const std::size_t next_sym_pos = prev_fft_pos + spec.n_fft;
        if (cps[l + 1] >= 6 && next_sym_pos + 2 <= out.size()) {
            const ComplexF post0 = postfix_sign * out[prev_fft_pos];
            const ComplexF post1 = postfix_sign * out[prev_fft_pos + 1];
            out[next_sym_pos] = 0.75f * post0 + 0.25f * out[next_sym_pos];
            out[next_sym_pos + 1] = 0.25f * post1 + 0.75f * out[next_sym_pos + 1];
        }
        prev_sym_pos = next_sym_pos;
    }
}

void extract_phase_compensated_subcarriers(const SlotGridSpec& spec,
                                           std::span<const ComplexF> freq_bins,
                                           int delta_from_ideal,
                                           float inv_sqrt_n,
                                           std::span<ComplexF> row) noexcept {
    const std::size_t total_sc = spec.total_sc();
    if (delta_from_ideal == 0) {
        for (std::size_t sc = 0; sc < total_sc; ++sc) {
            const int k = logical_sc_to_signed_bin(sc, total_sc, spec.null_dc_subcarrier);
            row[sc] = freq_bins[signed_bin_to_fft_index(k, spec.n_fft)] * inv_sqrt_n;
        }
        return;
    }

    const double phase_per_bin_rad =
        -2.0 * std::numbers::pi * static_cast<double>(delta_from_ideal) /
        static_cast<double>(spec.n_fft);
    const std::complex<double> step_phasor(std::cos(phase_per_bin_rad),
                                           std::sin(phase_per_bin_rad));
    const std::size_t dc_jump_sc = total_sc / 2;
    std::complex<double> phasor{1.0, 0.0};

    for (std::size_t sc = 0; sc < total_sc; ++sc) {
        const int k = logical_sc_to_signed_bin(sc, total_sc, spec.null_dc_subcarrier);
        if ((sc & 255u) == 0u || (spec.null_dc_subcarrier && sc == dc_jump_sc)) {
            const double ang_rad = phase_per_bin_rad * static_cast<double>(k);
            phasor = {std::cos(ang_rad), std::sin(ang_rad)};
        }
        const ComplexF phase_comp(static_cast<float>(phasor.real()),
                                  static_cast<float>(phasor.imag()));
        row[sc] = (freq_bins[signed_bin_to_fft_index(k, spec.n_fft)] * inv_sqrt_n) * phase_comp;
        phasor *= step_phasor;
    }
}

void prepare_demod_symbol_input(const SlotGridSpec& spec,
                                std::span<const ComplexF> raw_sym,
                                int delta_from_ideal,
                                float inv_sqrt_n,
                                bool accum_dc,
                                std::vector<ComplexF>& sym_work,
                                ComplexF& dc_acc,
                                std::span<const ComplexF>& fft_in_out) noexcept {
    if (!spec.half_subcarrier_shift) {
        fft_in_out = raw_sym;
        return;
    }
    ComplexF raw_sum{0.0f, 0.0f};
    for (std::size_t n = 0; n < spec.n_fft; ++n) {
        raw_sum += raw_sym[n];
        sym_work[n] = raw_sym[n];
    }
    if (accum_dc) dc_acc += raw_sum * inv_sqrt_n;
    // Per 3GPP TS 36.211 §5.6, TX +0.5*scs phase is anchored at (t - N_CP,l * T_s), so sample m
    // starting at (N_CP,l + delta_from_ideal) carries phase +pi * (delta_from_ideal + m) / N_fft.
    const double step_rad = -std::numbers::pi / static_cast<double>(spec.n_fft);
    const double init_rad = step_rad * static_cast<double>(delta_from_ideal);
    dsp::frequency_shift_inplace(sym_work, step_rad, init_rad);
    fft_in_out = sym_work;
}

} // namespace

bool is_valid_slot_grid_spec(const SlotGridSpec& spec) noexcept {
    if (spec.symbols_per_slot == 0 || spec.symbols_per_slot > 14 || spec.n_fft < 128 ||
        spec.n_fft > 65536 || spec.total_rb == 0 || spec.total_rb > (spec.n_fft - 1) / 12 ||
        !std::isfinite(spec.scs_hz) || !(spec.scs_hz > 0.0)) {
        return false;
    }
    const std::size_t safe_mu = std::min<std::size_t>(spec.mu, 6);
    return ((144 * spec.n_fft) % 2048 == 0) &&
           (((std::size_t{16} << safe_mu) * spec.n_fft) % 2048 == 0);
}

std::array<std::size_t, 14> compute_normal_cp_lengths(const SlotGridSpec& spec,
                                                      std::size_t slot_in_subframe) noexcept {
    // Base normal CP is 144/2048 * N_fft; every 0.5 ms boundary adds 16 * 2^mu * (N_fft / 2048).
    const std::size_t safe_mu = std::min<std::size_t>(spec.mu, 6);
    const std::size_t base_cp = (144 * spec.n_fft) / 2048;
    const std::size_t extra_05ms = ((std::size_t{16} << safe_mu) * spec.n_fft) / 2048;
    std::array<std::size_t, 14> cps{};
    cps.fill(base_cp);
    if (safe_mu == 0) {
        cps[0] += extra_05ms;
        cps[7] += extra_05ms;
    } else {
        const std::size_t slots_per_half_ms = std::size_t{1} << (safe_mu - 1);
        if ((slot_in_subframe % slots_per_half_ms) == 0) {
            cps[0] += extra_05ms;
        }
    }
    return cps;
}

std::size_t slot_total_samples(const SlotGridSpec& spec, std::size_t slot_in_subframe) noexcept {
    const auto cps = compute_normal_cp_lengths(spec, slot_in_subframe);
    std::size_t total_samples = 0;
    for (std::size_t l = 0; l < spec.symbols_per_slot && l < cps.size(); ++l) {
        total_samples += cps[l] + spec.n_fft;
    }
    return total_samples;
}

std::size_t annex_f_evm_window_samples(const SlotGridSpec& spec, bool is_lte) noexcept {
    const std::size_t base_cp = (144 * spec.n_fft) / 2048;
    const std::size_t max_w = std::max<std::size_t>(2, base_cp - 2);
    if (is_lte) {
        // 3GPP TS 36.101 Table F.5.3-1 normal-CP EVM window lengths W (in T_s = 1/30.72M s units).
        const std::size_t w_ts = (spec.total_rb <= 6)
                                     ? 80u
                                     : ((spec.total_rb <= 15)
                                            ? 96u
                                            : ((spec.total_rb <= 25)
                                                   ? 128u
                                                   : ((spec.total_rb <= 50) ? 132u : 136u)));
        return std::clamp<std::size_t>((w_ts * spec.n_fft) / 2048, 2, max_w);
    }
    // 3GPP TS 38.101-1 Tables F.5.3-1..3: W = 50% of N_CP_normal = 72 * N_fft / 2048.
    return std::clamp<std::size_t>((72 * spec.n_fft) / 2048, 2, max_w);
}

Result<std::vector<ComplexF>> modulate_slot_grid(const SlotGridSpec& spec,
                                                 const ResourceGrid& grid,
                                                 std::size_t slot_in_subframe,
                                                 dsp::IFftBackend& fft) {
    if (!is_valid_slot_grid_spec(spec) || grid.num_symbols != spec.symbols_per_slot ||
        grid.num_subcarriers != spec.total_sc()) {
        return make_error(ErrorCode::InvalidArgument, "Invalid 3GPP SlotGridSpec or ResourceGrid");
    }
    const auto cps = compute_normal_cp_lengths(spec, slot_in_subframe);
    const std::size_t n_total = slot_total_samples(spec, slot_in_subframe);
    std::vector<ComplexF> out(n_total, ComplexF{0.0f, 0.0f});
    std::vector<ComplexF> freq_bins(spec.n_fft, ComplexF{0.0f, 0.0f});
    std::vector<ComplexF> td_sym(spec.n_fft, ComplexF{0.0f, 0.0f});
    const float unitary_scale = static_cast<float>(std::sqrt(static_cast<double>(spec.n_fft)));
    const double half_sc_step_rad = std::numbers::pi / static_cast<double>(spec.n_fft);

    std::size_t write_pos = 0;
    for (std::size_t l = 0; l < spec.symbols_per_slot; ++l) {
        std::fill(freq_bins.begin(), freq_bins.end(), ComplexF{0.0f, 0.0f});
        const auto row = grid.symbol_row(l);
        for (std::size_t sc = 0; sc < spec.total_sc(); ++sc) {
            const int k = logical_sc_to_signed_bin(sc, spec.total_sc(), spec.null_dc_subcarrier);
            freq_bins[signed_bin_to_fft_index(k, spec.n_fft)] = row[sc];
        }
        if (auto r = fft.inverse(freq_bins, td_sym); !r) {
            return std::unexpected(r.error());
        }
        const std::size_t cp_len = cps[l];
        for (std::size_t n = 0; n < cp_len; ++n) {
            out[write_pos + n] = td_sym[spec.n_fft - cp_len + n] * unitary_scale;
        }
        for (std::size_t n = 0; n < spec.n_fft; ++n) {
            out[write_pos + cp_len + n] = td_sym[n] * unitary_scale;
        }
        if (spec.half_subcarrier_shift) {
            // Reset +0.5*scs phase at (t - N_CP,l * T_s) per 3GPP TS 36.211 §5.6.
            const double init_rad = -half_sc_step_rad * static_cast<double>(cp_len);
            dsp::frequency_shift_inplace(
                std::span<ComplexF>(out.data() + write_pos, cp_len + spec.n_fft),
                half_sc_step_rad, init_rad);
        }
        write_pos += cp_len + spec.n_fft;
    }

    apply_cyclic_postfix_wola(out, spec, cps);
    return out;
}

Result<ResourceGrid> demodulate_slot_grid(const SlotGridSpec& spec,
                                          std::span<const ComplexF> slot_iq,
                                          std::size_t slot_in_subframe,
                                          int cp_sample_offset,
                                          dsp::IFftBackend& fft,
                                          ComplexF* out_avg_dc_bin,
                                          std::span<const std::uint8_t> active_symbol_mask) {
    if (!is_valid_slot_grid_spec(spec)) {
        return make_error(ErrorCode::InvalidArgument, "Invalid 3GPP SlotGridSpec for slot FFT");
    }
    const std::size_t needed_samples = slot_total_samples(spec, slot_in_subframe);
    if (slot_iq.size() < needed_samples) {
        return make_error(ErrorCode::InvalidArgument, "Insufficient IQ samples for 3GPP slot FFT");
    }

    const auto cps = compute_normal_cp_lengths(spec, slot_in_subframe);
    ResourceGrid grid(spec.symbols_per_slot, spec.total_sc());
    std::vector<ComplexF> freq_bins(spec.n_fft);
    std::vector<ComplexF> sym_work(spec.half_subcarrier_shift ? spec.n_fft : 0);
    const float inv_sqrt_n = static_cast<float>(1.0 / std::sqrt(static_cast<double>(spec.n_fft)));
    ComplexF dc_acc{0.0f, 0.0f};
    std::size_t dc_sym_cnt = 0;

    const std::size_t base_cp = (144 * spec.n_fft) / 2048;
    std::size_t sym_base = 0;
    for (std::size_t l = 0; l < spec.symbols_per_slot; ++l) {
        const std::size_t cp_len = cps[l];
        const int delta_from_ideal =
            std::clamp(cp_sample_offset - static_cast<int>(base_cp / 2),
                       -static_cast<int>(cp_len), 0);
        const auto fft_start = static_cast<std::size_t>(
            static_cast<int>(sym_base + cp_len) + delta_from_ideal);
        const bool use_sym_dc = active_symbol_mask.empty() ||
                                (l < active_symbol_mask.size() && active_symbol_mask[l] != 0u);
        std::span<const ComplexF> fft_in;
        prepare_demod_symbol_input(spec, slot_iq.subspan(fft_start, spec.n_fft), delta_from_ideal,
                                   inv_sqrt_n, use_sym_dc, sym_work, dc_acc, fft_in);
        if (auto r = fft.forward(fft_in, freq_bins); !r) {
            return std::unexpected(r.error());
        }
        if (use_sym_dc) {
            if (!spec.half_subcarrier_shift) dc_acc += freq_bins[0] * inv_sqrt_n;
            ++dc_sym_cnt;
        }
        extract_phase_compensated_subcarriers(spec, freq_bins, delta_from_ideal, inv_sqrt_n,
                                              grid.symbol_row(l));
        sym_base += cp_len + spec.n_fft;
    }
    if (out_avg_dc_bin) {
        *out_avg_dc_bin = dc_acc / static_cast<float>(std::max<std::size_t>(1u, dc_sym_cnt));
    }
    return grid;
}

Result<std::vector<ComplexF>> transform_precode(std::span<const ComplexF> syms,
                                                dsp::IFftBackend& fft) {
    if (syms.empty()) {
        return make_error(ErrorCode::InvalidArgument, "Empty input for transform precoder");
    }
    std::vector<ComplexF> out(syms.size());
    if (auto r = fft.forward(syms, out); !r) {
        return std::unexpected(r.error());
    }
    const float scale = static_cast<float>(1.0 / std::sqrt(static_cast<double>(syms.size())));
    for (auto& s : out) {
        s *= scale;
    }
    return out;
}

Result<void> transform_deprecode_into(std::span<const ComplexF> subcs,
                                      std::vector<ComplexF>& out,
                                      dsp::IFftBackend& fft) {
    if (subcs.empty()) {
        return make_error(ErrorCode::InvalidArgument, "Empty input for inverse transform precoder");
    }
    out.resize(subcs.size());
    if (auto r = fft.inverse(subcs, out); !r) {
        return std::unexpected(r.error());
    }
    const float scale = static_cast<float>(std::sqrt(static_cast<double>(subcs.size())));
    for (auto& s : out) {
        s *= scale;
    }
    return {};
}

Result<std::vector<ComplexF>> transform_deprecode(std::span<const ComplexF> subcs,
                                                  dsp::IFftBackend& fft) {
    std::vector<ComplexF> out;
    if (auto r = transform_deprecode_into(subcs, out, fft); !r) {
        return std::unexpected(r.error());
    }
    return out;
}

} // namespace astrolabe::standards::threegpp
