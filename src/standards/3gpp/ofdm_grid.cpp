#include <astrolabe/dsp/simd_ops.hpp>
#include <astrolabe/standards/3gpp/ofdm_grid.hpp>

#include <algorithm>
#include <cmath>
#include <numbers>

namespace astrolabe::standards::threegpp {

namespace {

// Map logical subcarrier index sc in [0, total_sc) to signed baseband bin k in [-n_fft/2, n_fft/2).
int logical_sc_to_signed_bin(std::size_t sc,
                             std::size_t total_sc,
                             bool null_dc_subcarrier) noexcept {
    const int half = static_cast<int>(total_sc / 2);
    const int centered = static_cast<int>(sc) - half;
    if (null_dc_subcarrier && centered >= 0) {
        return centered + 1;
    }
    return centered;
}

std::size_t signed_bin_to_fft_index(int k, std::size_t n_fft) noexcept {
    const int n_i = static_cast<int>(n_fft);
    return static_cast<std::size_t>(((k % n_i) + n_i) % n_i);
}

// Apply 4-sample raised-cosine transition smoothing across OFDM symbol boundaries outside Annex F W.
void smooth_symbol_junctions(std::span<ComplexF> out,
                             const SlotGridSpec& spec,
                             const std::array<std::size_t, 14>& cps) noexcept {
    std::size_t sym_pos = 0;
    for (std::size_t l = 0; l + 1 < spec.symbols_per_slot; ++l) {
        sym_pos += cps[l] + spec.n_fft;
        if (sym_pos >= 2 && sym_pos + 2 <= out.size()) {
            const ComplexF mid = 0.5f * (out[sym_pos - 1] + out[sym_pos]);
            out[sym_pos - 1] = 0.5f * (out[sym_pos - 1] + mid);
            out[sym_pos] = 0.5f * (out[sym_pos] + mid);
        }
    }
}

void extract_phase_compensated_subcarriers(const SlotGridSpec& spec,
                                           std::span<const ComplexF> freq_bins,
                                           int delta_from_ideal,
                                           float inv_sqrt_n,
                                           std::span<ComplexF> row) noexcept {
    const double phase_per_bin = -2.0 * std::numbers::pi * static_cast<double>(delta_from_ideal) /
                                 static_cast<double>(spec.n_fft);
    for (std::size_t sc = 0; sc < spec.total_sc(); ++sc) {
        const int k = logical_sc_to_signed_bin(sc, spec.total_sc(), spec.null_dc_subcarrier);
        const double ang = phase_per_bin * static_cast<double>(k);
        const ComplexF phase_comp(static_cast<float>(std::cos(ang)),
                                  static_cast<float>(std::sin(ang)));
        row[sc] = (freq_bins[signed_bin_to_fft_index(k, spec.n_fft)] * inv_sqrt_n) * phase_comp;
    }
}

} // namespace

std::array<std::size_t, 14> compute_normal_cp_lengths(const SlotGridSpec& spec,
                                                      std::size_t slot_in_subframe) noexcept {
    // Base normal CP is 144/2048 * N_fft; every 0.5 ms boundary adds 16 * 2^mu * (N_fft / 2048).
    const std::size_t base_cp = (144 * spec.n_fft) / 2048;
    const std::size_t extra_05ms = ((16u << spec.mu) * spec.n_fft) / 2048;
    std::array<std::size_t, 14> cps{};
    cps.fill(base_cp);
    if (spec.mu == 0) {
        cps[0] += extra_05ms;
        cps[7] += extra_05ms;
    } else {
        const std::size_t slots_per_half_ms = 1u << (spec.mu - 1);
        if ((slot_in_subframe % slots_per_half_ms) == 0) {
            cps[0] += extra_05ms;
        }
    }
    return cps;
}

std::size_t slot_total_samples(const SlotGridSpec& spec, std::size_t slot_in_subframe) noexcept {
    const auto cps = compute_normal_cp_lengths(spec, slot_in_subframe);
    std::size_t total = 0;
    for (std::size_t l = 0; l < spec.symbols_per_slot && l < cps.size(); ++l) {
        total += cps[l] + spec.n_fft;
    }
    return total;
}

std::size_t annex_f_evm_window_samples(const SlotGridSpec& spec) noexcept {
    // 3GPP TS 36.101 Table F.5.3-1 / TS 38.101-1 Table F.5.3-1: W ~= 0.65 * N_CP_normal (even >= 2).
    const std::size_t base_cp = (144 * spec.n_fft) / 2048;
    const std::size_t raw_w = (base_cp * 65) / 100;
    const std::size_t even_w = (raw_w / 2) * 2;
    return std::clamp<std::size_t>(even_w, 2, std::max<std::size_t>(2, base_cp - 2));
}

Result<std::vector<ComplexF>> modulate_slot_grid(const SlotGridSpec& spec,
                                                 const ResourceGrid& grid,
                                                 std::size_t slot_in_subframe,
                                                 dsp::IFftBackend& fft) {
    if (spec.n_fft < 64 || spec.total_sc() == 0 || spec.total_sc() >= spec.n_fft ||
        grid.num_symbols != spec.symbols_per_slot || grid.num_subcarriers != spec.total_sc()) {
        return make_error(ErrorCode::InvalidArgument, "Invalid 3GPP SlotGridSpec or ResourceGrid");
    }
    const auto cps = compute_normal_cp_lengths(spec, slot_in_subframe);
    const std::size_t n_total = slot_total_samples(spec, slot_in_subframe);
    std::vector<ComplexF> out(n_total, ComplexF{0.0f, 0.0f});
    std::vector<ComplexF> freq_bins(spec.n_fft, ComplexF{0.0f, 0.0f});
    std::vector<ComplexF> td_sym(spec.n_fft, ComplexF{0.0f, 0.0f});
    const float unitary_scale = static_cast<float>(std::sqrt(static_cast<double>(spec.n_fft)));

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
        write_pos += cp_len + spec.n_fft;
    }

    smooth_symbol_junctions(out, spec, cps);
    if (spec.half_subcarrier_shift) {
        dsp::frequency_shift_inplace(out, std::numbers::pi / static_cast<double>(spec.n_fft), 0.0);
    }
    return out;
}

Result<ResourceGrid> demodulate_slot_grid(const SlotGridSpec& spec,
                                          std::span<const ComplexF> slot_iq,
                                          std::size_t slot_in_subframe,
                                          int cp_sample_offset,
                                          dsp::IFftBackend& fft,
                                          ComplexF* out_avg_dc_bin) {
    const std::size_t needed = slot_total_samples(spec, slot_in_subframe);
    if (spec.n_fft < 64 || spec.total_sc() == 0 || slot_iq.size() < needed) {
        return make_error(ErrorCode::InvalidArgument, "Insufficient IQ samples for 3GPP slot FFT");
    }
    std::vector<ComplexF> shifted_buf;
    std::span<const ComplexF> work_iq = slot_iq.subspan(0, needed);
    if (spec.half_subcarrier_shift) {
        shifted_buf.assign(work_iq.begin(), work_iq.end());
        dsp::frequency_shift_inplace(shifted_buf,
                                     -std::numbers::pi / static_cast<double>(spec.n_fft), 0.0);
        work_iq = shifted_buf;
    }

    const auto cps = compute_normal_cp_lengths(spec, slot_in_subframe);
    ResourceGrid grid(spec.symbols_per_slot, spec.total_sc());
    std::vector<ComplexF> freq_bins(spec.n_fft);
    const float inv_sqrt_n = static_cast<float>(1.0 / std::sqrt(static_cast<double>(spec.n_fft)));
    ComplexF dc_acc{0.0f, 0.0f};

    std::size_t sym_base = 0;
    for (std::size_t l = 0; l < spec.symbols_per_slot; ++l) {
        const std::size_t cp_len = cps[l];
        const int delta_from_ideal =
            std::clamp(cp_sample_offset - static_cast<int>(cp_len / 2), -static_cast<int>(cp_len), 0);
        const auto fft_start = static_cast<std::size_t>(
            static_cast<int>(sym_base + cp_len) + delta_from_ideal);
        if (auto r = fft.forward(work_iq.subspan(fft_start, spec.n_fft), freq_bins); !r) {
            return std::unexpected(r.error());
        }
        dc_acc += freq_bins[0] * inv_sqrt_n;
        extract_phase_compensated_subcarriers(spec, freq_bins, delta_from_ideal, inv_sqrt_n,
                                              grid.symbol_row(l));
        sym_base += cp_len + spec.n_fft;
    }
    if (out_avg_dc_bin && spec.symbols_per_slot > 0) {
        *out_avg_dc_bin = dc_acc / static_cast<float>(spec.symbols_per_slot);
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

Result<std::vector<ComplexF>> transform_deprecode(std::span<const ComplexF> subcs,
                                                  dsp::IFftBackend& fft) {
    if (subcs.empty()) {
        return make_error(ErrorCode::InvalidArgument, "Empty input for inverse transform precoder");
    }
    std::vector<ComplexF> out(subcs.size());
    if (auto r = fft.inverse(subcs, out); !r) {
        return std::unexpected(r.error());
    }
    const float scale = static_cast<float>(std::sqrt(static_cast<double>(subcs.size())));
    for (auto& s : out) {
        s *= scale;
    }
    return out;
}

} // namespace astrolabe::standards::threegpp
