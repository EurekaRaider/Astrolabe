#include "annex_f_evm_dc.hpp"

#include <algorithm>
#include <cmath>
#include <complex>
#include <cstddef>
#include <numbers>
#include <span>
#include <vector>

namespace astrolabe::standards::threegpp::annex_f_detail {

namespace {

[[nodiscard]] ComplexF predict_non_dc_channel(std::span<const ComplexF> h_sym,
                                              std::size_t rel_dc) noexcept {
    const std::size_t n = h_sym.size();
    if (n <= 1) return h_sym.empty() ? ComplexF{1.0f, 0.0f} : h_sym[0];
    // Use distance-2 neighbors when available so comb-2 linear interpolation across DC is bypassed.
    const std::size_t step = (n >= 5 && rel_dc >= 2 && rel_dc + 2 < n) ? 2 : 1;
    std::complex<double> slope_acc{0.0, 0.0};
    for (std::size_t k = 0; k + 1 < n; ++k) {
        if (k == rel_dc || k + 1 == rel_dc) continue;
        const std::complex<double> hk(h_sym[k].real(), h_sym[k].imag());
        const std::complex<double> hk1(h_sym[k + 1].real(), h_sym[k + 1].imag());
        slope_acc += hk1 * std::conj(hk);
    }
    const double alpha_rad =
        (std::norm(slope_acc) > 1e-30) ? std::atan2(slope_acc.imag(), slope_acc.real()) : 0.0;
    const double step_ang_rad = alpha_rad * static_cast<double>(step);
    const ComplexF rot_pos(static_cast<float>(std::cos(step_ang_rad)),
                           static_cast<float>(std::sin(step_ang_rad)));
    const ComplexF rot_neg = std::conj(rot_pos);
    if (rel_dc >= step && rel_dc + step < n) {
        return 0.5f * (h_sym[rel_dc - step] * rot_pos + h_sym[rel_dc + step] * rot_neg);
    }
    if (rel_dc + step < n) return h_sym[rel_dc + step] * rot_neg;
    return h_sym[rel_dc - step] * rot_pos;
}

[[nodiscard]] ComplexF half_sc_zero_hz_leakage(const SlotGridSpec& spec,
                                               std::size_t slot_in_subframe,
                                               std::size_t sym_l,
                                               std::size_t alloc_sc_start,
                                               std::span<const ComplexF> h_sym,
                                               std::span<const ComplexF> x_hat_alloc) noexcept {
    const auto cps = compute_normal_cp_lengths(spec, slot_in_subframe);
    const int delta = -static_cast<int>(cps[sym_l] / 2);
    const double inv_n = 1.0 / static_cast<double>(spec.n_fft);
    const int half_sc = static_cast<int>(spec.total_sc() / 2);
    std::complex<double> leak_sum{0.0, 0.0};
    for (std::size_t k_rel = 0; k_rel < x_hat_alloc.size(); ++k_rel) {
        const ComplexF s_hat = h_sym[k_rel] * x_hat_alloc[k_rel];
        if (std::norm(s_hat) <= 1e-24f) continue;
        const double k_shifted =
            static_cast<double>(static_cast<int>(alloc_sc_start + k_rel) - half_sc) + 0.5;
        const double w_rad = 2.0 * std::numbers::pi * k_shifted * inv_n;
        const std::complex<double> num =
            2.0 * std::polar(1.0, w_rad * static_cast<double>(delta));
        const std::complex<double> den = 1.0 - std::polar(1.0, w_rad);
        if (std::norm(den) <= 1e-24) continue;
        leak_sum += std::complex<double>(s_hat.real(), s_hat.imag()) * (num / den) * inv_n;
    }
    return ComplexF(static_cast<float>(leak_sum.real()), static_cast<float>(leak_sum.imag()));
}

} // namespace

void accumulate_pilot_dc_contribution(const SlotGridSpec& spec,
                                      const AnnexFEvmConfig& cfg,
                                      std::span<const std::size_t> pilot_syms,
                                      const std::vector<std::vector<ComplexF>>& pilot_h,
                                      ComplexF& mod_dc_sum) noexcept {
    if (spec.null_dc_subcarrier) return;
    const std::size_t sc_dc = spec.total_sc() / 2;
    const bool dc_in_alloc =
        (sc_dc >= cfg.alloc_sc_start && sc_dc < cfg.alloc_sc_start + cfg.alloc_sc_count);
    if (!spec.half_subcarrier_shift && !dc_in_alloc) return;

    std::vector<ComplexF> x_pilot;
    for (const auto& p : cfg.dmrs_pilots) {
        if (p.symbol_idx >= spec.symbols_per_slot || p.ref_symbols.empty() || p.sc_stride == 0) {
            continue;
        }
        const auto it = std::find(pilot_syms.begin(), pilot_syms.end(), p.symbol_idx);
        if (it == pilot_syms.end()) continue;
        const auto& h_row = pilot_h[static_cast<std::size_t>(it - pilot_syms.begin())];

        if (spec.half_subcarrier_shift) {
            x_pilot.assign(cfg.alloc_sc_count, ComplexF{0.0f, 0.0f});
            for (std::size_t m = 0; m < p.ref_symbols.size(); ++m) {
                const std::size_t rel = p.sc_offset + m * p.sc_stride;
                if (rel >= cfg.alloc_sc_count) break;
                x_pilot[rel] = p.ref_symbols[m];
            }
            mod_dc_sum += half_sc_zero_hz_leakage(spec, cfg.slot_in_subframe, p.symbol_idx,
                                                  cfg.alloc_sc_start, h_row, x_pilot);
            continue;
        }

        const std::size_t rel_dc = sc_dc - cfg.alloc_sc_start;
        if (rel_dc < p.sc_offset || ((rel_dc - p.sc_offset) % p.sc_stride) != 0) continue;
        const std::size_t m_dc = (rel_dc - p.sc_offset) / p.sc_stride;
        if (m_dc >= p.ref_symbols.size()) continue;
        mod_dc_sum += predict_non_dc_channel(h_row, rel_dc) * p.ref_symbols[m_dc];
    }
}

void accumulate_data_dc_contribution(const SlotGridSpec& spec,
                                     const AnnexFEvmConfig& cfg,
                                     std::size_t d_idx,
                                     std::span<const ComplexF> h_sym,
                                     std::span<const ComplexF> ideal_syms,
                                     ComplexF cpe_conj,
                                     dsp::IFftBackend& fft,
                                     ComplexF& mod_dc_sum) {
    if (spec.null_dc_subcarrier || ideal_syms.empty()) return;
    const std::size_t sc_dc = spec.total_sc() / 2;
    const bool dc_in_alloc =
        (sc_dc >= cfg.alloc_sc_start && sc_dc < cfg.alloc_sc_start + cfg.alloc_sc_count);
    if (!spec.half_subcarrier_shift && !dc_in_alloc) return;

    std::vector<ComplexF> x_sc;
    if (cfg.transform_precoding) {
        auto prec = transform_precode(ideal_syms, fft);
        if (!prec) return;
        x_sc = std::move(*prec);
    } else {
        x_sc.assign(ideal_syms.begin(), ideal_syms.end());
    }
    for (auto& v : x_sc) v *= cpe_conj;

    const bool has_mask = (d_idx < cfg.data_sc_masks.size() &&
                           cfg.data_sc_masks[d_idx].size() == cfg.alloc_sc_count);
    if (spec.half_subcarrier_shift) {
        std::vector<ComplexF> full_x(cfg.alloc_sc_count, ComplexF{0.0f, 0.0f});
        std::size_t pos = 0;
        for (std::size_t k = 0; k < cfg.alloc_sc_count && pos < x_sc.size(); ++k) {
            if (has_mask && !cfg.data_sc_masks[d_idx][k]) continue;
            full_x[k] = x_sc[pos++];
        }
        mod_dc_sum += half_sc_zero_hz_leakage(spec, cfg.slot_in_subframe,
                                              cfg.data_symbol_indices[d_idx], cfg.alloc_sc_start,
                                              h_sym, full_x);
        return;
    }

    const std::size_t rel_dc = sc_dc - cfg.alloc_sc_start;
    if (has_mask && !cfg.data_sc_masks[d_idx][rel_dc]) return;
    std::size_t data_pos = rel_dc;
    if (has_mask) {
        data_pos = 0;
        for (std::size_t k = 0; k < rel_dc; ++k) {
            if (cfg.data_sc_masks[d_idx][k]) ++data_pos;
        }
    }
    if (data_pos < x_sc.size()) {
        mod_dc_sum += predict_non_dc_channel(h_sym, rel_dc) * x_sc[data_pos];
    }
}

} // namespace astrolabe::standards::threegpp::annex_f_detail
