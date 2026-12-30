#include "annex_f_evm_dc.hpp"

#include <algorithm>
#include <cmath>
#include <complex>
#include <cstddef>
#include <limits>
#include <numbers>
#include <span>
#include <utility>
#include <vector>

namespace astrolabe::standards::threegpp::annex_f_detail {

namespace {

[[nodiscard]] ComplexF phase_rot_by(double alpha_rad, double d_sc) noexcept {
    const double ang = alpha_rad * d_sc;
    return ComplexF(static_cast<float>(std::cos(ang)), static_cast<float>(std::sin(ang)));
}

void sort_pilot_vectors(std::vector<std::size_t>& pos,
                        std::vector<ComplexF>& h_vals,
                        std::vector<ComplexF>* ref_vals) {
    if (std::is_sorted(pos.begin(), pos.end())) return;
    const std::size_t n = pos.size();
    std::vector<std::size_t> ord(n);
    for (std::size_t i = 0; i < n; ++i) ord[i] = i;
    std::sort(ord.begin(), ord.end(), [&](std::size_t a, std::size_t b) { return pos[a] < pos[b]; });
    std::vector<std::size_t> sp(n);
    std::vector<ComplexF> sh(n), sr(ref_vals ? n : 0);
    for (std::size_t i = 0; i < n; ++i) {
        sp[i] = pos[ord[i]];
        sh[i] = h_vals[ord[i]];
        if (ref_vals) sr[i] = (*ref_vals)[ord[i]];
    }
    pos = std::move(sp);
    h_vals = std::move(sh);
    if (ref_vals) *ref_vals = std::move(sr);
}

[[nodiscard]] ComplexF interpolate_non_dc_pilot_at(std::vector<std::size_t>& pos,
                                                   std::vector<ComplexF>& h_vals,
                                                   std::size_t target_sc) {
    sort_pilot_vectors(pos, h_vals, nullptr);
    const double alpha = estimate_sc_phase_slope(pos, h_vals);
    const auto it = std::lower_bound(pos.begin(), pos.end(), target_sc);
    if (it == pos.begin()) {
        return h_vals.front() *
               phase_rot_by(alpha, static_cast<double>(target_sc) - static_cast<double>(pos.front()));
    }
    if (it == pos.end()) {
        return h_vals.back() *
               phase_rot_by(alpha, static_cast<double>(target_sc) - static_cast<double>(pos.back()));
    }
    const std::size_t i1 = static_cast<std::size_t>(it - pos.begin());
    const std::size_t i0 = i1 - 1;
    const double dl = static_cast<double>(target_sc - pos[i0]);
    const double dr = static_cast<double>(pos[i1] - target_sc);
    const float t = static_cast<float>(dl / std::max(1.0, dl + dr));
    return (h_vals[i0] * phase_rot_by(alpha, +dl)) * (1.0f - t) +
           (h_vals[i1] * phase_rot_by(alpha, -dr)) * t;
}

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
    const std::size_t base_cp = (144 * spec.n_fft) / 2048;
    const int delta = std::clamp(-static_cast<int>(base_cp / 2), -static_cast<int>(cps[sym_l]), 0);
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

double estimate_sc_phase_slope(std::span<const std::size_t> pos,
                               std::span<const ComplexF> h_vals,
                               double* out_h2_sum) noexcept {
    const std::size_t n = h_vals.size();
    double h2_sum = 0.0;
    std::size_t min_dp = std::numeric_limits<std::size_t>::max();
    for (std::size_t i = 0; i + 1 < n; ++i) {
        if (pos[i + 1] > pos[i]) min_dp = std::min(min_dp, pos[i + 1] - pos[i]);
    }
    std::complex<double> acc{0.0, 0.0};
    for (std::size_t i = 0; i < n; ++i) {
        const std::complex<double> hi(h_vals[i].real(), h_vals[i].imag());
        h2_sum += std::norm(hi);
        if (i + 1 < n && (pos[i + 1] - pos[i]) == min_dp) {
            const std::complex<double> hi1(h_vals[i + 1].real(), h_vals[i + 1].imag());
            acc += hi1 * std::conj(hi);
        }
    }
    if (out_h2_sum) *out_h2_sum = h2_sum;
    if (min_dp == 0 || min_dp == std::numeric_limits<std::size_t>::max() ||
        std::norm(acc) <= 1e-30) {
        return 0.0;
    }
    return std::atan2(acc.imag(), acc.real()) / static_cast<double>(min_dp);
}

void interpolate_pilot_row(std::vector<std::size_t>& known_pos,
                           std::vector<ComplexF>& known_ref,
                           std::vector<ComplexF>& known_h,
                           std::size_t alloc_sc_count,
                           std::vector<ComplexF>& h_alloc) {
    h_alloc.assign(alloc_sc_count, ComplexF{1.0f, 0.0f});
    if (known_pos.empty()) return;
    sort_pilot_vectors(known_pos, known_h, &known_ref);
    const double alpha = estimate_sc_phase_slope(known_pos, known_h);
    std::size_t seg = 0;
    const std::size_t last_idx = known_pos.size() - 1;
    for (std::size_t sc = 0; sc < alloc_sc_count; ++sc) {
        if (sc <= known_pos.front()) {
            h_alloc[sc] = known_h.front() *
                          phase_rot_by(alpha, static_cast<double>(sc) - static_cast<double>(known_pos.front()));
        } else if (sc >= known_pos.back()) {
            h_alloc[sc] = known_h.back() *
                          phase_rot_by(alpha, static_cast<double>(sc) - static_cast<double>(known_pos.back()));
        } else {
            while (seg + 1 < last_idx && known_pos[seg + 1] < sc) ++seg;
            const std::size_t p0 = known_pos[seg], p1 = known_pos[seg + 1];
            if (p1 == p0) {
                h_alloc[sc] = known_h[seg];
                continue;
            }
            const double dl = static_cast<double>(sc - p0);
            const double dr = static_cast<double>(p1 - sc);
            const float t = static_cast<float>(dl / static_cast<double>(p1 - p0));
            h_alloc[sc] = (known_h[seg] * phase_rot_by(alpha, +dl)) * (1.0f - t) +
                          (known_h[seg + 1] * phase_rot_by(alpha, -dr)) * t;
        }
    }
}

[[nodiscard]] bool estimate_pilot_symbol_dc_diff(const DmrsSymbolPilot& p,
                                                 const ResourceGrid& raw_grid,
                                                 const AnnexFEvmConfig& cfg,
                                                 std::size_t sc_dc,
                                                 std::size_t rel_dc,
                                                 std::complex<double>& diff_out) {
    if (p.symbol_idx >= raw_grid.num_symbols || !p.valid_pattern()) return false;
    const auto rx_row = raw_grid.symbol_row(p.symbol_idx);
    std::vector<std::size_t> pos;
    std::vector<ComplexF> h_vals;
    ComplexF ref_dc{0.0f, 0.0f};
    bool has_dc = false;
    for (std::size_t m = 0; m < p.ref_symbols.size(); ++m) {
        const std::size_t rel = p.rel_sc_at(m);
        if (rel >= cfg.alloc_sc_count) break;
        const ComplexF ref = p.ref_symbols[m];
        const std::complex<double> fd(ref.real(), ref.imag());
        const double ref_n2 = std::norm(fd);
        if (!(ref_n2 > 1e-12) || !std::isfinite(ref_n2)) continue;
        if (rel == rel_dc) { ref_dc = ref; has_dc = true; continue; }
        const ComplexF y = rx_row[cfg.alloc_sc_start + rel];
        const std::complex<double> hq =
            (std::complex<double>(y.real(), y.imag()) * std::conj(fd)) / ref_n2;
        const double hr = std::isfinite(hq.real()) ? std::clamp(hq.real(), -1e15, 1e15) : 0.0;
        const double hi = std::isfinite(hq.imag()) ? std::clamp(hq.imag(), -1e15, 1e15) : 0.0;
        pos.push_back(rel);
        h_vals.emplace_back(static_cast<float>(hr), static_cast<float>(hi));
    }
    if (!has_dc || pos.empty()) return false;
    const ComplexF h_interp = interpolate_non_dc_pilot_at(pos, h_vals, rel_dc);
    const std::complex<double> pred_dc =
        std::complex<double>(h_interp.real(), h_interp.imag()) *
        std::complex<double>(ref_dc.real(), ref_dc.imag());
    const ComplexF rx_dc = rx_row[sc_dc];
    diff_out = {static_cast<double>(rx_dc.real()) - pred_dc.real(),
                static_cast<double>(rx_dc.imag()) - pred_dc.imag()};
    return std::isfinite(diff_out.real()) && std::isfinite(diff_out.imag());
}

ComplexF estimate_pilot_dc_seed(const SlotGridSpec& spec,
                                const ResourceGrid& raw_grid,
                                const AnnexFEvmConfig& cfg) {
    if (spec.null_dc_subcarrier || spec.half_subcarrier_shift) return {0.0f, 0.0f};
    const std::size_t sc_dc = spec.total_sc() / 2;
    if (sc_dc < cfg.alloc_sc_start || sc_dc >= cfg.alloc_sc_start + cfg.alloc_sc_count) {
        return {0.0f, 0.0f};
    }
    const std::size_t rel_dc = sc_dc - cfg.alloc_sc_start;
    std::complex<double> dc_bin_sum{0.0, 0.0};
    std::size_t hit_cnt = 0;
    for (const auto& p : cfg.dmrs_pilots) {
        std::complex<double> diff{0.0, 0.0};
        if (estimate_pilot_symbol_dc_diff(p, raw_grid, cfg, sc_dc, rel_dc, diff)) {
            dc_bin_sum += diff;
            ++hit_cnt;
        }
    }
    if (hit_cnt == 0) return {0.0f, 0.0f};
    const double inv =
        1.0 / (static_cast<double>(hit_cnt) * std::sqrt(static_cast<double>(spec.n_fft)));
    const double c_re = dc_bin_sum.real() * inv;
    const double c_im = dc_bin_sum.imag() * inv;
    if (!std::isfinite(c_re) || !std::isfinite(c_im)) return {0.0f, 0.0f};
    return ComplexF{static_cast<float>(std::clamp(c_re, -1e15, 1e15)),
                    static_cast<float>(std::clamp(c_im, -1e15, 1e15))};
}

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
        if (p.symbol_idx >= spec.symbols_per_slot || !p.valid_pattern()) {
            continue;
        }
        const auto it = std::find(pilot_syms.begin(), pilot_syms.end(), p.symbol_idx);
        if (it == pilot_syms.end()) continue;
        const auto& h_row = pilot_h[static_cast<std::size_t>(it - pilot_syms.begin())];

        if (spec.half_subcarrier_shift) {
            x_pilot.assign(cfg.alloc_sc_count, ComplexF{0.0f, 0.0f});
            for (std::size_t m = 0; m < p.ref_symbols.size(); ++m) {
                const std::size_t rel = p.rel_sc_at(m);
                if (rel >= cfg.alloc_sc_count) break;
                x_pilot[rel] = p.ref_symbols[m];
            }
            mod_dc_sum += half_sc_zero_hz_leakage(spec, cfg.slot_in_subframe, p.symbol_idx,
                                                  cfg.alloc_sc_start, h_row, x_pilot);
            continue;
        }

        const std::size_t rel_dc = sc_dc - cfg.alloc_sc_start;
        std::size_t m_dc = p.ref_symbols.size();
        if (!p.custom_rel_scs.empty()) {
            const auto cit =
                std::find(p.custom_rel_scs.begin(), p.custom_rel_scs.end(), rel_dc);
            if (cit != p.custom_rel_scs.end()) {
                m_dc = static_cast<std::size_t>(cit - p.custom_rel_scs.begin());
            }
        } else if (rel_dc >= p.sc_offset && ((rel_dc - p.sc_offset) % p.sc_stride) == 0) {
            m_dc = (rel_dc - p.sc_offset) / p.sc_stride;
        }
        if (m_dc >= p.ref_symbols.size()) continue;
        mod_dc_sum += predict_non_dc_channel(h_row, rel_dc) * p.ref_symbols[m_dc];
    }
}

[[nodiscard]] bool reconstruct_tp_subcarriers(const AnnexFEvmConfig& cfg,
                                              std::size_t d_idx,
                                              std::size_t expected_active_sc,
                                              std::span<const ComplexF> ideal_syms,
                                              ComplexF cpe_conj,
                                              dsp::IFftBackend& fft,
                                              std::vector<ComplexF>& x_sc) {
    std::vector<ComplexF> pre_dft;
    std::span<const ComplexF> pre_in = ideal_syms;
    const std::size_t sf = cfg.post_dft_occ_sf;
    if ((sf == 2 || sf == 4) && ideal_syms.size() * sf == expected_active_sc) {
        pre_dft.resize(ideal_syms.size() * sf);
        for (std::size_t m = 0; m < sf; ++m) {
            for (std::size_t r = 0; r < ideal_syms.size(); ++r) {
                pre_dft[m * ideal_syms.size() + r] = cfg.post_dft_occ_weights[m] * ideal_syms[r];
            }
        }
        pre_in = pre_dft;
    } else if (d_idx < cfg.post_dft_sym_derot.size() || d_idx < cfg.post_dft_sym_unshift.size()) {
        const std::size_t m_len = ideal_syms.size();
        const ComplexF rot = (d_idx < cfg.post_dft_sym_derot.size())
                                 ? std::conj(cfg.post_dft_sym_derot[d_idx])
                                 : ComplexF{1.0f, 0.0f};
        const std::size_t cs =
            (d_idx < cfg.post_dft_sym_unshift.size() && m_len > 0) ? (cfg.post_dft_sym_unshift[d_idx] % m_len) : 0;
        pre_dft.resize(m_len);
        for (std::size_t i = 0; i < m_len; ++i) pre_dft[i] = rot * ideal_syms[(i + cs) % m_len];
        pre_in = pre_dft;
    }
    auto prec = transform_precode(pre_in, fft);
    if (!prec) return false;
    x_sc = std::move(*prec);
    for (auto& v : x_sc) v *= cpe_conj;
    return true;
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

    const bool has_mask = (d_idx < cfg.data_sc_masks.size() &&
                           cfg.data_sc_masks[d_idx].size() == cfg.alloc_sc_count);
    if (!cfg.transform_precoding && !spec.half_subcarrier_shift) {
        const std::size_t rel_dc = sc_dc - cfg.alloc_sc_start;
        if (has_mask && !cfg.data_sc_masks[d_idx][rel_dc]) return;
        std::size_t data_pos = rel_dc;
        if (has_mask) {
            data_pos = 0;
            for (std::size_t k = 0; k < rel_dc; ++k) {
                if (cfg.data_sc_masks[d_idx][k]) ++data_pos;
            }
        }
        if (data_pos < ideal_syms.size()) {
            mod_dc_sum += predict_non_dc_channel(h_sym, rel_dc) * (ideal_syms[data_pos] * cpe_conj);
        }
        return;
    }

    std::size_t expected_active_sc = cfg.alloc_sc_count;
    if (has_mask) {
        expected_active_sc = 0;
        for (bool en : cfg.data_sc_masks[d_idx]) expected_active_sc += en ? 1u : 0u;
    }
    std::vector<ComplexF> x_sc;
    if (cfg.transform_precoding) {
        if (!reconstruct_tp_subcarriers(cfg, d_idx, expected_active_sc, ideal_syms, cpe_conj, fft, x_sc)) return;
    } else {
        x_sc.resize(ideal_syms.size());
        for (std::size_t i = 0; i < ideal_syms.size(); ++i) x_sc[i] = ideal_syms[i] * cpe_conj;
    }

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
