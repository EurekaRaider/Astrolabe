#include "annex_f_evm_dc.hpp"

#include <astrolabe/standards/3gpp/annex_f_evm.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <complex>
#include <cstddef>
#include <limits>
#include <numbers>
#include <span>
#include <vector>

namespace astrolabe::standards::threegpp {

namespace {

struct AnnexFScratch {
    std::vector<std::size_t> pilot_syms;
    std::vector<std::vector<ComplexF>> pilot_h;
    std::vector<std::size_t> known_pos;
    std::vector<ComplexF> known_ref;
    std::vector<ComplexF> known_h;
    std::vector<ComplexF> h_sym;
    std::vector<ComplexF> eq_sc;
    std::vector<ComplexF> deprec_syms;
    std::vector<ComplexF> occ_syms;
    std::vector<ComplexF> ideal_syms;
};

struct WindowEvalSummary {
    double evm_rms_pct{0.0};
    double evm_peak_pct{0.0};
    double dmrs_evm_pct{0.0};
    double dmrs_evm_peak_db{-60.0};
    double phase_err_rms_deg{0.0};
    double phase_err_peak_deg{0.0};
    float noise_var{1e-4f};
    ComplexF avg_dc{0.0f, 0.0f};
    std::vector<ComplexF> eq_syms;
    std::vector<ComplexF> mean_h;
    ResourceGrid raw_grid;
};

[[nodiscard]] double norm_d(ComplexF z) noexcept {
    const double re = static_cast<double>(z.real());
    const double im = static_cast<double>(z.imag());
    return re * re + im * im;
}

[[nodiscard]] ComplexF safe_div_conj(ComplexF num, ComplexF den, double floor_n2) noexcept {
    const std::complex<double> nd(num.real(), num.imag());
    const std::complex<double> dd(den.real(), den.imag());
    const std::complex<double> q = (nd * std::conj(dd)) / std::max(std::norm(dd), floor_n2);
    constexpr double kClamp = 1.0e15;
    const double qr = std::isfinite(q.real()) ? std::clamp(q.real(), -kClamp, kClamp) : 0.0;
    const double qi = std::isfinite(q.imag()) ? std::clamp(q.imag(), -kClamp, kClamp) : 0.0;
    return ComplexF{static_cast<float>(qr), static_cast<float>(qi)};
}

void interpolate_pilot_row_from_known(const AnnexFScratch& scratch,
                                      std::size_t alloc_sc_count,
                                      std::vector<ComplexF>& h_alloc) {
    h_alloc.assign(alloc_sc_count, ComplexF{1.0f, 0.0f});
    if (scratch.known_pos.empty()) return;

    std::size_t seg = 0;
    const std::size_t last_idx = scratch.known_pos.size() - 1;
    for (std::size_t sc = 0; sc < alloc_sc_count; ++sc) {
        if (sc <= scratch.known_pos.front()) {
            h_alloc[sc] = scratch.known_h.front();
        } else if (sc >= scratch.known_pos.back()) {
            h_alloc[sc] = scratch.known_h.back();
        } else {
            while (seg + 1 < last_idx && scratch.known_pos[seg + 1] < sc) {
                ++seg;
            }
            const std::size_t p0 = scratch.known_pos[seg];
            const std::size_t p1 = scratch.known_pos[seg + 1];
            const float t = static_cast<float>(sc - p0) / static_cast<float>(p1 - p0);
            h_alloc[sc] = scratch.known_h[seg] * (1.0f - t) + scratch.known_h[seg + 1] * t;
        }
    }
}

[[nodiscard]] double estimate_pilot_per_sc_phase_slope(const AnnexFScratch& scratch,
                                                       double& out_h2_sum) noexcept {
    const std::size_t m_cnt = scratch.known_h.size();
    out_h2_sum = 0.0;
    std::size_t min_dp = std::numeric_limits<std::size_t>::max();
    for (std::size_t m = 0; m + 1 < m_cnt; ++m) {
        if (scratch.known_pos[m + 1] > scratch.known_pos[m]) {
            min_dp = std::min(min_dp, scratch.known_pos[m + 1] - scratch.known_pos[m]);
        }
    }
    std::complex<double> slope_acc{0.0, 0.0};
    for (std::size_t m = 0; m < m_cnt; ++m) {
        out_h2_sum += norm_d(scratch.known_h[m]);
        if (m + 1 < m_cnt && (scratch.known_pos[m + 1] - scratch.known_pos[m]) == min_dp) {
            const std::complex<double> hm(scratch.known_h[m].real(), scratch.known_h[m].imag());
            const std::complex<double> hm1(scratch.known_h[m + 1].real(),
                                           scratch.known_h[m + 1].imag());
            slope_acc += hm1 * std::conj(hm);
        }
    }
    if (min_dp == 0 || min_dp == std::numeric_limits<std::size_t>::max() ||
        std::norm(slope_acc) <= 1e-30) {
        return 0.0;
    }
    return std::atan2(slope_acc.imag(), slope_acc.real()) / static_cast<double>(min_dp);
}

void accumulate_loo_pilot_evm(std::span<const ComplexF> rx_row,
                              std::size_t alloc_sc_start,
                              const AnnexFScratch& scratch,
                              double& dmrs_err2,
                              double& dmrs_ref2,
                              double& dmrs_max_err2,
                              std::size_t& dmrs_cnt) noexcept {
    const std::size_t m_cnt = scratch.known_h.size();
    if (m_cnt == 0) return;
    if (m_cnt == 1) {
        dmrs_ref2 += norm_d(scratch.known_ref[0]);
        ++dmrs_cnt;
        return;
    }

    double h2_sum = 0.0;
    const double alpha_sc_rad = estimate_pilot_per_sc_phase_slope(scratch, h2_sum);
    const double sym_mean_h2 = h2_sum / static_cast<double>(m_cnt);
    auto rot_by = [&](double d_sc) noexcept {
        const double ang = alpha_sc_rad * d_sc;
        return ComplexF(static_cast<float>(std::cos(ang)), static_cast<float>(std::sin(ang)));
    };

    for (std::size_t m = 0; m < m_cnt; ++m) {
        ComplexF h_loo{0.0f, 0.0f};
        if (m == 0) {
            const auto dp = static_cast<double>(scratch.known_pos[1] - scratch.known_pos[0]);
            h_loo = scratch.known_h[1] * rot_by(-dp);
        } else if (m + 1 == m_cnt) {
            const auto dp =
                static_cast<double>(scratch.known_pos[m_cnt - 1] - scratch.known_pos[m_cnt - 2]);
            h_loo = scratch.known_h[m_cnt - 2] * rot_by(+dp);
        } else {
            const auto dl = static_cast<double>(scratch.known_pos[m] - scratch.known_pos[m - 1]);
            const auto dr = static_cast<double>(scratch.known_pos[m + 1] - scratch.known_pos[m]);
            const auto wl = static_cast<float>(dr / std::max(1.0, dl + dr));
            const auto wr = static_cast<float>(dl / std::max(1.0, dl + dr));
            h_loo = wl * (scratch.known_h[m - 1] * rot_by(+dl)) +
                    wr * (scratch.known_h[m + 1] * rot_by(-dr));
        }
        const double denom = std::max({norm_d(h_loo), 1e-6 * sym_mean_h2, 1e-18});
        const ComplexF rx_p = rx_row[alloc_sc_start + scratch.known_pos[m]];
        const ComplexF eq_p = safe_div_conj(rx_p, h_loo, denom);
        const std::complex<double> diff(static_cast<double>(eq_p.real()) - scratch.known_ref[m].real(),
                                        static_cast<double>(eq_p.imag()) - scratch.known_ref[m].imag());
        const double e2 = std::norm(diff);
        const double r2 = norm_d(scratch.known_ref[m]);
        dmrs_err2 += e2;
        dmrs_ref2 += r2;
        dmrs_max_err2 = std::max(dmrs_max_err2, e2);
        ++dmrs_cnt;
    }
}

void compute_pilot_channel_and_evm(const ResourceGrid& grid,
                                   const AnnexFEvmConfig& cfg,
                                   AnnexFScratch& scratch,
                                   std::vector<ComplexF>& mean_h,
                                   double& dmrs_evm_pct,
                                   double& dmrs_evm_peak_db) {
    scratch.pilot_syms.clear();
    scratch.pilot_h.clear();
    scratch.pilot_syms.reserve(cfg.dmrs_pilots.size());
    scratch.pilot_h.reserve(cfg.dmrs_pilots.size());

    double dmrs_err2 = 0.0;
    double dmrs_ref2 = 0.0;
    double dmrs_max_err2 = 0.0;
    std::size_t dmrs_cnt = 0;

    for (const auto& p : cfg.dmrs_pilots) {
        if (p.symbol_idx >= grid.num_symbols || !p.valid_pattern()) {
            continue;
        }
        const auto rx_row = grid.symbol_row(p.symbol_idx);
        scratch.known_pos.clear();
        scratch.known_ref.clear();
        scratch.known_h.clear();
        for (std::size_t m = 0; m < p.ref_symbols.size(); ++m) {
            const std::size_t rel_sc = p.rel_sc_at(m);
            if (rel_sc >= cfg.alloc_sc_count) break;
            const ComplexF ref = p.ref_symbols[m];
            const double ref_n2 = norm_d(ref);
            if (ref_n2 <= 1e-12) continue;
            scratch.known_pos.push_back(rel_sc);
            scratch.known_ref.push_back(ref);
            scratch.known_h.push_back(safe_div_conj(rx_row[cfg.alloc_sc_start + rel_sc], ref, ref_n2));
        }
        const std::size_t row_idx = scratch.pilot_syms.size();
        scratch.pilot_syms.push_back(p.symbol_idx);
        if (scratch.pilot_h.size() <= row_idx) scratch.pilot_h.emplace_back();
        interpolate_pilot_row_from_known(scratch, cfg.alloc_sc_count, scratch.pilot_h[row_idx]);
        accumulate_loo_pilot_evm(rx_row, cfg.alloc_sc_start, scratch, dmrs_err2, dmrs_ref2,
                                 dmrs_max_err2, dmrs_cnt);
    }
    scratch.pilot_h.resize(scratch.pilot_syms.size());

    dmrs_evm_pct = (dmrs_ref2 > 0.0) ? (100.0 * std::sqrt(dmrs_err2 / dmrs_ref2)) : 0.0;
    if (dmrs_cnt > 0 && dmrs_ref2 > 0.0) {
        const double mean_ref2 = dmrs_ref2 / static_cast<double>(dmrs_cnt);
        dmrs_evm_peak_db = 10.0 * std::log10(std::max(dmrs_max_err2 / mean_ref2, 1e-10));
    } else {
        dmrs_evm_peak_db = -60.0;
    }

    mean_h.assign(cfg.alloc_sc_count, ComplexF{0.0f, 0.0f});
    if (!scratch.pilot_h.empty()) {
        const float inv_p = 1.0f / static_cast<float>(scratch.pilot_h.size());
        for (const auto& hr : scratch.pilot_h) {
            for (std::size_t k = 0; k < cfg.alloc_sc_count; ++k) mean_h[k] += hr[k] * inv_p;
        }
    }
}

void interpolate_channel_for_symbol(std::size_t sym_idx,
                                    const AnnexFScratch& scratch,
                                    std::size_t alloc_sc_count,
                                    std::vector<ComplexF>& out_h) {
    if (scratch.pilot_h.empty()) {
        out_h.assign(alloc_sc_count, ComplexF{1.0f, 0.0f});
        return;
    }
    if (scratch.pilot_h.size() == 1 || sym_idx <= scratch.pilot_syms.front()) {
        out_h = scratch.pilot_h.front();
        return;
    }
    if (sym_idx >= scratch.pilot_syms.back()) {
        out_h = scratch.pilot_h.back();
        return;
    }
    for (std::size_t p = 0; p + 1 < scratch.pilot_syms.size(); ++p) {
        const std::size_t s0 = scratch.pilot_syms[p];
        const std::size_t s1 = scratch.pilot_syms[p + 1];
        if (sym_idx < s0 || sym_idx > s1) continue;
        const float t =
            (s1 > s0) ? (static_cast<float>(sym_idx - s0) / static_cast<float>(s1 - s0)) : 0.0f;
        out_h.resize(alloc_sc_count);
        for (std::size_t k = 0; k < alloc_sc_count; ++k) {
            out_h[k] = scratch.pilot_h[p][k] * (1.0f - t) + scratch.pilot_h[p + 1][k] * t;
        }
        return;
    }
    out_h = scratch.pilot_h.front();
}

void accumulate_symbol_evm(std::span<ComplexF> sym_const,
                           ModScheme mod_scheme,
                           bool enable_ptrs_cpe,
                           std::vector<ComplexF>& ideal_out,
                           ComplexF& cpe_conj_out,
                           double& err2_sum,
                           double& ref2_sum,
                           double& peak_err2,
                           double& phase_sq_rad,
                           double& phase_peak_rad,
                           std::size_t& sym_cnt) {
    cpe_conj_out = ComplexF{1.0f, 0.0f};
    if (enable_ptrs_cpe) {
        std::complex<double> cpe_acc{0.0, 0.0};
        for (std::size_t m = 0; m < sym_const.size(); ++m) {
            const auto sl = slice_3gpp_symbol(sym_const[m], mod_scheme, m);
            const std::complex<double> sd(sym_const[m].real(), sym_const[m].imag());
            const std::complex<double> id(sl.ideal.real(), sl.ideal.imag());
            cpe_acc += sd * std::conj(id);
        }
        if (std::norm(cpe_acc) > 1e-24) {
            const std::complex<double> rot_d = std::conj(cpe_acc) / std::abs(cpe_acc);
            const ComplexF cpe_rot{static_cast<float>(rot_d.real()), static_cast<float>(rot_d.imag())};
            cpe_conj_out = std::conj(cpe_rot);
            for (auto& s : sym_const) s *= cpe_rot;
        }
    }

    ideal_out.resize(sym_const.size());
    for (std::size_t m = 0; m < sym_const.size(); ++m) {
        const auto sl = slice_3gpp_symbol(sym_const[m], mod_scheme, m);
        ideal_out[m] = sl.ideal;
        const std::complex<double> sd(sym_const[m].real(), sym_const[m].imag());
        const std::complex<double> id(sl.ideal.real(), sl.ideal.imag());
        const double e2 = std::norm(sd - id);
        const double r2 = std::norm(id);
        err2_sum += e2;
        ref2_sum += r2;
        peak_err2 = std::max(peak_err2, e2);
        const std::complex<double> ph_p = sd * std::conj(id);
        const double ph_rad = std::atan2(ph_p.imag(), ph_p.real());
        phase_sq_rad += ph_rad * ph_rad;
        phase_peak_rad = std::max(phase_peak_rad, std::abs(ph_rad));
        ++sym_cnt;
    }
}

void despread_post_dft_occ(std::span<const ComplexF> deprec,
                           std::size_t sf,
                           const std::array<ComplexF, 4>& weights,
                           std::vector<ComplexF>& out) {
    const std::size_t block_len = deprec.size() / sf;
    float norm_sum = 0.0f;
    for (std::size_t m = 0; m < sf; ++m) norm_sum += std::norm(weights[m]);
    const float inv_norm = (norm_sum > 1e-12f) ? (1.0f / norm_sum) : (1.0f / static_cast<float>(sf));
    out.resize(block_len);
    for (std::size_t r = 0; r < block_len; ++r) {
        ComplexF acc{0.0f, 0.0f};
        for (std::size_t m = 0; m < sf; ++m) {
            acc += deprec[m * block_len + r] * std::conj(weights[m]);
        }
        out[r] = acc * inv_norm;
    }
}

[[nodiscard]] Result<std::span<ComplexF>> equalize_data_symbol(
    const ResourceGrid& grid,
    const AnnexFEvmConfig& cfg,
    AnnexFScratch& scratch,
    std::size_t d_idx,
    dsp::IFftBackend& fft) {
    const std::size_t l = cfg.data_symbol_indices[d_idx];
    const auto rx_row = grid.symbol_row(l);
    interpolate_channel_for_symbol(l, scratch, cfg.alloc_sc_count, scratch.h_sym);
    scratch.eq_sc.clear();
    scratch.eq_sc.reserve(cfg.alloc_sc_count);
    const bool has_mask = (d_idx < cfg.data_sc_masks.size() &&
                           cfg.data_sc_masks[d_idx].size() == cfg.alloc_sc_count);
    for (std::size_t k = 0; k < cfg.alloc_sc_count; ++k) {
        if (has_mask && !cfg.data_sc_masks[d_idx][k]) continue;
        const ComplexF h = scratch.h_sym[k];
        scratch.eq_sc.push_back(safe_div_conj(rx_row[cfg.alloc_sc_start + k], h, 1e-18));
    }
    if (scratch.eq_sc.empty() || !cfg.transform_precoding) {
        return std::span<ComplexF>(scratch.eq_sc);
    }
    if (auto r = transform_deprecode_into(scratch.eq_sc, scratch.deprec_syms, fft); !r) {
        return std::unexpected(r.error());
    }
    const std::size_t sf = cfg.post_dft_occ_sf;
    if ((sf == 2 || sf == 4) && (scratch.deprec_syms.size() % sf == 0)) {
        despread_post_dft_occ(scratch.deprec_syms, sf, cfg.post_dft_occ_weights, scratch.occ_syms);
        return std::span<ComplexF>(scratch.occ_syms);
    }
    if (d_idx < cfg.post_dft_sym_derot.size() || d_idx < cfg.post_dft_sym_unshift.size()) {
        const std::size_t m_len = scratch.deprec_syms.size();
        const ComplexF derot =
            (d_idx < cfg.post_dft_sym_derot.size()) ? cfg.post_dft_sym_derot[d_idx] : ComplexF{1.0f, 0.0f};
        const std::size_t cs =
            (d_idx < cfg.post_dft_sym_unshift.size() && m_len > 0) ? (cfg.post_dft_sym_unshift[d_idx] % m_len) : 0;
        scratch.occ_syms.resize(m_len);
        for (std::size_t i = 0; i < m_len; ++i) {
            scratch.occ_syms[(i + cs) % m_len] = scratch.deprec_syms[i] * derot;
        }
        return std::span<ComplexF>(scratch.occ_syms);
    }
    return std::span<ComplexF>(scratch.deprec_syms);
}

[[nodiscard]] Result<WindowEvalSummary> evaluate_single_cp_window(
    const SlotGridSpec& spec,
    std::span<const ComplexF> slot_iq,
    const AnnexFEvmConfig& cfg,
    int cp_offset_samples,
    bool collect_symbols,
    AnnexFScratch& scratch,
    dsp::IFftBackend& fft) {
    WindowEvalSummary out;
    auto grid_res = demodulate_slot_grid(spec, slot_iq, cfg.slot_in_subframe, cp_offset_samples,
                                         fft, &out.avg_dc);
    if (!grid_res) return std::unexpected(grid_res.error());
    out.raw_grid = std::move(*grid_res);

    compute_pilot_channel_and_evm(out.raw_grid, cfg, scratch, out.mean_h, out.dmrs_evm_pct,
                                  out.dmrs_evm_peak_db);

    ComplexF mod_dc_sum{0.0f, 0.0f};
    if (collect_symbols) {
        annex_f_detail::accumulate_pilot_dc_contribution(spec, cfg, scratch.pilot_syms,
                                                         scratch.pilot_h, mod_dc_sum);
    }

    double err2_sum = 0.0;
    double ref2_sum = 0.0;
    double peak_err2 = 0.0;
    double phase_sq_rad = 0.0;
    double phase_peak_rad = 0.0;
    std::size_t sym_cnt = 0;

    for (std::size_t d_idx = 0; d_idx < cfg.data_symbol_indices.size(); ++d_idx) {
        if (cfg.data_symbol_indices[d_idx] >= spec.symbols_per_slot) continue;
        auto sym_const = equalize_data_symbol(out.raw_grid, cfg, scratch, d_idx, fft);
        if (!sym_const) return std::unexpected(sym_const.error());
        if (sym_const->empty()) continue;
        ComplexF cpe_conj{1.0f, 0.0f};
        accumulate_symbol_evm(*sym_const, cfg.mod_scheme, cfg.enable_ptrs_cpe, scratch.ideal_syms,
                              cpe_conj, err2_sum, ref2_sum, peak_err2, phase_sq_rad,
                              phase_peak_rad, sym_cnt);
        if (collect_symbols) {
            annex_f_detail::accumulate_data_dc_contribution(
                spec, cfg, d_idx, scratch.h_sym, scratch.ideal_syms, cpe_conj, fft, mod_dc_sum);
            out.eq_syms.insert(out.eq_syms.end(), sym_const->begin(), sym_const->end());
        }
    }

    if (collect_symbols) {
        out.avg_dc -= mod_dc_sum / static_cast<float>(spec.symbols_per_slot);
    }
    if (ref2_sum > 0.0 && sym_cnt > 0) {
        out.evm_rms_pct = 100.0 * std::sqrt(err2_sum / ref2_sum);
        out.evm_peak_pct = 100.0 * std::sqrt(peak_err2);
        out.phase_err_rms_deg =
            std::sqrt(phase_sq_rad / static_cast<double>(sym_cnt)) * (180.0 / std::numbers::pi);
        out.phase_err_peak_deg = phase_peak_rad * (180.0 / std::numbers::pi);
        out.noise_var =
            static_cast<float>(std::clamp(err2_sum / static_cast<double>(sym_cnt), 1e-6, 2.0));
    }
    return out;
}

void compute_flatness_and_iq_offset(std::span<const ComplexF> channel_est,
                                    ComplexF avg_dc,
                                    double& iq_offset_dbc,
                                    double& flatness_db) noexcept {
    double sig_pwr = 0.0;
    double min_h_db = std::numeric_limits<double>::infinity();
    double max_h_db = -std::numeric_limits<double>::infinity();
    for (const auto& h : channel_est) {
        const double p = norm_d(h);
        sig_pwr += p;
        const double db = 10.0 * std::log10(std::max(p, 1e-20));
        min_h_db = std::min(min_h_db, db);
        max_h_db = std::max(max_h_db, db);
    }
    const double dc_pwr = std::isfinite(norm_d(avg_dc)) ? norm_d(avg_dc) : 0.0;
    iq_offset_dbc = 10.0 * std::log10(std::max(dc_pwr, 1e-20) / std::max(sig_pwr, 1e-20));
    flatness_db = std::isfinite(max_h_db - min_h_db) ? (max_h_db - min_h_db) : 0.0;
}

} // namespace

Result<AnnexFEvmResult> evaluate_slot_annex_f(const SlotGridSpec& spec,
                                              std::span<const ComplexF> synced_slot_iq,
                                              const AnnexFEvmConfig& cfg,
                                              dsp::IFftBackend& fft) {
    if (!is_valid_slot_grid_spec(spec)) {
        return make_error(ErrorCode::InvalidArgument, "Invalid 3GPP SlotGridSpec for Annex F EVM");
    }
    if (cfg.alloc_sc_count == 0 || cfg.alloc_sc_start > spec.total_sc() ||
        cfg.alloc_sc_count > spec.total_sc() - cfg.alloc_sc_start) {
        return make_error(ErrorCode::InvalidArgument, "Invalid RB/subcarrier allocation bounds");
    }

    AnnexFScratch scratch;
    const std::size_t w = annex_f_evm_window_samples(spec, cfg.is_lte_window);
    const int low_off = -static_cast<int>(w / 2);
    const int high_off = static_cast<int>((w + 1) / 2);
    auto center = evaluate_single_cp_window(spec, synced_slot_iq, cfg, 0, true, scratch, fft);
    if (!center) return std::unexpected(center.error());
    auto low_w = evaluate_single_cp_window(spec, synced_slot_iq, cfg, low_off, false, scratch, fft);
    if (!low_w) return std::unexpected(low_w.error());
    auto high_w =
        evaluate_single_cp_window(spec, synced_slot_iq, cfg, high_off, false, scratch, fft);
    if (!high_w) return std::unexpected(high_w.error());

    AnnexFEvmResult res;
    res.evm_center_rms_pct = center->evm_rms_pct;
    res.evm_low_rms_pct = low_w->evm_rms_pct;
    res.evm_high_rms_pct = high_w->evm_rms_pct;
    res.evm_annex_f_rms_pct = std::max(res.evm_low_rms_pct, res.evm_high_rms_pct);
    res.evm_peak_pct = std::max({center->evm_peak_pct, low_w->evm_peak_pct, high_w->evm_peak_pct});
    res.evm_rms_db = 20.0 * std::log10(std::max(res.evm_annex_f_rms_pct / 100.0, 1e-5));
    res.evm_peak_db = 20.0 * std::log10(std::max(res.evm_peak_pct / 100.0, 1e-5));
    res.dmrs_evm_rms_pct = std::max(low_w->dmrs_evm_pct, high_w->dmrs_evm_pct);
    res.dmrs_evm_peak_db =
        std::max({center->dmrs_evm_peak_db, low_w->dmrs_evm_peak_db, high_w->dmrs_evm_peak_db});
    res.phase_error_rms_deg = center->phase_err_rms_deg;
    res.phase_error_peak_deg = center->phase_err_peak_deg;
    res.post_eq_noise_var = center->noise_var;
    res.equalized_data_symbols = std::move(center->eq_syms);
    res.center_raw_grid = std::move(center->raw_grid);
    res.channel_est = std::move(center->mean_h);
    compute_flatness_and_iq_offset(res.channel_est, center->avg_dc, res.iq_origin_offset_dbc,
                                   res.spectral_flatness_db);
    return res;
}

} // namespace astrolabe::standards::threegpp
