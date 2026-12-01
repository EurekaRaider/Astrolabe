#include <astrolabe/standards/3gpp/annex_f_evm.hpp>

#include <algorithm>
#include <cmath>
#include <limits>
#include <numbers>
#include <vector>

namespace astrolabe::standards::threegpp {

namespace {

std::vector<ComplexF> estimate_pilot_channel_row(std::span<const ComplexF> rx_row,
                                                 std::size_t alloc_sc_start,
                                                 std::size_t alloc_sc_count,
                                                 const DmrsSymbolpilot& pilot) {
    std::vector<ComplexF> h_alloc(alloc_sc_count, ComplexF{1.0f, 0.0f});
    std::vector<std::size_t> known_pos;
    std::vector<ComplexF> known_h;
    known_pos.reserve(pilot.ref_symbols.size());
    known_h.reserve(pilot.ref_symbols.size());

    for (std::size_t m = 0; m < pilot.ref_symbols.size(); ++m) {
        const std::size_t rel_sc = pilot.sc_offset + m * pilot.sc_stride;
        if (rel_sc >= alloc_sc_count) break;
        const ComplexF ref = pilot.ref_symbols[m];
        const float ref_n2 = std::norm(ref);
        if (ref_n2 <= 1e-12f) continue;
        known_pos.push_back(rel_sc);
        known_h.push_back((rx_row[alloc_sc_start + rel_sc] * std::conj(ref)) / ref_n2);
    }
    if (known_pos.empty()) return h_alloc;

    for (std::size_t sc = 0; sc < alloc_sc_count; ++sc) {
        if (sc <= known_pos.front()) {
            h_alloc[sc] = known_h.front();
        } else if (sc >= known_pos.back()) {
            h_alloc[sc] = known_h.back();
        } else {
            const auto it = std::upper_bound(known_pos.begin(), known_pos.end(), sc);
            const std::size_t i1 = static_cast<std::size_t>(it - known_pos.begin());
            const std::size_t i0 = i1 - 1;
            const float t = static_cast<float>(sc - known_pos[i0]) /
                            static_cast<float>(known_pos[i1] - known_pos[i0]);
            h_alloc[sc] = known_h[i0] * (1.0f - t) + known_h[i1] * t;
        }
    }
    return h_alloc;
}

std::vector<ComplexF> interpolate_channel_for_symbol(
    std::size_t sym_idx,
    std::span<const DmrsSymbolpilot> pilots,
    const std::vector<std::vector<ComplexF>>& pilot_h,
    std::size_t alloc_sc_count) {
    if (pilot_h.empty()) return std::vector<ComplexF>(alloc_sc_count, ComplexF{1.0f, 0.0f});
    if (pilot_h.size() == 1 || sym_idx <= pilots.front().symbol_idx) return pilot_h.front();
    if (sym_idx >= pilots.back().symbol_idx) return pilot_h.back();

    for (std::size_t p = 0; p + 1 < pilots.size(); ++p) {
        const std::size_t s0 = pilots[p].symbol_idx;
        const std::size_t s1 = pilots[p + 1].symbol_idx;
        if (sym_idx < s0 || sym_idx > s1) continue;
        const float t =
            (s1 > s0) ? (static_cast<float>(sym_idx - s0) / static_cast<float>(s1 - s0)) : 0.0f;
        std::vector<ComplexF> out(alloc_sc_count);
        for (std::size_t k = 0; k < alloc_sc_count; ++k) {
            out[k] = pilot_h[p][k] * (1.0f - t) + pilot_h[p + 1][k] * t;
        }
        return out;
    }
    return pilot_h.front();
}

struct WindowEvalSummary {
    double evm_rms_pct{0.0};
    double evm_peak_pct{0.0};
    double dmrs_evm_pct{0.0};
    double phase_err_rms_deg{0.0};
    float noise_var{1e-4f};
    ComplexF avg_dc{0.0f, 0.0f};
    std::vector<ComplexF> eq_syms;
    std::vector<ComplexF> mean_h;
    ResourceGrid raw_grid;
};

void accumulate_symbol_evm(std::span<ComplexF> sym_const,
                           ModScheme mod_scheme,
                           double& err2_sum,
                           double& ref2_sum,
                           double& peak_err2,
                           double& phase_sq_rad,
                           std::size_t& sym_cnt) noexcept {
    ComplexF cpe_acc{0.0f, 0.0f};
    for (std::size_t m = 0; m < sym_const.size(); ++m) {
        const auto sl = slice_3gpp_symbol(sym_const[m], mod_scheme, m);
        cpe_acc += sym_const[m] * std::conj(sl.ideal);
    }
    if (std::norm(cpe_acc) > 1e-16f) {
        const ComplexF cpe_rot = std::conj(cpe_acc) / std::abs(cpe_acc);
        for (auto& s : sym_const) s *= cpe_rot;
    }
    for (std::size_t m = 0; m < sym_const.size(); ++m) {
        const auto sl = slice_3gpp_symbol(sym_const[m], mod_scheme, m);
        const double e2 = static_cast<double>(std::norm(sym_const[m] - sl.ideal));
        const double r2 = static_cast<double>(std::norm(sl.ideal));
        err2_sum += e2;
        ref2_sum += r2;
        peak_err2 = std::max(peak_err2, e2 / std::max(r2, 1e-9));
        const ComplexF ph_p = sym_const[m] * std::conj(sl.ideal);
        const double ph =
            std::atan2(static_cast<double>(ph_p.imag()), static_cast<double>(ph_p.real()));
        phase_sq_rad += ph * ph;
        ++sym_cnt;
    }
}

void compute_pilot_channel_and_evm(const ResourceGrid& grid,
                                   const AnnexFEvmConfig& cfg,
                                   std::vector<std::vector<ComplexF>>& pilot_h,
                                   std::vector<ComplexF>& mean_h,
                                   double& dmrs_evm_pct) {
    pilot_h.clear();
    pilot_h.reserve(cfg.dmrs_pilots.size());
    double dmrs_err2 = 0.0;
    double dmrs_ref2 = 0.0;
    for (const auto& p : cfg.dmrs_pilots) {
        const auto rx_row = grid.symbol_row(p.symbol_idx);
        auto h_row = estimate_pilot_channel_row(rx_row, cfg.alloc_sc_start, cfg.alloc_sc_count, p);
        for (std::size_t m = 0; m < p.ref_symbols.size(); ++m) {
            const std::size_t rel_sc = p.sc_offset + m * p.sc_stride;
            if (rel_sc >= cfg.alloc_sc_count) break;
            const ComplexF h = h_row[rel_sc];
            const ComplexF eq_p =
                (rx_row[cfg.alloc_sc_start + rel_sc] * std::conj(h)) / std::max(std::norm(h), 1e-18f);
            dmrs_err2 += static_cast<double>(std::norm(eq_p - p.ref_symbols[m]));
            dmrs_ref2 += static_cast<double>(std::norm(p.ref_symbols[m]));
        }
        pilot_h.push_back(std::move(h_row));
    }
    dmrs_evm_pct = (dmrs_ref2 > 0.0) ? (100.0 * std::sqrt(dmrs_err2 / dmrs_ref2)) : 0.0;
    mean_h.assign(cfg.alloc_sc_count, ComplexF{0.0f, 0.0f});
    if (!pilot_h.empty()) {
        const float inv_p = 1.0f / static_cast<float>(pilot_h.size());
        for (const auto& hr : pilot_h) {
            for (std::size_t k = 0; k < cfg.alloc_sc_count; ++k) mean_h[k] += hr[k] * inv_p;
        }
    }
}

Result<std::vector<ComplexF>> equalize_data_symbol(const ResourceGrid& grid,
                                                   const AnnexFEvmConfig& cfg,
                                                   const std::vector<std::vector<ComplexF>>& pilot_h,
                                                   std::size_t d_idx,
                                                   dsp::IFftBackend& fft) {
    const std::size_t l = cfg.data_symbol_indices[d_idx];
    const auto rx_row = grid.symbol_row(l);
    const auto h_sym = interpolate_channel_for_symbol(l, cfg.dmrs_pilots, pilot_h, cfg.alloc_sc_count);
    std::vector<ComplexF> eq_sc;
    eq_sc.reserve(cfg.alloc_sc_count);
    const bool has_mask = (d_idx < cfg.data_sc_masks.size() &&
                           cfg.data_sc_masks[d_idx].size() == cfg.alloc_sc_count);
    for (std::size_t k = 0; k < cfg.alloc_sc_count; ++k) {
        if (has_mask && !cfg.data_sc_masks[d_idx][k]) continue;
        const ComplexF h = h_sym[k];
        eq_sc.push_back((rx_row[cfg.alloc_sc_start + k] * std::conj(h)) /
                        std::max(std::norm(h), 1e-18f));
    }
    if (eq_sc.empty() || !cfg.transform_precoding) return eq_sc;
    return transform_deprecode(eq_sc, fft);
}

Result<WindowEvalSummary> evaluate_single_cp_window(const SlotGridSpec& spec,
                                                    std::span<const ComplexF> slot_iq,
                                                    const AnnexFEvmConfig& cfg,
                                                    int cp_offset,
                                                    bool collect_symbols,
                                                    dsp::IFftBackend& fft) {
    WindowEvalSummary out;
    auto grid_res =
        demodulate_slot_grid(spec, slot_iq, cfg.slot_in_subframe, cp_offset, fft, &out.avg_dc);
    if (!grid_res) return std::unexpected(grid_res.error());
    out.raw_grid = std::move(*grid_res);

    std::vector<std::vector<ComplexF>> pilot_h;
    compute_pilot_channel_and_evm(out.raw_grid, cfg, pilot_h, out.mean_h, out.dmrs_evm_pct);

    double err2_sum = 0.0, ref2_sum = 0.0, peak_err2 = 0.0, phase_sq_rad = 0.0;
    std::size_t sym_cnt = 0;
    for (std::size_t d_idx = 0; d_idx < cfg.data_symbol_indices.size(); ++d_idx) {
        if (cfg.data_symbol_indices[d_idx] >= spec.symbols_per_slot) continue;
        auto sym_const = equalize_data_symbol(out.raw_grid, cfg, pilot_h, d_idx, fft);
        if (!sym_const) return std::unexpected(sym_const.error());
        if (sym_const->empty()) continue;
        accumulate_symbol_evm(*sym_const, cfg.mod_scheme, err2_sum, ref2_sum, peak_err2,
                              phase_sq_rad, sym_cnt);
        if (collect_symbols) {
            out.eq_syms.insert(out.eq_syms.end(), sym_const->begin(), sym_const->end());
        }
    }

    if (ref2_sum > 0.0 && sym_cnt > 0) {
        out.evm_rms_pct = 100.0 * std::sqrt(err2_sum / ref2_sum);
        out.evm_peak_pct = 100.0 * std::sqrt(peak_err2);
        out.phase_err_rms_deg =
            std::sqrt(phase_sq_rad / static_cast<double>(sym_cnt)) * (180.0 / std::numbers::pi);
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
        const double p = static_cast<double>(std::norm(h));
        sig_pwr += p;
        const double db = 10.0 * std::log10(std::max(p, 1e-20));
        min_h_db = std::min(min_h_db, db);
        max_h_db = std::max(max_h_db, db);
    }
    const double dc_pwr = static_cast<double>(std::norm(avg_dc));
    iq_offset_dbc = 10.0 * std::log10(std::max(dc_pwr, 1e-20) / std::max(sig_pwr, 1e-20));
    flatness_db = std::isfinite(max_h_db - min_h_db) ? (max_h_db - min_h_db) : 0.0;
}

} // namespace

Result<AnnexFEvmResult> evaluate_slot_annex_f(const SlotGridSpec& spec,
                                              std::span<const ComplexF> synced_slot_iq,
                                              const AnnexFEvmConfig& cfg,
                                              dsp::IFftBackend& fft) {
    if (cfg.alloc_sc_count == 0 || cfg.alloc_sc_start + cfg.alloc_sc_count > spec.total_sc()) {
        return make_error(ErrorCode::InvalidArgument, "Invalid RB/subcarrier allocation bounds");
    }

    const int half_w = static_cast<int>(annex_f_evm_window_samples(spec) / 2);
    auto center = evaluate_single_cp_window(spec, synced_slot_iq, cfg, 0, true, fft);
    if (!center) return std::unexpected(center.error());
    auto low_w = evaluate_single_cp_window(spec, synced_slot_iq, cfg, -half_w, false, fft);
    if (!low_w) return std::unexpected(low_w.error());
    auto high_w = evaluate_single_cp_window(spec, synced_slot_iq, cfg, +half_w, false, fft);
    if (!high_w) return std::unexpected(high_w.error());

    AnnexFEvmResult res;
    res.evm_center_rms_pct = center->evm_rms_pct;
    res.evm_low_rms_pct = low_w->evm_rms_pct;
    res.evm_high_rms_pct = high_w->evm_rms_pct;
    res.evm_annex_f_rms_pct = std::max(res.evm_low_rms_pct, res.evm_high_rms_pct);
    res.evm_peak_pct = std::max({center->evm_peak_pct, low_w->evm_peak_pct, high_w->evm_peak_pct});
    res.evm_rms_db = 20.0 * std::log10(std::max(res.evm_annex_f_rms_pct / 100.0, 1e-5));
    res.evm_peak_db = 20.0 * std::log10(std::max(res.evm_peak_pct / 100.0, 1e-5));
    res.dmrs_evm_rms_pct = center->dmrs_evm_pct;
    res.phase_error_rms_deg = center->phase_err_rms_deg;
    res.post_eq_noise_var = center->noise_var;
    res.equalized_data_symbols = std::move(center->eq_syms);
    res.center_raw_grid = std::move(center->raw_grid);
    res.channel_est = std::move(center->mean_h);
    compute_flatness_and_iq_offset(res.channel_est, center->avg_dc, res.iq_origin_offset_dbc,
                                   res.spectral_flatness_db);
    return res;
}

} // namespace astrolabe::standards::threegpp
