#include "slot_sync_internal.hpp"

#include <astrolabe/dsp/simd_ops.hpp>

#include <algorithm>
#include <cmath>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <numbers>
#include <span>
#include <vector>

namespace astrolabe::standards::threegpp::slot_sync_detail {

namespace {

struct CachedPilotBins {
    const DmrsSymbolPilot* pilot{nullptr};
    double cp_weight{0.25};
    std::vector<ComplexF> bins;
};

[[nodiscard]] std::size_t pilot_fft_bin(const SlotGridSpec& spec,
                                        std::size_t sc,
                                        int int_cfo_bins) noexcept {
    const int half_sc = static_cast<int>(spec.total_sc() / 2);
    const int n_i = static_cast<int>(spec.n_fft);
    int k = static_cast<int>(sc) - half_sc;
    if (spec.null_dc_subcarrier && k >= 0) ++k;
    return static_cast<std::size_t>((((k + int_cfo_bins) % n_i) + n_i) % n_i);
}

[[nodiscard]] bool forward_pilot_symbol_fft(const SlotGridSpec& spec,
                                            std::span<const ComplexF> sym_td,
                                            std::vector<ComplexF>& sym_scratch,
                                            std::vector<ComplexF>& bins,
                                            dsp::IFftBackend& fft) {
    if (!spec.half_subcarrier_shift) {
        return fft.forward(sym_td, bins).has_value();
    }
    sym_scratch.assign(sym_td.begin(), sym_td.end());
    dsp::frequency_shift_inplace(
        sym_scratch, -std::numbers::pi / static_cast<double>(spec.n_fft), 0.0);
    return fft.forward(sym_scratch, bins).has_value();
}

[[nodiscard]] double compute_cp_weight(std::span<const ComplexF> cand_slot,
                                       std::size_t sym_offset,
                                       std::size_t cp_len,
                                       std::size_t n_fft) noexcept {
    std::complex<double> cp_corr{0.0, 0.0};
    double cp_pwr = 1e-20;
    for (std::size_t n = 2; n + 2 < cp_len; ++n) {
        const ComplexF a = cand_slot[sym_offset + n];
        const ComplexF b = cand_slot[sym_offset + n_fft + n];
        const std::complex<double> ad(a.real(), a.imag());
        const std::complex<double> bd(b.real(), b.imag());
        cp_corr += std::conj(ad) * bd;
        cp_pwr += 0.5 * (std::norm(ad) + std::norm(bd));
    }
    return 0.25 + 0.75 * (std::abs(cp_corr) / cp_pwr);
}

[[nodiscard]] double score_pilot_subblocks(const SlotGridSpec& spec,
                                           std::span<const ComplexF> bins,
                                           std::size_t alloc_sc_start,
                                           std::size_t alloc_sc_count,
                                           const DmrsSymbolPilot& p,
                                           int int_cfo_bins) noexcept {
    double coh_energy = 0.0;
    double sig_energy = 1e-20;
    const std::size_t sub_blk =
        p.custom_rel_scs.empty() ? ((p.sc_stride >= 3) ? 3u : 6u) : 4u;
    for (std::size_t base_m = 0; base_m < p.ref_symbols.size(); base_m += sub_blk) {
        std::complex<double> blk_acc{0.0, 0.0};
        double blk_ref_energy = 0.0;
        for (std::size_t j = 0; j < sub_blk && base_m + j < p.ref_symbols.size(); ++j) {
            const std::size_t m = base_m + j;
            const std::size_t rel_sc = p.rel_sc_at(m);
            if (rel_sc >= alloc_sc_count) break;
            const std::size_t sc = alloc_sc_start + rel_sc;
            if (sc >= spec.total_sc()) break;
            const std::size_t bidx = pilot_fft_bin(spec, sc, int_cfo_bins);
            const std::complex<double> bd(bins[bidx].real(), bins[bidx].imag());
            const std::complex<double> rd(p.ref_symbols[m].real(), p.ref_symbols[m].imag());
            blk_acc += bd * std::conj(rd);
            sig_energy += std::norm(bd);
            blk_ref_energy += std::norm(rd);
        }
        if (blk_ref_energy > 1e-20) {
            // Normalize by actual pilot reference energy (handles boosted sqrt(2)/sqrt(3) DMRS).
            coh_energy += std::norm(blk_acc) / blk_ref_energy;
        }
    }
    return coh_energy / sig_energy;
}

[[nodiscard]] double evaluate_pilot_match(const SlotGridSpec& spec,
                                          std::span<const ComplexF> cand_slot,
                                          const std::array<std::size_t, 14>& offs,
                                          const std::array<std::size_t, 14>& cps,
                                          std::size_t alloc_sc_start,
                                          std::size_t alloc_sc_count,
                                          std::span<const DmrsSymbolPilot> pilots,
                                          bool first_pilot_only,
                                          std::vector<ComplexF>& sym_scratch,
                                          std::vector<ComplexF>& scratch_bins,
                                          dsp::IFftBackend& fft) {
    std::array<double, 5> acc{};
    std::size_t used = 0;
    for (const auto& p : pilots) {
        if (p.symbol_idx >= spec.symbols_per_slot || !p.valid_pattern()) continue;
        const std::size_t sym_off = offs[p.symbol_idx];
        const std::size_t cp_len = cps[p.symbol_idx];
        if (sym_off + cp_len + spec.n_fft > cand_slot.size()) continue;
        if (!forward_pilot_symbol_fft(spec, cand_slot.subspan(sym_off + cp_len, spec.n_fft),
                                      sym_scratch, scratch_bins, fft)) {
            continue;
        }
        const double cp_w = compute_cp_weight(cand_slot, sym_off, cp_len, spec.n_fft);
        for (int icfo = -2; icfo <= 2; ++icfo) {
            acc[static_cast<std::size_t>(icfo + 2)] +=
                score_pilot_subblocks(spec, scratch_bins, alloc_sc_start, alloc_sc_count, p, icfo) *
                cp_w;
        }
        ++used;
        if (first_pilot_only) break;
    }
    if (used == 0) return 0.0;
    const double inv_used = 1.0 / static_cast<double>(used);
    double best = 0.0;
    for (int icfo = -2; icfo <= 2; ++icfo) {
        const double w = (icfo == 0) ? 1.0 : 0.985;
        best = std::max(best, acc[static_cast<std::size_t>(icfo + 2)] * inv_used * w);
    }
    return best;
}

void build_cached_pilot_bins(const SlotGridSpec& spec,
                             std::span<const ComplexF> cand_slot,
                             const std::array<std::size_t, 14>& offs,
                             const std::array<std::size_t, 14>& cps,
                             std::span<const DmrsSymbolPilot> pilots,
                             std::vector<ComplexF>& sym_scratch,
                             std::vector<CachedPilotBins>& cached_out,
                             dsp::IFftBackend& fft) {
    cached_out.clear();
    cached_out.reserve(pilots.size());
    for (const auto& p : pilots) {
        if (p.symbol_idx >= spec.symbols_per_slot || !p.valid_pattern()) continue;
        const std::size_t sym_off = offs[p.symbol_idx];
        const std::size_t cp_len = cps[p.symbol_idx];
        if (sym_off + cp_len + spec.n_fft > cand_slot.size()) continue;
        CachedPilotBins entry;
        entry.pilot = &p;
        entry.cp_weight = compute_cp_weight(cand_slot, sym_off, cp_len, spec.n_fft);
        entry.bins.resize(spec.n_fft);
        if (forward_pilot_symbol_fft(spec, cand_slot.subspan(sym_off + cp_len, spec.n_fft),
                                     sym_scratch, entry.bins, fft)) {
            cached_out.push_back(std::move(entry));
        }
    }
}

[[nodiscard]] int estimate_cached_timing_delta(const SlotGridSpec& spec,
                                               const std::array<std::size_t, 14>& cps,
                                               std::size_t alloc_sc_start,
                                               std::size_t alloc_sc_count,
                                               std::span<const CachedPilotBins> cached,
                                               int int_cfo_bins,
                                               dsp::IFftBackend& fft) {
    if (cached.empty()) return 0;
    // Accumulate per-symbol IFFT power delay profiles non-coherently so residual inter-symbol
    // carrier phase from integer CFO (e.g. exact 180 deg on LTE {3,10} at |icfo|=1) never cancels.
    std::vector<ComplexF> cross_spec(spec.n_fft);
    std::vector<ComplexF> corr_td(spec.n_fft);
    std::vector<double> pdp(spec.n_fft, 0.0);
    bool any_ok = false;
    for (const auto& entry : cached) {
        std::fill(cross_spec.begin(), cross_spec.end(), ComplexF{0.0f, 0.0f});
        const auto& p = *entry.pilot;
        for (std::size_t m = 0; m < p.ref_symbols.size(); ++m) {
            const std::size_t rel_sc = p.rel_sc_at(m);
            if (rel_sc >= alloc_sc_count) break;
            const std::size_t sc = alloc_sc_start + rel_sc;
            if (sc >= spec.total_sc()) break;
            cross_spec[pilot_fft_bin(spec, sc, 0)] =
                entry.bins[pilot_fft_bin(spec, sc, int_cfo_bins)] * std::conj(p.ref_symbols[m]);
        }
        if (!fft.inverse(cross_spec, corr_td)) continue;
        any_ok = true;
        for (std::size_t tau = 0; tau < spec.n_fft; ++tau) {
            const double re = corr_td[tau].real();
            const double im = corr_td[tau].imag();
            pdp[tau] += re * re + im * im;
        }
    }
    if (!any_ok) return 0;
    const std::size_t ref_cp = (spec.symbols_per_slot > 1) ? cps[1] : cps[0];
    const std::size_t max_lag = std::max<std::size_t>(ref_cp, spec.n_fft / 6);
    std::size_t best_tau = 0;
    double best_p = -1.0;
    for (std::size_t tau = 0; tau < spec.n_fft; ++tau) {
        if (tau > max_lag && tau + max_lag < spec.n_fft) continue;
        if (pdp[tau] > best_p) {
            best_p = pdp[tau];
            best_tau = tau;
        }
    }
    return (best_tau <= spec.n_fft / 2) ? -static_cast<int>(best_tau)
                                        : static_cast<int>(spec.n_fft - best_tau);
}

void select_best_icfo_cached(const SlotGridSpec& spec,
                             std::size_t alloc_sc_start,
                             std::size_t alloc_sc_count,
                             std::span<const CachedPilotBins> cached,
                             int& best_icfo,
                             double& best_score) noexcept {
    best_score = -1.0;
    double best_weighted = -1.0;
    for (int icfo = -2; icfo <= 2; ++icfo) {
        double acc = 0.0;
        for (const auto& entry : cached) {
            acc += score_pilot_subblocks(spec, entry.bins, alloc_sc_start, alloc_sc_count,
                                         *entry.pilot, icfo) *
                   entry.cp_weight;
        }
        const double sc = !cached.empty() ? (acc / static_cast<double>(cached.size())) : 0.0;
        const double weighted = sc * ((icfo == 0) ? 1.0 : 0.985);
        if (weighted > best_weighted) {
            best_weighted = weighted;
            best_score = sc;
            best_icfo = icfo;
        }
    }
}

void resolve_negative_timing_wrap(const SlotGridSpec& spec,
                                  std::span<const ComplexF> derot,
                                  std::size_t slot_len,
                                  std::size_t max_start,
                                  const std::array<std::size_t, 14>& offs,
                                  const std::array<std::size_t, 14>& cps,
                                  std::size_t alloc_sc_start,
                                  std::size_t alloc_sc_count,
                                  std::span<const DmrsSymbolPilot> dmrs_pilots,
                                  std::int64_t next_pos,
                                  std::vector<ComplexF>& sym_scratch,
                                  std::size_t& best_pos,
                                  int& best_icfo,
                                  double& best_score,
                                  dsp::IFftBackend& fft) {
    const std::int64_t wrapped_pos = next_pos + static_cast<std::int64_t>(slot_len);
    std::vector<CachedPilotBins> eval_cached;
    if (wrapped_pos <= static_cast<std::int64_t>(max_start)) {
        build_cached_pilot_bins(spec, derot.subspan(static_cast<std::size_t>(wrapped_pos), slot_len),
                                offs, cps, dmrs_pilots, sym_scratch, eval_cached, fft);
        int w_icfo = 0;
        double w_score = -1.0;
        select_best_icfo_cached(spec, alloc_sc_start, alloc_sc_count, eval_cached, w_icfo, w_score);
        if (w_score >= 0.85 * best_score) {
            best_pos = static_cast<std::size_t>(wrapped_pos);
            best_icfo = w_icfo;
            best_score = w_score;
            return;
        }
    }
    if (best_pos == 0) return;
    build_cached_pilot_bins(spec, derot.subspan(0, slot_len), offs, cps, dmrs_pilots, sym_scratch,
                            eval_cached, fft);
    int zero_icfo = 0;
    double zero_score = -1.0;
    select_best_icfo_cached(spec, alloc_sc_start, alloc_sc_count, eval_cached, zero_icfo,
                            zero_score);
    if (zero_score >= 0.85 * best_score) {
        best_pos = 0;
        best_icfo = zero_icfo;
        best_score = zero_score;
    }
}

void apply_timing_delta_refinement(const SlotGridSpec& spec,
                                   std::span<const ComplexF> derot,
                                   std::size_t slot_len,
                                   std::size_t max_start,
                                   const std::array<std::size_t, 14>& offs,
                                   const std::array<std::size_t, 14>& cps,
                                   std::size_t alloc_sc_start,
                                   std::size_t alloc_sc_count,
                                   std::span<const DmrsSymbolPilot> dmrs_pilots,
                                   std::int64_t next_pos,
                                   std::vector<ComplexF>& sym_scratch,
                                   std::vector<CachedPilotBins>& cached,
                                   std::size_t& best_pos,
                                   int& best_icfo,
                                   double& best_score,
                                   dsp::IFftBackend& fft) {
    if (next_pos < 0) {
        resolve_negative_timing_wrap(spec, derot, slot_len, max_start, offs, cps, alloc_sc_start,
                                     alloc_sc_count, dmrs_pilots, next_pos, sym_scratch, best_pos,
                                     best_icfo, best_score, fft);
        return;
    }
    const auto clamped_pos = static_cast<std::size_t>(
        std::clamp<std::int64_t>(next_pos, 0, static_cast<std::int64_t>(max_start)));
    if (clamped_pos == best_pos) return;
    build_cached_pilot_bins(spec, derot.subspan(clamped_pos, slot_len), offs, cps, dmrs_pilots,
                            sym_scratch, cached, fft);
    int refined_icfo = 0;
    double refined_score = -1.0;
    select_best_icfo_cached(spec, alloc_sc_start, alloc_sc_count, cached, refined_icfo,
                            refined_score);
    if (refined_score >= 0.85 * best_score) {
        best_pos = clamped_pos;
        best_icfo = refined_icfo;
        best_score = refined_score;
    }
}

} // namespace

void refine_pilot_timing_and_icfo(const SlotGridSpec& spec,
                                  std::span<const ComplexF> derot,
                                  std::size_t slot_len,
                                  std::size_t slot_in_subframe,
                                  std::size_t alloc_sc_start,
                                  std::size_t alloc_sc_count,
                                  std::span<const DmrsSymbolPilot> dmrs_pilots,
                                  std::span<const std::size_t> cands,
                                  std::size_t& best_pos,
                                  int& best_icfo,
                                  double& best_score,
                                  dsp::IFftBackend& fft) {
    const std::size_t max_start = derot.size() - slot_len;
    const auto cps = compute_normal_cp_lengths(spec, slot_in_subframe);
    const auto offs = compute_symbol_offsets(spec, slot_in_subframe);
    std::vector<ComplexF> sym_scratch(spec.half_subcarrier_shift ? spec.n_fft : 0);
    std::vector<ComplexF> scratch_bins(spec.n_fft);

    std::vector<ScoredPos> pilot_cands;
    pilot_cands.reserve(cands.size());
    for (std::size_t pos : cands) {
        if (pos > max_start) continue;
        const double sc = evaluate_pilot_match(spec, derot.subspan(pos, slot_len), offs, cps,
                                               alloc_sc_start, alloc_sc_count, dmrs_pilots, true,
                                               sym_scratch, scratch_bins, fft);
        pilot_cands.push_back({sc, pos});
    }
    std::sort(pilot_cands.begin(), pilot_cands.end(),
              [](const ScoredPos& a, const ScoredPos& b) { return a.score > b.score; });
    if (!pilot_cands.empty()) best_pos = pilot_cands.front().pos;

    if (dmrs_pilots.size() > 1 && pilot_cands.size() > 1) {
        const std::size_t n_verify = std::min<std::size_t>(12, pilot_cands.size());
        double best_all = -1.0;
        for (std::size_t idx = 0; idx < n_verify; ++idx) {
            const std::size_t pos = pilot_cands[idx].pos;
            const double sc_all = evaluate_pilot_match(
                spec, derot.subspan(pos, slot_len), offs, cps, alloc_sc_start, alloc_sc_count,
                dmrs_pilots, false, sym_scratch, scratch_bins, fft);
            if (sc_all > best_all) {
                best_all = sc_all;
                best_pos = pos;
            }
        }
    }

    std::vector<CachedPilotBins> cached;
    build_cached_pilot_bins(spec, derot.subspan(best_pos, slot_len), offs, cps, dmrs_pilots,
                            sym_scratch, cached, fft);
    select_best_icfo_cached(spec, alloc_sc_start, alloc_sc_count, cached, best_icfo, best_score);
    const int delta_samples = estimate_cached_timing_delta(
        spec, cps, alloc_sc_start, alloc_sc_count, cached, best_icfo, fft);
    const std::int64_t next_pos =
        static_cast<std::int64_t>(best_pos) - static_cast<std::int64_t>(delta_samples);
    apply_timing_delta_refinement(spec, derot, slot_len, max_start, offs, cps, alloc_sc_start,
                                  alloc_sc_count, dmrs_pilots, next_pos, sym_scratch, cached,
                                  best_pos, best_icfo, best_score, fft);
}

void polish_pair_dmrs_cfo(const SlotGridSpec& spec,
                          const std::array<std::size_t, 14>& offs,
                          const std::array<std::size_t, 14>& cps,
                          std::size_t alloc_sc_start,
                          const DmrsSymbolPilot& p0,
                          const DmrsSymbolPilot& p1,
                          SlotSyncResult& sync,
                          dsp::IFftBackend& fft) {
    if (p1.symbol_idx <= p0.symbol_idx || p0.sc_stride != p1.sc_stride ||
        p0.sc_offset != p1.sc_offset || p0.custom_rel_scs != p1.custom_rel_scs) {
        return;
    }
    const std::size_t pos0 = offs[p0.symbol_idx] + cps[p0.symbol_idx];
    const std::size_t pos1 = offs[p1.symbol_idx] + cps[p1.symbol_idx];
    if (pos1 + spec.n_fft > sync.cfo_corrected_slot.size()) return;

    std::vector<ComplexF> sym_scratch(spec.half_subcarrier_shift ? spec.n_fft : 0);
    std::vector<ComplexF> bins0(spec.n_fft);
    std::vector<ComplexF> bins1(spec.n_fft);
    if (!forward_pilot_symbol_fft(
            spec, std::span<const ComplexF>(sync.cfo_corrected_slot).subspan(pos0, spec.n_fft),
            sym_scratch, bins0, fft) ||
        !forward_pilot_symbol_fft(
            spec, std::span<const ComplexF>(sync.cfo_corrected_slot).subspan(pos1, spec.n_fft),
            sym_scratch, bins1, fft)) {
        return;
    }

    const std::size_t n_m = std::min(p0.ref_symbols.size(), p1.ref_symbols.size());
    std::complex<double> rot_acc{0.0, 0.0};
    for (std::size_t m = 0; m < n_m; ++m) {
        const std::size_t sc = alloc_sc_start + p0.rel_sc_at(m);
        if (sc >= spec.total_sc()) break;
        const std::size_t bidx = pilot_fft_bin(spec, sc, 0);
        const std::complex<double> b0(bins0[bidx].real(), bins0[bidx].imag());
        const std::complex<double> b1(bins1[bidx].real(), bins1[bidx].imag());
        const std::complex<double> r0(p0.ref_symbols[m].real(), p0.ref_symbols[m].imag());
        const std::complex<double> r1(p1.ref_symbols[m].real(), p1.ref_symbols[m].imag());
        rot_acc += (b1 * std::conj(r1)) * std::conj(b0 * std::conj(r0));
    }
    const double dt_samples = static_cast<double>(pos1 - pos0);
    if (std::norm(rot_acc) <= 1e-20 || !(dt_samples > 0.0)) return;
    const double dphi_rad = std::atan2(rot_acc.imag(), rot_acc.real());
    const double df_hz = (dphi_rad / (2.0 * std::numbers::pi * dt_samples)) * spec.sample_rate_hz();
    if (std::abs(df_hz) < 0.45 * spec.sample_rate_hz() / dt_samples) {
        sync.freq_error_hz += df_hz;
        dsp::frequency_shift_inplace(
            sync.cfo_corrected_slot, -2.0 * std::numbers::pi * df_hz / spec.sample_rate_hz(), 0.0);
    }
}

void polish_inter_dmrs_cfo(const SlotGridSpec& spec,
                           std::size_t slot_in_subframe,
                           std::size_t alloc_sc_start,
                           std::span<const DmrsSymbolPilot> dmrs_pilots,
                           SlotSyncResult& sync,
                           dsp::IFftBackend& fft) {
    std::vector<const DmrsSymbolPilot*> valid;
    valid.reserve(dmrs_pilots.size());
    for (const auto& p : dmrs_pilots) {
        if (p.symbol_idx < spec.symbols_per_slot && p.valid_pattern()) valid.push_back(&p);
    }
    if (valid.size() < 2) return;
    const auto offs = compute_symbol_offsets(spec, slot_in_subframe);
    const auto cps = compute_normal_cp_lengths(spec, slot_in_subframe);
    if (valid.size() >= 3) {
        polish_pair_dmrs_cfo(spec, offs, cps, alloc_sc_start, *valid[0], *valid[1], sync, fft);
    }
    polish_pair_dmrs_cfo(spec, offs, cps, alloc_sc_start, *valid.front(), *valid.back(), sync, fft);
}

} // namespace astrolabe::standards::threegpp::slot_sync_detail
