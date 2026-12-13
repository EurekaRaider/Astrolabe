#include <astrolabe/dsp/simd_ops.hpp>
#include <astrolabe/standards/3gpp/annex_f_evm.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <numbers>
#include <span>
#include <string>
#include <vector>

namespace astrolabe::standards::threegpp {

namespace {

[[nodiscard]] bool is_valid_sync_spec(const SlotGridSpec& spec) noexcept {
    return spec.symbols_per_slot > 0 && spec.symbols_per_slot <= 14 && spec.n_fft >= 64 &&
           spec.total_sc() > 0 && spec.total_sc() < spec.n_fft && std::isfinite(spec.scs_hz) &&
           (spec.scs_hz > 0.0);
}

void find_active_envelope(std::span<const ComplexF> iq,
                          std::size_t min_len_samples,
                          std::size_t& start_out,
                          std::size_t& len_out) noexcept {
    start_out = 0;
    len_out = iq.size();
    if (iq.size() <= min_len_samples) return;

    const std::size_t blk_samples = std::max<std::size_t>(32, min_len_samples / 64);
    const std::size_t n_blk = iq.size() / blk_samples;
    if (n_blk < 4) return;

    std::vector<double> pwr_mw(n_blk, 0.0);
    double max_p_mw = 0.0;
    for (std::size_t b = 0; b < n_blk; ++b) {
        pwr_mw[b] = dsp::compute_power_stats_mw(iq.subspan(b * blk_samples, blk_samples)).mean_mw;
        max_p_mw = std::max(max_p_mw, pwr_mw[b]);
    }
    const double thresh_mw = max_p_mw * 0.10;
    std::size_t first_on = n_blk;
    std::size_t last_on = 0;
    for (std::size_t b = 0; b < n_blk; ++b) {
        if (pwr_mw[b] >= thresh_mw) {
            first_on = std::min(first_on, b);
            last_on = b;
        }
    }
    if (first_on < n_blk) {
        const std::size_t safe_first = (first_on >= 2) ? (first_on - 2) : 0;
        start_out = safe_first * blk_samples;
        len_out = std::min(
            iq.size() - start_out,
            std::max(min_len_samples, (last_on - safe_first + 3) * blk_samples));
    }
}

[[nodiscard]] std::array<std::size_t, 14> compute_symbol_offsets(
    const SlotGridSpec& spec,
    std::size_t slot_in_subframe) noexcept {
    const auto cps = compute_normal_cp_lengths(spec, slot_in_subframe);
    std::array<std::size_t, 14> offs{};
    std::size_t cur = 0;
    for (std::size_t l = 0; l < spec.symbols_per_slot && l < 14; ++l) {
        offs[l] = cur;
        cur += cps[l] + spec.n_fft;
    }
    return offs;
}

struct CpPrefixTables {
    std::vector<std::complex<double>> prod_ps;
    std::vector<double> pwr_ps;

    void build(std::span<const ComplexF> iq, std::size_t n_fft) {
        const std::size_t n_pairs = (iq.size() > n_fft) ? (iq.size() - n_fft) : 0;
        prod_ps.assign(n_pairs + 1, {0.0, 0.0});
        pwr_ps.assign(n_pairs + 1, 0.0);
        for (std::size_t i = 0; i < n_pairs; ++i) {
            const ComplexF a = iq[i];
            const ComplexF b = iq[i + n_fft];
            const ComplexF p = std::conj(a) * b;
            prod_ps[i + 1] = prod_ps[i] + std::complex<double>(p.real(), p.imag());
            pwr_ps[i + 1] = pwr_ps[i] + 0.5 * static_cast<double>(std::norm(a) + std::norm(b));
        }
    }

    [[nodiscard]] double eval_slot(std::size_t base,
                                   const SlotGridSpec& spec,
                                   const std::array<std::size_t, 14>& offs,
                                   const std::array<std::size_t, 14>& cps,
                                   std::complex<double>& sum_out) const noexcept {
        sum_out = {0.0, 0.0};
        double pwr_mw = 1e-20;
        for (std::size_t l = 0; l < spec.symbols_per_slot; ++l) {
            if (cps[l] <= 4) continue;
            const std::size_t a = base + offs[l] + 2;
            const std::size_t b = base + offs[l] + cps[l] - 2;
            if (b >= prod_ps.size()) continue;
            sum_out += (prod_ps[b] - prod_ps[a]);
            pwr_mw += (pwr_ps[b] - pwr_ps[a]);
        }
        return std::abs(sum_out) / pwr_mw;
    }
};

struct ScoredPos {
    double score;
    std::size_t pos;
};

void select_spaced_cp_peaks(const std::vector<ScoredPos>& scored,
                            std::size_t min_sep_samples,
                            std::vector<std::size_t>& top_cp_positions) {
    for (const auto& sp : scored) {
        if (top_cp_positions.size() >= 18) break;
        const bool too_close = std::any_of(
            top_cp_positions.begin(), top_cp_positions.end(), [&](std::size_t p) {
                return (sp.pos > p ? sp.pos - p : p - sp.pos) < min_sep_samples;
            });
        if (!too_close) top_cp_positions.push_back(sp.pos);
    }
}

[[nodiscard]] double estimate_cp_cfo_and_peaks(std::span<const ComplexF> iq,
                                               const SlotGridSpec& spec,
                                               std::size_t slot_in_subframe,
                                               std::vector<std::size_t>& top_cp_positions) {
    top_cp_positions.clear();
    const std::size_t slot_len = slot_total_samples(spec, slot_in_subframe);
    if (iq.size() < slot_len) return 0.0;

    const auto cps = compute_normal_cp_lengths(spec, slot_in_subframe);
    const auto offs = compute_symbol_offsets(spec, slot_in_subframe);
    const std::size_t ref_cp = (spec.symbols_per_slot > 1) ? cps[1] : cps[0];
    CpPrefixTables tbl;
    tbl.build(iq, spec.n_fft);

    const std::size_t max_off = iq.size() - slot_len;
    const std::size_t step_samples = std::max<std::size_t>(1, ref_cp / 6);
    std::vector<ScoredPos> scored;
    scored.reserve(max_off / step_samples + 2);

    std::complex<double> best_corr{0.0, 0.0};
    double best_score = -1.0;
    for (std::size_t base = 0; base <= max_off; base += step_samples) {
        std::complex<double> sum{};
        const double raw_sc = tbl.eval_slot(base, spec, offs, cps, sum);
        const double sc = std::isfinite(raw_sc) ? raw_sc : -1.0;
        scored.push_back({sc, base});
        if (sc > best_score) {
            best_score = sc;
            best_corr = sum;
        }
    }
    std::sort(scored.begin(), scored.end(),
              [](const ScoredPos& x, const ScoredPos& y) { return x.score > y.score; });
    select_spaced_cp_peaks(scored, std::max<std::size_t>(4, ref_cp / 2), top_cp_positions);
    // When half_subcarrier_shift (+0.5*scs) is active, samples N_fft apart carry exp(+j*pi) = -1.
    if (spec.half_subcarrier_shift) {
        best_corr = -best_corr;
    }
    if (std::norm(best_corr) <= 1e-24) return 0.0;
    return (std::atan2(best_corr.imag(), best_corr.real()) / (2.0 * std::numbers::pi)) *
           spec.scs_hz;
}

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

[[nodiscard]] double score_pilot_subblocks(const SlotGridSpec& spec, std::span<const ComplexF> bins,
                                           std::size_t alloc_sc_start, std::size_t alloc_sc_count,
                                           const DmrsSymbolPilot& p, int int_cfo_bins) noexcept {
    double coh_energy = 0.0;
    double sig_energy = 1e-20;
    constexpr std::size_t kSubBlk = 4;
    for (std::size_t base_m = 0; base_m < p.ref_symbols.size(); base_m += kSubBlk) {
        ComplexF blk_acc{0.0f, 0.0f};
        std::size_t cnt = 0;
        for (std::size_t j = 0; j < kSubBlk && base_m + j < p.ref_symbols.size(); ++j) {
            const std::size_t m = base_m + j;
            const std::size_t rel_sc = p.sc_offset + m * p.sc_stride;
            if (rel_sc >= alloc_sc_count) break;
            const std::size_t sc = alloc_sc_start + rel_sc;
            if (sc >= spec.total_sc()) break;
            const std::size_t bidx = pilot_fft_bin(spec, sc, int_cfo_bins);
            blk_acc += bins[bidx] * std::conj(p.ref_symbols[m]);
            sig_energy += static_cast<double>(std::norm(bins[bidx]));
            ++cnt;
        }
        if (cnt > 0) {
            coh_energy += static_cast<double>(std::norm(blk_acc)) / static_cast<double>(cnt);
        }
    }
    return coh_energy / sig_energy;
}

[[nodiscard]] double score_single_pilot_symbol(const SlotGridSpec& spec,
                                               std::span<const ComplexF> cand_slot,
                                               std::size_t sym_offset, std::size_t cp_len,
                                               std::size_t alloc_sc_start, std::size_t alloc_sc_count,
                                               const DmrsSymbolPilot& p, int int_cfo_bins,
                                               std::vector<ComplexF>& sym_scratch,
                                               std::vector<ComplexF>& bins,
                                               dsp::IFftBackend& fft) {
    if (sym_offset + cp_len + spec.n_fft > cand_slot.size()) return 0.0;
    ComplexF cp_corr{0.0f, 0.0f};
    double cp_pwr = 1e-20;
    for (std::size_t n = 2; n + 2 < cp_len; ++n) {
        const ComplexF a = cand_slot[sym_offset + n];
        const ComplexF b = cand_slot[sym_offset + spec.n_fft + n];
        cp_corr += std::conj(a) * b;
        cp_pwr += 0.5 * static_cast<double>(std::norm(a) + std::norm(b));
    }
    const double cp_norm = static_cast<double>(std::abs(cp_corr)) / cp_pwr;
    if (!forward_pilot_symbol_fft(spec, cand_slot.subspan(sym_offset + cp_len, spec.n_fft),
                                  sym_scratch, bins, fft)) {
        return 0.0;
    }
    const double pilot_coh =
        score_pilot_subblocks(spec, bins, alloc_sc_start, alloc_sc_count, p, int_cfo_bins);
    return pilot_coh * (0.25 + 0.75 * cp_norm);
}

[[nodiscard]] double evaluate_pilot_match(const SlotGridSpec& spec,
                                          std::span<const ComplexF> cand_slot,
                                          std::size_t slot_in_subframe, std::size_t alloc_sc_start,
                                          std::size_t alloc_sc_count,
                                          std::span<const DmrsSymbolPilot> pilots, int int_cfo_bins,
                                          bool first_pilot_only, std::vector<ComplexF>& sym_scratch,
                                          std::vector<ComplexF>& scratch_bins,
                                          dsp::IFftBackend& fft) {
    const auto cps = compute_normal_cp_lengths(spec, slot_in_subframe);
    const auto offs = compute_symbol_offsets(spec, slot_in_subframe);
    double acc = 0.0;
    std::size_t used = 0;
    for (const auto& p : pilots) {
        if (p.symbol_idx >= spec.symbols_per_slot || p.ref_symbols.empty() || p.sc_stride == 0) {
            continue;
        }
        acc += score_single_pilot_symbol(spec, cand_slot, offs[p.symbol_idx], cps[p.symbol_idx],
                                         alloc_sc_start, alloc_sc_count, p, int_cfo_bins,
                                         sym_scratch, scratch_bins, fft);
        ++used;
        if (first_pilot_only) break;
    }
    return (used > 0) ? (acc / static_cast<double>(used)) : 0.0;
}

[[nodiscard]] int estimate_matched_filter_timing_delta(
    const SlotGridSpec& spec, std::span<const ComplexF> cand_slot, std::size_t slot_in_subframe,
    std::size_t alloc_sc_start, std::size_t alloc_sc_count, std::span<const DmrsSymbolPilot> pilots,
    int int_cfo_bins, std::vector<ComplexF>& sym_scratch, std::vector<ComplexF>& rx_bins,
    dsp::IFftBackend& fft) {
    const auto cps = compute_normal_cp_lengths(spec, slot_in_subframe);
    const auto offs = compute_symbol_offsets(spec, slot_in_subframe);
    std::vector<ComplexF> cross_spec(spec.n_fft, ComplexF{0.0f, 0.0f});

    for (const auto& p : pilots) {
        if (p.symbol_idx >= spec.symbols_per_slot || p.ref_symbols.empty() || p.sc_stride == 0) {
            continue;
        }
        const std::size_t fft_pos = offs[p.symbol_idx] + cps[p.symbol_idx];
        if (fft_pos + spec.n_fft > cand_slot.size()) continue;
        if (!forward_pilot_symbol_fft(spec, cand_slot.subspan(fft_pos, spec.n_fft), sym_scratch,
                                      rx_bins, fft)) {
            continue;
        }
        for (std::size_t m = 0; m < p.ref_symbols.size(); ++m) {
            const std::size_t rel_sc = p.sc_offset + m * p.sc_stride;
            if (rel_sc >= alloc_sc_count) break;
            const std::size_t sc = alloc_sc_start + rel_sc;
            if (sc >= spec.total_sc()) break;
            cross_spec[pilot_fft_bin(spec, sc, 0)] +=
                rx_bins[pilot_fft_bin(spec, sc, int_cfo_bins)] * std::conj(p.ref_symbols[m]);
        }
    }

    std::vector<ComplexF> corr_td(spec.n_fft);
    if (!fft.inverse(cross_spec, corr_td)) return 0;
    const std::size_t ref_cp = (spec.symbols_per_slot > 1) ? cps[1] : cps[0];
    const std::size_t max_lag = std::max<std::size_t>(ref_cp, spec.n_fft / 6);
    std::size_t best_tau = 0;
    double best_p = -1.0;
    for (std::size_t tau = 0; tau < spec.n_fft; ++tau) {
        if (tau > max_lag && tau + max_lag < spec.n_fft) continue;
        const double p = static_cast<double>(std::norm(corr_td[tau]));
        if (p > best_p) {
            best_p = p;
            best_tau = tau;
        }
    }
    return (best_tau <= spec.n_fft / 2) ? -static_cast<int>(best_tau)
                                        : static_cast<int>(spec.n_fft - best_tau);
}

void refine_pilot_timing_and_icfo(const SlotGridSpec& spec, std::span<const ComplexF> derot,
                                  std::size_t slot_len, std::size_t slot_in_subframe,
                                  std::size_t alloc_sc_start, std::size_t alloc_sc_count,
                                  std::span<const DmrsSymbolPilot> dmrs_pilots,
                                  const std::vector<std::size_t>& cands, std::size_t& best_pos,
                                  int& best_icfo, double& best_score, dsp::IFftBackend& fft) {
    const std::size_t max_start = derot.size() - slot_len;
    std::vector<ComplexF> sym_scratch(spec.half_subcarrier_shift ? spec.n_fft : 0);
    std::vector<ComplexF> scratch_bins(spec.n_fft);

    std::vector<ScoredPos> pilot_cands;
    pilot_cands.reserve(cands.size());
    for (std::size_t pos : cands) {
        if (pos > max_start) continue;
        const double sc = evaluate_pilot_match(spec, derot.subspan(pos, slot_len), slot_in_subframe,
                                               alloc_sc_start, alloc_sc_count, dmrs_pilots, 0, true,
                                               sym_scratch, scratch_bins, fft);
        pilot_cands.push_back({sc, pos});
    }
    std::sort(pilot_cands.begin(), pilot_cands.end(),
              [](const ScoredPos& a, const ScoredPos& b) { return a.score > b.score; });
    if (!pilot_cands.empty()) {
        best_pos = pilot_cands.front().pos;
        best_score = pilot_cands.front().score;
    }
    if (dmrs_pilots.size() > 1 && pilot_cands.size() > 1) {
        // Disambiguate cyclic-shift collisions across multi-symbol DMRS (e.g., PUCCH F1A/F0).
        const std::size_t n_verify = std::min<std::size_t>(12, pilot_cands.size());
        double best_all = -1.0;
        for (std::size_t idx = 0; idx < n_verify; ++idx) {
            const std::size_t pos = pilot_cands[idx].pos;
            const double sc_all = evaluate_pilot_match(
                spec, derot.subspan(pos, slot_len), slot_in_subframe, alloc_sc_start,
                alloc_sc_count, dmrs_pilots, 0, false, sym_scratch, scratch_bins, fft);
            if (sc_all > best_all) {
                best_all = sc_all;
                best_pos = pos;
            }
        }
    }
    best_score = -1.0;
    for (int icfo = -2; icfo <= 2; ++icfo) {
        const double sc = evaluate_pilot_match(spec, derot.subspan(best_pos, slot_len),
                                               slot_in_subframe, alloc_sc_start, alloc_sc_count,
                                               dmrs_pilots, icfo, false, sym_scratch, scratch_bins,
                                               fft);
        if (sc * ((icfo == 0) ? 1.0 : 0.85) > best_score) {
            best_score = sc;
            best_icfo = icfo;
        }
    }
    const int delta_samples = estimate_matched_filter_timing_delta(
        spec, derot.subspan(best_pos, slot_len), slot_in_subframe, alloc_sc_start, alloc_sc_count,
        dmrs_pilots, best_icfo, sym_scratch, scratch_bins, fft);
    std::int64_t next_pos =
        static_cast<std::int64_t>(best_pos) - static_cast<std::int64_t>(delta_samples);
    if (next_pos < 0 &&
        next_pos + static_cast<std::int64_t>(slot_len) <= static_cast<std::int64_t>(max_start)) {
        next_pos += static_cast<std::int64_t>(slot_len);
    }
    best_pos = static_cast<std::size_t>(
        std::clamp<std::int64_t>(next_pos, 0, static_cast<std::int64_t>(max_start)));
}

void polish_inter_dmrs_cfo(const SlotGridSpec& spec, std::size_t slot_in_subframe,
                           std::size_t alloc_sc_start, std::span<const DmrsSymbolPilot> dmrs_pilots,
                           SlotSyncResult& sync, dsp::IFftBackend& fft) {
    const DmrsSymbolPilot* p0 = nullptr;
    const DmrsSymbolPilot* p1 = nullptr;
    for (const auto& p : dmrs_pilots) {
        if (p.symbol_idx >= spec.symbols_per_slot || p.ref_symbols.empty() || p.sc_stride == 0) {
            continue;
        }
        if (!p0) p0 = &p;
        p1 = &p;
    }
    if (!p0 || !p1 || p0 == p1 || p0->sc_stride != p1->sc_stride ||
        p0->sc_offset != p1->sc_offset || p1->symbol_idx <= p0->symbol_idx) {
        return;
    }
    auto fg = demodulate_slot_grid(spec, sync.cfo_corrected_slot, slot_in_subframe, 0, fft);
    if (!fg) return;

    const auto r0 = fg->symbol_row(p0->symbol_idx);
    const auto r1 = fg->symbol_row(p1->symbol_idx);
    const std::size_t n_m = std::min(p0->ref_symbols.size(), p1->ref_symbols.size());
    ComplexF rot_acc{0.0f, 0.0f};
    for (std::size_t m = 0; m < n_m; ++m) {
        const std::size_t sc = alloc_sc_start + p0->sc_offset + m * p0->sc_stride;
        if (sc >= spec.total_sc()) break;
        rot_acc += (r1[sc] * std::conj(p1->ref_symbols[m])) *
                   std::conj(r0[sc] * std::conj(p0->ref_symbols[m]));
    }
    const auto offs = compute_symbol_offsets(spec, slot_in_subframe);
    const auto cps = compute_normal_cp_lengths(spec, slot_in_subframe);
    const double dt_samples = static_cast<double>((offs[p1->symbol_idx] + cps[p1->symbol_idx]) -
                                                  (offs[p0->symbol_idx] + cps[p0->symbol_idx]));
    if (std::norm(rot_acc) <= 1e-20f || !(dt_samples > 0.0)) return;
    const double dphi_rad =
        std::atan2(static_cast<double>(rot_acc.imag()), static_cast<double>(rot_acc.real()));
    const double df_hz = (dphi_rad / (2.0 * std::numbers::pi * dt_samples)) * spec.sample_rate_hz();
    if (std::abs(df_hz) < 0.40 * spec.sample_rate_hz() / dt_samples) {
        sync.freq_error_hz += df_hz;
        dsp::frequency_shift_inplace(
            sync.cfo_corrected_slot, -2.0 * std::numbers::pi * df_hz / spec.sample_rate_hz(), 0.0);
    }
}

} // namespace

Result<SlotSyncResult> acquire_slot_sync(std::span<const ComplexF> iq, const SlotGridSpec& spec,
                                         std::size_t slot_in_subframe, std::size_t alloc_sc_start,
                                         std::size_t alloc_sc_count,
                                         std::span<const DmrsSymbolPilot> dmrs_pilots,
                                         dsp::IFftBackend& fft) {
    if (!is_valid_sync_spec(spec)) {
        return make_error(ErrorCode::InvalidArgument, "Invalid 3GPP SlotGridSpec for slot sync");
    }
    const std::size_t slot_len = slot_total_samples(spec, slot_in_subframe);
    if (iq.size() < slot_len) {
        return make_error(ErrorCode::InvalidArgument,
                          "Capture buffer shorter than one 3GPP slot (" +
                              std::to_string(slot_len) + " samples required)");
    }
    for (const auto& s : iq) {
        if (!std::isfinite(s.real()) || !std::isfinite(s.imag())) {
            return make_error(ErrorCode::InvalidArgument,
                              "Non-finite IQ samples in 3GPP slot capture");
        }
    }

    SlotSyncResult sync;
    find_active_envelope(iq, slot_len, sync.active_burst_start, sync.active_burst_len);
    // Allow up to one slot pre-margin so end-of-slot bursts (SRS, Short PUCCH F0/F2) keep sym 0..11.
    const std::size_t raw_base =
        (sync.active_burst_start > slot_len) ? (sync.active_burst_start - slot_len) : 0;
    const std::size_t search_base = (raw_base + slot_len <= iq.size()) ? raw_base : 0;
    const std::size_t search_avail = std::min(iq.size() - search_base, 3 * slot_len + spec.n_fft);
    const auto active_span = iq.subspan(search_base, search_avail);

    std::vector<std::size_t> cands;
    const double frac_cfo_hz =
        estimate_cp_cfo_and_peaks(active_span, spec, slot_in_subframe, cands);
    std::vector<ComplexF> derot(active_span.begin(), active_span.end());
    dsp::frequency_shift_inplace(
        derot, -2.0 * std::numbers::pi * frac_cfo_hz / spec.sample_rate_hz(), 0.0);

    const std::size_t max_start = derot.size() - slot_len;
    const std::size_t uni_step =
        std::max<std::size_t>(std::max<std::size_t>(4, (144 * spec.n_fft) / 2048), spec.n_fft / 12);
    for (std::size_t pos = 0; pos <= max_start; pos += uni_step) cands.push_back(pos);

    std::size_t best_pos = 0;
    int best_icfo = 0;
    double best_score = -1.0;
    if (!dmrs_pilots.empty()) {
        refine_pilot_timing_and_icfo(spec, derot, slot_len, slot_in_subframe, alloc_sc_start,
                                     alloc_sc_count, dmrs_pilots, cands, best_pos, best_icfo,
                                     best_score, fft);
    }

    sync.slot_start_sample = search_base + best_pos;
    sync.freq_error_hz = frac_cfo_hz + static_cast<double>(best_icfo) * spec.scs_hz;
    sync.correlation_metric = std::max(0.0, best_score);
    sync.cfo_corrected_slot.assign(
        iq.begin() + static_cast<std::ptrdiff_t>(sync.slot_start_sample),
        iq.begin() + static_cast<std::ptrdiff_t>(sync.slot_start_sample + slot_len));
    dsp::frequency_shift_inplace(
        sync.cfo_corrected_slot,
        -2.0 * std::numbers::pi * sync.freq_error_hz / spec.sample_rate_hz(), 0.0);

    polish_inter_dmrs_cfo(spec, slot_in_subframe, alloc_sc_start, dmrs_pilots, sync, fft);
    return sync;
}

} // namespace astrolabe::standards::threegpp
