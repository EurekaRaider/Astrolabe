#include "slot_sync_internal.hpp"

#include <astrolabe/dsp/simd_ops.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <complex>
#include <cstddef>
#include <numbers>
#include <span>
#include <string>
#include <utility>
#include <vector>

namespace astrolabe::standards::threegpp {

namespace slot_sync_detail {

namespace {

void select_spaced_cp_peaks(std::span<const ScoredPos> scored,
                            std::size_t min_sep_samples,
                            std::size_t max_peaks,
                            std::vector<std::size_t>& top_cp_positions) {
    for (const auto& sp : scored) {
        if (top_cp_positions.size() >= max_peaks) break;
        const bool too_close = std::any_of(
            top_cp_positions.begin(), top_cp_positions.end(), [&](std::size_t p) {
                return (sp.pos > p ? sp.pos - p : p - sp.pos) < min_sep_samples;
            });
        if (!too_close) top_cp_positions.push_back(sp.pos);
    }
}

[[nodiscard]] std::size_t cp_layout_key(const SlotGridSpec& spec,
                                        std::size_t slot_in_subframe) noexcept {
    const std::size_t safe_mu = std::min<std::size_t>(spec.mu, 6);
    if (safe_mu <= 1) return 0;
    const std::size_t slots_per_half_ms = std::size_t{1} << (safe_mu - 1);
    return ((slot_in_subframe % slots_per_half_ms) == 0) ? 0u : 1u;
}

struct CachedCpLayout {
    bool ready{false};
    std::size_t slot_len{0};
    double frac_cfo_hz{0.0};
    std::vector<std::size_t> cands;
    std::vector<ComplexF> derot;
};

void prepare_cp_layout(std::span<const ComplexF> active_span,
                       const CpPrefixTables& tbl,
                       const SlotGridSpec& spec,
                       std::size_t slot_in_subframe,
                       CachedCpLayout& layout) {
    layout.slot_len = slot_total_samples(spec, slot_in_subframe);
    layout.frac_cfo_hz =
        estimate_cp_cfo_and_candidates(tbl, active_span.size(), spec, slot_in_subframe, layout.cands);
    layout.derot.assign(active_span.begin(), active_span.end());
    dsp::frequency_shift_inplace(
        layout.derot, -2.0 * std::numbers::pi * layout.frac_cfo_hz / spec.sample_rate_hz(), 0.0);
    layout.ready = true;
}

} // namespace

void CpPrefixTables::build(std::span<const ComplexF> iq, std::size_t n_fft) {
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

double CpPrefixTables::eval_slot(std::size_t base,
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

std::array<std::size_t, 14> compute_symbol_offsets(const SlotGridSpec& spec,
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
        len_out = std::min(iq.size() - start_out,
                           std::max(min_len_samples, (last_on - safe_first + 3) * blk_samples));
    }
}

double estimate_cp_cfo_and_candidates(const CpPrefixTables& tbl,
                                      std::size_t active_len,
                                      const SlotGridSpec& spec,
                                      std::size_t slot_in_subframe,
                                      std::vector<std::size_t>& cands_out) {
    cands_out.clear();
    const std::size_t slot_len = slot_total_samples(spec, slot_in_subframe);
    if (active_len < slot_len) return 0.0;

    const auto cps = compute_normal_cp_lengths(spec, slot_in_subframe);
    const auto offs = compute_symbol_offsets(spec, slot_in_subframe);
    const std::size_t ref_cp = (spec.symbols_per_slot > 1) ? cps[1] : cps[0];
    const std::size_t max_off = active_len - slot_len;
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
    const std::size_t max_peaks =
        std::clamp<std::size_t>(18 + 3 * (active_len / std::max<std::size_t>(1, slot_len)), 18, 96);
    select_spaced_cp_peaks(scored, std::max<std::size_t>(4, ref_cp / 2), max_peaks, cands_out);

    const std::size_t uni_step =
        std::max<std::size_t>(std::max<std::size_t>(4, (144 * spec.n_fft) / 2048), spec.n_fft / 12);
    for (std::size_t pos = 0; pos <= max_off; pos += uni_step) cands_out.push_back(pos);
    std::sort(cands_out.begin(), cands_out.end());
    cands_out.erase(std::unique(cands_out.begin(), cands_out.end()), cands_out.end());

    if (spec.half_subcarrier_shift) best_corr = -best_corr;
    if (std::norm(best_corr) <= 1e-24) return 0.0;
    return (std::atan2(best_corr.imag(), best_corr.real()) / (2.0 * std::numbers::pi)) *
           spec.scs_hz;
}

[[nodiscard]] double refine_locked_cp_cfo_hz(const CpPrefixTables& tbl,
                                             const SlotGridSpec& spec,
                                             std::size_t slot_in_sf,
                                             std::size_t win_pos,
                                             double initial_cfo_hz) noexcept {
    const auto cps = compute_normal_cp_lengths(spec, slot_in_sf);
    const auto offs = compute_symbol_offsets(spec, slot_in_sf);
    std::complex<double> cp_sum{};
    if (tbl.eval_slot(win_pos, spec, offs, cps, cp_sum) <= 0.15) return initial_cfo_hz;
    if (spec.half_subcarrier_shift) cp_sum = -cp_sum;
    if (std::norm(cp_sum) <= 1e-24) return initial_cfo_hz;
    const double cp_frac_hz =
        (std::atan2(cp_sum.imag(), cp_sum.real()) / (2.0 * std::numbers::pi)) * spec.scs_hz;
    const double k_int = std::round((initial_cfo_hz - cp_frac_hz) / spec.scs_hz);
    return cp_frac_hz + k_int * spec.scs_hz;
}

[[nodiscard]] Result<std::size_t> validate_multi_slot_sync_inputs(
    std::span<const ComplexF> iq,
    const SlotGridSpec& spec,
    std::span<const SlotSyncCandidate> candidates) {
    if (!is_valid_slot_grid_spec(spec) || candidates.empty()) {
        return make_error(ErrorCode::InvalidArgument, "Invalid 3GPP SlotGridSpec for slot sync");
    }
    std::size_t max_slot_len = 0;
    for (const auto& c : candidates) {
        max_slot_len = std::max(max_slot_len, slot_total_samples(spec, c.slot_in_subframe));
    }
    if (iq.size() < max_slot_len) {
        return make_error(ErrorCode::InvalidArgument,
                          "Capture buffer shorter than one 3GPP slot (" +
                              std::to_string(max_slot_len) + " samples required)");
    }
    if (!dsp::all_finite_iq(iq)) {
        return make_error(ErrorCode::InvalidArgument, "Non-finite IQ samples in 3GPP slot capture");
    }
    return max_slot_len;
}

struct WinningSlotLock {
    std::size_t idx{0};
    std::size_t pos{0};
    int icfo{0};
    double score{-2.0};
};

[[nodiscard]] WinningSlotLock select_winning_slot_candidate(
    std::span<const ComplexF> active_span,
    const CpPrefixTables& tbl,
    const SlotGridSpec& spec,
    std::size_t alloc_sc_start,
    std::size_t alloc_sc_count,
    std::span<const SlotSyncCandidate> candidates,
    double early_lock_corr,
    std::array<CachedCpLayout, 2>& layouts,
    dsp::IFftBackend& fft) {
    WinningSlotLock win;
    for (std::size_t i = 0; i < candidates.size(); ++i) {
        const auto& cand = candidates[i];
        auto& lay = layouts[cp_layout_key(spec, cand.slot_in_subframe)];
        if (!lay.ready) prepare_cp_layout(active_span, tbl, spec, cand.slot_in_subframe, lay);
        std::size_t pos = 0;
        int icfo = 0;
        double score = -1.0;
        if (!cand.dmrs_pilots.empty()) {
            refine_pilot_timing_and_icfo(spec, lay.derot, lay.slot_len, cand.slot_in_subframe,
                                         alloc_sc_start, alloc_sc_count, cand.dmrs_pilots,
                                         lay.cands, pos, icfo, score, fft);
        }
        if (score > win.score) {
            win = WinningSlotLock{i, pos, icfo, score};
            if (early_lock_corr > 0.0 && win.score >= early_lock_corr) break;
        }
    }
    return win;
}

} // namespace slot_sync_detail

Result<MultiSlotSyncResult> acquire_multi_slot_sync(std::span<const ComplexF> iq,
                                                    const SlotGridSpec& spec,
                                                    std::size_t alloc_sc_start,
                                                    std::size_t alloc_sc_count,
                                                    std::span<const SlotSyncCandidate> candidates,
                                                    double early_lock_corr,
                                                    dsp::IFftBackend& fft) {
    auto max_len_res = slot_sync_detail::validate_multi_slot_sync_inputs(iq, spec, candidates);
    if (!max_len_res) return std::unexpected(max_len_res.error());
    const std::size_t max_slot_len = *max_len_res;

    std::size_t active_start = 0, active_len = 0;
    slot_sync_detail::find_active_envelope(iq, max_slot_len, active_start, active_len);
    const std::size_t raw_base = (active_start > max_slot_len) ? (active_start - max_slot_len) : 0;
    const std::size_t search_base = (raw_base + max_slot_len <= iq.size()) ? raw_base : 0;
    const std::size_t avail_len = iq.size() - search_base;
    const std::size_t wanted_len =
        std::max(3 * max_slot_len + spec.n_fft, active_len + 2 * max_slot_len);
    const auto active_span =
        iq.subspan(search_base, std::min({avail_len, wanted_len, 42 * max_slot_len}));

    slot_sync_detail::CpPrefixTables tbl;
    tbl.build(active_span, spec.n_fft);
    std::array<slot_sync_detail::CachedCpLayout, 2> layouts{};
    const auto win = slot_sync_detail::select_winning_slot_candidate(
        active_span, tbl, spec, alloc_sc_start, alloc_sc_count, candidates, early_lock_corr,
        layouts, fft);

    const auto& win_cand = candidates[win.idx];
    const auto& win_lay = layouts[slot_sync_detail::cp_layout_key(spec, win_cand.slot_in_subframe)];
    const double locked_cfo_hz = slot_sync_detail::refine_locked_cp_cfo_hz(
        tbl, spec, win_cand.slot_in_subframe, win.pos,
        win_lay.frac_cfo_hz + static_cast<double>(win.icfo) * spec.scs_hz);

    const std::size_t slot_start = search_base + win.pos;
    MultiSlotSyncResult out;
    out.best_slot_idx = win_cand.slot_idx;
    out.sync.active_burst_start = active_start;
    out.sync.active_burst_len = active_len;
    out.sync.slot_start_sample = slot_start;
    out.sync.freq_error_hz = locked_cfo_hz;
    out.sync.correlation_metric = std::max(0.0, win.score);
    out.sync.cfo_corrected_slot.assign(
        iq.begin() + static_cast<std::ptrdiff_t>(slot_start),
        iq.begin() + static_cast<std::ptrdiff_t>(slot_start + win_lay.slot_len));
    dsp::frequency_shift_inplace(
        out.sync.cfo_corrected_slot,
        -2.0 * std::numbers::pi * out.sync.freq_error_hz / spec.sample_rate_hz(), 0.0);
    slot_sync_detail::polish_inter_dmrs_cfo(
        spec, win_cand.slot_in_subframe, alloc_sc_start, win_cand.dmrs_pilots, out.sync, fft);
    return out;
}

Result<SlotSyncResult> acquire_slot_sync(std::span<const ComplexF> iq,
                                         const SlotGridSpec& spec,
                                         std::size_t slot_in_subframe,
                                         std::size_t alloc_sc_start,
                                         std::size_t alloc_sc_count,
                                         std::span<const DmrsSymbolPilot> dmrs_pilots,
                                         dsp::IFftBackend& fft) {
    const std::array<SlotSyncCandidate, 1> single{{
        SlotSyncCandidate{slot_in_subframe, slot_in_subframe, dmrs_pilots},
    }};
    auto res =
        acquire_multi_slot_sync(iq, spec, alloc_sc_start, alloc_sc_count, single, 0.0, fft);
    if (!res) return std::unexpected(res.error());
    return std::move(res->sync);
}

} // namespace astrolabe::standards::threegpp
