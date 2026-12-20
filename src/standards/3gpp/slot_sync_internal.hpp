#pragma once

#include <astrolabe/standards/3gpp/annex_f_evm.hpp>

#include <array>
#include <complex>
#include <cstddef>
#include <span>
#include <vector>

namespace astrolabe::standards::threegpp::slot_sync_detail {

struct ScoredPos {
    double score{0.0};
    std::size_t pos{0};
};

struct CpPrefixTables {
    std::vector<std::complex<double>> prod_ps;
    std::vector<double> pwr_ps;

    void build(std::span<const ComplexF> iq, std::size_t n_fft);

    [[nodiscard]] double eval_slot(std::size_t base,
                                   const SlotGridSpec& spec,
                                   const std::array<std::size_t, 14>& offs,
                                   const std::array<std::size_t, 14>& cps,
                                   std::complex<double>& sum_out) const noexcept;
};

[[nodiscard]] std::array<std::size_t, 14> compute_symbol_offsets(
    const SlotGridSpec& spec,
    std::size_t slot_in_subframe) noexcept;

void find_active_envelope(std::span<const ComplexF> iq,
                          std::size_t min_len_samples,
                          std::size_t& start_out,
                          std::size_t& len_out) noexcept;

[[nodiscard]] double estimate_cp_cfo_and_candidates(const CpPrefixTables& tbl,
                                                    std::size_t active_len,
                                                    const SlotGridSpec& spec,
                                                    std::size_t slot_in_subframe,
                                                    std::vector<std::size_t>& cands_out);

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
                                  dsp::IFftBackend& fft);

void polish_inter_dmrs_cfo(const SlotGridSpec& spec,
                           std::size_t slot_in_subframe,
                           std::size_t alloc_sc_start,
                           std::span<const DmrsSymbolPilot> dmrs_pilots,
                           SlotSyncResult& sync,
                           dsp::IFftBackend& fft);

} // namespace astrolabe::standards::threegpp::slot_sync_detail
