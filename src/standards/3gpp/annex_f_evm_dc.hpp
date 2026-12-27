#pragma once

#include <astrolabe/standards/3gpp/annex_f_evm.hpp>

#include <cstddef>
#include <span>
#include <vector>

namespace astrolabe::standards::threegpp::annex_f_detail {

[[nodiscard]] double estimate_sc_phase_slope(std::span<const std::size_t> pos,
                                             std::span<const ComplexF> h_vals,
                                             double* out_h2_sum = nullptr) noexcept;

void interpolate_pilot_row(std::vector<std::size_t>& known_pos,
                           std::vector<ComplexF>& known_ref,
                           std::vector<ComplexF>& known_h,
                           std::size_t alloc_sc_count,
                           std::vector<ComplexF>& h_alloc);

[[nodiscard]] ComplexF estimate_pilot_dc_seed(const SlotGridSpec& spec,
                                              const ResourceGrid& raw_grid,
                                              const AnnexFEvmConfig& cfg);

void accumulate_pilot_dc_contribution(const SlotGridSpec& spec,
                                      const AnnexFEvmConfig& cfg,
                                      std::span<const std::size_t> pilot_syms,
                                      const std::vector<std::vector<ComplexF>>& pilot_h,
                                      ComplexF& mod_dc_sum) noexcept;

void accumulate_data_dc_contribution(const SlotGridSpec& spec,
                                     const AnnexFEvmConfig& cfg,
                                     std::size_t d_idx,
                                     std::span<const ComplexF> h_sym,
                                     std::span<const ComplexF> ideal_syms,
                                     ComplexF cpe_conj,
                                     dsp::IFftBackend& fft,
                                     ComplexF& mod_dc_sum);

} // namespace astrolabe::standards::threegpp::annex_f_detail
