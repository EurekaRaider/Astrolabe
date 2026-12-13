#pragma once

#include <astrolabe/standards/3gpp/annex_f_evm.hpp>

#include <cstddef>
#include <span>
#include <vector>

namespace astrolabe::standards::threegpp::annex_f_detail {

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
