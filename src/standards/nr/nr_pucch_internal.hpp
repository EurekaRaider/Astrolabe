#pragma once

#include "nr_internal.hpp"

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

namespace astrolabe::standards::nr {

struct NrPucchRxEval {
    bool uci_ok{false};
    double evm_pct{0.0};
    double evm_peak_db{-60.0};
    double phase_err_rms_deg{0.0};
    double phase_err_peak_deg{0.0};
    double ferr_hz{0.0};
    std::vector<ComplexF> const_pts;
    std::vector<ComplexF> synced_slot;
    threegpp::ResourceGrid raw_grid;
};

// Precompute all 14 PUCCH cyclic-shift hopping angles (rad) for one slot in a single Gold pass.
[[nodiscard]] std::array<double, 14> compute_nr_pucch_hop_alphas_rad(std::uint16_t cell_id,
                                                                     std::size_t slot_idx,
                                                                     std::size_t mu = 1);

// 3GPP TS 38.211 §6.3.2.5.1 / §6.3.2.6.1 PUCCH Formats 2/3/4 scrambling c_init.
[[nodiscard]] constexpr std::uint32_t nr_pucch_scrambling_c_init(
    const NrResolvedConfig& cfg) noexcept {
    return (static_cast<std::uint32_t>(cfg.rnti) << 15u) +
           static_cast<std::uint32_t>(cfg.cell_id);
}

[[nodiscard]] inline std::size_t resolve_nr_pucch_n_rb(const NrResolvedConfig& cfg) noexcept {
    const std::size_t max_rb = std::max<std::size_t>(1, cfg.grid.max_rb);
    if (cfg.pucch_format == 2 || cfg.pucch_format == 3) {
        return std::clamp<std::size_t>(cfg.rb_num, 1, std::min<std::size_t>(16, max_rb));
    }
    return 1;
}

[[nodiscard]] inline std::size_t nr_pucch_active_offset_samples(
    const threegpp::SlotGridSpec& grid_spec,
    std::size_t slot_idx,
    int pucch_format) noexcept {
    if (pucch_format != 0 && pucch_format != 2) return 0;
    const auto cps = threegpp::compute_normal_cp_lengths(
        grid_spec, nr_slot_in_subframe(slot_idx, grid_spec.mu));
    std::size_t off = 0;
    for (std::size_t l = 0; l < 12; ++l) off += cps[l] + grid_spec.n_fft;
    return off;
}

// 3GPP TS 38.211 Table 6.3.2.6.3-1 (N_SF=2) and Table 6.3.2.6.3-2 (N_SF=4) block-wise OCC w_n(m).
[[nodiscard]] inline std::array<ComplexF, 4> pucch_f4_occ_weights(
    std::size_t sf, std::size_t occ_idx) noexcept {
    constexpr std::array<std::array<ComplexF, 2>, 2> kOcc2{{
        {{ComplexF{1.0f, 0.0f}, ComplexF{1.0f, 0.0f}}},
        {{ComplexF{1.0f, 0.0f}, ComplexF{-1.0f, 0.0f}}},
    }};
    constexpr std::array<std::array<ComplexF, 4>, 4> kOcc4{{
        {{ComplexF{1.0f, 0.0f}, ComplexF{1.0f, 0.0f}, ComplexF{1.0f, 0.0f}, ComplexF{1.0f, 0.0f}}},
        {{ComplexF{1.0f, 0.0f}, ComplexF{0.0f, -1.0f}, ComplexF{-1.0f, 0.0f}, ComplexF{0.0f, 1.0f}}},
        {{ComplexF{1.0f, 0.0f}, ComplexF{-1.0f, 0.0f}, ComplexF{1.0f, 0.0f}, ComplexF{-1.0f, 0.0f}}},
        {{ComplexF{1.0f, 0.0f}, ComplexF{0.0f, 1.0f}, ComplexF{-1.0f, 0.0f}, ComplexF{0.0f, -1.0f}}},
    }};
    if (sf == 4) return kOcc4[occ_idx % 4u];
    const auto& r = kOcc2[occ_idx % 2u];
    return {{r[0], r[1], ComplexF{0.0f, 0.0f}, ComplexF{0.0f, 0.0f}}};
}

[[nodiscard]] std::vector<std::uint8_t> build_pucch_info_bits(const NrResolvedConfig& cfg);

[[nodiscard]] Result<void> tx_nr_pucch_f0(const NrResolvedConfig& cfg,
                                          std::span<const std::uint8_t> uci_info,
                                          std::size_t sc_start, std::size_t m_sc,
                                          threegpp::ResourceGrid& grid, dsp::IFftBackend& fft);
[[nodiscard]] Result<void> tx_nr_pucch_f1(const NrResolvedConfig& cfg,
                                          std::span<const std::uint8_t> uci_info,
                                          std::size_t sc_start, std::size_t m_sc,
                                          threegpp::ResourceGrid& grid, dsp::IFftBackend& fft);

[[nodiscard]] Result<NrPucchRxEval> rx_nr_pucch_f0(std::span<const ComplexF> iq,
                                                   const threegpp::SlotGridSpec& grid_spec,
                                                   const NrResolvedConfig& cfg,
                                                   std::span<const std::uint8_t> expected_uci,
                                                   std::size_t sc_start, std::size_t m_sc,
                                                   dsp::IFftBackend& fft);
[[nodiscard]] Result<NrPucchRxEval> rx_nr_pucch_f1(std::span<const ComplexF> iq,
                                                   const threegpp::SlotGridSpec& grid_spec,
                                                   const NrResolvedConfig& cfg,
                                                   std::span<const std::uint8_t> expected_uci,
                                                   std::size_t sc_start, std::size_t m_sc,
                                                   dsp::IFftBackend& fft);

} // namespace astrolabe::standards::nr
