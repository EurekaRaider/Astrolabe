#pragma once

#include "lte_internal.hpp"

#include <astrolabe/standards/3gpp/annex_f_evm.hpp>

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

namespace astrolabe::standards::lte {

enum class LtePucchFam : std::uint8_t { Fmt1 = 0, Fmt2 = 1, Fmt345 = 2 };

struct LtePucchCtx {
    LtePucchFam fam{LtePucchFam::Fmt1};
    std::size_t n_rb{1};
    std::size_t prb0{0};
    std::size_t prb1{0};
    std::size_t sc_start0{0};
    std::size_t sc_start1{0};
    std::size_t m_sc{12};
    std::vector<std::size_t> sync_dmrs_syms;
    std::vector<std::size_t> mod_rs_syms;
    std::vector<std::size_t> data_syms;
    threegpp::ModScheme mod{threegpp::ModScheme::Qpsk};
    std::array<double, 14> alphas_rad{};
    std::array<std::size_t, 14> n_cs_cell{};
    std::array<std::size_t, 14> n_cs_cell_raw{};

    [[nodiscard]] constexpr std::size_t sc_start_for_sym(std::size_t sym_l) const noexcept {
        return (sym_l < 7u) ? sc_start0 : sc_start1;
    }
};

struct LtePucchRxEval {
    bool uci_pass{false};
    double evm_pct{100.0};
    double evm_peak_db{0.0};
    std::vector<ComplexF> const_pts;
    threegpp::ResourceGrid raw_grid;
};

[[nodiscard]] constexpr std::uint32_t lte_pucch_c_init(const LteResolvedConfig& cfg) noexcept {
    const auto sf = static_cast<std::uint32_t>(cfg.subframe_idx % 10u);
    return (((sf + 1u) * (2u * static_cast<std::uint32_t>(cfg.cell_id) + 1u)) << 16u) +
           static_cast<std::uint32_t>(cfg.rnti);
}

// 3GPP TS 36.211 Table 5.5.2.2.1-2 Format 1/1a/1b DFT-3 DMRS OCC.
[[nodiscard]] inline ComplexF pucch_f1_dmrs_occ3(std::size_t occ_idx,
                                                 std::size_t rs_in_slot) noexcept {
    constexpr std::array<std::array<ComplexF, 3>, 3> kDft3{{
        {{{1.0f, 0.0f}, {1.0f, 0.0f}, {1.0f, 0.0f}}},
        {{{1.0f, 0.0f}, {-0.5f, 0.8660254f}, {-0.5f, -0.8660254f}}},
        {{{1.0f, 0.0f}, {-0.5f, -0.8660254f}, {-0.5f, 0.8660254f}}},
    }};
    return kDft3[occ_idx % 3u][rs_in_slot % 3u];
}

[[nodiscard]] LtePucchCtx build_lte_pucch_ctx(const LteResolvedConfig& cfg);
[[nodiscard]] std::vector<std::uint8_t> build_lte_pucch_uci_bits(const LteResolvedConfig& cfg,
                                                                 LtePucchFam fam,
                                                                 std::uint32_t payload);
[[nodiscard]] Result<std::vector<threegpp::DmrsSymbolPilot>> build_lte_pucch_dmrs(
    const LteResolvedConfig& cfg,
    const LtePucchCtx& ctx);

[[nodiscard]] Result<void> tx_lte_pucch_fmt345(const LteResolvedConfig& cfg,
                                               const LtePucchCtx& ctx,
                                               std::span<const std::uint8_t> uci_info,
                                               threegpp::ResourceGrid& grid,
                                               dsp::IFftBackend& fft);

[[nodiscard]] Result<LtePucchRxEval> rx_lte_pucch_fmt345(
    const LteResolvedConfig& cfg,
    const threegpp::SlotGridSpec& grid_spec,
    const LtePucchCtx& ctx,
    std::span<const threegpp::DmrsSymbolPilot> dmrs,
    std::span<const ComplexF> synced_slot,
    dsp::IFftBackend& fft);

} // namespace astrolabe::standards::lte
