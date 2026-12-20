#pragma once

#include <astrolabe/core/types.hpp>
#include <astrolabe/dsp/fft.hpp>

#include <array>
#include <cstddef>
#include <span>
#include <vector>

namespace astrolabe::standards::threegpp {

struct SlotGridSpec {
    std::size_t n_fft{2048};
    double scs_hz{15000.0};
    std::size_t total_rb{100};
    std::size_t symbols_per_slot{14};
    std::size_t mu{0};                  // 0=15kHz, 1=30kHz, 2=60kHz
    bool null_dc_subcarrier{false};     // true for LTE DL; false for LTE UL and 5G NR
    bool half_subcarrier_shift{false};  // true when LTE UL 7.5 kHz shift is enabled

    [[nodiscard]] constexpr double sample_rate_hz() const noexcept {
        return static_cast<double>(n_fft) * scs_hz;
    }

    [[nodiscard]] constexpr std::size_t total_sc() const noexcept {
        return 12 * total_rb;
    }
};

struct ResourceGrid {
    std::size_t num_symbols{0};
    std::size_t num_subcarriers{0};
    std::vector<ComplexF> cells;

    ResourceGrid() = default;
    ResourceGrid(std::size_t syms, std::size_t scs)
        : num_symbols(syms), num_subcarriers(scs), cells(syms * scs, ComplexF{0.0f, 0.0f}) {}

    [[nodiscard]] std::span<ComplexF> symbol_row(std::size_t sym) noexcept {
        return std::span<ComplexF>(cells.data() + sym * num_subcarriers, num_subcarriers);
    }

    [[nodiscard]] std::span<const ComplexF> symbol_row(std::size_t sym) const noexcept {
        return std::span<const ComplexF>(cells.data() + sym * num_subcarriers, num_subcarriers);
    }
};

// Validate 3GPP SlotGridSpec invariants (non-empty RB allocation, exact integer CP lengths).
[[nodiscard]] bool is_valid_slot_grid_spec(const SlotGridSpec& spec) noexcept;

// Compute exact 3GPP normal-CP sample lengths for all symbols in a 14-symbol slot.
[[nodiscard]] std::array<std::size_t, 14> compute_normal_cp_lengths(
    const SlotGridSpec& spec,
    std::size_t slot_in_subframe = 0) noexcept;

// Total time-domain samples in one slot (sum of 14 CP lengths + 14 * n_fft).
[[nodiscard]] std::size_t slot_total_samples(const SlotGridSpec& spec,
                                             std::size_t slot_in_subframe = 0) noexcept;

// 3GPP Annex F EVM window length W (samples) for normal CP:
//   - NR (is_lte == false): TS 38.101-1 Tables F.5.3-1..3 (50% of N_CP_normal).
//   - LTE (is_lte == true): TS 36.101 Table F.5.3-1 ({5, 12, 32, 66, 102, 136}).
[[nodiscard]] std::size_t annex_f_evm_window_samples(const SlotGridSpec& spec,
                                                     bool is_lte = false) noexcept;

// Map a 14-symbol ResourceGrid to unitary time-domain CP-OFDM samples.
[[nodiscard]] Result<std::vector<ComplexF>> modulate_slot_grid(const SlotGridSpec& spec,
                                                               const ResourceGrid& grid,
                                                               std::size_t slot_in_subframe,
                                                               dsp::IFftBackend& fft);

// Demodulate one time-domain slot into a ResourceGrid at `cp_sample_offset` relative to the
// nominal CP midpoint (applying exact phase-slope compensation exp(-j 2*pi*k*delta/N_fft)).
[[nodiscard]] Result<ResourceGrid> demodulate_slot_grid(const SlotGridSpec& spec,
                                                        std::span<const ComplexF> slot_iq,
                                                        std::size_t slot_in_subframe,
                                                        int cp_sample_offset,
                                                        dsp::IFftBackend& fft,
                                                        ComplexF* out_avg_dc_bin = nullptr);

// Unitary DFT-s-OFDM transform precoder (1/sqrt(M) * DFT_M) and inverse (sqrt(M) * IDFT_M).
[[nodiscard]] Result<std::vector<ComplexF>> transform_precode(std::span<const ComplexF> syms,
                                                              dsp::IFftBackend& fft);
[[nodiscard]] Result<void> transform_deprecode_into(std::span<const ComplexF> subcs,
                                                    std::vector<ComplexF>& out,
                                                    dsp::IFftBackend& fft);
[[nodiscard]] Result<std::vector<ComplexF>> transform_deprecode(std::span<const ComplexF> subcs,
                                                                dsp::IFftBackend& fft);

} // namespace astrolabe::standards::threegpp
