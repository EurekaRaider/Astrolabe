#pragma once

#include <astrolabe/core/types.hpp>
#include <astrolabe/dsp/fft.hpp>
#include <astrolabe/standards/3gpp/modulation_llr.hpp>
#include <astrolabe/standards/3gpp/ofdm_grid.hpp>

#include <array>
#include <cstddef>
#include <span>
#include <vector>

namespace astrolabe::standards::threegpp {

struct DmrsSymbolPilot {
    std::size_t symbol_idx{0};
    std::size_t sc_offset{0};  // Subcarrier start offset inside allocation (0 or 1 for comb-2)
    std::size_t sc_stride{1};  // 1 = full-density, 2 = comb-2 (Type 1), etc.
    std::vector<ComplexF> ref_symbols;
    // Optional explicit subcarrier offsets in [0, alloc_sc_count) for irregular pilot combs
    // (e.g., 5G NR DMRS Configuration Type 2 {0, 1, 6, 7} per PRB).
    std::vector<std::size_t> custom_rel_scs{};

    [[nodiscard]] bool valid_pattern() const noexcept {
        if (ref_symbols.empty()) return false;
        return custom_rel_scs.empty() ? (sc_stride > 0)
                                      : (custom_rel_scs.size() == ref_symbols.size());
    }

    [[nodiscard]] std::size_t rel_sc_at(std::size_t m) const noexcept {
        return (m < custom_rel_scs.size()) ? custom_rel_scs[m] : (sc_offset + m * sc_stride);
    }
};

struct SlotSyncResult {
    std::size_t slot_start_sample{0};
    std::size_t active_burst_start{0};
    std::size_t active_burst_len{0};
    double freq_error_hz{0.0};
    double correlation_metric{0.0};
    std::vector<ComplexF> cfo_corrected_slot;
};

struct SlotSyncCandidate {
    std::size_t slot_idx{0};
    std::size_t slot_in_subframe{0};
    std::span<const DmrsSymbolPilot> dmrs_pilots;
};

struct MultiSlotSyncResult {
    SlotSyncResult sync;
    std::size_t best_slot_idx{0};
};

// Two-stage blind/assisted 3GPP slot timing + CFO acquisition:
//   1. Active burst gating + CP cyclic autocorrelation for fractional CFO & coarse symbol grid.
//   2. Frequency-domain correlation against `dmrs_pilots` across candidate offsets & integer CFO.
[[nodiscard]] Result<SlotSyncResult> acquire_slot_sync(
    std::span<const ComplexF> iq,
    const SlotGridSpec& spec,
    std::size_t slot_in_subframe,
    std::size_t alloc_sc_start,
    std::size_t alloc_sc_count,
    std::span<const DmrsSymbolPilot> dmrs_pilots,
    dsp::IFftBackend& fft);

// Multi-slot timing + CFO acquisition that shares active-envelope detection and CP autocorrelation
// prefix tables across all candidate slot hypotheses before pilot disambiguation.
[[nodiscard]] Result<MultiSlotSyncResult> acquire_multi_slot_sync(
    std::span<const ComplexF> iq,
    const SlotGridSpec& spec,
    std::size_t alloc_sc_start,
    std::size_t alloc_sc_count,
    std::span<const SlotSyncCandidate> candidates,
    double early_lock_corr,
    dsp::IFftBackend& fft);

struct AnnexFEvmConfig {
    std::size_t slot_in_subframe{0};
    std::size_t alloc_sc_start{0};
    std::size_t alloc_sc_count{12};
    ModScheme mod_scheme{ModScheme::Qpsk};
    bool transform_precoding{false};
    bool enable_ptrs_cpe{false};
    std::vector<DmrsSymbolPilot> dmrs_pilots;
    std::vector<std::size_t> data_symbol_indices;
    // Optional per-data-symbol bitmask of subcarriers inside [0, alloc_sc_count) carrying data
    // (empty = all subcarriers in [0, alloc_sc_count) carry data).
    std::vector<std::vector<bool>> data_sc_masks;
    bool is_lte_window{false};  // true = TS 36.101 Table F.5.3-1; false = TS 38.101-1 Table F.5.3
    std::size_t post_dft_occ_sf{1};  // 1 = none; 2 or 4 = blockwise post-IDFT OCC despreading
    std::array<ComplexF, 4> post_dft_occ_weights{};
    std::vector<ComplexF> post_dft_sym_derot{};
    std::vector<std::size_t> post_dft_sym_unshift{};
};

struct AnnexFEvmResult {
    double evm_annex_f_rms_pct{0.0}; // max(evm_low_rms_pct, evm_high_rms_pct) per 3GPP Annex F
    double evm_low_rms_pct{0.0};
    double evm_high_rms_pct{0.0};
    double evm_center_rms_pct{0.0};
    double evm_peak_pct{0.0};
    double evm_rms_db{-60.0};
    double evm_peak_db{-60.0};
    double dmrs_evm_rms_pct{0.0};
    double dmrs_evm_peak_db{-60.0};
    double iq_origin_offset_dbc{-80.0};
    double spectral_flatness_db{0.0};
    double phase_error_rms_deg{0.0};
    double phase_error_peak_deg{0.0};
    float post_eq_noise_var{1e-4f};
    std::vector<ComplexF> equalized_data_symbols;
    ResourceGrid center_raw_grid;
    std::vector<ComplexF> channel_est; // Mean channel H[sc] across allocated subcarriers
};

// Evaluate 3GPP TS 36.101 / TS 38.101-1 Annex F High/Low Dual-Window EVM + Center-Window
// equalized symbols for downstream LLR/FEC decoding and constellation visualization.
[[nodiscard]] Result<AnnexFEvmResult> evaluate_slot_annex_f(
    const SlotGridSpec& spec,
    std::span<const ComplexF> synced_slot_iq,
    const AnnexFEvmConfig& cfg,
    dsp::IFftBackend& fft);

} // namespace astrolabe::standards::threegpp
