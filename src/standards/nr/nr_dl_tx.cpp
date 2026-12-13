#include "nr_internal.hpp"

#include <astrolabe/standards/3gpp/sequences.hpp>

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace astrolabe::standards::nr {

namespace {

[[nodiscard]] std::array<float, 127> build_nr_pss_127(std::uint16_t cell_id) noexcept {
    // 3GPP TS 38.211 §7.4.2.2.1 length-127 m-sequence PSS.
    std::array<std::uint8_t, 127> x{};
    x[0] = 0; x[1] = 1; x[2] = 1; x[3] = 0; x[4] = 1; x[5] = 1; x[6] = 1;
    for (std::size_t i = 0; i + 7 < 127; ++i) {
        x[i + 7] = static_cast<std::uint8_t>((x[i + 4] ^ x[i]) & 1u);
    }
    const std::size_t m_shift = 43u * (static_cast<std::size_t>(cell_id) % 3u);
    std::array<float, 127> d{};
    for (std::size_t n = 0; n < 127; ++n) {
        d[n] = (x[(n + m_shift) % 127u] != 0u) ? -1.0f : 1.0f;
    }
    return d;
}

[[nodiscard]] std::array<float, 127> build_nr_sss_127(std::uint16_t cell_id) noexcept {
    // 3GPP TS 38.211 §7.4.2.3.1 length-127 Gold/m-sequence SSS.
    std::array<std::uint8_t, 127> x0{};
    std::array<std::uint8_t, 127> x1{};
    x0[0] = 1u;
    x1[0] = 1u;
    for (std::size_t i = 0; i + 7 < 127; ++i) {
        x0[i + 7] = static_cast<std::uint8_t>((x0[i + 4] ^ x0[i]) & 1u);
        x1[i + 7] = static_cast<std::uint8_t>((x1[i + 1] ^ x1[i]) & 1u);
    }
    const std::size_t nid1 = static_cast<std::size_t>(cell_id) / 3u;
    const std::size_t nid2 = static_cast<std::size_t>(cell_id) % 3u;
    const std::size_t m0 = 15u * (nid1 / 112u) + 5u * nid2;
    const std::size_t m1 = nid1 % 112u;
    std::array<float, 127> d{};
    for (std::size_t n = 0; n < 127; ++n) {
        const std::uint8_t bit =
            static_cast<std::uint8_t>((x0[(n + m0) % 127u] ^ x1[(n + m1) % 127u]) & 1u);
        d[n] = (bit != 0u) ? -1.0f : 1.0f;
    }
    return d;
}

// 3GPP TS 38.213 §4.1 FR1 SS/PBCH candidate starting OFDM symbols per slot:
//   - FDD (paired spectrum, Case A / Case C): primary SSB at l0=2 in slot 0.
//   - TDD 30 kHz (unpaired Case B): {4, 8} in slot 0, {2, 6} in slot 1.
//   - TDD 15/60 kHz (unpaired Case A): {2, 8} in slot 0.
[[nodiscard]] std::vector<std::size_t> nr_ssb_candidate_starts(const NrResolvedConfig& cfg,
                                                               std::size_t slot_in_frame) {
    if (cfg.duplex == NrDuplex::Fdd) {
        return (slot_in_frame == 0) ? std::vector<std::size_t>{2} : std::vector<std::size_t>{};
    }
    if (cfg.grid.scs_khz == 30) {
        if (slot_in_frame == 0) return {4, 8};
        if (slot_in_frame == 1) return {2, 6};
        return {};
    }
    return (slot_in_frame == 0) ? std::vector<std::size_t>{2, 8} : std::vector<std::size_t>{};
}

[[nodiscard]] Result<void> map_single_nr_ssb(threegpp::ResourceGrid& grid,
                                             std::vector<std::vector<bool>>& occupied,
                                             const NrResolvedConfig& cfg,
                                             std::size_t l0) {
    if (grid.num_subcarriers < 240 || l0 + 4 > grid.num_symbols) return {};
    const std::size_t ssb_sc0 = (grid.num_subcarriers - 240) / 2;
    for (std::size_t l = l0; l < l0 + 4; ++l) {
        for (std::size_t k = 0; k < 240; ++k) occupied[l][ssb_sc0 + k] = true;
    }

    const auto pss = build_nr_pss_127(cfg.cell_id);
    const auto sss = build_nr_sss_127(cfg.cell_id);
    for (std::size_t n = 0; n < 127; ++n) {
        grid.symbol_row(l0)[ssb_sc0 + 56 + n] = ComplexF(pss[n], 0.0f);
        grid.symbol_row(l0 + 2)[ssb_sc0 + 56 + n] = ComplexF(sss[n], 0.0f);
    }

    const std::size_t v_off = cfg.cell_id % 4;
    const auto pbch_dmrs = threegpp::generate_gold_qpsk(0xB0C4u + cfg.cell_id, 144);
    const auto mib_payload = threegpp::generate_gold_bits(0x31B0u + cfg.cell_id, 32);
    auto pbch_coded = nr_polar_encode_with_crc(mib_payload, threegpp::CrcType::Crc24C, 864);
    if (!pbch_coded) return std::unexpected(pbch_coded.error());
    const auto pbch_scr = threegpp::scramble_bits_gold(*pbch_coded, cfg.cell_id);
    auto pbch_qpsk = threegpp::modulate_3gpp_bits(pbch_scr, threegpp::ModScheme::Qpsk);
    if (!pbch_qpsk) return std::unexpected(pbch_qpsk.error());

    std::size_t p_idx = 0;
    std::size_t d_idx = 0;
    for (std::size_t sym_rel : {1u, 2u, 3u}) {
        auto row = grid.symbol_row(l0 + sym_rel);
        for (std::size_t k = 0; k < 240; ++k) {
            if (sym_rel == 2 && k >= 48 && k < 192) continue;
            if ((k % 4) == v_off) row[ssb_sc0 + k] = pbch_dmrs[p_idx++ % pbch_dmrs.size()];
            else if (d_idx < pbch_qpsk->size()) row[ssb_sc0 + k] = (*pbch_qpsk)[d_idx++];
        }
    }
    return {};
}

[[nodiscard]] Result<void> map_nr_ssb_candidates(threegpp::ResourceGrid& grid,
                                                 std::vector<std::vector<bool>>& occupied,
                                                 const NrResolvedConfig& cfg,
                                                 std::size_t slot_in_frame) {
    for (std::size_t l0 : nr_ssb_candidate_starts(cfg, slot_in_frame)) {
        if (auto r = map_single_nr_ssb(grid, occupied, cfg, l0); !r) {
            return std::unexpected(r.error());
        }
    }
    return {};
}

[[nodiscard]] Result<void> map_nr_coreset0_pdcch(threegpp::ResourceGrid& grid,
                                                 std::vector<std::vector<bool>>& occupied,
                                                 const NrResolvedConfig& cfg,
                                                 std::size_t slot_idx) {
    const std::size_t pdcch_sc = std::min<std::size_t>(grid.num_subcarriers, 288);
    std::size_t data_re = 0;
    for (std::size_t k = 0; k < pdcch_sc; ++k) {
        if ((k % 4) != 1) ++data_re;
    }
    const auto dci_bits = threegpp::generate_gold_bits(0xDC10u + cfg.cell_id, 40);
    auto dci_coded =
        nr_polar_encode_with_crc(dci_bits, threegpp::CrcType::Crc24C, data_re * 2, cfg.rnti);
    if (!dci_coded) return std::unexpected(dci_coded.error());
    const auto dci_scr = threegpp::scramble_bits_gold(
        *dci_coded, (static_cast<std::uint32_t>(cfg.rnti) << 16u) + cfg.cell_id);
    auto dci_qpsk = threegpp::modulate_3gpp_bits(dci_scr, threegpp::ModScheme::Qpsk);
    if (!dci_qpsk) return std::unexpected(dci_qpsk.error());
    const auto dmrs_qpsk = threegpp::generate_gold_qpsk(
        0xC000u + static_cast<std::uint32_t>(slot_idx) + cfg.cell_id, pdcch_sc / 4 + 2);

    auto row0 = grid.symbol_row(0);
    std::size_t d_i = 0;
    std::size_t p_i = 0;
    for (std::size_t k = 0; k < pdcch_sc; ++k) {
        occupied[0][k] = true;
        row0[k] = ((k % 4) == 1) ? dmrs_qpsk[p_i++] : (*dci_qpsk)[d_i++];
    }
    return {};
}

void map_nr_pdsch_dmrs(threegpp::ResourceGrid& grid,
                       std::vector<std::vector<bool>>& occupied,
                       const NrResolvedConfig& cfg,
                       std::size_t slot_idx,
                       std::size_t sc_lo,
                       std::size_t sc_hi) {
    for (std::size_t l : {2u, 11u}) {
        const auto dmrs_q = threegpp::generate_gold_qpsk(
            0xD115u + static_cast<std::uint32_t>(14 * slot_idx + l) + cfg.cell_id,
            (sc_hi - sc_lo) / 2 + 2);
        auto row = grid.symbol_row(l);
        std::size_t p_i = 0;
        for (std::size_t sc = sc_lo; sc < sc_hi; ++sc) {
            if (occupied[l][sc]) continue;
            occupied[l][sc] = true;
            if (((sc - sc_lo) & 1u) == 0u) row[sc] = dmrs_q[p_i++] * 1.41421356f;
        }
    }
}

[[nodiscard]] Result<void> fill_nr_pdsch_grid(threegpp::ResourceGrid& grid,
                                              const std::vector<std::vector<bool>>& occupied,
                                              const NrResolvedConfig& cfg,
                                              std::size_t slot_idx) {
    const std::size_t sc_lo = 12 * cfg.rb_start;
    const std::size_t sc_hi = sc_lo + 12 * cfg.rb_num;
    std::size_t pdsch_res = 0;
    for (std::size_t l = 1; l < 14; ++l) {
        for (std::size_t sc = sc_lo; sc < sc_hi; ++sc) {
            if (!occupied[l][sc]) ++pdsch_res;
        }
    }
    if (pdsch_res == 0) return {};

    const std::size_t qm = threegpp::bits_per_symbol(cfg.mod);
    // 3GPP TS 38.211 §7.3.1.1 (q = 0): c_init = n_RNTI * 2^15 + N_ID^cell.
    const std::uint32_t c_init =
        (static_cast<std::uint32_t>(cfg.rnti) << 15u) + static_cast<std::uint32_t>(cfg.cell_id);
    std::vector<std::uint8_t> scr_bits;
    if (cfg.dl_profile.rfind("NR-FR1-TM", 0) == 0) {
        scr_bits = threegpp::generate_gold_bits(c_init, pdsch_res * qm);
    } else {
        const auto tb = threegpp::generate_gold_bits(
            0xD500u + static_cast<std::uint32_t>(slot_idx), cfg.tbs_bits);
        const double nom_r =
            static_cast<double>(cfg.tbs_bits) / static_cast<double>(pdsch_res * qm);
        auto coded = nr_ldpc_encode_tb(tb, pdsch_res * qm, nom_r, 0);
        if (!coded) return std::unexpected(coded.error());
        scr_bits = threegpp::scramble_bits_gold(*coded, c_init);
    }
    auto pdsch_syms = threegpp::modulate_3gpp_bits(scr_bits, cfg.mod);
    if (!pdsch_syms) return std::unexpected(pdsch_syms.error());

    const bool boost_alt = (cfg.dl_profile == "NR-FR1-TM1.2");
    std::size_t idx = 0;
    for (std::size_t l = 1; l < 14; ++l) {
        auto row = grid.symbol_row(l);
        for (std::size_t sc = sc_lo; sc < sc_hi; ++sc) {
            if (occupied[l][sc]) continue;
            const float gain = boost_alt ? ((((sc / 12) & 1u) != 0u) ? 0.7079f : 1.4125f) : 1.0f;
            row[sc] = (*pdsch_syms)[idx++] * gain;
        }
    }
    return {};
}

[[nodiscard]] Result<std::vector<ComplexF>> synthesize_nr_dl_slot(
    const threegpp::SlotGridSpec& grid_spec,
    const NrResolvedConfig& cfg,
    std::size_t slot_offset,
    dsp::IFftBackend& fft) {
    const std::size_t slot_abs = cfg.slot_idx + slot_offset;
    threegpp::ResourceGrid grid(14, grid_spec.total_sc());
    std::vector<std::vector<bool>> occupied(14, std::vector<bool>(grid_spec.total_sc(), false));
    if (auto r = map_nr_ssb_candidates(grid, occupied, cfg, slot_abs); !r) {
        return std::unexpected(r.error());
    }
    if (auto r = map_nr_coreset0_pdcch(grid, occupied, cfg, slot_abs); !r) {
        return std::unexpected(r.error());
    }
    map_nr_pdsch_dmrs(grid, occupied, cfg, slot_abs, 12 * cfg.rb_start,
                      12 * (cfg.rb_start + cfg.rb_num));
    if (auto r = fill_nr_pdsch_grid(grid, occupied, cfg, slot_abs); !r) {
        return std::unexpected(r.error());
    }
    return threegpp::modulate_slot_grid(grid_spec, grid, slot_abs, fft);
}

} // namespace

Result<IdealBasebandWaveform> generate_nr_downlink(const NrResolvedConfig& cfg,
                                                   dsp::IFftBackend& fft) {
    const auto grid_spec = make_nr_slot_grid(cfg.grid);
    IdealBasebandWaveform wf;
    wf.standard_name = "NR5G";
    wf.description = "NR5G FR1 DL " + cfg.dl_profile + " " + std::to_string(cfg.grid.bw_mhz) +
                     "MHz/" + std::to_string(cfg.grid.scs_khz) + "kHz " +
                     std::string(threegpp::mod_scheme_name(cfg.mod));
    wf.sample_rate_hz = grid_spec.sample_rate_hz();
    wf.occupied_bw_hz = static_cast<double>(cfg.rb_num * 12) * cfg.grid.scs_hz();
    wf.num_channels = 1;

    for (std::size_t s = 0; s < cfg.num_slots; ++s) {
        auto slot_iq = synthesize_nr_dl_slot(grid_spec, cfg, s, fft);
        if (!slot_iq) return std::unexpected(slot_iq.error());
        wf.samples.insert(wf.samples.end(), slot_iq->begin(), slot_iq->end());
    }
    finalize_nr_waveform_unit_rms(wf, 0, cfg.idle_us);
    return wf;
}

} // namespace astrolabe::standards::nr
