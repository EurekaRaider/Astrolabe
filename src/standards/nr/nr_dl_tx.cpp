#include "nr_internal.hpp"

#include <astrolabe/standards/3gpp/sequences.hpp>

#include <algorithm>
#include <array>
#include <cmath>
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
                                             std::vector<std::uint8_t>& occupied,
                                             const NrResolvedConfig& cfg,
                                             std::size_t l0,
                                             std::size_t i_ssb_bar) {
    const std::size_t n_sc = grid.num_subcarriers;
    if (n_sc < 240 || l0 + 4 > grid.num_symbols) return {};
    const std::size_t ssb_sc0 = (n_sc - 240) / 2;
    for (std::size_t l = l0; l < l0 + 4; ++l) {
        for (std::size_t k = 0; k < 240; ++k) occupied[l * n_sc + ssb_sc0 + k] = 1u;
    }

    const auto pss = build_nr_pss_127(cfg.cell_id);
    const auto sss = build_nr_sss_127(cfg.cell_id);
    for (std::size_t n = 0; n < 127; ++n) {
        grid.symbol_row(l0)[ssb_sc0 + 56 + n] = ComplexF(pss[n], 0.0f);
        grid.symbol_row(l0 + 2)[ssb_sc0 + 56 + n] = ComplexF(sss[n], 0.0f);
    }

    // 3GPP TS 38.211 §7.4.1.4.1 PBCH DMRS Gold c_init.
    const std::uint32_t i_ssb = static_cast<std::uint32_t>(i_ssb_bar & 7u) + 1u;
    const std::uint32_t pbch_dmrs_c_init =
        (1u << 11u) * i_ssb * (static_cast<std::uint32_t>(cfg.cell_id / 4u) + 1u) +
        (1u << 6u) * i_ssb + static_cast<std::uint32_t>(cfg.cell_id % 4u);
    const std::size_t v_off = cfg.cell_id % 4;
    const auto pbch_dmrs = threegpp::generate_gold_qpsk(pbch_dmrs_c_init, 144);
    const auto mib_payload = threegpp::generate_gold_bits(0x31B0u + cfg.cell_id, 32);
    auto pbch_coded = nr_polar_encode_with_crc(mib_payload, threegpp::CrcType::Crc24C, 864, 0, true);
    if (!pbch_coded) return std::unexpected(pbch_coded.error());
    // 3GPP TS 38.211 §7.3.3.1: PBCH scrambling sequence c_init = N_ID^cell offset by v * M_bit.
    const auto pbch_gold = threegpp::generate_gold_slice(
        cfg.cell_id, (i_ssb_bar & 7u) * pbch_coded->size(), pbch_coded->size());
    std::vector<std::uint8_t> pbch_scr(pbch_coded->size());
    for (std::size_t i = 0; i < pbch_coded->size(); ++i) {
        pbch_scr[i] = static_cast<std::uint8_t>(((*pbch_coded)[i] ^ pbch_gold[i]) & 1u);
    }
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
                                                 std::vector<std::uint8_t>& occupied,
                                                 const NrResolvedConfig& cfg,
                                                 std::size_t slot_in_frame) {
    const auto starts = nr_ssb_candidate_starts(cfg, slot_in_frame);
    for (std::size_t idx = 0; idx < starts.size(); ++idx) {
        const std::size_t i_ssb = (slot_in_frame == 1 ? 2u : 0u) + idx;
        if (auto r = map_single_nr_ssb(grid, occupied, cfg, starts[idx], i_ssb); !r) {
            return std::unexpected(r.error());
        }
    }
    return {};
}

[[nodiscard]] Result<void> map_nr_coreset0_pdcch(threegpp::ResourceGrid& grid,
                                                 std::vector<std::uint8_t>& occupied,
                                                 const NrResolvedConfig& cfg,
                                                 std::size_t slot_in_frame) {
    const bool is_tm = cfg.dl_profile.starts_with("NR-FR1-TM");
    // TS 38.141-1 §4.9.2.2: NR-FR1-TM* uses a single CCE (6 RBs = 72 subcarriers) for PDCCH.
    const std::size_t pdcch_sc = std::min<std::size_t>(grid.num_subcarriers, is_tm ? 72u : 288u);
    std::size_t data_re = 0;
    for (std::size_t k = 0; k < pdcch_sc; ++k) {
        if ((k % 4) != 1) ++data_re;
    }
    const auto dci_bits = threegpp::generate_gold_bits(0xDC10u + cfg.cell_id, 40);
    // TS 38.212 §7.3.2: PDCCH DCI prepends 24 one-bits during CRC-24C calculation.
    auto dci_coded = nr_polar_encode_with_crc(
        dci_bits, threegpp::CrcType::Crc24C, data_re * 2, cfg.rnti, true, true);
    if (!dci_coded) return std::unexpected(dci_coded.error());
    const auto dci_scr = threegpp::scramble_bits_gold(
        *dci_coded, (static_cast<std::uint32_t>(cfg.rnti) << 16u) + cfg.cell_id);
    auto dci_qpsk = threegpp::modulate_3gpp_bits(dci_scr, threegpp::ModScheme::Qpsk);
    if (!dci_qpsk) return std::unexpected(dci_qpsk.error());
    // 3GPP TS 38.211 §7.4.1.3.1 PDCCH DMRS Gold c_init (symbol l = 0, CRB0-indexed).
    const auto dmrs_qpsk = threegpp::generate_gold_qpsk_slice(
        nr_dmrs_gold_c_init(slot_in_frame, 0, cfg.cell_id, 0), 0, pdcch_sc / 4 + 2);

    auto row0 = grid.symbol_row(0);
    std::size_t d_i = 0;
    std::size_t p_i = 0;
    for (std::size_t k = 0; k < pdcch_sc; ++k) {
        occupied[k] = 1u;
        row0[k] = ((k % 4) == 1) ? dmrs_qpsk[p_i++] : (*dci_qpsk)[d_i++];
    }
    return {};
}

void resolve_nr_pdsch_rb_bounds(const NrResolvedConfig& cfg,
                                std::size_t max_rb,
                                std::size_t& rb_start_out,
                                std::size_t& rb_num_out) noexcept {
    // 3GPP TS 38.141-1 §4.9.2.2: NR-FR1-TM2 and NR-FR1-TM2a allocate a single unboosted PRB.
    const bool is_tm2 = (cfg.dl_profile == "NR-FR1-TM2" || cfg.dl_profile == "NR-FR1-TM2A");
    rb_start_out = std::min(cfg.rb_start, max_rb > 0 ? (max_rb - 1) : 0);
    rb_num_out = is_tm2 ? 1u : std::min(cfg.rb_num, max_rb - rb_start_out);
}

void map_nr_pdsch_dmrs(threegpp::ResourceGrid& grid,
                       std::vector<std::uint8_t>& occupied,
                       const NrResolvedConfig& cfg,
                       std::size_t slot_in_frame,
                       std::size_t rb_start,
                       std::size_t rb_num) {
    const std::size_t n_sc = grid.num_subcarriers;
    const std::size_t sc_lo = std::min(12 * rb_start, n_sc);
    const std::size_t sc_hi = std::min(sc_lo + 12 * rb_num, n_sc);
    for (std::size_t l : {2u, 11u}) {
        // 3GPP TS 38.211 §7.4.1.1.1 PDSCH DMRS Gold c_init indexed from CRB0.
        const auto dmrs_q = threegpp::generate_gold_qpsk_slice(
            nr_dmrs_gold_c_init(slot_in_frame, l, cfg.cell_id, 0), 6 * rb_start, 6 * rb_num + 2);
        auto row = grid.symbol_row(l);
        for (std::size_t sc = sc_lo; sc < sc_hi; ++sc) {
            if (occupied[l * n_sc + sc] != 0u) continue;
            occupied[l * n_sc + sc] = 1u;
            if (((sc - sc_lo) & 1u) == 0u) {
                row[sc] = dmrs_q[(sc - sc_lo) / 2] * 1.41421356f;
            }
        }
    }
}

[[nodiscard]] Result<void> fill_nr_tm_split_pdsch(threegpp::ResourceGrid& grid,
                                                  const std::vector<std::uint8_t>& occupied,
                                                  const NrResolvedConfig& cfg,
                                                  std::size_t sc_lo,
                                                  std::size_t sc_hi,
                                                  std::size_t rb_num,
                                                  std::uint32_t c_init) {
    const std::size_t n_sc = grid.num_subcarriers;
    const bool is_tm32 = (cfg.dl_profile == "NR-FR1-TM3.2");
    const std::size_t n_pri =
        std::max<std::size_t>(1u, is_tm32 ? ((rb_num * 3u + 2u) / 5u) : (rb_num / 2u));
    const std::size_t n_bal = (rb_num > n_pri) ? (rb_num - n_pri) : 0u;
    const double p_pri = is_tm32 ? 0.5011872336 : 0.2511886432; // -3 dB / -6 dB
    const float g_pri = static_cast<float>(std::sqrt(p_pri));
    const float g_bal =
        (n_bal > 0)
            ? static_cast<float>(std::sqrt(std::max(
                  0.01, (static_cast<double>(rb_num) - static_cast<double>(n_pri) * p_pri) /
                            static_cast<double>(n_bal))))
            : 1.0f;
    std::size_t pri_res = 0, bal_res = 0;
    for (std::size_t l = 1; l < 14; ++l) {
        for (std::size_t sc = sc_lo; sc < sc_hi; ++sc) {
            if (occupied[l * n_sc + sc] != 0u) continue;
            if (((sc - sc_lo) / 12u) < n_pri) ++pri_res;
            else ++bal_res;
        }
    }
    const auto pri_mod = is_tm32 ? threegpp::ModScheme::Qam16 : threegpp::ModScheme::Qpsk;
    std::vector<ComplexF> pri_syms;
    std::vector<ComplexF> bal_syms;
    if (pri_res > 0) {
        const auto pri_bits =
            threegpp::generate_gold_bits(c_init, pri_res * threegpp::bits_per_symbol(pri_mod));
        auto res = threegpp::modulate_3gpp_bits(pri_bits, pri_mod);
        if (!res) return std::unexpected(res.error());
        pri_syms = std::move(*res);
    }
    if (bal_res > 0) {
        const auto bal_bits = threegpp::generate_gold_bits(c_init ^ 0x5A5Au, bal_res * 2u);
        auto res = threegpp::modulate_3gpp_bits(bal_bits, threegpp::ModScheme::Qpsk);
        if (!res) return std::unexpected(res.error());
        bal_syms = std::move(*res);
    }
    std::size_t p_idx = 0, b_idx = 0;
    for (std::size_t l = 1; l < 14; ++l) {
        auto row = grid.symbol_row(l);
        for (std::size_t sc = sc_lo; sc < sc_hi; ++sc) {
            if (occupied[l * n_sc + sc] != 0u) continue;
            const bool is_pri = (((sc - sc_lo) / 12u) < n_pri);
            row[sc] = is_pri ? (pri_syms[p_idx++] * g_pri) : (bal_syms[b_idx++] * g_bal);
        }
    }
    return {};
}

[[nodiscard]] Result<void> fill_nr_pdsch_grid(threegpp::ResourceGrid& grid,
                                              const std::vector<std::uint8_t>& occupied,
                                              const NrResolvedConfig& cfg,
                                              std::size_t slot_in_frame,
                                              std::size_t rb_start,
                                              std::size_t rb_num) {
    const std::size_t n_sc = grid.num_subcarriers;
    const std::size_t sc_lo = std::min(12 * rb_start, n_sc);
    const std::size_t sc_hi = std::min(sc_lo + 12 * rb_num, n_sc);
    const std::uint32_t c_init =
        (static_cast<std::uint32_t>(cfg.rnti) << 15u) + static_cast<std::uint32_t>(cfg.cell_id);
    if (cfg.dl_profile == "NR-FR1-TM3.2" || cfg.dl_profile == "NR-FR1-TM3.3") {
        return fill_nr_tm_split_pdsch(grid, occupied, cfg, sc_lo, sc_hi, rb_num, c_init);
    }
    std::size_t pdsch_res = 0;
    for (std::size_t l = 1; l < 14; ++l) {
        for (std::size_t sc = sc_lo; sc < sc_hi; ++sc) {
            if (occupied[l * n_sc + sc] == 0u) ++pdsch_res;
        }
    }
    if (pdsch_res == 0) return {};

    const std::size_t qm = threegpp::bits_per_symbol(cfg.mod);
    std::vector<std::uint8_t> scr_bits;
    if (cfg.dl_profile.starts_with("NR-FR1-TM")) {
        scr_bits = threegpp::generate_gold_bits(c_init, pdsch_res * qm);
    } else {
        const auto tb = threegpp::generate_gold_bits(
            0xD500u + static_cast<std::uint32_t>(slot_in_frame), cfg.tbs_bits);
        auto coded = nr_ldpc_encode_tb(tb, pdsch_res * qm, nr_mcs_target_code_rate(cfg), 0, qm);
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
            if (occupied[l * n_sc + sc] != 0u) continue;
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
    const std::size_t slot_in_frame =
        (cfg.slot_idx + slot_offset) % nr_slots_per_frame(cfg.grid.mu);
    threegpp::ResourceGrid grid(14, grid_spec.total_sc());
    std::vector<std::uint8_t> occupied(14 * grid_spec.total_sc(), 0u);
    std::size_t rb_start = 0;
    std::size_t rb_num = 0;
    resolve_nr_pdsch_rb_bounds(cfg, cfg.grid.max_rb, rb_start, rb_num);
    if (!cfg.dl_profile.starts_with("NR-FR1-TM")) {
        if (auto r = map_nr_ssb_candidates(grid, occupied, cfg, slot_in_frame); !r) {
            return std::unexpected(r.error());
        }
    }
    if (auto r = map_nr_coreset0_pdcch(grid, occupied, cfg, slot_in_frame); !r) {
        return std::unexpected(r.error());
    }
    map_nr_pdsch_dmrs(grid, occupied, cfg, slot_in_frame, rb_start, rb_num);
    if (auto r = fill_nr_pdsch_grid(grid, occupied, cfg, slot_in_frame, rb_start, rb_num); !r) {
        return std::unexpected(r.error());
    }
    return threegpp::modulate_slot_grid(
        grid_spec, grid, nr_slot_in_subframe(slot_in_frame, cfg.grid.mu), fft);
}

[[nodiscard]] double compute_nr_dl_occupied_bw_hz(const NrResolvedConfig& cfg,
                                                  std::size_t total_sc) noexcept {
    const bool is_tm = cfg.dl_profile.starts_with("NR-FR1-TM");
    std::size_t rb_start = 0, rb_num = 0;
    resolve_nr_pdsch_rb_bounds(cfg, cfg.grid.max_rb, rb_start, rb_num);
    std::size_t min_sc = 0;
    std::size_t max_sc = std::min<std::size_t>(total_sc, is_tm ? 72u : 288u);
    max_sc = std::max(max_sc, std::min(total_sc, 12u * (rb_start + rb_num)));
    if (!is_tm && total_sc >= 240u) {
        for (std::size_t s = 0; s < cfg.num_slots; ++s) {
            const std::size_t sf = (cfg.slot_idx + s) % nr_slots_per_frame(cfg.grid.mu);
            if (!nr_ssb_candidate_starts(cfg, sf).empty()) {
                max_sc = std::max(max_sc, (total_sc - 240u) / 2u + 240u);
                break;
            }
        }
    }
    return static_cast<double>(max_sc - min_sc) * cfg.grid.scs_hz();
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
    wf.occupied_bw_hz = compute_nr_dl_occupied_bw_hz(cfg, grid_spec.total_sc());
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
