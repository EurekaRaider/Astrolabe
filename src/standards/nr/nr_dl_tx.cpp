#include "nr_internal.hpp"

#include <astrolabe/dsp/simd_ops.hpp>
#include <astrolabe/standards/3gpp/sequences.hpp>

#include <algorithm>
#include <array>
#include <cmath>

namespace astrolabe::standards::nr {

namespace {

std::array<float, 127> build_nr_pss_127(std::uint16_t cell_id) noexcept {
    std::array<std::uint8_t, 127> x{};
    x[0] = 0; x[1] = 1; x[2] = 1; x[3] = 0; x[4] = 1; x[5] = 1; x[6] = 1;
    for (std::size_t i = 0; i + 7 < 127; ++i) {
        x[i + 7] = static_cast<std::uint8_t>((x[i + 4] ^ x[i]) & 1u);
    }
    const std::size_t m_shift = 43 * (cell_id % 3);
    std::array<float, 127> d{};
    for (std::size_t n = 0; n < 127; ++n) {
        d[n] = (x[(n + m_shift) % 127] != 0u) ? -1.0f : 1.0f;
    }
    return d;
}

Result<void> map_nr_ssb(threegpp::ResourceGrid& grid,
                        std::vector<std::vector<bool>>& occupied,
                        const NrResolvedConfig& cfg) {
    if (grid.num_subcarriers < 240) return {};
    const std::size_t ssb_sc0 = (grid.num_subcarriers - 240) / 2;
    constexpr std::size_t kL0 = 2;
    for (std::size_t l = kL0; l < kL0 + 4; ++l) {
        for (std::size_t k = 0; k < 240; ++k) occupied[l][ssb_sc0 + k] = true;
    }

    const auto pss = build_nr_pss_127(cfg.cell_id);
    const auto sss_bits = threegpp::generate_gold_bits(0x55500u + cfg.cell_id, 127);
    for (std::size_t n = 0; n < 127; ++n) {
        grid.symbol_row(kL0)[ssb_sc0 + 56 + n] = ComplexF(pss[n], 0.0f);
        grid.symbol_row(kL0 + 2)[ssb_sc0 + 56 + n] = ComplexF(sss_bits[n] ? -1.0f : 1.0f, 0.0f);
    }

    const std::size_t v_off = cfg.cell_id % 4;
    const auto pbch_dmrs = threegpp::generate_gold_qpsk(0xB0C4u + cfg.cell_id, 144);
    const auto mib_payload = threegpp::generate_gold_bits(0x31B0u + cfg.cell_id, 32);
    auto pbch_coded = nr_polar_encode_with_crc(mib_payload, threegpp::CrcType::Crc24C, 864);
    if (!pbch_coded) return std::unexpected(pbch_coded.error());
    const auto pbch_scr = threegpp::scramble_bits_gold(*pbch_coded, cfg.cell_id);
    auto pbch_qpsk = threegpp::modulate_3gpp_bits(pbch_scr, threegpp::ModScheme::Qpsk);
    if (!pbch_qpsk) return std::unexpected(pbch_qpsk.error());

    std::size_t p_idx = 0, d_idx = 0;
    for (std::size_t sym_rel : {1u, 2u, 3u}) {
        auto row = grid.symbol_row(kL0 + sym_rel);
        for (std::size_t k = 0; k < 240; ++k) {
            if (sym_rel == 2 && k >= 48 && k < 192) continue;
            if ((k % 4) == v_off) row[ssb_sc0 + k] = pbch_dmrs[p_idx++ % pbch_dmrs.size()];
            else if (d_idx < pbch_qpsk->size()) row[ssb_sc0 + k] = (*pbch_qpsk)[d_idx++];
        }
    }
    return {};
}

Result<void> map_nr_coreset0_pdcch(threegpp::ResourceGrid& grid,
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
    std::size_t d_i = 0, p_i = 0;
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
            if (((sc - sc_lo) & 1u) == 0) row[sc] = dmrs_q[p_i++] * 1.41421356f;
        }
    }
}

Result<void> fill_nr_pdsch_grid(threegpp::ResourceGrid& grid,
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
    const std::uint32_t c_init = (static_cast<std::uint32_t>(cfg.rnti) << 15u) +
                                 (static_cast<std::uint32_t>(slot_idx & 0x1Fu) << 10u) + cfg.cell_id;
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
            const float gain = boost_alt ? (((sc / 12) & 1u) ? 0.7079f : 1.4125f) : 1.0f;
            row[sc] = (*pdsch_syms)[idx++] * gain;
        }
    }
    return {};
}

Result<std::vector<ComplexF>> synthesize_nr_dl_slot(const threegpp::SlotGridSpec& grid_spec,
                                                    const NrResolvedConfig& cfg,
                                                    std::size_t s,
                                                    dsp::IFftBackend& fft) {
    threegpp::ResourceGrid grid(14, grid_spec.total_sc());
    std::vector<std::vector<bool>> occupied(14, std::vector<bool>(grid_spec.total_sc(), false));
    if (s == 0) {
        if (auto r = map_nr_ssb(grid, occupied, cfg); !r) return std::unexpected(r.error());
    }
    if (auto r = map_nr_coreset0_pdcch(grid, occupied, cfg, s); !r) {
        return std::unexpected(r.error());
    }
    map_nr_pdsch_dmrs(grid, occupied, cfg, s, 12 * cfg.rb_start, 12 * (cfg.rb_start + cfg.rb_num));
    if (auto r = fill_nr_pdsch_grid(grid, occupied, cfg, s); !r) {
        return std::unexpected(r.error());
    }
    return threegpp::modulate_slot_grid(grid_spec, grid, cfg.slot_idx + s, fft);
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

    wf.packet_samples = wf.samples.size();
    const auto st = dsp::compute_power_stats_mw(wf.samples);
    const float inv_rms =
        (st.mean_mw > 1e-20) ? static_cast<float>(1.0 / std::sqrt(st.mean_mw)) : 1.0f;
    for (auto& x : wf.samples) x *= inv_rms;
    const auto nst = dsp::compute_power_stats_mw(wf.samples);
    wf.papr_db = 10.0 * std::log10(std::max(1.0, nst.peak_mw / std::max(1e-12, nst.mean_mw)));
    wf.idle_samples =
        static_cast<std::size_t>(std::round(std::max(0.0, cfg.idle_us) * 1e-6 * wf.sample_rate_hz));
    if (wf.idle_samples > 0) wf.samples.insert(wf.samples.end(), wf.idle_samples, {0.0f, 0.0f});
    return wf;
}

} // namespace astrolabe::standards::nr
