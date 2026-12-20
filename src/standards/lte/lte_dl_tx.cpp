#include "lte_internal.hpp"

#include <astrolabe/standards/3gpp/crc_and_rm.hpp>
#include <astrolabe/standards/3gpp/sequences.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <numbers>
#include <string>
#include <vector>

namespace astrolabe::standards::lte {

namespace {

// 3GPP TS 36.211 §6.11.2.1 length-31 m-sequences mapped {0,1} -> {+1,-1}.
[[nodiscard]] std::array<float, 62> generate_lte_sss_sequence(std::uint16_t cell_id,
                                                              std::size_t sf_idx) noexcept {
    const std::size_t nid2 = cell_id % 3;
    const std::size_t nid1 = cell_id / 3;
    const std::size_t q_prime = nid1 / 30;
    const std::size_t q = (nid1 + (q_prime * (q_prime + 1)) / 2) / 30;
    const std::size_t m_prime = nid1 + (q * (q + 1)) / 2;
    const std::size_t m0 = m_prime % 31;
    const std::size_t m1 = (m0 + (m_prime / 31) + 1) % 31;

    std::array<std::uint8_t, 31> xs{}, xc{}, xz{};
    xs[4] = 1u;
    xc[4] = 1u;
    xz[4] = 1u;
    for (std::size_t i = 0; i < 26; ++i) {
        xs[i + 5] = static_cast<std::uint8_t>((xs[i + 2] ^ xs[i]) & 1u);
        xc[i + 5] = static_cast<std::uint8_t>((xc[i + 3] ^ xc[i]) & 1u);
        xz[i + 5] = static_cast<std::uint8_t>((xz[i + 4] ^ xz[i + 2] ^ xz[i + 1] ^ xz[i]) & 1u);
    }
    auto to_bpsk = [](std::uint8_t b) noexcept -> float { return b ? -1.0f : 1.0f; };

    const bool is_sf5 = ((sf_idx % 10) == 5);
    std::array<float, 62> d{};
    for (std::size_t n = 0; n < 31; ++n) {
        const float s0 = to_bpsk(xs[(n + m0) % 31]);
        const float s1 = to_bpsk(xs[(n + m1) % 31]);
        const float c0 = to_bpsk(xc[(n + nid2) % 31]);
        const float c1 = to_bpsk(xc[(n + nid2 + 3) % 31]);
        const float z0 = to_bpsk(xz[(n + (m0 % 8)) % 31]);
        const float z1 = to_bpsk(xz[(n + (m1 % 8)) % 31]);
        d[2 * n] = (is_sf5 ? s1 : s0) * c0;
        d[2 * n + 1] = (is_sf5 ? s0 : s1) * c1 * (is_sf5 ? z1 : z0);
    }
    return d;
}

void write_pss_symbol(threegpp::ResourceGrid& grid,
                      std::vector<std::uint8_t>& occupied,
                      std::size_t sym_idx,
                      std::uint16_t cell_id) noexcept {
    constexpr std::array<std::size_t, 3> kPssRoots{{25, 29, 34}};
    const std::size_t n_sc = grid.num_subcarriers;
    const std::size_t c0 = n_sc / 2 - 36;
    const std::size_t start_62 = n_sc / 2 - 31;
    for (std::size_t sc = c0; sc < c0 + 72; ++sc) occupied[sym_idx * n_sc + sc] = 1u;

    auto row_pss = grid.symbol_row(sym_idx);
    const double u = static_cast<double>(kPssRoots[cell_id % 3]);
    for (std::size_t n = 0; n < 62; ++n) {
        const double m = (n < 31) ? static_cast<double>(n) : static_cast<double>(n + 1);
        const double ang = -std::numbers::pi * u * m * (m + 1.0) / 63.0;
        row_pss[start_62 + n] =
            ComplexF(static_cast<float>(std::cos(ang)), static_cast<float>(std::sin(ang)));
    }
}

void write_sss_symbol(threegpp::ResourceGrid& grid,
                      std::vector<std::uint8_t>& occupied,
                      std::size_t sym_idx,
                      std::uint16_t cell_id,
                      std::size_t sf_idx) noexcept {
    const std::size_t n_sc = grid.num_subcarriers;
    const std::size_t c0 = n_sc / 2 - 36;
    const std::size_t start_62 = n_sc / 2 - 31;
    for (std::size_t sc = c0; sc < c0 + 72; ++sc) occupied[sym_idx * n_sc + sc] = 1u;

    const auto sss = generate_lte_sss_sequence(cell_id, sf_idx);
    auto row_sss = grid.symbol_row(sym_idx);
    for (std::size_t n = 0; n < 62; ++n) row_sss[start_62 + n] = ComplexF{sss[n], 0.0f};
}

void map_lte_pss_sss(threegpp::ResourceGrid& grid,
                     std::vector<std::uint8_t>& occupied,
                     const LteResolvedConfig& cfg,
                     std::size_t sf_idx) noexcept {
    if (grid.num_subcarriers < 72) return;
    if (cfg.duplex == LteDuplex::Fdd) {
        if ((sf_idx % 5) != 0) return;
        write_sss_symbol(grid, occupied, 5, cfg.cell_id, sf_idx);
        write_pss_symbol(grid, occupied, 6, cfg.cell_id);
        return;
    }
    if ((sf_idx % 5) == 0) write_sss_symbol(grid, occupied, 13, cfg.cell_id, sf_idx);
    if ((sf_idx % 5) == 1) write_pss_symbol(grid, occupied, 2, cfg.cell_id);
}

void map_lte_crs(threegpp::ResourceGrid& grid,
                 std::vector<std::uint8_t>& occupied,
                 std::uint16_t cell_id,
                 std::size_t sf_idx) {
    const std::size_t n_sc = grid.num_subcarriers;
    const std::size_t n_rb = n_sc / 12;
    const std::size_t v_shift = cell_id % 6;
    for (std::size_t sym : {0u, 4u, 7u, 11u}) {
        const std::size_t slot_ns = 2 * (sf_idx % 10) + (sym >= 7 ? 1 : 0);
        const std::size_t l_in_slot = sym % 7;
        const std::uint32_t c_init =
            ((1u << 10u) * static_cast<std::uint32_t>(7 * (slot_ns + 1) + l_in_slot + 1) *
             static_cast<std::uint32_t>(2 * cell_id + 1)) +
            static_cast<std::uint32_t>(2 * cell_id) + 1u;
        const auto crs_qpsk = threegpp::generate_gold_qpsk_slice(c_init, 110 - n_rb, 2 * n_rb);
        const std::size_t v_off = (l_in_slot == 0) ? 0 : 3;
        auto row = grid.symbol_row(sym);
        for (std::size_t m = 0; m < 2 * n_rb; ++m) {
            const std::size_t sc = 6 * m + ((v_off + v_shift) % 6);
            if (sc >= n_sc) continue;
            row[sc] = crs_qpsk[m];
            occupied[sym * n_sc + sc] = 1u;
        }
    }
}

[[nodiscard]] Result<void> map_lte_pdcch(threegpp::ResourceGrid& grid,
                                         std::vector<std::uint8_t>& occupied,
                                         const LteResolvedConfig& cfg,
                                         std::size_t sf_idx) {
    std::size_t pdcch_res = 0;
    for (std::size_t sc = 0; sc < grid.num_subcarriers; ++sc) {
        if (occupied[sc] == 0u) ++pdcch_res;
    }
    if (pdcch_res == 0) return {};

    const auto dci_payload = threegpp::generate_gold_bits(0xDC10u + cfg.cell_id, 28);
    const auto dci_crc = threegpp::append_crc_bits(dci_payload, threegpp::CrcType::Crc16, cfg.rnti);
    auto dci_coded = lte_tbcc_encode_ratematch(dci_crc, pdcch_res * 2);
    if (!dci_coded) return std::unexpected(dci_coded.error());
    const auto dci_scr = threegpp::scramble_bits_gold(
        *dci_coded, (static_cast<std::uint32_t>(sf_idx % 10) << 9u) + cfg.cell_id);
    auto dci_syms = threegpp::modulate_3gpp_bits(dci_scr, threegpp::ModScheme::Qpsk);
    if (!dci_syms) return std::unexpected(dci_syms.error());

    auto row0 = grid.symbol_row(0);
    std::size_t idx = 0;
    for (std::size_t sc = 0; sc < grid.num_subcarriers; ++sc) {
        if (occupied[sc] != 0u) continue;
        row0[sc] = (*dci_syms)[idx++];
        occupied[sc] = 1u;
    }
    return {};
}

[[nodiscard]] Result<void> map_lte_pbch(threegpp::ResourceGrid& grid,
                                        std::vector<std::uint8_t>& occupied,
                                        const LteResolvedConfig& cfg,
                                        std::size_t sf_idx) {
    const std::size_t n_sc = grid.num_subcarriers;
    if ((sf_idx % 10) != 0 || n_sc < 72) return {};
    const std::size_t c0 = n_sc / 2 - 36;
    const std::size_t crs_mod3 = cfg.cell_id % 3;
    for (std::size_t l : {7u, 8u}) {
        for (std::size_t sc = c0; sc < c0 + 72; ++sc) {
            if ((sc % 3) == crs_mod3) occupied[l * n_sc + sc] = 1u;
        }
    }
    std::size_t pbch_res = 0;
    for (std::size_t l = 7; l <= 10; ++l) {
        for (std::size_t sc = c0; sc < c0 + 72; ++sc) {
            if (occupied[l * n_sc + sc] == 0u) ++pbch_res;
        }
    }
    if (pbch_res == 0) return {};

    const auto mib = threegpp::generate_gold_bits(0x4D4942u + cfg.cell_id, 24);
    const auto mib_crc = threegpp::append_crc_bits(mib, threegpp::CrcType::Crc16);
    auto pbch_coded = lte_tbcc_encode_ratematch(mib_crc, pbch_res * 2);
    if (!pbch_coded) return std::unexpected(pbch_coded.error());
    const auto pbch_scr = threegpp::scramble_bits_gold(*pbch_coded, cfg.cell_id);
    auto pbch_qpsk = threegpp::modulate_3gpp_bits(pbch_scr, threegpp::ModScheme::Qpsk);
    if (!pbch_qpsk) return std::unexpected(pbch_qpsk.error());

    std::size_t idx = 0;
    for (std::size_t l = 7; l <= 10; ++l) {
        auto row = grid.symbol_row(l);
        for (std::size_t sc = c0; sc < c0 + 72; ++sc) {
            if (occupied[l * n_sc + sc] != 0u) continue;
            row[sc] = (*pbch_qpsk)[idx++];
            occupied[l * n_sc + sc] = 1u;
        }
    }
    return {};
}

[[nodiscard]] std::vector<float> build_etm_rb_gains(const LteResolvedConfig& cfg,
                                                    std::size_t rb_start,
                                                    std::size_t rb_count) {
    std::vector<float> gains(rb_count, 1.0f);
    if (cfg.dl_profile != "ETM_1.2" && cfg.dl_profile != "ETM_3.2") return gains;
    double pwr_sum = 0.0;
    for (std::size_t i = 0; i < rb_count; ++i) {
        const std::size_t rb = rb_start + i;
        // TS 36.141 §6.1.1.2 E-TM1.2 (+3 dB boosted vs de-boosted) normalized to exact unit mean power.
        const double p_lin =
            (cfg.dl_profile == "ETM_1.2") ? (((rb % 5) < 2) ? 2.0 : (1.0 / 3.0))
                                          : ((rb & 1u) ? 0.5 : 2.0);
        gains[i] = static_cast<float>(std::sqrt(p_lin));
        pwr_sum += p_lin;
    }
    const float norm =
        (pwr_sum > 1e-12) ? static_cast<float>(std::sqrt(static_cast<double>(rb_count) / pwr_sum)) : 1.0f;
    for (float& g : gains) g *= norm;
    return gains;
}

[[nodiscard]] Result<void> fill_lte_pdsch_grid(threegpp::ResourceGrid& grid,
                                               const std::vector<std::uint8_t>& occupied,
                                               const LteResolvedConfig& cfg,
                                               std::size_t sf) {
    const std::size_t n_sc = grid.num_subcarriers;
    const std::size_t eff_rb_num = (cfg.dl_profile == "ETM_2") ? 1u : cfg.rb_num;
    const std::size_t sc_lo = std::min(12 * cfg.rb_start, n_sc);
    const std::size_t sc_hi = std::min(n_sc, sc_lo + 12 * eff_rb_num);
    std::size_t pdsch_res = 0;
    for (std::size_t l = 1; l < 14; ++l) {
        for (std::size_t sc = sc_lo; sc < sc_hi; ++sc) {
            if (occupied[l * n_sc + sc] == 0u) ++pdsch_res;
        }
    }
    if (pdsch_res == 0) return {};

    const std::size_t qm = threegpp::bits_per_symbol(cfg.mod);
    const std::uint32_t c_init = (static_cast<std::uint32_t>(cfg.rnti) << 14u) +
                                 (static_cast<std::uint32_t>(sf % 10) << 9u) + cfg.cell_id;
    std::vector<std::uint8_t> scr_bits;
    if (cfg.dl_profile.rfind("ETM", 0) == 0) {
        scr_bits = threegpp::generate_gold_bits(c_init, pdsch_res * qm);
    } else {
        const auto tb = threegpp::generate_gold_bits(
            0xD100u + static_cast<std::uint32_t>(sf % 10), cfg.tbs_bits);
        auto coded = (cfg.tbs_bits > 6120)
                         ? lte_turbo_encode_segmented_tb(tb, pdsch_res * qm, 0, qm)
                         : lte_turbo_encode_tb(tb, pdsch_res * qm, 0);
        if (!coded) return std::unexpected(coded.error());
        scr_bits = threegpp::scramble_bits_gold(*coded, c_init);
    }
    auto pdsch_syms = threegpp::modulate_3gpp_bits(scr_bits, cfg.mod);
    if (!pdsch_syms) return std::unexpected(pdsch_syms.error());

    const auto rb_gains = build_etm_rb_gains(cfg, cfg.rb_start, eff_rb_num);
    std::size_t idx = 0;
    for (std::size_t l = 1; l < 14; ++l) {
        auto row = grid.symbol_row(l);
        for (std::size_t sc = sc_lo; sc < sc_hi; ++sc) {
            if (occupied[l * n_sc + sc] != 0u) continue;
            const std::size_t rel_rb = (sc - sc_lo) / 12;
            row[sc] = (*pdsch_syms)[idx++] * rb_gains[rel_rb];
        }
    }
    return {};
}

[[nodiscard]] Result<std::vector<ComplexF>> synthesize_lte_dl_subframe(
    const threegpp::SlotGridSpec& grid_spec,
    const LteResolvedConfig& cfg,
    std::size_t sf,
    dsp::IFftBackend& fft) {
    threegpp::ResourceGrid grid(14, grid_spec.total_sc());
    std::vector<std::uint8_t> occupied(14 * grid_spec.total_sc(), 0u);
    map_lte_pss_sss(grid, occupied, cfg, sf);
    map_lte_crs(grid, occupied, cfg.cell_id, sf);
    if (auto r = map_lte_pdcch(grid, occupied, cfg, sf); !r) return std::unexpected(r.error());
    if (auto r = map_lte_pbch(grid, occupied, cfg, sf); !r) return std::unexpected(r.error());
    if (auto r = fill_lte_pdsch_grid(grid, occupied, cfg, sf); !r) return std::unexpected(r.error());
    return threegpp::modulate_slot_grid(grid_spec, grid, 0, fft);
}

} // namespace

Result<IdealBasebandWaveform> generate_lte_downlink(const LteResolvedConfig& cfg,
                                                    dsp::IFftBackend& fft) {
    const auto grid_spec = make_lte_slot_grid(cfg.bw, true, false);
    IdealBasebandWaveform wf;
    wf.standard_name = "LTE";
    wf.description = "LTE DL " + cfg.dl_profile + " " +
                     std::to_string(static_cast<int>(cfg.bw.bw_mhz)) + "MHz " +
                     std::string(threegpp::mod_scheme_name(cfg.mod));
    wf.sample_rate_hz = grid_spec.sample_rate_hz();
    wf.occupied_bw_hz = static_cast<double>(cfg.rb_num) * 180e3;
    wf.num_channels = 1;

    for (std::size_t sf = 0; sf < cfg.num_subframes; ++sf) {
        auto sf_iq = synthesize_lte_dl_subframe(grid_spec, cfg, sf, fft);
        if (!sf_iq) return std::unexpected(sf_iq.error());
        wf.samples.insert(wf.samples.end(), sf_iq->begin(), sf_iq->end());
    }
    finalize_lte_unit_rms_waveform(wf, 0, cfg.idle_us);
    return wf;
}

} // namespace astrolabe::standards::lte
