#include "lte_internal.hpp"

#include <astrolabe/dsp/simd_ops.hpp>
#include <astrolabe/standards/3gpp/crc_and_rm.hpp>
#include <astrolabe/standards/3gpp/sequences.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <numbers>

namespace astrolabe::standards::lte {

namespace {

void map_lte_pss_sss(threegpp::ResourceGrid& grid, std::uint16_t cell_id, std::size_t sf_idx) {
    if ((sf_idx % 5) != 0 || grid.num_subcarriers < 72) return;
    constexpr std::array<std::size_t, 3> kPssRoots{{25, 29, 34}};
    const std::size_t start_62 = grid.num_subcarriers / 2 - 31;

    auto row_pss = grid.symbol_row(6);
    const double u = static_cast<double>(kPssRoots[cell_id % 3]);
    for (std::size_t n = 0; n < 62; ++n) {
        const double m = (n < 31) ? static_cast<double>(n) : static_cast<double>(n + 1);
        const double ang = -std::numbers::pi * u * m * (m + 1.0) / 63.0;
        row_pss[start_62 + n] =
            ComplexF(static_cast<float>(std::cos(ang)), static_cast<float>(std::sin(ang)));
    }

    const auto sss_bits = threegpp::generate_gold_bits(
        (static_cast<std::uint32_t>(cell_id) << 4u) | ((sf_idx == 5) ? 1u : 0u), 62);
    auto row_sss = grid.symbol_row(5);
    for (std::size_t n = 0; n < 62; ++n) {
        row_sss[start_62 + n] = ComplexF(sss_bits[n] ? -1.0f : 1.0f, 0.0f);
    }
}

void map_lte_crs(threegpp::ResourceGrid& grid,
                 std::vector<std::vector<bool>>& occupied,
                 std::uint16_t cell_id,
                 std::size_t sf_idx) {
    const std::size_t n_rb = grid.num_subcarriers / 12;
    const std::size_t v_shift = cell_id % 6;
    for (std::size_t sym : {0u, 4u, 7u, 11u}) {
        const std::size_t slot_ns = 2 * (sf_idx % 10) + (sym >= 7 ? 1 : 0);
        const std::size_t l_in_slot = sym % 7;
        const std::uint32_t c_init =
            ((1u << 10u) * static_cast<std::uint32_t>(7 * (slot_ns + 1) + l_in_slot + 1) *
             static_cast<std::uint32_t>(2 * cell_id + 1)) +
            static_cast<std::uint32_t>(2 * cell_id) + 1u;
        const auto crs_qpsk = threegpp::generate_gold_qpsk(c_init, 2 * 110);
        const std::size_t v_off = (l_in_slot == 0) ? 0 : 3;
        auto row = grid.symbol_row(sym);
        for (std::size_t m = 0; m < 2 * n_rb; ++m) {
            const std::size_t sc = 6 * m + ((v_off + v_shift) % 6);
            if (sc >= grid.num_subcarriers) continue;
            row[sc] = crs_qpsk[m + 110 - n_rb];
            occupied[sym][sc] = true;
        }
    }
}

Result<void> map_lte_pdcch(threegpp::ResourceGrid& grid,
                           std::vector<std::vector<bool>>& occupied,
                           const LteResolvedConfig& cfg,
                           std::size_t sf_idx) {
    std::size_t pdcch_res = 0;
    for (std::size_t sc = 0; sc < grid.num_subcarriers; ++sc) {
        if (!occupied[0][sc]) ++pdcch_res;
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
        if (occupied[0][sc]) continue;
        row0[sc] = (*dci_syms)[idx++];
        occupied[0][sc] = true;
    }
    return {};
}

Result<void> map_lte_pbch(threegpp::ResourceGrid& grid,
                          std::vector<std::vector<bool>>& occupied,
                          const LteResolvedConfig& cfg,
                          std::size_t sf_idx) {
    if ((sf_idx % 10) != 0 || grid.num_subcarriers < 72) return {};
    const std::size_t c0 = grid.num_subcarriers / 2 - 36;
    std::size_t pbch_res = 0;
    for (std::size_t l = 7; l <= 10; ++l) {
        for (std::size_t sc = c0; sc < c0 + 72; ++sc) {
            if (!occupied[l][sc]) ++pbch_res;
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
            if (occupied[l][sc]) continue;
            row[sc] = (*pbch_qpsk)[idx++];
            occupied[l][sc] = true;
        }
    }
    return {};
}

Result<void> fill_lte_pdsch_grid(threegpp::ResourceGrid& grid,
                                 const std::vector<std::vector<bool>>& occupied,
                                 const LteResolvedConfig& cfg,
                                 std::size_t sf) {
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
    const std::uint32_t c_init = (static_cast<std::uint32_t>(cfg.rnti) << 14u) +
                                 (static_cast<std::uint32_t>(sf % 10) << 9u) + cfg.cell_id;
    std::vector<std::uint8_t> scr_bits;
    if (cfg.dl_profile.rfind("ETM", 0) == 0) {
        scr_bits = threegpp::generate_gold_bits(c_init, pdsch_res * qm);
    } else {
        const auto tb =
            threegpp::generate_gold_bits(0xD100u + static_cast<std::uint32_t>(sf), cfg.tbs_bits);
        auto coded = lte_turbo_encode_tb(tb, pdsch_res * qm, 0);
        if (!coded) return std::unexpected(coded.error());
        scr_bits = threegpp::scramble_bits_gold(*coded, c_init);
    }
    auto pdsch_syms = threegpp::modulate_3gpp_bits(scr_bits, cfg.mod);
    if (!pdsch_syms) return std::unexpected(pdsch_syms.error());

    const bool boost_alt = (cfg.dl_profile == "ETM_1.2" || cfg.dl_profile == "ETM_3.2");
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

Result<std::vector<ComplexF>> synthesize_lte_dl_subframe(const threegpp::SlotGridSpec& grid_spec,
                                                         const LteResolvedConfig& cfg,
                                                         std::size_t sf,
                                                         dsp::IFftBackend& fft) {
    threegpp::ResourceGrid grid(14, grid_spec.total_sc());
    std::vector<std::vector<bool>> occupied(14, std::vector<bool>(grid_spec.total_sc(), false));
    if ((sf % 5) == 0 && grid_spec.total_sc() >= 72) {
        const std::size_t c0 = grid_spec.total_sc() / 2 - 36;
        for (std::size_t sc = c0; sc < c0 + 72; ++sc) {
            occupied[5][sc] = true;
            occupied[6][sc] = true;
        }
        map_lte_pss_sss(grid, cfg.cell_id, sf);
    }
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

    wf.packet_samples = wf.samples.size();
    const auto st = dsp::compute_power_stats_mw(wf.samples);
    const float inv_rms =
        (st.mean_mw > 1e-20) ? static_cast<float>(1.0 / std::sqrt(st.mean_mw)) : 1.0f;
    for (auto& s : wf.samples) s *= inv_rms;
    const auto nst = dsp::compute_power_stats_mw(wf.samples);
    wf.papr_db = 10.0 * std::log10(std::max(1.0, nst.peak_mw / std::max(1e-12, nst.mean_mw)));
    wf.idle_samples =
        static_cast<std::size_t>(std::round(std::max(0.0, cfg.idle_us) * 1e-6 * wf.sample_rate_hz));
    if (wf.idle_samples > 0) {
        wf.samples.insert(wf.samples.end(), wf.idle_samples, ComplexF{0.0f, 0.0f});
    }
    return wf;
}

} // namespace astrolabe::standards::lte
