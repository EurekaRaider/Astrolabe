#include "lte_pucch_internal.hpp"

#include <astrolabe/dsp/simd_ops.hpp>
#include <astrolabe/standards/3gpp/crc_and_rm.hpp>
#include <astrolabe/standards/3gpp/sequences.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <numbers>
#include <span>
#include <string>
#include <utility>
#include <vector>

namespace astrolabe::standards::lte {

namespace {

// 3GPP TS 36.211 Table 5.4.1-1 (Format 1a/1b) & Table 5.4.2-1 (Format 2a/2b d(10)).
[[nodiscard]] ComplexF map_pucch_axial_symbol(bool two_bits, std::uint8_t b0, std::uint8_t b1) noexcept {
    if (!two_bits) return (b0 != 0u) ? ComplexF{-1.0f, 0.0f} : ComplexF{1.0f, 0.0f};
    constexpr std::array<ComplexF, 4> kMap2B{{{1.0f, 0.0f}, {0.0f, -1.0f}, {0.0f, 1.0f}, {-1.0f, 0.0f}}};
    return kMap2B[((b0 & 1u) << 1u) | (b1 & 1u)];
}

[[nodiscard]] ComplexF slice_pucch_axial_symbol(ComplexF sym, bool two_bits,
                                                std::array<std::uint8_t, 2>& bits_out) noexcept {
    if (!two_bits || std::abs(sym.real()) >= std::abs(sym.imag())) {
        bits_out = (sym.real() < 0.0f) ? std::array<std::uint8_t, 2>{1u, 1u}
                                       : std::array<std::uint8_t, 2>{0u, 0u};
        return (sym.real() < 0.0f) ? ComplexF{-1.0f, 0.0f} : ComplexF{1.0f, 0.0f};
    }
    bits_out = (sym.imag() < 0.0f) ? std::array<std::uint8_t, 2>{0u, 1u}
                                   : std::array<std::uint8_t, 2>{1u, 0u};
    return (sym.imag() < 0.0f) ? ComplexF{0.0f, -1.0f} : ComplexF{0.0f, 1.0f};
}

[[nodiscard]] ComplexF map_pucch_2ab_rs_symbol(LtePucchFormat fmt, std::size_t cqi_bits,
                                               std::uint32_t payload) noexcept {
    const auto b0 = static_cast<std::uint8_t>((cqi_bits < 32) ? ((payload >> cqi_bits) & 1u) : 0u);
    const auto b1 = static_cast<std::uint8_t>((cqi_bits + 1 < 32) ? ((payload >> (cqi_bits + 1)) & 1u) : 0u);
    return map_pucch_axial_symbol(fmt == LtePucchFormat::F2B, b0, b1);
}

// 3GPP TS 36.211 Table 5.4.1-2 Walsh-4 data OCC & Table 5.5.2.2.1-2 DFT-3 DMRS OCC.
[[nodiscard]] float pucch_f1_data_occ4(std::size_t occ_idx, std::size_t sym_in_slot) noexcept {
    constexpr std::array<std::array<float, 4>, 3> kWalsh4{{
        {{1.0f, 1.0f, 1.0f, 1.0f}}, {{1.0f, -1.0f, 1.0f, -1.0f}}, {{1.0f, -1.0f, -1.0f, 1.0f}},
    }};
    return kWalsh4[occ_idx % 3u][sym_in_slot & 3u];
}

[[nodiscard]] ComplexF pucch_f1_dmrs_occ3(std::size_t occ_idx, std::size_t rs_in_slot) noexcept {
    constexpr std::array<std::array<ComplexF, 3>, 3> kDft3{{
        {{{1.0f, 0.0f}, {1.0f, 0.0f}, {1.0f, 0.0f}}},
        {{{1.0f, 0.0f}, {-0.5f, 0.8660254f}, {-0.5f, -0.8660254f}}},
        {{{1.0f, 0.0f}, {-0.5f, -0.8660254f}, {-0.5f, 0.8660254f}}},
    }};
    return kDft3[occ_idx % 3u][rs_in_slot % 3u];
}

[[nodiscard]] Result<std::vector<threegpp::DmrsSymbolPilot>> build_pucch_dmrs(
    const LteResolvedConfig& cfg,
    const LtePucchCtx& ctx) {
    std::vector<threegpp::DmrsSymbolPilot> out;
    out.reserve(ctx.sync_dmrs_syms.size());
    for (std::size_t idx = 0; idx < ctx.sync_dmrs_syms.size(); ++idx) {
        const std::size_t l = ctx.sync_dmrs_syms[idx];
        auto seq = threegpp::generate_low_papr_sequence(
            ctx.m_sc, cfg.cell_id % 30, 0, ctx.alphas_rad[l], true);
        if (!seq) return std::unexpected(seq.error());
        if (ctx.fam == LtePucchFam::Fmt1) {
            const ComplexF w = pucch_f1_dmrs_occ3(cfg.pucch_occ_idx, idx % 3u);
            for (auto& s : *seq) s *= w;
        }
        out.push_back(threegpp::DmrsSymbolPilot{l, 0, 1, std::move(*seq)});
    }
    return out;
}

[[nodiscard]] Result<void> write_spread_pucch_sym(const LteResolvedConfig& cfg,
                                                  const LtePucchCtx& ctx,
                                                  std::size_t sym_l,
                                                  ComplexF mod_sym,
                                                  threegpp::ResourceGrid& grid) {
    auto seq = threegpp::generate_low_papr_sequence(
        ctx.m_sc, cfg.cell_id % 30, 0, ctx.alphas_rad[sym_l], true);
    if (!seq) return std::unexpected(seq.error());
    auto row = grid.symbol_row(sym_l);
    for (std::size_t k = 0; k < ctx.m_sc; ++k) row[ctx.sc_start + k] = mod_sym * (*seq)[k];
    return {};
}

[[nodiscard]] Result<void> tx_pucch_fmt12(const LteResolvedConfig& cfg,
                                          const LtePucchCtx& ctx,
                                          std::span<const std::uint8_t> uci_info,
                                          threegpp::ResourceGrid& grid) {
    if (ctx.fam == LtePucchFam::Fmt1) {
        ComplexF d0{1.0f, 0.0f};
        if (cfg.pucch_fmt != LtePucchFormat::F1 && !uci_info.empty()) {
            const bool is_1b = (cfg.pucch_fmt == LtePucchFormat::F1B);
            d0 = map_pucch_axial_symbol(is_1b, uci_info[0], is_1b && uci_info.size() > 1 ? uci_info[1] : 0u);
        }
        for (std::size_t idx = 0; idx < ctx.data_syms.size(); ++idx) {
            const ComplexF w_d0 = d0 * pucch_f1_data_occ4(cfg.pucch_occ_idx, idx % 4u);
            if (auto r = write_spread_pucch_sym(cfg, ctx, ctx.data_syms[idx], w_d0, grid); !r) {
                return r;
            }
        }
        return {};
    }
    auto coded = threegpp::encode_pucch_f2_rm20(uci_info);
    if (!coded) return std::unexpected(coded.error());
    auto qpsk = threegpp::modulate_3gpp_bits(
        threegpp::scramble_bits_gold(*coded, lte_pucch_c_init(cfg)), threegpp::ModScheme::Qpsk);
    if (!qpsk) return std::unexpected(qpsk.error());
    for (std::size_t idx = 0; idx < ctx.data_syms.size(); ++idx) {
        if (auto r = write_spread_pucch_sym(cfg, ctx, ctx.data_syms[idx], (*qpsk)[idx], grid); !r) {
            return r;
        }
    }
    if (!ctx.mod_rs_syms.empty()) {
        const ComplexF d10 =
            map_pucch_2ab_rs_symbol(cfg.pucch_fmt, uci_info.size(), cfg.uci_payload);
        for (std::size_t l : ctx.mod_rs_syms) {
            if (auto r = write_spread_pucch_sym(cfg, ctx, l, d10, grid); !r) return r;
        }
    }
    return {};
}

[[nodiscard]] double estimate_pucch_channel_and_rho(const threegpp::ResourceGrid& grid,
                                                    std::span<const threegpp::DmrsSymbolPilot> dmrs,
                                                    const LtePucchCtx& ctx,
                                                    std::vector<ComplexF>& h_est_out) {
    h_est_out.assign(ctx.m_sc, ComplexF{0.0f, 0.0f});
    if (dmrs.empty()) return 0.0;
    const auto n_dmrs = static_cast<double>(dmrs.size());
    double indiv_energy = 0.0, sum_energy = 0.0;
    for (const auto& p : dmrs) {
        const auto row = grid.symbol_row(p.symbol_idx);
        for (std::size_t k = 0; k < ctx.m_sc; ++k) {
            const ComplexF hk = row[ctx.sc_start + k] * std::conj(p.ref_symbols[k]);
            h_est_out[k] += hk;
            indiv_energy += static_cast<double>(std::norm(hk));
        }
    }
    for (std::size_t k = 0; k < ctx.m_sc; ++k) {
        sum_energy += static_cast<double>(std::norm(h_est_out[k]));
        h_est_out[k] /= static_cast<float>(n_dmrs);
    }
    if (dmrs.size() < 2 || indiv_energy <= 1e-20) return 0.0;
    return (sum_energy - indiv_energy) / ((n_dmrs - 1.0) * indiv_energy);
}

[[nodiscard]] Result<ComplexF> despread_pucch_symbol(const threegpp::ResourceGrid& grid,
                                                     std::size_t sym_l,
                                                     std::span<const ComplexF> h_est,
                                                     const LteResolvedConfig& cfg,
                                                     const LtePucchCtx& ctx,
                                                     double& sym_eq_energy_out) {
    auto seq = threegpp::generate_low_papr_sequence(
        ctx.m_sc, cfg.cell_id % 30, 0, ctx.alphas_rad[sym_l], true);
    if (!seq) return std::unexpected(seq.error());
    const auto row = grid.symbol_row(sym_l);
    ComplexF acc{0.0f, 0.0f};
    double eq_e = 0.0;
    for (std::size_t k = 0; k < ctx.m_sc; ++k) {
        const ComplexF eq =
            (row[ctx.sc_start + k] * std::conj(h_est[k])) / std::max(std::norm(h_est[k]), 1e-18f);
        eq_e += static_cast<double>(std::norm(eq));
        acc += eq * std::conj((*seq)[k]);
    }
    acc /= static_cast<float>(ctx.m_sc);
    sym_eq_energy_out = eq_e / static_cast<double>(ctx.m_sc);
    return acc;
}

[[nodiscard]] Result<ComplexF> accum_mod_rs_evm(const LteResolvedConfig& cfg,
                                                const LtePucchCtx& ctx,
                                                const threegpp::ResourceGrid& grid,
                                                std::span<const ComplexF> h_est,
                                                double& err2_io,
                                                double& ref2_io,
                                                double& peak_err2_io) {
    const bool is_2b = (cfg.pucch_fmt == LtePucchFormat::F2B);
    std::array<std::uint8_t, 2> dummy_bits{};
    ComplexF rs_acc{0.0f, 0.0f};
    for (std::size_t l : ctx.mod_rs_syms) {
        double eq_e = 0.0;
        auto sym = despread_pucch_symbol(grid, l, h_est, cfg, ctx, eq_e);
        if (!sym) return std::unexpected(sym.error());
        const ComplexF ideal_rs = slice_pucch_axial_symbol(*sym, is_2b, dummy_bits);
        const double e2 = static_cast<double>(std::norm(*sym - ideal_rs));
        err2_io += e2;
        ref2_io += 1.0;
        peak_err2_io = std::max(peak_err2_io, e2);
        rs_acc += *sym;
    }
    return rs_acc / static_cast<float>(std::max<std::size_t>(1, ctx.mod_rs_syms.size()));
}

[[nodiscard]] Result<bool> eval_pucch_fmt2_uci(const LteResolvedConfig& cfg,
                                               const LtePucchCtx& ctx,
                                               const threegpp::ResourceGrid& grid,
                                               std::span<const ComplexF> h_est,
                                               std::span<const ComplexF> const_pts,
                                               bool snr_ok,
                                               double& err2_io,
                                               double& ref2_io,
                                               double& peak_err2_io) {
    const std::size_t n_cqi = std::clamp<std::size_t>(cfg.uci_bits, 1, 13);
    const auto descr = threegpp::descramble_llrs_gold(
        threegpp::demodulate_3gpp_llrs(const_pts, ctx.mod, 0.02f), lte_pucch_c_init(cfg));
    auto dec = threegpp::decode_pucch_f2_rm20(descr, n_cqi);
    if (!dec) return false;
    bool pass = snr_ok && threegpp::verify_reencoded_uci_llrs(descr, *dec, true, 0.35, 0.55);

    if (!ctx.mod_rs_syms.empty()) {
        auto rs_acc = accum_mod_rs_evm(cfg, ctx, grid, h_est, err2_io, ref2_io, peak_err2_io);
        if (!rs_acc) return std::unexpected(rs_acc.error());
        std::array<std::uint8_t, 2> dummy_bits{};
        const ComplexF dec_d10 =
            slice_pucch_axial_symbol(*rs_acc, cfg.pucch_fmt == LtePucchFormat::F2B, dummy_bits);
        pass = pass && (std::abs(*rs_acc - dec_d10) < 0.6f);
        if (cfg.expected_uci_payload.has_value()) {
            const ComplexF exp_d10 =
                map_pucch_2ab_rs_symbol(cfg.pucch_fmt, n_cqi, *cfg.expected_uci_payload);
            pass = pass && (std::abs(dec_d10 - exp_d10) < 0.25f);
        }
    }
    if (cfg.expected_uci_payload.has_value()) {
        pass = pass &&
               (*dec == build_lte_pucch_uci_bits(cfg, LtePucchFam::Fmt2, *cfg.expected_uci_payload));
    }
    return pass;
}

[[nodiscard]] bool eval_pucch_fmt1_uci(const LteResolvedConfig& cfg,
                                       std::span<const ComplexF> pts,
                                       bool snr_ok) {
    if (!snr_ok || pts.empty()) return false;
    ComplexF sum_sym{0.0f, 0.0f};
    for (const auto& c : pts) sum_sym += c;
    sum_sym /= static_cast<float>(pts.size());
    if (std::abs(sum_sym) < 0.45f) return false;
    if (cfg.pucch_fmt == LtePucchFormat::F1) return sum_sym.real() > 0.5f * std::abs(sum_sym);
    if (!cfg.expected_uci_payload.has_value()) return true;
    const auto exp = build_lte_pucch_uci_bits(cfg, LtePucchFam::Fmt1, *cfg.expected_uci_payload);
    std::array<std::uint8_t, 2> hard_bits{};
    (void)slice_pucch_axial_symbol(sum_sym, cfg.pucch_fmt == LtePucchFormat::F1B, hard_bits);
    return std::equal(exp.begin(), exp.end(), hard_bits.begin());
}

[[nodiscard]] Result<LtePucchRxEval> eval_pucch_12_single_window(
    const LteResolvedConfig& cfg,
    const threegpp::SlotGridSpec& grid_spec,
    const LtePucchCtx& ctx,
    std::span<const threegpp::DmrsSymbolPilot> dmrs,
    std::span<const ComplexF> synced_slot,
    int cp_off,
    bool decode_uci,
    dsp::IFftBackend& fft) {
    auto grid = threegpp::demodulate_slot_grid(grid_spec, synced_slot, 0, cp_off, fft);
    if (!grid) return std::unexpected(grid.error());
    std::vector<ComplexF> h_est;
    const double dmrs_rho = estimate_pucch_channel_and_rho(*grid, dmrs, ctx, h_est);

    LtePucchRxEval ev;
    double err2 = 0.0, ref2 = 0.0, peak_err2 = 0.0, out_e = 0.0, in_e = 0.0;
    std::array<std::uint8_t, 2> dummy_bits{};
    for (std::size_t idx = 0; idx < ctx.data_syms.size(); ++idx) {
        double eq_e = 0.0;
        auto acc = despread_pucch_symbol(*grid, ctx.data_syms[idx], h_est, cfg, ctx, eq_e);
        if (!acc) return std::unexpected(acc.error());
        if (ctx.fam == LtePucchFam::Fmt1) *acc *= pucch_f1_data_occ4(cfg.pucch_occ_idx, idx % 4u);
        out_e += static_cast<double>(std::norm(*acc));
        in_e += eq_e;
        ComplexF ideal{1.0f, 0.0f};
        if (ctx.fam == LtePucchFam::Fmt1 && cfg.pucch_fmt != LtePucchFormat::F1) {
            ideal = slice_pucch_axial_symbol(*acc, cfg.pucch_fmt == LtePucchFormat::F1B, dummy_bits);
        } else if (ctx.fam == LtePucchFam::Fmt2) {
            ideal = threegpp::slice_3gpp_symbol(*acc, ctx.mod, 0).ideal;
        }
        const double e2 = static_cast<double>(std::norm(*acc - ideal));
        err2 += e2;
        ref2 += static_cast<double>(std::norm(ideal));
        peak_err2 = std::max(peak_err2, e2);
        if (decode_uci) ev.const_pts.push_back(*acc);
    }
    if (decode_uci) {
        const double despread_ratio = (in_e > 1e-20) ? (out_e / in_e) : 0.0;
        const double data_evm_pct = (ref2 > 0.0) ? (100.0 * std::sqrt(err2 / ref2)) : 100.0;
        const bool snr_ok = (dmrs_rho >= 0.45) && (despread_ratio >= 0.35) && (data_evm_pct <= 35.0);
        if (ctx.fam == LtePucchFam::Fmt1) {
            ev.uci_pass = eval_pucch_fmt1_uci(cfg, ev.const_pts, snr_ok);
        } else {
            auto ok = eval_pucch_fmt2_uci(cfg, ctx, *grid, h_est, ev.const_pts, snr_ok, err2, ref2,
                                          peak_err2);
            if (!ok) return std::unexpected(ok.error());
            ev.uci_pass = *ok;
        }
        ev.raw_grid = std::move(*grid);
    } else if (!ctx.mod_rs_syms.empty()) {
        auto rs = accum_mod_rs_evm(cfg, ctx, *grid, h_est, err2, ref2, peak_err2);
        if (!rs) return std::unexpected(rs.error());
    }
    ev.evm_pct = (ref2 > 0.0) ? (100.0 * std::sqrt(err2 / ref2)) : 100.0;
    ev.evm_peak_db = 10.0 * std::log10(std::max(peak_err2, 1e-10));
    return ev;
}

[[nodiscard]] Result<LtePucchRxEval> rx_pucch_despread_12(
    const LteResolvedConfig& cfg,
    const threegpp::SlotGridSpec& grid_spec,
    const LtePucchCtx& ctx,
    std::span<const threegpp::DmrsSymbolPilot> dmrs,
    std::span<const ComplexF> synced_slot,
    dsp::IFftBackend& fft) {
    auto center =
        eval_pucch_12_single_window(cfg, grid_spec, ctx, dmrs, synced_slot, 0, true, fft);
    if (!center) return center;
    const std::size_t w = threegpp::annex_f_evm_window_samples(grid_spec, true);
    auto low_w = eval_pucch_12_single_window(
        cfg, grid_spec, ctx, dmrs, synced_slot, -static_cast<int>(w / 2), false, fft);
    auto high_w = eval_pucch_12_single_window(
        cfg, grid_spec, ctx, dmrs, synced_slot, static_cast<int>((w + 1) / 2), false, fft);
    if (low_w && high_w) {
        center->evm_pct = std::max(low_w->evm_pct, high_w->evm_pct);
        center->evm_peak_db =
            std::max({center->evm_peak_db, low_w->evm_peak_db, high_w->evm_peak_db});
    }
    return center;
}

[[nodiscard]] MeasurementResult assemble_pucch_result(const CalibratedBurstMeta& meta,
                                                      const LteResolvedConfig& cfg,
                                                      const LtePucchCtx& ctx,
                                                      const threegpp::SlotSyncResult& sync,
                                                      LtePucchRxEval&& rx_ev,
                                                      SpectrumTrace&& spec_tr) {
    const auto pwr = dsp::compute_power_stats_mw(sync.cfo_corrected_slot);
    const double p_rms_dbm = 10.0 * std::log10(std::max(1e-20, pwr.mean_mw));
    const double p_peak_dbm = 10.0 * std::log10(std::max(1e-20, pwr.peak_mw));
    const double evm_db = 20.0 * std::log10(std::max(1e-5, rx_ev.evm_pct / 100.0));
    const double evm_lim_pct = cfg.evm_limit_pct.value_or(lte_normative_evm_limit_pct(ctx.mod));
    const bool pass = std::isfinite(rx_ev.evm_pct) && (rx_ev.evm_pct <= evm_lim_pct) &&
                      rx_ev.uci_pass &&
                      check_lte_freq_error_pass(cfg, meta.center_freq_hz, sync.freq_error_hz);
    auto res =
        make_lte_base_result("LTE_PUCCH_F" + cfg.pucch_format, pass, meta, std::move(spec_tr));
    res.constellation = std::move(rx_ev.const_pts);
    res.rb_profile =
        threegpp::build_rb_power_profile(rx_ev.raw_grid, ctx.sc_start / 12, ctx.n_rb, 15.0);
    res.metrics = {
        {"POWER_RMS", p_rms_dbm, "dBm"},
        {"EVM_RMS_PCT", rx_ev.evm_pct, "%"},
        {"EVM_RMS_DB", evm_db, "dB"},
        {"EVM_PEAK_DB", rx_ev.evm_peak_db, "dB"},
        {"POWER_PEAK", p_peak_dbm, "dBm"},
        {"PAPR", p_peak_dbm - p_rms_dbm, "dB"},
        {"FREQ_ERROR", sync.freq_error_hz, "Hz"},
        {"CRC_PASS", rx_ev.uci_pass ? 1.0 : 0.0, ""},
        {"UCI_PASS", rx_ev.uci_pass ? 1.0 : 0.0, ""},
        {"BLER_PCT", rx_ev.uci_pass ? 0.0 : 100.0, "%"},
    };
    return res;
}

} // namespace

LtePucchCtx build_lte_pucch_ctx(const LteResolvedConfig& cfg) {
    LtePucchCtx ctx;
    switch (cfg.pucch_fmt) {
        case LtePucchFormat::F1:
        case LtePucchFormat::F1A:
        case LtePucchFormat::F1B:
            ctx.fam = LtePucchFam::Fmt1;
            ctx.sync_dmrs_syms = {2, 3, 4, 9, 10, 11};
            ctx.data_syms = {0, 1, 5, 6, 7, 8, 12, 13};
            ctx.mod = (cfg.pucch_fmt == LtePucchFormat::F1B) ? threegpp::ModScheme::Qpsk
                                                             : threegpp::ModScheme::Bpsk;
            break;
        case LtePucchFormat::F2:
        case LtePucchFormat::F2A:
        case LtePucchFormat::F2B:
            ctx.fam = LtePucchFam::Fmt2;
            ctx.sync_dmrs_syms = (cfg.pucch_fmt == LtePucchFormat::F2)
                                     ? std::vector<std::size_t>{1, 5, 8, 12}
                                     : std::vector<std::size_t>{1, 8};
            if (cfg.pucch_fmt != LtePucchFormat::F2) ctx.mod_rs_syms = {5, 12};
            ctx.data_syms = {0, 2, 3, 4, 6, 7, 9, 10, 11, 13};
            break;
        case LtePucchFormat::F3:
        case LtePucchFormat::F4:
        case LtePucchFormat::F5:
            ctx.fam = LtePucchFam::Fmt345;
            ctx.sync_dmrs_syms = (cfg.pucch_fmt == LtePucchFormat::F3)
                                     ? std::vector<std::size_t>{1, 5, 8, 12}
                                     : std::vector<std::size_t>{3, 10};
            ctx.data_syms = (cfg.pucch_fmt == LtePucchFormat::F3)
                                ? std::vector<std::size_t>{0, 2, 3, 4, 6, 7, 9, 10, 11, 13}
                                : std::vector<std::size_t>{0, 1, 2, 4, 5, 6, 7, 8, 9, 11, 12, 13};
            break;
    }
    const std::size_t raw =
        (cfg.pucch_fmt == LtePucchFormat::F4) ? std::clamp<std::size_t>(cfg.rb_num, 1, 4) : 1;
    ctx.n_rb = std::min(raw, std::max<std::size_t>(1, cfg.bw.n_rb));
    ctx.m_sc = 12 * ctx.n_rb;
    ctx.sc_start = 12 * std::min(cfg.rb_start, cfg.bw.n_rb - ctx.n_rb);

    // 3GPP TS 36.211 §5.4: n_cs^cell(n_s, l) reads 112 Gold bits starting at 112 * (subframe % 10).
    const auto bits =
        threegpp::generate_gold_slice(cfg.cell_id, 112u * (cfg.subframe_idx % 10u), 112u);
    for (std::size_t l = 0; l < 14; ++l) {
        std::size_t n_cs = 0;
        for (std::size_t i = 0; i < 8; ++i) {
            n_cs |= (static_cast<std::size_t>(bits[8 * l + i] & 1u) << i);
        }
        ctx.n_cs_cell[l] = n_cs % 12u;
        ctx.alphas_rad[l] =
            (2.0 * std::numbers::pi * static_cast<double>(ctx.n_cs_cell[l])) / 12.0;
    }
    return ctx;
}

std::vector<std::uint8_t> build_lte_pucch_uci_bits(const LteResolvedConfig& cfg,
                                                   LtePucchFam fam,
                                                   std::uint32_t payload) {
    if (cfg.pucch_fmt == LtePucchFormat::F1) return {};
    std::size_t n_bits = std::clamp<std::size_t>(cfg.uci_bits, 12, 64);
    if (fam == LtePucchFam::Fmt1) {
        n_bits = (cfg.pucch_fmt == LtePucchFormat::F1B) ? 2 : 1;
    } else if (fam == LtePucchFam::Fmt2) {
        n_bits = std::clamp<std::size_t>(cfg.uci_bits, 1, 13);
    } else if (cfg.pucch_fmt == LtePucchFormat::F3) {
        n_bits = std::clamp<std::size_t>(cfg.uci_bits, 1, 21);
    }
    return build_lte_uci_info_bits(n_bits, payload);
}

Result<IdealBasebandWaveform> generate_lte_pucch(const LteResolvedConfig& cfg,
                                                 dsp::IFftBackend& fft) {
    const auto grid_spec = make_lte_slot_grid(cfg.bw, false, cfg.half_sc_shift);
    const auto ctx = build_lte_pucch_ctx(cfg);
    auto dmrs = build_pucch_dmrs(cfg, ctx);
    if (!dmrs) return std::unexpected(dmrs.error());

    threegpp::ResourceGrid grid(14, grid_spec.total_sc());
    for (const auto& p : *dmrs) {
        auto row = grid.symbol_row(p.symbol_idx);
        for (std::size_t k = 0; k < ctx.m_sc; ++k) row[ctx.sc_start + k] = p.ref_symbols[k];
    }
    const auto uci_info = build_lte_pucch_uci_bits(cfg, ctx.fam, cfg.uci_payload);
    auto tx_res = (ctx.fam == LtePucchFam::Fmt345)
                      ? tx_lte_pucch_fmt345(cfg, ctx, uci_info, grid, fft)
                      : tx_pucch_fmt12(cfg, ctx, uci_info, grid);
    if (!tx_res) return std::unexpected(tx_res.error());
    auto slot_iq = threegpp::modulate_slot_grid(grid_spec, grid, 0, fft);
    if (!slot_iq) return std::unexpected(slot_iq.error());

    IdealBasebandWaveform wf;
    wf.standard_name = "LTE";
    wf.description = "LTE UL PUCCH Format " + cfg.pucch_format;
    wf.sample_rate_hz = grid_spec.sample_rate_hz();
    wf.occupied_bw_hz = static_cast<double>(ctx.n_rb) * 180e3;
    wf.num_channels = 1;
    wf.samples = std::move(*slot_iq);
    finalize_lte_unit_rms_waveform(wf, 0, cfg.idle_us);
    return wf;
}

Result<MeasurementResult> analyze_lte_pucch(std::span<const ComplexF> iq,
                                            const CalibratedBurstMeta& meta,
                                            const LteResolvedConfig& cfg,
                                            dsp::IFftBackend& fft) {
    const auto grid_spec =
        make_lte_slot_grid(cfg.bw, false, cfg.half_sc_shift, meta.sample_rate_hz);
    const auto ctx = build_lte_pucch_ctx(cfg);
    auto dmrs = build_pucch_dmrs(cfg, ctx);
    if (!dmrs) return std::unexpected(dmrs.error());
    auto sync = threegpp::acquire_slot_sync(iq, grid_spec, 0, ctx.sc_start, ctx.m_sc, *dmrs, fft);
    if (!sync) return std::unexpected(sync.error());

    auto rx_ev =
        (ctx.fam == LtePucchFam::Fmt345)
            ? rx_lte_pucch_fmt345(cfg, grid_spec, ctx, *dmrs, sync->cfo_corrected_slot, fft)
            : rx_pucch_despread_12(cfg, grid_spec, ctx, *dmrs, sync->cfo_corrected_slot, fft);
    if (!rx_ev) return std::unexpected(rx_ev.error());
    auto spec_tr = threegpp::build_burst_spectrum_trace(
        sync->cfo_corrected_slot, meta.center_freq_hz, grid_spec.sample_rate_hz(), fft, 2048);
    if (!spec_tr) return std::unexpected(spec_tr.error());
    return assemble_pucch_result(meta, cfg, ctx, *sync, std::move(*rx_ev), std::move(*spec_tr));
}

} // namespace astrolabe::standards::lte
