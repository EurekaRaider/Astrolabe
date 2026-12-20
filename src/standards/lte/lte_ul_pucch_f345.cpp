#include "lte_pucch_internal.hpp"

#include <astrolabe/standards/3gpp/crc_and_rm.hpp>
#include <astrolabe/standards/3gpp/sequences.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <numbers>
#include <span>
#include <utility>
#include <vector>

namespace astrolabe::standards::lte {

namespace {

// 3GPP TS 36.211 Table 5.4.2A-1 length-5 DFT orthogonal cover sequence w_{n_oc}(m).
[[nodiscard]] std::array<ComplexF, 5> pucch_f3_occ5_weights(std::size_t occ_idx) noexcept {
    const double n_oc = static_cast<double>(occ_idx % 5u);
    std::array<ComplexF, 5> w{};
    for (std::size_t m = 0; m < 5; ++m) {
        const double ang = (2.0 * std::numbers::pi * n_oc * static_cast<double>(m)) / 5.0;
        w[m] = ComplexF(static_cast<float>(std::cos(ang)), static_cast<float>(std::sin(ang)));
    }
    return w;
}

// 3GPP TS 36.211 Table 5.4.2C-1 length-2 pre-DFT orthogonal cover sequence w_{n_oc}(m).
[[nodiscard]] std::array<ComplexF, 4> pucch_f5_occ2_weights(std::size_t occ_idx) noexcept {
    const float second = ((occ_idx & 1u) != 0u) ? -1.0f : 1.0f;
    return {{ComplexF{1.0f, 0.0f}, ComplexF{second, 0.0f}, ComplexF{0.0f, 0.0f},
             ComplexF{0.0f, 0.0f}}};
}

// 3GPP TS 36.212 §5.2.3.1 Format 3 48-bit single (A <= 11) or dual (12 <= A <= 21) RM encoder.
[[nodiscard]] Result<std::vector<std::uint8_t>> encode_pucch_f3_bits(
    std::span<const std::uint8_t> uci_info) {
    if (uci_info.size() <= 11) {
        return threegpp::encode_small_uci_bits(uci_info, 48);
    }
    const std::size_t a1 = uci_info.size() / 2;
    const std::size_t a2 = uci_info.size() - a1;
    auto rm1 = threegpp::encode_small_uci_bits(uci_info.subspan(0, a1), 24);
    if (!rm1) return std::unexpected(rm1.error());
    auto rm2 = threegpp::encode_small_uci_bits(uci_info.subspan(a1, a2), 24);
    if (!rm2) return std::unexpected(rm2.error());
    std::vector<std::uint8_t> mux(48, 0u);
    for (std::size_t k = 0; k < 12; ++k) {
        mux[4 * k + 0] = (*rm1)[2 * k + 0];
        mux[4 * k + 1] = (*rm1)[2 * k + 1];
        mux[4 * k + 2] = (*rm2)[2 * k + 0];
        mux[4 * k + 3] = (*rm2)[2 * k + 1];
    }
    return mux;
}

[[nodiscard]] bool decode_pucch_f3_llrs(const LteResolvedConfig& cfg,
                                        std::span<const float> descr_llrs,
                                        bool signal_ok) {
    if (!signal_ok || descr_llrs.size() != 48) return false;
    const std::size_t a_tot = std::clamp<std::size_t>(cfg.uci_bits, 1, 21);
    std::vector<std::uint8_t> decoded;
    if (a_tot <= 11) {
        auto d = threegpp::decode_small_uci_llrs(descr_llrs, a_tot);
        if (!d || !threegpp::verify_reencoded_uci_llrs(descr_llrs, *d, false, 0.35, 0.55)) {
            return false;
        }
        decoded = std::move(*d);
    } else {
        const std::size_t a1 = a_tot / 2;
        const std::size_t a2 = a_tot - a1;
        std::array<float, 24> llr1{}, llr2{};
        for (std::size_t k = 0; k < 12; ++k) {
            llr1[2 * k + 0] = descr_llrs[4 * k + 0];
            llr1[2 * k + 1] = descr_llrs[4 * k + 1];
            llr2[2 * k + 0] = descr_llrs[4 * k + 2];
            llr2[2 * k + 1] = descr_llrs[4 * k + 3];
        }
        auto d1 = threegpp::decode_small_uci_llrs(llr1, a1);
        auto d2 = threegpp::decode_small_uci_llrs(llr2, a2);
        if (!d1 || !d2 || !threegpp::verify_reencoded_uci_llrs(llr1, *d1, false, 0.35, 0.55) ||
            !threegpp::verify_reencoded_uci_llrs(llr2, *d2, false, 0.35, 0.55)) {
            return false;
        }
        decoded = std::move(*d1);
        decoded.insert(decoded.end(), d2->begin(), d2->end());
    }
    if (!cfg.expected_uci_payload.has_value()) return true;
    return decoded == build_lte_pucch_uci_bits(cfg, LtePucchFam::Fmt345, *cfg.expected_uci_payload);
}

[[nodiscard]] Result<void> tx_lte_pucch_fmt3(const LteResolvedConfig& cfg,
                                             const LtePucchCtx& ctx,
                                             std::span<const std::uint8_t> uci_info,
                                             threegpp::ResourceGrid& grid,
                                             dsp::IFftBackend& fft) {
    auto coded = encode_pucch_f3_bits(uci_info);
    if (!coded) return std::unexpected(coded.error());
    auto qpsk = threegpp::modulate_3gpp_bits(
        threegpp::scramble_bits_gold(*coded, lte_pucch_c_init(cfg)), threegpp::ModScheme::Qpsk);
    if (!qpsk) return std::unexpected(qpsk.error());

    const auto occ_w = pucch_f3_occ5_weights(cfg.pucch_occ_idx);
    std::array<ComplexF, 12> sym_buf{};
    for (std::size_t idx = 0; idx < ctx.data_syms.size(); ++idx) {
        const std::size_t slot_half = idx / 5u;
        const std::size_t m_in_slot = idx % 5u;
        const ComplexF w = occ_w[m_in_slot];
        const std::size_t cs = ctx.n_cs_cell[ctx.data_syms[idx]];
        for (std::size_t k = 0; k < 12; ++k) {
            sym_buf[k] = w * (*qpsk)[slot_half * 12u + ((k + cs) % 12u)];
        }
        auto prec = threegpp::transform_precode(sym_buf, fft);
        if (!prec) return std::unexpected(prec.error());
        auto row = grid.symbol_row(ctx.data_syms[idx]);
        for (std::size_t k = 0; k < 12; ++k) row[ctx.sc_start + k] = (*prec)[k];
    }
    return {};
}

[[nodiscard]] bool decode_pucch_tbcc_uci(const LteResolvedConfig& cfg,
                                         std::span<const ComplexF> pts,
                                         threegpp::ModScheme mod,
                                         float noise_var,
                                         bool signal_ok) {
    if (!signal_ok) return false;
    const auto llrs = threegpp::descramble_llrs_gold(
        threegpp::demodulate_3gpp_llrs(pts, mod, noise_var), lte_pucch_c_init(cfg));
    auto dec =
        lte_tbcc_deratematch_decode(llrs, std::clamp<std::size_t>(cfg.uci_bits, 12, 64) + 8);
    if (!dec || !threegpp::verify_crc_bits(*dec, threegpp::CrcType::Crc8)) return false;
    if (!cfg.expected_uci_payload.has_value()) return true;
    const auto exp = build_lte_pucch_uci_bits(cfg, LtePucchFam::Fmt345, *cfg.expected_uci_payload);
    return std::equal(exp.begin(), exp.end(), dec->begin());
}

} // namespace

Result<void> tx_lte_pucch_fmt345(const LteResolvedConfig& cfg,
                                 const LtePucchCtx& ctx,
                                 std::span<const std::uint8_t> uci_info,
                                 threegpp::ResourceGrid& grid,
                                 dsp::IFftBackend& fft) {
    if (cfg.pucch_fmt == LtePucchFormat::F3) {
        return tx_lte_pucch_fmt3(cfg, ctx, uci_info, grid, fft);
    }
    const bool is_fmt5 = (cfg.pucch_fmt == LtePucchFormat::F5);
    const std::size_t syms_per_ofdm = is_fmt5 ? (ctx.m_sc / 2) : ctx.m_sc;
    const auto with_crc = threegpp::append_crc_bits(uci_info, threegpp::CrcType::Crc8);
    auto coded = lte_tbcc_encode_ratematch(with_crc, ctx.data_syms.size() * syms_per_ofdm * 2);
    if (!coded) return std::unexpected(coded.error());
    auto qpsk = threegpp::modulate_3gpp_bits(
        threegpp::scramble_bits_gold(*coded, lte_pucch_c_init(cfg)), threegpp::ModScheme::Qpsk);
    if (!qpsk) return std::unexpected(qpsk.error());

    const auto occ_w = pucch_f5_occ2_weights(cfg.pucch_occ_idx);
    std::vector<ComplexF> spread(ctx.m_sc);
    for (std::size_t idx = 0; idx < ctx.data_syms.size(); ++idx) {
        std::span<const ComplexF> pre_in(qpsk->data() + idx * syms_per_ofdm, syms_per_ofdm);
        if (is_fmt5) {
            for (std::size_t k = 0; k < syms_per_ofdm; ++k) {
                spread[k] = occ_w[0] * pre_in[k];
                spread[k + syms_per_ofdm] = occ_w[1] * pre_in[k];
            }
            pre_in = spread;
        }
        auto prec = threegpp::transform_precode(pre_in, fft);
        if (!prec) return std::unexpected(prec.error());
        auto row = grid.symbol_row(ctx.data_syms[idx]);
        for (std::size_t k = 0; k < ctx.m_sc; ++k) row[ctx.sc_start + k] = (*prec)[k];
    }
    return {};
}

Result<LtePucchRxEval> rx_lte_pucch_fmt345(const LteResolvedConfig& cfg,
                                           const threegpp::SlotGridSpec& grid_spec,
                                           const LtePucchCtx& ctx,
                                           std::span<const threegpp::DmrsSymbolPilot> dmrs,
                                           std::span<const ComplexF> synced_slot,
                                           dsp::IFftBackend& fft) {
    const bool is_fmt3 = (cfg.pucch_fmt == LtePucchFormat::F3);
    const bool is_fmt5 = (cfg.pucch_fmt == LtePucchFormat::F5);
    threegpp::AnnexFEvmConfig evm_cfg;
    evm_cfg.alloc_sc_start = ctx.sc_start;
    evm_cfg.alloc_sc_count = ctx.m_sc;
    evm_cfg.mod_scheme = ctx.mod;
    evm_cfg.transform_precoding = true;
    evm_cfg.is_lte_window = true;
    evm_cfg.post_dft_occ_sf = is_fmt5 ? 2u : 1u;
    if (is_fmt5) evm_cfg.post_dft_occ_weights = pucch_f5_occ2_weights(cfg.pucch_occ_idx);
    if (is_fmt3) {
        const auto occ_w = pucch_f3_occ5_weights(cfg.pucch_occ_idx);
        evm_cfg.post_dft_sym_derot.reserve(ctx.data_syms.size());
        evm_cfg.post_dft_sym_unshift.reserve(ctx.data_syms.size());
        for (std::size_t idx = 0; idx < ctx.data_syms.size(); ++idx) {
            evm_cfg.post_dft_sym_derot.push_back(std::conj(occ_w[idx % 5u]));
            evm_cfg.post_dft_sym_unshift.push_back(ctx.n_cs_cell[ctx.data_syms[idx]]);
        }
    }
    evm_cfg.dmrs_pilots.assign(dmrs.begin(), dmrs.end());
    evm_cfg.data_symbol_indices = ctx.data_syms;
    auto evm = threegpp::evaluate_slot_annex_f(grid_spec, synced_slot, evm_cfg, fft);
    if (!evm) return std::unexpected(evm.error());

    LtePucchRxEval ev;
    ev.evm_pct = evm->evm_annex_f_rms_pct;
    ev.evm_peak_db = evm->evm_peak_db;
    ev.raw_grid = std::move(evm->center_raw_grid);

    if (is_fmt3 && evm->equalized_data_symbols.size() == 120) {
        std::vector<ComplexF> despread(24, ComplexF{0.0f, 0.0f});
        for (std::size_t idx = 0; idx < 10; ++idx) {
            const std::size_t slot_half = idx / 5u;
            for (std::size_t k = 0; k < 12; ++k) {
                despread[slot_half * 12u + k] += evm->equalized_data_symbols[idx * 12u + k] * 0.2f;
            }
        }
        const auto descr = threegpp::descramble_llrs_gold(
            threegpp::demodulate_3gpp_llrs(despread, ctx.mod, evm->post_eq_noise_var * 0.2f),
            lte_pucch_c_init(cfg));
        ev.uci_pass = decode_pucch_f3_llrs(cfg, descr, ev.evm_pct <= 40.0);
        ev.const_pts = std::move(despread);
        return ev;
    }

    ev.uci_pass = decode_pucch_tbcc_uci(
        cfg, evm->equalized_data_symbols, ctx.mod, evm->post_eq_noise_var, ev.evm_pct <= 40.0);
    ev.const_pts = std::move(evm->equalized_data_symbols);
    return ev;
}

} // namespace astrolabe::standards::lte
