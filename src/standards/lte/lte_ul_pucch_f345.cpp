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

// 3GPP TS 36.211 §5.4.2A slot-dependent Format 3 OCC index: n_oc,1 = (3 * n_oc,0) mod 5.
[[nodiscard]] constexpr std::size_t pucch_f3_slot_occ(std::size_t occ_idx,
                                                      std::size_t slot_half) noexcept {
    const std::size_t n_oc0 = occ_idx % 5u;
    return (slot_half == 0u) ? n_oc0 : ((3u * n_oc0) % 5u);
}

// 3GPP TS 36.211 §5.4.2A Format 3 symbol phase hop: exp(j * (pi/2) * floor(n_cs^cell / 64)).
[[nodiscard]] constexpr ComplexF pucch_f3_phase_hop(std::size_t n_cs_raw) noexcept {
    constexpr std::array<ComplexF, 4> kQuad{{
        {1.0f, 0.0f}, {0.0f, 1.0f}, {-1.0f, 0.0f}, {0.0f, -1.0f},
    }};
    return kQuad[(n_cs_raw / 64u) & 3u];
}

// 3GPP TS 36.211 §5.5.2.1.1 PUSCH/PUCCH-F4/F5 DMRS n_PN(n_s) cyclic shift.
[[nodiscard]] std::size_t lte_pusch_dmrs_n_pn(std::uint16_t cell_id, std::size_t slot_ns) {
    const std::uint32_t c_init =
        32u * static_cast<std::uint32_t>(cell_id / 30u) + static_cast<std::uint32_t>(cell_id % 30u);
    const auto bits = threegpp::generate_gold_slice(c_init, 8u * 7u * (slot_ns % 20u), 8u);
    std::size_t n_pn = 0;
    for (std::size_t i = 0; i < 8; ++i) {
        n_pn |= (static_cast<std::size_t>(bits[i] & 1u) << i);
    }
    return n_pn;
}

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

[[nodiscard]] bool verify_rm32_llrs(std::span<const float> llrs,
                                    std::span<const std::uint8_t> decoded) {
    auto re_enc = threegpp::encode_rm32_uci_bits(decoded, llrs.size());
    if (!re_enc || re_enc->size() != llrs.size()) return false;
    double agreed = 0.0, abs_sum = 0.0;
    for (std::size_t i = 0; i < llrs.size(); ++i) {
        if (!std::isfinite(llrs[i])) return false;
        const double v = static_cast<double>(llrs[i]);
        agreed += (((*re_enc)[i] & 1u) != 0u) ? -v : v;
        abs_sum += std::abs(v);
    }
    const double mean_abs = abs_sum / static_cast<double>(llrs.size());
    return (mean_abs >= 0.35) && (abs_sum > 1e-12) && ((agreed / abs_sum) >= 0.55);
}

// 3GPP TS 36.212 §5.2.3.1 Format 3 48-bit single (O <= 11) or dual (12 <= O <= 22) (32, O) RM.
[[nodiscard]] Result<std::vector<std::uint8_t>> encode_pucch_f3_bits(
    std::span<const std::uint8_t> uci_info) {
    if (uci_info.size() <= 11) {
        return threegpp::encode_rm32_uci_bits(uci_info, 48);
    }
    const std::size_t a1 = (uci_info.size() + 1u) / 2u;
    const std::size_t a2 = uci_info.size() - a1;
    auto rm1 = threegpp::encode_rm32_uci_bits(uci_info.subspan(0, a1), 24);
    if (!rm1) return std::unexpected(rm1.error());
    auto rm2 = threegpp::encode_rm32_uci_bits(uci_info.subspan(a1, a2), 24);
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
    const std::size_t a_tot = std::clamp<std::size_t>(cfg.uci_bits, 1, 22);
    std::vector<std::uint8_t> decoded;
    if (a_tot <= 11) {
        auto d = threegpp::decode_rm32_uci_llrs(descr_llrs, a_tot);
        if (!d || !verify_rm32_llrs(descr_llrs, *d)) return false;
        decoded = std::move(*d);
    } else {
        const std::size_t a1 = (a_tot + 1u) / 2u;
        const std::size_t a2 = a_tot - a1;
        std::array<float, 24> llr1{}, llr2{};
        for (std::size_t k = 0; k < 12; ++k) {
            llr1[2 * k + 0] = descr_llrs[4 * k + 0];
            llr1[2 * k + 1] = descr_llrs[4 * k + 1];
            llr2[2 * k + 0] = descr_llrs[4 * k + 2];
            llr2[2 * k + 1] = descr_llrs[4 * k + 3];
        }
        auto d1 = threegpp::decode_rm32_uci_llrs(llr1, a1);
        auto d2 = threegpp::decode_rm32_uci_llrs(llr2, a2);
        if (!d1 || !d2 || !verify_rm32_llrs(llr1, *d1) || !verify_rm32_llrs(llr2, *d2)) {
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

    const std::array<std::array<ComplexF, 5>, 2> occ_w{{
        pucch_f3_occ5_weights(pucch_f3_slot_occ(cfg.pucch_occ_idx, 0)),
        pucch_f3_occ5_weights(pucch_f3_slot_occ(cfg.pucch_occ_idx, 1)),
    }};
    std::array<ComplexF, 12> sym_buf{};
    for (std::size_t idx = 0; idx < ctx.data_syms.size(); ++idx) {
        const std::size_t sym_l = ctx.data_syms[idx];
        const std::size_t slot_half = idx / 5u;
        const ComplexF w = occ_w[slot_half][idx % 5u] * pucch_f3_phase_hop(ctx.n_cs_cell_raw[sym_l]);
        const std::size_t cs = ctx.n_cs_cell[sym_l];
        for (std::size_t k = 0; k < 12; ++k) {
            sym_buf[k] = w * (*qpsk)[slot_half * 12u + ((k + cs) % 12u)];
        }
        auto prec = threegpp::transform_precode(sym_buf, fft);
        if (!prec) return std::unexpected(prec.error());
        auto row = grid.symbol_row(sym_l);
        const std::size_t sc_s = ctx.sc_start_for_sym(sym_l);
        for (std::size_t k = 0; k < 12; ++k) row[sc_s + k] = (*prec)[k];
    }
    return {};
}

[[nodiscard]] bool decode_pucch_tbcc_uci(const LteResolvedConfig& cfg,
                                         std::span<const ComplexF> pts,
                                         threegpp::ModScheme mod,
                                         float noise_var,
                                         double evm_pct) {
    if (!std::isfinite(evm_pct) || evm_pct > 40.0 || pts.empty()) return false;
    const auto llrs = threegpp::descramble_llrs_gold(
        threegpp::demodulate_3gpp_llrs(pts, mod, noise_var), lte_pucch_c_init(cfg));
    double abs_sum = 0.0;
    for (float v : llrs) {
        if (!std::isfinite(v)) return false;
        abs_sum += std::abs(static_cast<double>(v));
    }
    if (llrs.empty() || (abs_sum / static_cast<double>(llrs.size())) < 0.35) return false;
    auto dec =
        lte_tbcc_deratematch_decode(llrs, std::clamp<std::size_t>(cfg.uci_bits, 12, 64) + 8);
    if (!dec || !threegpp::verify_crc_bits(*dec, threegpp::CrcType::Crc8)) return false;
    if (!cfg.expected_uci_payload.has_value()) return true;
    const auto exp = build_lte_pucch_uci_bits(cfg, LtePucchFam::Fmt345, *cfg.expected_uci_payload);
    return std::equal(exp.begin(), exp.end(), dec->begin());
}

[[nodiscard]] Result<threegpp::AnnexFEvmResult> eval_pucch_fmt345_slot_half(
    const LteResolvedConfig& cfg,
    const threegpp::SlotGridSpec& grid_spec,
    const LtePucchCtx& ctx,
    std::span<const threegpp::DmrsSymbolPilot> dmrs,
    std::span<const ComplexF> synced_slot,
    std::size_t slot_half,
    dsp::IFftBackend& fft) {
    const bool is_fmt3 = (cfg.pucch_fmt == LtePucchFormat::F3);
    const bool is_fmt5 = (cfg.pucch_fmt == LtePucchFormat::F5);
    threegpp::AnnexFEvmConfig evm_cfg;
    evm_cfg.alloc_sc_start = (slot_half == 0u) ? ctx.sc_start0 : ctx.sc_start1;
    evm_cfg.alloc_sc_count = ctx.m_sc;
    evm_cfg.mod_scheme = ctx.mod;
    evm_cfg.transform_precoding = true;
    evm_cfg.is_lte_window = true;
    evm_cfg.post_dft_occ_sf = is_fmt5 ? 2u : 1u;
    if (is_fmt5) evm_cfg.post_dft_occ_weights = pucch_f5_occ2_weights(cfg.pucch_occ_idx);

    // Evaluate each 7-symbol slot independently so the mirrored other slot's near-DC energy
    // cannot leak into this slot's 0-Hz carrier-leakage (LO DC) estimate.
    auto half_spec = grid_spec;
    half_spec.symbols_per_slot = 7;
    const std::size_t half_len = threegpp::slot_total_samples(half_spec, 0);
    if ((slot_half + 1u) * half_len > synced_slot.size()) {
        return make_error(ErrorCode::InvalidArgument, "LTE PUCCH slot buffer shorter than 14 symbols");
    }
    const auto half_iq = synced_slot.subspan(slot_half * half_len, half_len);

    for (const auto& p : dmrs) {
        if ((p.symbol_idx >= 7u ? 1u : 0u) != slot_half) continue;
        auto local_p = p;
        local_p.symbol_idx = p.symbol_idx % 7u;
        local_p.sc_offset = 0;
        evm_cfg.dmrs_pilots.push_back(std::move(local_p));
    }
    const auto occ_w = pucch_f3_occ5_weights(pucch_f3_slot_occ(cfg.pucch_occ_idx, slot_half));
    for (std::size_t sym_l : ctx.data_syms) {
        if ((sym_l >= 7u ? 1u : 0u) != slot_half) continue;
        const std::size_t m_in_slot = evm_cfg.data_symbol_indices.size();
        evm_cfg.data_symbol_indices.push_back(sym_l % 7u);
        if (is_fmt3) {
            const ComplexF w = occ_w[m_in_slot % 5u] * pucch_f3_phase_hop(ctx.n_cs_cell_raw[sym_l]);
            evm_cfg.post_dft_sym_derot.push_back(std::conj(w));
            evm_cfg.post_dft_sym_unshift.push_back(ctx.n_cs_cell[sym_l]);
        }
    }
    return threegpp::evaluate_slot_annex_f(half_spec, half_iq, evm_cfg, fft);
}

// 3GPP TS 36.211 §5.4: n_cs^cell(n_s, l) reads 112 Gold bits starting at 112 * (subframe % 10).
void populate_lte_pucch_cell_ncs(const LteResolvedConfig& cfg, LtePucchCtx& ctx) {
    const auto bits =
        threegpp::generate_gold_slice(cfg.cell_id, 112u * (cfg.subframe_idx % 10u), 112u);
    for (std::size_t l = 0; l < 14; ++l) {
        std::size_t n_cs = 0;
        for (std::size_t i = 0; i < 8; ++i) {
            n_cs |= (static_cast<std::size_t>(bits[8 * l + i] & 1u) << i);
        }
        ctx.n_cs_cell_raw[l] = n_cs;
        ctx.n_cs_cell[l] = n_cs % 12u;
        ctx.alphas_rad[l] =
            (2.0 * std::numbers::pi * static_cast<double>(ctx.n_cs_cell[l])) / 12.0;
    }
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
    ctx.prb0 = std::min(cfg.rb_start, cfg.bw.n_rb - ctx.n_rb);
    ctx.prb1 = cfg.bw.n_rb - ctx.n_rb - ctx.prb0;
    ctx.sc_start0 = 12 * ctx.prb0;
    ctx.sc_start1 = 12 * ctx.prb1;
    populate_lte_pucch_cell_ncs(cfg, ctx);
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
        n_bits = std::clamp<std::size_t>(cfg.uci_bits, 1, 22);
    }
    return build_lte_uci_info_bits(n_bits, payload);
}

Result<std::vector<threegpp::DmrsSymbolPilot>> build_lte_pucch_dmrs(const LteResolvedConfig& cfg,
                                                                    const LtePucchCtx& ctx) {
    // 3GPP TS 36.211 Table 5.5.2.2.1-3 Format 3 (N_SF=5) DMRS cyclic shift offset.
    constexpr std::array<std::size_t, 5> kF3DmrsShift{{0, 3, 6, 8, 10}};
    std::vector<threegpp::DmrsSymbolPilot> out;
    out.reserve(ctx.sync_dmrs_syms.size());
    for (std::size_t idx = 0; idx < ctx.sync_dmrs_syms.size(); ++idx) {
        const std::size_t l = ctx.sync_dmrs_syms[idx];
        const std::size_t slot_half = (l >= 7u) ? 1u : 0u;
        double alpha_rad = ctx.alphas_rad[l];
        if (cfg.pucch_fmt == LtePucchFormat::F3) {
            const std::size_t n_oc = pucch_f3_slot_occ(cfg.pucch_occ_idx, slot_half);
            const std::size_t cs = (ctx.n_cs_cell[l] + kF3DmrsShift[n_oc]) % 12u;
            alpha_rad = (2.0 * std::numbers::pi * static_cast<double>(cs)) / 12.0;
        } else if (cfg.pucch_fmt == LtePucchFormat::F4 || cfg.pucch_fmt == LtePucchFormat::F5) {
            const std::size_t ns = 2u * (cfg.subframe_idx % 10u) + slot_half;
            const std::size_t f5_off =
                (cfg.pucch_fmt == LtePucchFormat::F5) ? (6u * (cfg.pucch_occ_idx & 1u)) : 0u;
            const std::size_t cs = (lte_pusch_dmrs_n_pn(cfg.cell_id, ns) + f5_off) % 12u;
            alpha_rad = (2.0 * std::numbers::pi * static_cast<double>(cs)) / 12.0;
        }
        auto seq = threegpp::generate_low_papr_sequence(
            ctx.m_sc, cfg.cell_id % 30, 0, alpha_rad, true);
        if (!seq) return std::unexpected(seq.error());
        if (ctx.fam == LtePucchFam::Fmt1) {
            const ComplexF w = pucch_f1_dmrs_occ3(cfg.pucch_occ_idx, idx % 3u);
            for (auto& s : *seq) s *= w;
        }
        out.push_back(threegpp::DmrsSymbolPilot{l, ctx.sc_start_for_sym(l), 1, std::move(*seq)});
    }
    return out;
}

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
        const std::size_t sym_l = ctx.data_syms[idx];
        auto row = grid.symbol_row(sym_l);
        const std::size_t sc_s = ctx.sc_start_for_sym(sym_l);
        for (std::size_t k = 0; k < ctx.m_sc; ++k) row[sc_s + k] = (*prec)[k];
    }
    return {};
}

Result<LtePucchRxEval> rx_lte_pucch_fmt345(const LteResolvedConfig& cfg,
                                           const threegpp::SlotGridSpec& grid_spec,
                                           const LtePucchCtx& ctx,
                                           std::span<const threegpp::DmrsSymbolPilot> dmrs,
                                           std::span<const ComplexF> synced_slot,
                                           dsp::IFftBackend& fft) {
    auto evm0 = eval_pucch_fmt345_slot_half(cfg, grid_spec, ctx, dmrs, synced_slot, 0, fft);
    if (!evm0) return std::unexpected(evm0.error());
    auto evm1 = eval_pucch_fmt345_slot_half(cfg, grid_spec, ctx, dmrs, synced_slot, 1, fft);
    if (!evm1) return std::unexpected(evm1.error());

    constexpr double kInvSqrt2 = 0.7071067811865475;
    LtePucchRxEval ev;
    const double low_rms = std::hypot(evm0->evm_low_rms_pct, evm1->evm_low_rms_pct) * kInvSqrt2;
    const double high_rms = std::hypot(evm0->evm_high_rms_pct, evm1->evm_high_rms_pct) * kInvSqrt2;
    ev.evm_pct = std::max(low_rms, high_rms);
    ev.evm_peak_db = std::max(evm0->evm_peak_db, evm1->evm_peak_db);
    ev.raw_grid = threegpp::ResourceGrid(14, grid_spec.total_sc());
    for (std::size_t l = 0; l < 7 && l < evm0->center_raw_grid.num_symbols; ++l) {
        const auto s0 = evm0->center_raw_grid.symbol_row(l);
        auto d0 = ev.raw_grid.symbol_row(l);
        std::copy(s0.begin(), s0.end(), d0.begin());
    }
    for (std::size_t l = 0; l < 7 && l < evm1->center_raw_grid.num_symbols; ++l) {
        const auto s1 = evm1->center_raw_grid.symbol_row(l);
        auto d1 = ev.raw_grid.symbol_row(7 + l);
        std::copy(s1.begin(), s1.end(), d1.begin());
    }

    std::vector<ComplexF> eq_all = std::move(evm0->equalized_data_symbols);
    eq_all.insert(eq_all.end(), evm1->equalized_data_symbols.begin(),
                  evm1->equalized_data_symbols.end());
    const float noise_var = 0.5f * (evm0->post_eq_noise_var + evm1->post_eq_noise_var);

    if (cfg.pucch_fmt == LtePucchFormat::F3 && eq_all.size() == 120) {
        std::vector<ComplexF> despread(24, ComplexF{0.0f, 0.0f});
        for (std::size_t idx = 0; idx < 10; ++idx) {
            const std::size_t slot_half = idx / 5u;
            for (std::size_t k = 0; k < 12; ++k) {
                despread[slot_half * 12u + k] += eq_all[idx * 12u + k] * 0.2f;
            }
        }
        const auto descr = threegpp::descramble_llrs_gold(
            threegpp::demodulate_3gpp_llrs(despread, ctx.mod, noise_var * 0.2f),
            lte_pucch_c_init(cfg));
        ev.uci_pass = decode_pucch_f3_llrs(cfg, descr, std::isfinite(ev.evm_pct) && ev.evm_pct <= 40.0);
        ev.const_pts = std::move(despread);
        return ev;
    }

    ev.uci_pass = decode_pucch_tbcc_uci(cfg, eq_all, ctx.mod, noise_var, ev.evm_pct);
    ev.const_pts = std::move(eq_all);
    return ev;
}

} // namespace astrolabe::standards::lte
