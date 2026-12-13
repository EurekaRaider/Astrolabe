#include "lte_internal.hpp"

#include <astrolabe/dsp/simd_ops.hpp>
#include <astrolabe/standards/3gpp/annex_f_evm.hpp>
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
#include <string_view>
#include <utility>
#include <vector>

namespace astrolabe::standards::lte {

namespace {

enum class PucchFam : std::uint8_t { Fmt1 = 0, Fmt2 = 1, Fmt345 = 2 };

struct PucchCtx {
    PucchFam fam{PucchFam::Fmt1};
    std::size_t n_rb{1}, sc_start{0}, m_sc{12};
    std::vector<std::size_t> sync_dmrs_syms, mod_rs_syms, data_syms;
    threegpp::ModScheme mod{threegpp::ModScheme::Qpsk};
    std::array<double, 14> alphas_rad{};
};

struct PucchRxEval {
    bool uci_pass{false};
    double evm_pct{100.0}, evm_peak_db{0.0};
    std::vector<ComplexF> const_pts;
    threegpp::ResourceGrid raw_grid;
};

// 3GPP TS 36.211 §5.4.2 / §5.4.2A / §5.4.2B / §5.4.2C scrambling initializer.
[[nodiscard]] std::uint32_t pucch_c_init(const LteResolvedConfig& cfg) noexcept {
    const auto sf = static_cast<std::uint32_t>(cfg.subframe_idx % 10);
    return (((sf + 1u) * (2u * static_cast<std::uint32_t>(cfg.cell_id) + 1u)) << 16u) +
           static_cast<std::uint32_t>(cfg.rnti);
}

[[nodiscard]] PucchCtx build_pucch_ctx(const LteResolvedConfig& cfg) {
    PucchCtx ctx;
    const std::string_view fmt = cfg.pucch_format;
    if (fmt == "1" || fmt == "1A" || fmt == "1B") {
        ctx.fam = PucchFam::Fmt1;
        ctx.sync_dmrs_syms = {2, 3, 4, 9, 10, 11};
        ctx.data_syms = {0, 1, 5, 6, 7, 8, 12, 13};
        ctx.mod = (fmt == "1B") ? threegpp::ModScheme::Qpsk : threegpp::ModScheme::Bpsk;
    } else if (fmt == "2" || fmt == "2A" || fmt == "2B") {
        ctx.fam = PucchFam::Fmt2;
        // Symbols 1 and 8 are unmodulated DMRS; 5 and 12 carry HARQ-ACK d(10) on 2a/2b.
        ctx.sync_dmrs_syms = (fmt == "2") ? std::vector<std::size_t>{1, 5, 8, 12}
                                          : std::vector<std::size_t>{1, 8};
        if (fmt != "2") ctx.mod_rs_syms = {5, 12};
        ctx.data_syms = {0, 2, 3, 4, 6, 7, 9, 10, 11, 13};
    } else {
        ctx.fam = PucchFam::Fmt345;
        ctx.sync_dmrs_syms = (fmt == "3") ? std::vector<std::size_t>{1, 5, 8, 12}
                                          : std::vector<std::size_t>{3, 10};
        ctx.data_syms = (fmt == "3")
                            ? std::vector<std::size_t>{0, 2, 3, 4, 6, 7, 9, 10, 11, 13}
                            : std::vector<std::size_t>{0, 1, 2, 4, 5, 6, 7, 8, 9, 11, 12, 13};
    }
    const std::size_t raw = (fmt == "4") ? std::clamp<std::size_t>(cfg.rb_num, 1, 4) : 1;
    ctx.n_rb = std::min(raw, std::max<std::size_t>(1, cfg.bw.n_rb));
    ctx.m_sc = 12 * ctx.n_rb;
    ctx.sc_start = 12 * std::min(cfg.rb_start, cfg.bw.n_rb - ctx.n_rb);

    // Pre-generate all 14 * 8 = 112 Gold cyclic-shift bits once per TX/RX call.
    const auto bits = threegpp::generate_gold_bits(cfg.cell_id, 112);
    for (std::size_t l = 0; l < 14; ++l) {
        std::size_t n_cs = 0;
        for (std::size_t i = 0; i < 8; ++i) n_cs |= (static_cast<std::size_t>(bits[8 * l + i] & 1u) << i);
        ctx.alphas_rad[l] = (2.0 * std::numbers::pi * static_cast<double>(n_cs % 12)) / 12.0;
    }
    return ctx;
}

[[nodiscard]] std::vector<std::uint8_t> build_pucch_uci_bits(const LteResolvedConfig& cfg, PucchFam fam,
                                                             std::uint32_t payload) {
    if (cfg.pucch_format == "1") return {};
    std::size_t n_bits = std::clamp<std::size_t>(cfg.uci_bits, 12, 64);
    if (fam == PucchFam::Fmt1) n_bits = (cfg.pucch_format == "1B") ? 2 : 1;
    if (fam == PucchFam::Fmt2) n_bits = std::clamp<std::size_t>(cfg.uci_bits, 1, 11);
    return build_lte_uci_info_bits(n_bits, payload);
}

// 3GPP TS 36.211 Table 5.4.2-1: Format 2a/2b HARQ-ACK symbol d(10) on 2nd RS.
[[nodiscard]] ComplexF map_pucch_2ab_rs_symbol(std::string_view fmt, std::size_t cqi_bits,
                                               std::uint32_t payload) noexcept {
    constexpr std::array<ComplexF, 4> kMap2B{{{1.0f, 0.0f}, {0.0f, -1.0f}, {0.0f, 1.0f}, {-1.0f, 0.0f}}};
    const std::size_t b0 = (cqi_bits < 32) ? ((payload >> cqi_bits) & 1u) : 0u;
    if (fmt == "2A") return b0 ? ComplexF{-1.0f, 0.0f} : ComplexF{1.0f, 0.0f};
    const std::size_t b1 = (cqi_bits + 1 < 32) ? ((payload >> (cqi_bits + 1)) & 1u) : 0u;
    return kMap2B[(b0 << 1u) | b1];
}

[[nodiscard]] ComplexF slice_pucch_2ab_rs_symbol(ComplexF sym, std::string_view fmt) noexcept {
    if (fmt == "2A" || std::abs(sym.real()) >= std::abs(sym.imag())) {
        return (sym.real() < 0.0f) ? ComplexF{-1.0f, 0.0f} : ComplexF{1.0f, 0.0f};
    }
    return (sym.imag() < 0.0f) ? ComplexF{0.0f, -1.0f} : ComplexF{0.0f, 1.0f};
}

[[nodiscard]] Result<std::vector<threegpp::DmrsSymbolPilot>> build_pucch_dmrs(
    const LteResolvedConfig& cfg, const PucchCtx& ctx) {
    std::vector<threegpp::DmrsSymbolPilot> out;
    out.reserve(ctx.sync_dmrs_syms.size());
    for (std::size_t l : ctx.sync_dmrs_syms) {
        auto seq = threegpp::generate_low_papr_sequence(ctx.m_sc, cfg.cell_id % 30, 0, ctx.alphas_rad[l]);
        if (!seq) return std::unexpected(seq.error());
        out.push_back(threegpp::DmrsSymbolPilot{l, 0, 1, std::move(*seq)});
    }
    return out;
}

[[nodiscard]] Result<void> write_spread_pucch_sym(const LteResolvedConfig& cfg, const PucchCtx& ctx,
                                                  std::size_t sym_l, ComplexF mod_sym,
                                                  threegpp::ResourceGrid& grid) {
    auto seq = threegpp::generate_low_papr_sequence(ctx.m_sc, cfg.cell_id % 30, 0, ctx.alphas_rad[sym_l]);
    if (!seq) return std::unexpected(seq.error());
    auto row = grid.symbol_row(sym_l);
    for (std::size_t k = 0; k < ctx.m_sc; ++k) row[ctx.sc_start + k] = mod_sym * (*seq)[k];
    return {};
}

[[nodiscard]] Result<void> tx_pucch_fmt12(const LteResolvedConfig& cfg, const PucchCtx& ctx,
                                          std::span<const std::uint8_t> uci_info,
                                          threegpp::ResourceGrid& grid) {
    if (ctx.fam == PucchFam::Fmt1) {
        ComplexF d0{1.0f, 0.0f}; // Format 1: unmodulated SR symbol d(0) = 1
        if (cfg.pucch_format != "1") {
            auto sym_vec = threegpp::modulate_3gpp_bits(uci_info, ctx.mod);
            if (!sym_vec) return std::unexpected(sym_vec.error());
            d0 = (*sym_vec)[0];
        }
        for (std::size_t l : ctx.data_syms) {
            if (auto r = write_spread_pucch_sym(cfg, ctx, l, d0, grid); !r) return r;
        }
        return {};
    }
    auto coded = threegpp::encode_small_uci_bits(uci_info, 20);
    if (!coded) return std::unexpected(coded.error());
    auto qpsk = threegpp::modulate_3gpp_bits(
        threegpp::scramble_bits_gold(*coded, pucch_c_init(cfg)), threegpp::ModScheme::Qpsk);
    if (!qpsk) return std::unexpected(qpsk.error());
    for (std::size_t idx = 0; idx < ctx.data_syms.size(); ++idx) {
        if (auto r = write_spread_pucch_sym(cfg, ctx, ctx.data_syms[idx], (*qpsk)[idx], grid); !r) return r;
    }
    if (!ctx.mod_rs_syms.empty()) {
        const ComplexF d10 = map_pucch_2ab_rs_symbol(cfg.pucch_format, uci_info.size(), cfg.uci_payload);
        for (std::size_t l : ctx.mod_rs_syms) {
            if (auto r = write_spread_pucch_sym(cfg, ctx, l, d10, grid); !r) return r;
        }
    }
    return {};
}

[[nodiscard]] Result<void> tx_pucch_fmt345(const LteResolvedConfig& cfg, const PucchCtx& ctx,
                                           std::span<const std::uint8_t> uci_info,
                                           threegpp::ResourceGrid& grid, dsp::IFftBackend& fft) {
    const bool is_fmt5 = (cfg.pucch_format == "5");
    const std::size_t syms_per_ofdm = is_fmt5 ? (ctx.m_sc / 2) : ctx.m_sc;
    const auto with_crc = threegpp::append_crc_bits(uci_info, threegpp::CrcType::Crc8);
    auto coded = lte_tbcc_encode_ratematch(with_crc, ctx.data_syms.size() * syms_per_ofdm * 2);
    if (!coded) return std::unexpected(coded.error());
    auto qpsk = threegpp::modulate_3gpp_bits(
        threegpp::scramble_bits_gold(*coded, pucch_c_init(cfg)), threegpp::ModScheme::Qpsk);
    if (!qpsk) return std::unexpected(qpsk.error());

    constexpr float kInvSqrt2 = 0.7071067811865475f;
    std::vector<ComplexF> spread(ctx.m_sc);
    for (std::size_t idx = 0; idx < ctx.data_syms.size(); ++idx) {
        std::span<const ComplexF> pre_in(qpsk->data() + idx * syms_per_ofdm, syms_per_ofdm);
        if (is_fmt5) {
            // TS 36.211 §5.4.2C length-2 pre-DFT orthogonal cover code w_0 = [+1, +1] / sqrt(2).
            for (std::size_t k = 0; k < syms_per_ofdm; ++k) {
                spread[k] = spread[k + syms_per_ofdm] = pre_in[k] * kInvSqrt2;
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

[[nodiscard]] double estimate_pucch_channel_and_rho(const threegpp::ResourceGrid& grid,
                                                    std::span<const threegpp::DmrsSymbolPilot> dmrs,
                                                    const PucchCtx& ctx,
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
    // Unbiased cross-DMRS correlation: +1.0 on coherent pilots, 0.0 expected on thermal noise.
    return (sum_energy - indiv_energy) / ((n_dmrs - 1.0) * indiv_energy);
}

[[nodiscard]] Result<ComplexF> despread_pucch_symbol(const threegpp::ResourceGrid& grid,
                                                     std::size_t sym_l, std::span<const ComplexF> h_est,
                                                     const LteResolvedConfig& cfg, const PucchCtx& ctx,
                                                     double& sym_eq_energy_out) {
    auto seq = threegpp::generate_low_papr_sequence(ctx.m_sc, cfg.cell_id % 30, 0, ctx.alphas_rad[sym_l]);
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

[[nodiscard]] Result<bool> eval_pucch_fmt2_uci(const LteResolvedConfig& cfg, const PucchCtx& ctx,
                                               const threegpp::ResourceGrid& grid,
                                               std::span<const ComplexF> h_est,
                                               std::span<const ComplexF> const_pts, bool snr_ok,
                                               double& err2_io, double& ref2_io, double& peak_err2_io) {
    const std::size_t n_cqi = std::clamp<std::size_t>(cfg.uci_bits, 1, 11);
    const auto descr = threegpp::descramble_llrs_gold(
        threegpp::demodulate_3gpp_llrs(const_pts, ctx.mod, 0.02f), pucch_c_init(cfg));
    auto dec = threegpp::decode_small_uci_llrs(descr, n_cqi);
    if (!dec) return false;
    bool pass = snr_ok && (compute_small_uci_rm_corr_ratio(descr, *dec) >= 0.55);

    if (!ctx.mod_rs_syms.empty()) {
        ComplexF rs_acc{0.0f, 0.0f};
        for (std::size_t l : ctx.mod_rs_syms) {
            double eq_e = 0.0;
            auto sym = despread_pucch_symbol(grid, l, h_est, cfg, ctx, eq_e);
            if (!sym) return std::unexpected(sym.error());
            const ComplexF ideal_rs = slice_pucch_2ab_rs_symbol(*sym, cfg.pucch_format);
            const double e2 = static_cast<double>(std::norm(*sym - ideal_rs));
            err2_io += e2;
            ref2_io += 1.0;
            peak_err2_io = std::max(peak_err2_io, e2);
            rs_acc += *sym;
        }
        rs_acc /= static_cast<float>(ctx.mod_rs_syms.size());
        const ComplexF dec_d10 = slice_pucch_2ab_rs_symbol(rs_acc, cfg.pucch_format);
        pass = pass && (std::abs(rs_acc - dec_d10) < 0.6f);
        if (cfg.expected_uci_payload.has_value()) {
            const ComplexF exp_d10 = map_pucch_2ab_rs_symbol(cfg.pucch_format, n_cqi, *cfg.expected_uci_payload);
            pass = pass && (std::abs(dec_d10 - exp_d10) < 0.25f);
        }
    }
    if (cfg.expected_uci_payload.has_value()) {
        pass = pass && (*dec == build_pucch_uci_bits(cfg, PucchFam::Fmt2, *cfg.expected_uci_payload));
    }
    return pass;
}

[[nodiscard]] bool eval_pucch_fmt1_uci(const LteResolvedConfig& cfg, const PucchCtx& ctx,
                                       std::span<const ComplexF> pts, bool snr_ok) {
    if (!snr_ok || pts.empty()) return false;
    ComplexF sum_sym{0.0f, 0.0f};
    for (const auto& c : pts) sum_sym += c;
    sum_sym /= static_cast<float>(pts.size());
    if (cfg.pucch_format == "1") return sum_sym.real() > 0.5f * std::abs(sum_sym);
    if (!cfg.expected_uci_payload.has_value()) return true;
    const auto exp = build_pucch_uci_bits(cfg, PucchFam::Fmt1, *cfg.expected_uci_payload);
    const auto sl = threegpp::slice_3gpp_symbol(sum_sym, ctx.mod, 0);
    return std::equal(exp.begin(), exp.end(), std::begin(sl.hard_bits));
}

[[nodiscard]] Result<PucchRxEval> rx_pucch_despread_12(
    const LteResolvedConfig& cfg, const threegpp::SlotGridSpec& grid_spec, const PucchCtx& ctx,
    std::span<const threegpp::DmrsSymbolPilot> dmrs, std::span<const ComplexF> synced_slot,
    dsp::IFftBackend& fft) {
    auto grid = threegpp::demodulate_slot_grid(grid_spec, synced_slot, 0, 0, fft);
    if (!grid) return std::unexpected(grid.error());
    std::vector<ComplexF> h_est;
    const double dmrs_rho = estimate_pucch_channel_and_rho(*grid, dmrs, ctx, h_est);

    PucchRxEval ev;
    double err2 = 0.0, ref2 = 0.0, peak_err2 = 0.0, out_e = 0.0, in_e = 0.0;
    for (std::size_t l : ctx.data_syms) {
        double eq_e = 0.0;
        auto acc = despread_pucch_symbol(*grid, l, h_est, cfg, ctx, eq_e);
        if (!acc) return std::unexpected(acc.error());
        out_e += static_cast<double>(std::norm(*acc));
        in_e += eq_e;
        const ComplexF ideal = (cfg.pucch_format == "1")
                                   ? ComplexF{1.0f, 0.0f}
                                   : threegpp::slice_3gpp_symbol(*acc, ctx.mod, 0).ideal;
        const double e2 = static_cast<double>(std::norm(*acc - ideal));
        err2 += e2;
        ref2 += static_cast<double>(std::norm(ideal));
        peak_err2 = std::max(peak_err2, e2);
        ev.const_pts.push_back(*acc);
    }
    const double despread_ratio = (in_e > 1e-20) ? (out_e / in_e) : 0.0;
    const double data_evm_pct = (ref2 > 0.0) ? (100.0 * std::sqrt(err2 / ref2)) : 100.0;
    const bool snr_ok = (dmrs_rho >= 0.45) && (despread_ratio >= 0.35) && (data_evm_pct <= 35.0);
    if (ctx.fam == PucchFam::Fmt1) {
        ev.uci_pass = eval_pucch_fmt1_uci(cfg, ctx, ev.const_pts, snr_ok);
    } else {
        auto ok = eval_pucch_fmt2_uci(cfg, ctx, *grid, h_est, ev.const_pts, snr_ok, err2, ref2, peak_err2);
        if (!ok) return std::unexpected(ok.error());
        ev.uci_pass = *ok;
    }
    ev.evm_pct = (ref2 > 0.0) ? (100.0 * std::sqrt(err2 / ref2)) : 100.0;
    ev.evm_peak_db = 10.0 * std::log10(std::max(peak_err2, 1e-10));
    ev.raw_grid = std::move(*grid);
    return ev;
}

[[nodiscard]] bool decode_pucch_tbcc_uci(const LteResolvedConfig& cfg, std::span<const ComplexF> pts,
                                         threegpp::ModScheme mod, float noise_var, bool signal_ok) {
    if (!signal_ok) return false;
    const auto llrs = threegpp::descramble_llrs_gold(
        threegpp::demodulate_3gpp_llrs(pts, mod, noise_var), pucch_c_init(cfg));
    auto dec = lte_tbcc_deratematch_decode(llrs, std::clamp<std::size_t>(cfg.uci_bits, 12, 64) + 8);
    if (!dec || !threegpp::verify_crc_bits(*dec, threegpp::CrcType::Crc8)) return false;
    if (!cfg.expected_uci_payload.has_value()) return true;
    const auto exp = build_pucch_uci_bits(cfg, PucchFam::Fmt345, *cfg.expected_uci_payload);
    return std::equal(exp.begin(), exp.end(), dec->begin());
}

[[nodiscard]] Result<PucchRxEval> rx_pucch_fmt5(
    const LteResolvedConfig& cfg, const threegpp::SlotGridSpec& grid_spec, const PucchCtx& ctx,
    std::span<const threegpp::DmrsSymbolPilot> dmrs, std::span<const ComplexF> synced_slot,
    dsp::IFftBackend& fft) {
    auto grid = threegpp::demodulate_slot_grid(grid_spec, synced_slot, 0, 0, fft);
    if (!grid) return std::unexpected(grid.error());
    std::vector<ComplexF> h_est, eq_sc(ctx.m_sc);
    const double dmrs_rho = estimate_pucch_channel_and_rho(*grid, dmrs, ctx, h_est);

    constexpr float kInvSqrt2 = 0.7071067811865475f;
    const std::size_t half_sc = ctx.m_sc / 2;
    PucchRxEval ev;
    ev.const_pts.reserve(ctx.data_syms.size() * half_sc);
    double err2 = 0.0, ref2 = 0.0, peak_err2 = 0.0;
    for (std::size_t l : ctx.data_syms) {
        const auto row = grid->symbol_row(l);
        for (std::size_t k = 0; k < ctx.m_sc; ++k) {
            eq_sc[k] = (row[ctx.sc_start + k] * std::conj(h_est[k])) /
                       std::max(std::norm(h_est[k]), 1e-18f);
        }
        auto td = threegpp::transform_deprecode(eq_sc, fft);
        if (!td) return std::unexpected(td.error());
        for (std::size_t k = 0; k < half_sc; ++k) {
            const ComplexF d_hat = ((*td)[k] + (*td)[k + half_sc]) * kInvSqrt2;
            const auto sl = threegpp::slice_3gpp_symbol(d_hat, ctx.mod, 0);
            const double e2 = static_cast<double>(std::norm(d_hat - sl.ideal));
            err2 += e2;
            ref2 += static_cast<double>(std::norm(sl.ideal));
            peak_err2 = std::max(peak_err2, e2);
            ev.const_pts.push_back(d_hat);
        }
    }
    const float nvar = static_cast<float>(
        std::clamp(err2 / std::max<double>(1.0, static_cast<double>(ev.const_pts.size())), 1e-6, 2.0));
    ev.evm_pct = (ref2 > 0.0) ? (100.0 * std::sqrt(err2 / ref2)) : 100.0;
    ev.evm_peak_db = 10.0 * std::log10(std::max(peak_err2, 1e-10));
    ev.uci_pass = decode_pucch_tbcc_uci(
        cfg, ev.const_pts, ctx.mod, nvar, (dmrs_rho >= 0.45) && (ev.evm_pct <= 40.0));
    ev.raw_grid = std::move(*grid);
    return ev;
}

[[nodiscard]] Result<PucchRxEval> rx_pucch_fmt345(
    const LteResolvedConfig& cfg, const threegpp::SlotGridSpec& grid_spec, const PucchCtx& ctx,
    std::span<const threegpp::DmrsSymbolPilot> dmrs, std::span<const ComplexF> synced_slot,
    dsp::IFftBackend& fft) {
    if (cfg.pucch_format == "5") return rx_pucch_fmt5(cfg, grid_spec, ctx, dmrs, synced_slot, fft);
    threegpp::AnnexFEvmConfig evm_cfg;
    evm_cfg.alloc_sc_start = ctx.sc_start;
    evm_cfg.alloc_sc_count = ctx.m_sc;
    evm_cfg.mod_scheme = ctx.mod;
    evm_cfg.transform_precoding = true;
    evm_cfg.dmrs_pilots.assign(dmrs.begin(), dmrs.end());
    evm_cfg.data_symbol_indices = ctx.data_syms;
    auto evm = threegpp::evaluate_slot_annex_f(grid_spec, synced_slot, evm_cfg, fft);
    if (!evm) return std::unexpected(evm.error());

    PucchRxEval ev;
    ev.evm_pct = evm->evm_annex_f_rms_pct;
    ev.evm_peak_db = evm->evm_peak_db;
    ev.uci_pass = decode_pucch_tbcc_uci(
        cfg, evm->equalized_data_symbols, ctx.mod, evm->post_eq_noise_var, ev.evm_pct <= 40.0);
    ev.const_pts = std::move(evm->equalized_data_symbols);
    ev.raw_grid = std::move(evm->center_raw_grid);
    return ev;
}

[[nodiscard]] MeasurementResult assemble_pucch_result(const CalibratedBurstMeta& meta,
                                                      const LteResolvedConfig& cfg, const PucchCtx& ctx,
                                                      const threegpp::SlotSyncResult& sync,
                                                      PucchRxEval&& rx_ev, SpectrumTrace&& spec_tr) {
    const auto pwr = dsp::compute_power_stats_mw(sync.cfo_corrected_slot);
    const double p_rms_dbm = 10.0 * std::log10(std::max(1e-20, pwr.mean_mw));
    const double p_peak_dbm = 10.0 * std::log10(std::max(1e-20, pwr.peak_mw));
    const double evm_db = 20.0 * std::log10(std::max(1e-5, rx_ev.evm_pct / 100.0));
    const double evm_lim_pct = cfg.evm_limit_pct.value_or(lte_normative_evm_limit_pct(ctx.mod));
    const bool pass = std::isfinite(rx_ev.evm_pct) && (rx_ev.evm_pct <= evm_lim_pct) &&
                      rx_ev.uci_pass &&
                      check_lte_freq_error_pass(cfg, meta.center_freq_hz, sync.freq_error_hz);
    auto res = make_lte_base_result("LTE_PUCCH_F" + cfg.pucch_format, pass, meta, std::move(spec_tr));
    res.constellation = std::move(rx_ev.const_pts);
    res.rb_profile = threegpp::build_rb_power_profile(rx_ev.raw_grid, ctx.sc_start / 12, ctx.n_rb, 15.0);
    res.metrics = {
        {"POWER_RMS", p_rms_dbm, "dBm"}, {"EVM_RMS_PCT", rx_ev.evm_pct, "%"},
        {"EVM_RMS_DB", evm_db, "dB"}, {"EVM_PEAK_DB", rx_ev.evm_peak_db, "dB"},
        {"POWER_PEAK", p_peak_dbm, "dBm"}, {"PAPR", p_peak_dbm - p_rms_dbm, "dB"},
        {"FREQ_ERROR", sync.freq_error_hz, "Hz"}, {"CRC_PASS", rx_ev.uci_pass ? 1.0 : 0.0, ""},
        {"UCI_PASS", rx_ev.uci_pass ? 1.0 : 0.0, ""}, {"BLER_PCT", rx_ev.uci_pass ? 0.0 : 100.0, "%"},
    };
    return res;
}

} // namespace

Result<IdealBasebandWaveform> generate_lte_pucch(const LteResolvedConfig& cfg, dsp::IFftBackend& fft) {
    const auto grid_spec = make_lte_slot_grid(cfg.bw, false, cfg.half_sc_shift);
    const auto ctx = build_pucch_ctx(cfg);
    auto dmrs = build_pucch_dmrs(cfg, ctx);
    if (!dmrs) return std::unexpected(dmrs.error());

    threegpp::ResourceGrid grid(14, grid_spec.total_sc());
    for (const auto& p : *dmrs) {
        auto row = grid.symbol_row(p.symbol_idx);
        for (std::size_t k = 0; k < ctx.m_sc; ++k) row[ctx.sc_start + k] = p.ref_symbols[k];
    }
    const auto uci_info = build_pucch_uci_bits(cfg, ctx.fam, cfg.uci_payload);
    auto tx_res = (ctx.fam == PucchFam::Fmt345) ? tx_pucch_fmt345(cfg, ctx, uci_info, grid, fft)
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
                                            const LteResolvedConfig& cfg, dsp::IFftBackend& fft) {
    const auto grid_spec = make_lte_slot_grid(cfg.bw, false, cfg.half_sc_shift, meta.sample_rate_hz);
    const auto ctx = build_pucch_ctx(cfg);
    auto dmrs = build_pucch_dmrs(cfg, ctx);
    if (!dmrs) return std::unexpected(dmrs.error());
    auto sync = threegpp::acquire_slot_sync(iq, grid_spec, 0, ctx.sc_start, ctx.m_sc, *dmrs, fft);
    if (!sync) return std::unexpected(sync.error());

    auto rx_ev = (ctx.fam == PucchFam::Fmt345)
                     ? rx_pucch_fmt345(cfg, grid_spec, ctx, *dmrs, sync->cfo_corrected_slot, fft)
                     : rx_pucch_despread_12(cfg, grid_spec, ctx, *dmrs, sync->cfo_corrected_slot, fft);
    if (!rx_ev) return std::unexpected(rx_ev.error());
    auto spec_tr = threegpp::build_burst_spectrum_trace(
        sync->cfo_corrected_slot, meta.center_freq_hz, grid_spec.sample_rate_hz(), fft, 2048);
    if (!spec_tr) return std::unexpected(spec_tr.error());
    return assemble_pucch_result(meta, cfg, ctx, *sync, std::move(*rx_ev), std::move(*spec_tr));
}

} // namespace astrolabe::standards::lte
