#include "nr_pucch_internal.hpp"

#include <astrolabe/standards/3gpp/annex_f_evm.hpp>
#include <astrolabe/standards/3gpp/sequences.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <numbers>
#include <span>
#include <utility>
#include <vector>

namespace astrolabe::standards::nr {

namespace {

[[nodiscard]] std::size_t format0_mcs_from_bits(std::span<const std::uint8_t> bits) noexcept {
    if (bits.size() == 1) return (bits[0] != 0u) ? 6u : 0u;
    constexpr std::array<std::size_t, 4> kMap{{0, 3, 9, 6}};
    return kMap[static_cast<std::uint8_t>(((bits[0] & 1u) << 1u) | (bits[1] & 1u))];
}

[[nodiscard]] std::vector<std::uint8_t> format0_bits_from_mcs(std::size_t m_cs,
                                                              std::size_t num_bits) {
    if (num_bits == 1) return {static_cast<std::uint8_t>((m_cs == 6u) ? 1u : 0u)};
    if (m_cs == 0u) return {0u, 0u};
    if (m_cs == 3u) return {0u, 1u};
    return (m_cs == 9u) ? std::vector<std::uint8_t>{1u, 0u} : std::vector<std::uint8_t>{1u, 1u};
}

struct Format0CandSeq {
    std::size_t m_cs{0};
    std::vector<ComplexF> s12;
    std::vector<ComplexF> s13;
};

[[nodiscard]] Result<std::vector<Format0CandSeq>> build_pucch_f0_candidates(
    const NrResolvedConfig& cfg,
    const std::array<double, 14>& alphas_rad,
    std::size_t num_uci_bits) {
    constexpr std::array<std::size_t, 2> kCands1{{0u, 6u}};
    constexpr std::array<std::size_t, 4> kCands2{{0u, 3u, 6u, 9u}};
    const auto cands = (num_uci_bits == 1) ? std::span<const std::size_t>(kCands1)
                                           : std::span<const std::size_t>(kCands2);
    std::vector<Format0CandSeq> out;
    out.reserve(cands.size());
    for (std::size_t m_cs : cands) {
        const double mcs_rad = (2.0 * std::numbers::pi * static_cast<double>(m_cs)) / 12.0;
        auto s12 = threegpp::generate_low_papr_sequence(12, cfg.cell_id % 30, 0,
                                                        alphas_rad[12] + mcs_rad);
        auto s13 = threegpp::generate_low_papr_sequence(12, cfg.cell_id % 30, 0,
                                                        alphas_rad[13] + mcs_rad);
        if (!s12 || !s13) return make_error(ErrorCode::InternalError, "PUCCH F0 sequence error");
        out.push_back(Format0CandSeq{m_cs, std::move(*s12), std::move(*s13)});
    }
    return out;
}

void compute_f0_joint_metrics(std::span<const ComplexF> row12_alloc,
                              std::span<const ComplexF> row13_alloc,
                              std::span<const ComplexF> s12,
                              std::span<const ComplexF> s13,
                              double& rho_out,
                              NrPucchRxEval& out) {
    // demodulate_slot_grid already compensates any cp_off subcarrier phase ramp.
    std::array<ComplexF, 24> y_vec{};
    std::array<ComplexF, 24> ref_seq{};
    std::complex<double> num{0.0, 0.0};
    double e_y = 0.0;
    for (std::size_t k = 0; k < 12; ++k) {
        y_vec[k] = row12_alloc[k];
        y_vec[12 + k] = row13_alloc[k];
        ref_seq[k] = s12[k];
        ref_seq[12 + k] = s13[k];
        for (std::size_t idx : {k, 12 + k}) {
            const std::complex<double> yd(y_vec[idx].real(), y_vec[idx].imag());
            const std::complex<double> sd(ref_seq[idx].real(), ref_seq[idx].imag());
            num += yd * std::conj(sd);
            e_y += std::norm(yd);
        }
    }
    if (!(e_y > 1e-20) || !(std::norm(num) > 1e-30)) {
        rho_out = 0.0;
        out.evm_pct = 100.0;
        out.evm_peak_db = 0.0;
        return;
    }
    const std::complex<double> h_hat = num / 24.0;
    rho_out = std::abs(num) / std::sqrt(24.0 * e_y);
    const double h_pow = std::norm(h_hat);
    double err2 = 0.0, max_err2 = 0.0, phase_sq_rad = 0.0, phase_peak_rad = 0.0;
    out.const_pts.clear();
    out.const_pts.reserve(24);
    for (std::size_t i = 0; i < 24; ++i) {
        const std::complex<double> yd(y_vec[i].real(), y_vec[i].imag());
        const std::complex<double> sd(ref_seq[i].real(), ref_seq[i].imag());
        const std::complex<double> pred = h_hat * sd;
        const double e2 = std::norm(yd - pred);
        err2 += e2;
        max_err2 = std::max(max_err2, e2);
        const std::complex<double> eq = (yd * std::conj(sd)) / h_hat;
        const double ph_rad = std::atan2(eq.imag(), eq.real());
        phase_sq_rad += ph_rad * ph_rad;
        phase_peak_rad = std::max(phase_peak_rad, std::abs(ph_rad));
        out.const_pts.emplace_back(static_cast<float>(eq.real()), static_cast<float>(eq.imag()));
    }
    out.evm_pct = 100.0 * std::sqrt(err2 / std::max(24.0 * h_pow, 1e-20));
    out.evm_peak_db = 10.0 * std::log10(std::max(max_err2 / std::max(h_pow, 1e-20), 1e-10));
    out.phase_err_rms_deg = std::sqrt(phase_sq_rad / 24.0) * (180.0 / std::numbers::pi);
    out.phase_err_peak_deg = phase_peak_rad * (180.0 / std::numbers::pi);
}

[[nodiscard]] Result<void> evaluate_f1_data_symbols(
    const threegpp::ResourceGrid& grid, const NrResolvedConfig& cfg,
    const std::array<double, 14>& alphas_rad, std::span<const ComplexF, 12> h_mean,
    std::size_t sc_start, threegpp::ModScheme mod, NrPucchRxEval& out, ComplexF& avg_sym_out) {
    double err2 = 0.0, ref2 = 0.0, max_err2 = 0.0, phase_sq_rad = 0.0, phase_peak_rad = 0.0;
    avg_sym_out = ComplexF{0.0f, 0.0f};
    out.const_pts.reserve(7);
    for (std::size_t l = 1; l < 14; l += 2) {
        auto seq = threegpp::generate_low_papr_sequence(12, cfg.cell_id % 30, 0, alphas_rad[l]);
        if (!seq) return std::unexpected(seq.error());
        std::complex<double> sym_acc{0.0, 0.0};
        const auto row = grid.symbol_row(l);
        for (std::size_t k = 0; k < 12; ++k) {
            const std::complex<double> yk(row[sc_start + k].real(), row[sc_start + k].imag());
            const std::complex<double> hk(h_mean[k].real(), h_mean[k].imag());
            const std::complex<double> sk((*seq)[k].real(), (*seq)[k].imag());
            const double h_norm = std::max(std::norm(hk), 1e-36);
            sym_acc += ((yk * std::conj(hk)) / h_norm) * std::conj(sk);
        }
        sym_acc /= 12.0;
        const ComplexF sym_d(static_cast<float>(sym_acc.real()), static_cast<float>(sym_acc.imag()));
        const auto sl = threegpp::slice_3gpp_symbol(sym_d, mod, 0);
        const double e2 = static_cast<double>(std::norm(sym_d - sl.ideal));
        err2 += e2;
        ref2 += static_cast<double>(std::norm(sl.ideal));
        max_err2 = std::max(max_err2, e2);
        const ComplexF ph_p = sym_d * std::conj(sl.ideal);
        const double ph_rad =
            std::atan2(static_cast<double>(ph_p.imag()), static_cast<double>(ph_p.real()));
        phase_sq_rad += ph_rad * ph_rad;
        phase_peak_rad = std::max(phase_peak_rad, std::abs(ph_rad));
        avg_sym_out += sym_d / 7.0f;
        out.const_pts.push_back(sym_d);
    }
    const double mean_ref2 = (ref2 > 0.0) ? (ref2 / 7.0) : 1.0;
    out.evm_pct = (ref2 > 0.0) ? (100.0 * std::sqrt(err2 / ref2)) : 100.0;
    out.evm_peak_db = 10.0 * std::log10(std::max(max_err2 / mean_ref2, 1e-10));
    out.phase_err_rms_deg = std::sqrt(phase_sq_rad / 7.0) * (180.0 / std::numbers::pi);
    out.phase_err_peak_deg = phase_peak_rad * (180.0 / std::numbers::pi);
    return {};
}

[[nodiscard]] Result<std::pair<double, double>> eval_f0_window_evm(
    const threegpp::SlotGridSpec& grid_spec, std::span<const ComplexF> synced_slot,
    std::size_t slot_in_sf, std::size_t sc_start, std::span<const ComplexF> s12,
    std::span<const ComplexF> s13, int cp_off, dsp::IFftBackend& fft) {
    auto grid = threegpp::demodulate_slot_grid(grid_spec, synced_slot, slot_in_sf, cp_off, fft);
    if (!grid) return std::unexpected(grid.error());
    NrPucchRxEval tmp;
    double rho = 0.0;
    compute_f0_joint_metrics(grid->symbol_row(12).subspan(sc_start, 12),
                             grid->symbol_row(13).subspan(sc_start, 12), s12, s13, rho, tmp);
    return std::make_pair(tmp.evm_pct, tmp.evm_peak_db);
}

[[nodiscard]] Result<std::pair<double, double>> eval_f1_window_evm(
    const threegpp::SlotGridSpec& grid_spec, std::span<const ComplexF> synced_slot,
    std::size_t slot_in_sf, const NrResolvedConfig& cfg, const std::array<double, 14>& alphas_rad,
    std::span<const threegpp::DmrsSymbolPilot> pilots, std::size_t sc_start,
    threegpp::ModScheme mod, int cp_off, dsp::IFftBackend& fft) {
    auto grid = threegpp::demodulate_slot_grid(grid_spec, synced_slot, slot_in_sf, cp_off, fft);
    if (!grid) return std::unexpected(grid.error());
    std::array<ComplexF, 12> h_mean{};
    for (const auto& p : pilots) {
        const auto row = grid->symbol_row(p.symbol_idx);
        for (std::size_t k = 0; k < 12; ++k) {
            h_mean[k] += (row[sc_start + k] * std::conj(p.ref_symbols[k])) / 7.0f;
        }
    }
    NrPucchRxEval tmp;
    ComplexF avg_sym{};
    if (auto r = evaluate_f1_data_symbols(*grid, cfg, alphas_rad, h_mean, sc_start, mod, tmp,
                                          avg_sym); !r) {
        return std::unexpected(r.error());
    }
    return std::make_pair(tmp.evm_pct, tmp.evm_peak_db);
}

} // namespace

std::array<double, 14> compute_nr_pucch_hop_alphas_rad(std::uint16_t cell_id,
                                                       std::size_t slot_idx,
                                                       std::size_t mu) {
    // 3GPP TS 38.211 §6.3.2.2.2: slot index n_{s,f}^mu wraps over 10 * 2^mu slots per radio frame.
    const std::size_t slot_in_frame = slot_idx % nr_slots_per_frame(mu);
    const std::size_t slot_base_bit = 8u * 14u * slot_in_frame;
    const auto bits = threegpp::generate_gold_slice(cell_id, slot_base_bit, 8u * 14u);
    std::array<double, 14> alphas_rad{};
    for (std::size_t sym_l = 0; sym_l < 14; ++sym_l) {
        const std::size_t base = 8u * sym_l;
        std::size_t n_cs = 0;
        for (std::size_t i = 0; i < 8; ++i) {
            n_cs |= (static_cast<std::size_t>(bits[base + i] & 1u) << i);
        }
        alphas_rad[sym_l] = (2.0 * std::numbers::pi * static_cast<double>(n_cs % 12u)) / 12.0;
    }
    return alphas_rad;
}

std::vector<std::uint8_t> build_pucch_info_bits(const NrResolvedConfig& cfg) {
    const std::size_t n_b = (cfg.pucch_format <= 1) ? std::clamp<std::size_t>(cfg.uci_bits, 1, 2)
                                                    : std::clamp<std::size_t>(cfg.uci_bits, 3, 128);
    return build_nr_uci_bits(cfg, n_b);
}

Result<void> tx_nr_pucch_f0(const NrResolvedConfig& cfg, std::span<const std::uint8_t> uci_info,
                            std::size_t sc_start, std::size_t /*m_sc*/,
                            threegpp::ResourceGrid& grid, dsp::IFftBackend& /*fft*/) {
    // 3GPP TS 38.211 §6.3.2.3.1 & §6.3.2.2.2: PUCCH Format 0 has no DMRS; both OFDM symbols
    // carry the UCI cyclic shift m_cs added to each symbol's hopped alpha_l.
    const auto alphas_rad =
        compute_nr_pucch_hop_alphas_rad(cfg.cell_id, cfg.slot_idx, cfg.grid.mu);
    const std::size_t m_cs = format0_mcs_from_bits(uci_info);
    const double mcs_rad = (2.0 * std::numbers::pi * static_cast<double>(m_cs)) / 12.0;
    auto s12 =
        threegpp::generate_low_papr_sequence(12, cfg.cell_id % 30, 0, alphas_rad[12] + mcs_rad);
    auto s13 =
        threegpp::generate_low_papr_sequence(12, cfg.cell_id % 30, 0, alphas_rad[13] + mcs_rad);
    if (!s12 || !s13) return make_error(ErrorCode::InternalError, "PUCCH F0 sequence error");
    for (std::size_t k = 0; k < 12; ++k) {
        grid.symbol_row(12)[sc_start + k] = (*s12)[k];
        grid.symbol_row(13)[sc_start + k] = (*s13)[k];
    }
    return {};
}

Result<void> tx_nr_pucch_f1(const NrResolvedConfig& cfg, std::span<const std::uint8_t> uci_info,
                            std::size_t sc_start, std::size_t /*m_sc*/,
                            threegpp::ResourceGrid& grid, dsp::IFftBackend& /*fft*/) {
    const auto alphas_rad =
        compute_nr_pucch_hop_alphas_rad(cfg.cell_id, cfg.slot_idx, cfg.grid.mu);
    const auto mod =
        (uci_info.size() == 2) ? threegpp::ModScheme::Qpsk : threegpp::ModScheme::Bpsk;
    auto d_vec = threegpp::modulate_3gpp_bits(uci_info, mod);
    if (!d_vec) return std::unexpected(d_vec.error());
    for (std::size_t l = 0; l < 14; ++l) {
        auto seq = threegpp::generate_low_papr_sequence(12, cfg.cell_id % 30, 0, alphas_rad[l]);
        if (!seq) return std::unexpected(seq.error());
        const ComplexF scale = ((l & 1u) == 0u) ? ComplexF{1.0f, 0.0f} : (*d_vec)[0];
        auto row = grid.symbol_row(l);
        for (std::size_t k = 0; k < 12; ++k) row[sc_start + k] = scale * (*seq)[k];
    }
    return {};
}

[[nodiscard]] Result<threegpp::MultiSlotSyncResult> sync_pucch_f0_candidates(
    std::span<const ComplexF> iq, const threegpp::SlotGridSpec& grid_spec,
    const std::vector<Format0CandSeq>& cand_seqs, std::size_t slot_in_sf,
    std::size_t sc_start, dsp::IFftBackend& fft) {
    std::vector<std::vector<threegpp::DmrsSymbolPilot>> pilot_sets(cand_seqs.size());
    std::vector<threegpp::SlotSyncCandidate> sync_cands;
    sync_cands.reserve(cand_seqs.size());
    for (std::size_t i = 0; i < cand_seqs.size(); ++i) {
        pilot_sets[i] = {{12, 0, 1, cand_seqs[i].s12}, {13, 0, 1, cand_seqs[i].s13}};
        sync_cands.push_back(threegpp::SlotSyncCandidate{i, slot_in_sf, pilot_sets[i]});
    }
    return threegpp::acquire_multi_slot_sync(iq, grid_spec, sc_start, 12, sync_cands, 0.85, fft);
}

Result<NrPucchRxEval> rx_nr_pucch_f0(std::span<const ComplexF> iq,
                                     const threegpp::SlotGridSpec& grid_spec,
                                     const NrResolvedConfig& cfg,
                                     std::span<const std::uint8_t> expected_uci,
                                     std::size_t sc_start, std::size_t /*m_sc*/,
                                     dsp::IFftBackend& fft) {
    const auto alphas_rad =
        compute_nr_pucch_hop_alphas_rad(cfg.cell_id, cfg.slot_idx, cfg.grid.mu);
    const std::size_t slot_in_sf = nr_slot_in_subframe(cfg.slot_idx, cfg.grid.mu);
    auto cand_seqs = build_pucch_f0_candidates(cfg, alphas_rad, expected_uci.size());
    if (!cand_seqs) return std::unexpected(cand_seqs.error());
    std::vector<ComplexF> padded_iq;
    const auto sync_iq = pad_nr_short_burst_if_needed(
        iq, nr_pucch_active_offset_samples(grid_spec, cfg.slot_idx, 0),
        threegpp::slot_total_samples(grid_spec, slot_in_sf), padded_iq);
    auto msync = sync_pucch_f0_candidates(sync_iq, grid_spec, *cand_seqs, slot_in_sf, sc_start, fft);
    if (!msync) return std::unexpected(msync.error());
    auto grid = threegpp::demodulate_slot_grid(grid_spec, msync->sync.cfo_corrected_slot,
                                               slot_in_sf, 0, fft);
    if (!grid) return std::unexpected(grid.error());

    const auto row12 = grid->symbol_row(12).subspan(sc_start, 12);
    const auto row13 = grid->symbol_row(13).subspan(sc_start, 12);
    std::size_t best_idx = 0;
    double best_rho = -1.0;
    NrPucchRxEval out;
    for (std::size_t i = 0; i < cand_seqs->size(); ++i) {
        NrPucchRxEval cand_ev;
        double rho = 0.0;
        compute_f0_joint_metrics(row12, row13, (*cand_seqs)[i].s12, (*cand_seqs)[i].s13,
                                 rho, cand_ev);
        if (rho > best_rho) {
            best_rho = rho;
            best_idx = i;
            out = std::move(cand_ev);
        }
    }
    if (!(best_rho > 0.0)) {
        return make_error(ErrorCode::InvalidArgument, "Zero-energy NR PUCCH Format 0 burst");
    }

    const auto& win = (*cand_seqs)[best_idx];
    const std::size_t w = threegpp::annex_f_evm_window_samples(grid_spec, false);
    auto low_ev = eval_f0_window_evm(grid_spec, msync->sync.cfo_corrected_slot, slot_in_sf,
                                     sc_start, win.s12, win.s13, -static_cast<int>(w / 2), fft);
    auto high_ev = eval_f0_window_evm(grid_spec, msync->sync.cfo_corrected_slot, slot_in_sf,
                                      sc_start, win.s12, win.s13, static_cast<int>((w + 1) / 2), fft);
    if (low_ev && high_ev) {
        out.evm_pct = std::max(low_ev->first, high_ev->first);
        out.evm_peak_db = std::max({out.evm_peak_db, low_ev->second, high_ev->second});
    }

    const auto dec_bits = format0_bits_from_mcs(win.m_cs, expected_uci.size());
    const bool sig_ok =
        (best_rho >= 0.85) && (out.evm_pct < 55.0) && (msync->sync.correlation_metric >= 0.35);
    out.uci_ok = sig_ok && (!cfg.expected_uci_payload.has_value() ||
                            std::equal(dec_bits.begin(), dec_bits.end(), expected_uci.begin(),
                                       expected_uci.end()));
    out.ferr_hz = msync->sync.freq_error_hz;
    out.synced_slot = std::move(msync->sync.cfo_corrected_slot);
    out.raw_grid = std::move(*grid);
    return out;
}

Result<NrPucchRxEval> rx_nr_pucch_f1(std::span<const ComplexF> iq,
                                     const threegpp::SlotGridSpec& grid_spec,
                                     const NrResolvedConfig& cfg,
                                     std::span<const std::uint8_t> expected_uci,
                                     std::size_t sc_start, std::size_t /*m_sc*/,
                                     dsp::IFftBackend& fft) {
    const auto alphas_rad =
        compute_nr_pucch_hop_alphas_rad(cfg.cell_id, cfg.slot_idx, cfg.grid.mu);
    const std::size_t slot_in_sf = nr_slot_in_subframe(cfg.slot_idx, cfg.grid.mu);
    std::vector<threegpp::DmrsSymbolPilot> pilots;
    pilots.reserve(7);
    for (std::size_t l = 0; l < 14; l += 2) {
        auto seq = threegpp::generate_low_papr_sequence(12, cfg.cell_id % 30, 0, alphas_rad[l]);
        if (!seq) return std::unexpected(seq.error());
        pilots.push_back(threegpp::DmrsSymbolPilot{l, 0, 1, std::move(*seq)});
    }
    auto sync = threegpp::acquire_slot_sync(iq, grid_spec, slot_in_sf, sc_start, 12, pilots, fft);
    if (!sync) return std::unexpected(sync.error());
    auto grid =
        threegpp::demodulate_slot_grid(grid_spec, sync->cfo_corrected_slot, slot_in_sf, 0, fft);
    if (!grid) return std::unexpected(grid.error());

    std::array<ComplexF, 12> h_mean{};
    for (const auto& p : pilots) {
        const auto row = grid->symbol_row(p.symbol_idx);
        for (std::size_t k = 0; k < 12; ++k) {
            h_mean[k] += (row[sc_start + k] * std::conj(p.ref_symbols[k])) / 7.0f;
        }
    }
    const auto mod =
        (expected_uci.size() == 2) ? threegpp::ModScheme::Qpsk : threegpp::ModScheme::Bpsk;
    NrPucchRxEval out;
    ComplexF avg_sym{0.0f, 0.0f};
    if (auto r = evaluate_f1_data_symbols(*grid, cfg, alphas_rad, h_mean, sc_start, mod, out,
                                          avg_sym); !r) return std::unexpected(r.error());
    const std::size_t w = threegpp::annex_f_evm_window_samples(grid_spec, false);
    auto low_ev = eval_f1_window_evm(grid_spec, sync->cfo_corrected_slot, slot_in_sf, cfg,
                                     alphas_rad, pilots, sc_start, mod,
                                     -static_cast<int>(w / 2), fft);
    auto high_ev = eval_f1_window_evm(grid_spec, sync->cfo_corrected_slot, slot_in_sf, cfg,
                                      alphas_rad, pilots, sc_start, mod,
                                      static_cast<int>((w + 1) / 2), fft);
    if (low_ev && high_ev) {
        out.evm_pct = std::max(low_ev->first, high_ev->first);
        out.evm_peak_db = std::max({out.evm_peak_db, low_ev->second, high_ev->second});
    }

    const auto sl_final = threegpp::slice_3gpp_symbol(avg_sym, mod, 0);
    const bool sig_ok = (out.evm_pct < 50.0) && (sync->correlation_metric >= 0.35);
    out.uci_ok = sig_ok && (!cfg.expected_uci_payload.has_value() ||
                            std::equal(expected_uci.begin(), expected_uci.end(),
                                       std::begin(sl_final.hard_bits)));
    out.ferr_hz = sync->freq_error_hz;
    out.synced_slot = std::move(sync->cfo_corrected_slot);
    out.raw_grid = std::move(*grid);
    return out;
}

} // namespace astrolabe::standards::nr
