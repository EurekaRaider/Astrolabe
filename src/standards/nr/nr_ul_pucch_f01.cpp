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

struct Format0Match {
    double best_corr_mag{-1.0};
    std::complex<double> best_corr{1.0, 0.0};
    std::array<ComplexF, 12> best_cand{};
    std::size_t best_mcs{0};
};

[[nodiscard]] Format0Match search_pucch_f0_cyclic_shift(
    const NrResolvedConfig& cfg, double alpha13_base_rad, std::span<const ComplexF, 12> h,
    std::span<const ComplexF> row13_alloc, std::size_t num_uci_bits) {
    constexpr std::array<std::size_t, 2> kCands1{{0u, 6u}};
    constexpr std::array<std::size_t, 4> kCands2{{0u, 3u, 6u, 9u}};
    const auto cands = (num_uci_bits == 1) ? std::span<const std::size_t>(kCands1)
                                           : std::span<const std::size_t>(kCands2);
    Format0Match best;
    for (std::size_t m_cs : cands) {
        const double alpha_rad =
            alpha13_base_rad + (2.0 * std::numbers::pi * static_cast<double>(m_cs)) / 12.0;
        auto cand = threegpp::generate_low_papr_sequence(12, cfg.cell_id % 30, 0, alpha_rad);
        if (!cand) continue;
        std::complex<double> corr{0.0, 0.0};
        for (std::size_t k = 0; k < 12; ++k) {
            const ComplexF pred = h[k] * (*cand)[k];
            corr += std::complex<double>(row13_alloc[k].real(), row13_alloc[k].imag()) *
                    std::conj(std::complex<double>(pred.real(), pred.imag()));
        }
        const double mag = std::abs(corr);
        if (mag > best.best_corr_mag) {
            best.best_corr_mag = mag;
            best.best_corr = corr;
            std::copy_n(cand->begin(), 12, best.best_cand.begin());
            best.best_mcs = m_cs;
        }
    }
    return best;
}

void compute_f0_vector_metrics(std::span<const ComplexF, 12> h,
                               std::span<const ComplexF> row13_alloc,
                               const Format0Match& match, double e12, double e13,
                               NrPucchRxEval& out) {
    const double err2 = std::max(0.0, e13 + e12 - 2.0 * match.best_corr_mag);
    out.evm_pct = 100.0 * std::sqrt(err2 / e12);
    const std::complex<double> cpe_conj =
        (match.best_corr_mag > 1e-20) ? (std::conj(match.best_corr) / match.best_corr_mag)
                                      : std::complex<double>{1.0, 0.0};
    const ComplexF cpe_f(static_cast<float>(cpe_conj.real()), static_cast<float>(cpe_conj.imag()));
    const double mean_e12 = e12 / 12.0;

    double max_err2 = 0.0, phase_sq_rad = 0.0, phase_peak_rad = 0.0;
    out.const_pts.reserve(12);
    for (std::size_t k = 0; k < 12; ++k) {
        const ComplexF ref_k = h[k] * match.best_cand[k];
        const ComplexF rx_k = row13_alloc[k] * cpe_f;
        max_err2 = std::max(max_err2, static_cast<double>(std::norm(rx_k - ref_k)));
        const ComplexF ph_p = rx_k * std::conj(ref_k);
        const double ph_rad =
            std::atan2(static_cast<double>(ph_p.imag()), static_cast<double>(ph_p.real()));
        phase_sq_rad += ph_rad * ph_rad;
        phase_peak_rad = std::max(phase_peak_rad, std::abs(ph_rad));
        out.const_pts.push_back(ph_p / std::max(static_cast<float>(mean_e12), 1e-18f));
    }
    out.evm_peak_db = 10.0 * std::log10(std::max(max_err2 / std::max(mean_e12, 1e-20), 1e-10));
    out.phase_err_rms_deg = std::sqrt(phase_sq_rad / 12.0) * (180.0 / std::numbers::pi);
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
        ComplexF sym_d{0.0f, 0.0f};
        const auto row = grid.symbol_row(l);
        for (std::size_t k = 0; k < 12; ++k) {
            const ComplexF eq = (row[sc_start + k] * std::conj(h_mean[k])) /
                                std::max(std::norm(h_mean[k]), 1e-18f);
            sym_d += eq * std::conj((*seq)[k]);
        }
        sym_d /= 12.0f;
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
    std::span<const ComplexF, 12> best_cand, int cp_off, dsp::IFftBackend& fft) {
    auto grid = threegpp::demodulate_slot_grid(grid_spec, synced_slot, slot_in_sf, cp_off, fft);
    if (!grid) return std::unexpected(grid.error());
    std::array<ComplexF, 12> h{};
    double e12 = 0.0, e13 = 0.0;
    std::complex<double> corr{0.0, 0.0};
    const auto r12 = grid->symbol_row(12);
    const auto r13 = grid->symbol_row(13).subspan(sc_start, 12);
    for (std::size_t k = 0; k < 12; ++k) {
        h[k] = r12[sc_start + k] * std::conj(s12[k]);
        e12 += static_cast<double>(std::norm(h[k]));
        e13 += static_cast<double>(std::norm(r13[k]));
        const ComplexF pred = h[k] * best_cand[k];
        corr += std::complex<double>(r13[k].real(), r13[k].imag()) *
                std::conj(std::complex<double>(pred.real(), pred.imag()));
    }
    if (!(e12 > 1e-20)) return std::make_pair(100.0, 0.0);
    Format0Match m{std::abs(corr), corr, {}, 0};
    std::copy_n(best_cand.begin(), 12, m.best_cand.begin());
    NrPucchRxEval tmp;
    compute_f0_vector_metrics(h, r13, m, e12, e13, tmp);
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
                                                    : std::clamp<std::size_t>(cfg.uci_bits, 4, 64);
    return build_nr_uci_bits(cfg, n_b);
}

Result<void> tx_nr_pucch_f0(const NrResolvedConfig& cfg, std::span<const std::uint8_t> uci_info,
                            std::size_t sc_start, std::size_t /*m_sc*/,
                            threegpp::ResourceGrid& grid, dsp::IFftBackend& /*fft*/) {
    const auto alphas_rad =
        compute_nr_pucch_hop_alphas_rad(cfg.cell_id, cfg.slot_idx, cfg.grid.mu);
    const std::size_t m_cs = format0_mcs_from_bits(uci_info);
    const double alpha13_rad =
        alphas_rad[13] + (2.0 * std::numbers::pi * static_cast<double>(m_cs)) / 12.0;
    auto s12 = threegpp::generate_low_papr_sequence(12, cfg.cell_id % 30, 0, alphas_rad[12]);
    auto s13 = threegpp::generate_low_papr_sequence(12, cfg.cell_id % 30, 0, alpha13_rad);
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

Result<NrPucchRxEval> rx_nr_pucch_f0(std::span<const ComplexF> iq,
                                     const threegpp::SlotGridSpec& grid_spec,
                                     const NrResolvedConfig& cfg,
                                     std::span<const std::uint8_t> expected_uci,
                                     std::size_t sc_start, std::size_t /*m_sc*/,
                                     dsp::IFftBackend& fft) {
    const auto alphas_rad =
        compute_nr_pucch_hop_alphas_rad(cfg.cell_id, cfg.slot_idx, cfg.grid.mu);
    const std::size_t slot_in_sf = nr_slot_in_subframe(cfg.slot_idx, cfg.grid.mu);
    auto s12 = threegpp::generate_low_papr_sequence(12, cfg.cell_id % 30, 0, alphas_rad[12]);
    if (!s12) return std::unexpected(s12.error());
    const std::vector<threegpp::DmrsSymbolPilot> p0{{12, 0, 1, *s12}};
    auto sync = threegpp::acquire_slot_sync(iq, grid_spec, slot_in_sf, sc_start, 12, p0, fft);
    if (!sync) return std::unexpected(sync.error());
    auto grid =
        threegpp::demodulate_slot_grid(grid_spec, sync->cfo_corrected_slot, slot_in_sf, 0, fft);
    if (!grid) return std::unexpected(grid.error());

    std::array<ComplexF, 12> h{};
    double e12 = 0.0, e13 = 0.0;
    const auto row12 = grid->symbol_row(12);
    const auto row13_alloc = grid->symbol_row(13).subspan(sc_start, 12);
    for (std::size_t k = 0; k < 12; ++k) {
        h[k] = row12[sc_start + k] * std::conj((*s12)[k]);
        e12 += static_cast<double>(std::norm(h[k]));
        e13 += static_cast<double>(std::norm(row13_alloc[k]));
    }
    if (!(e12 > 1e-20) || !(e13 > 1e-20)) {
        return make_error(ErrorCode::InvalidArgument, "Zero-energy NR PUCCH Format 0 burst");
    }
    const auto match =
        search_pucch_f0_cyclic_shift(cfg, alphas_rad[13], h, row13_alloc, expected_uci.size());
    const double rho = match.best_corr_mag / std::sqrt(e12 * e13);

    NrPucchRxEval out;
    compute_f0_vector_metrics(h, row13_alloc, match, e12, e13, out);
    const std::size_t w = threegpp::annex_f_evm_window_samples(grid_spec, false);
    auto low_ev = eval_f0_window_evm(grid_spec, sync->cfo_corrected_slot, slot_in_sf, sc_start,
                                     *s12, match.best_cand, -static_cast<int>(w / 2), fft);
    auto high_ev = eval_f0_window_evm(grid_spec, sync->cfo_corrected_slot, slot_in_sf, sc_start,
                                      *s12, match.best_cand, static_cast<int>((w + 1) / 2), fft);
    if (low_ev && high_ev) {
        out.evm_pct = std::max(low_ev->first, high_ev->first);
        out.evm_peak_db = std::max({out.evm_peak_db, low_ev->second, high_ev->second});
    }

    const auto dec_bits = format0_bits_from_mcs(match.best_mcs, expected_uci.size());
    const bool sig_ok =
        (rho >= 0.85) && (out.evm_pct < 55.0) && (sync->correlation_metric >= 0.35);
    out.uci_ok = sig_ok && (!cfg.expected_uci_payload.has_value() ||
                            std::equal(dec_bits.begin(), dec_bits.end(), expected_uci.begin(),
                                       expected_uci.end()));
    out.ferr_hz = sync->freq_error_hz;
    out.synced_slot = std::move(sync->cfo_corrected_slot);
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
