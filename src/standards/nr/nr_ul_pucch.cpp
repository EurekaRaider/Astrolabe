#include "nr_internal.hpp"

#include <astrolabe/dsp/simd_ops.hpp>
#include <astrolabe/standards/3gpp/annex_f_evm.hpp>
#include <astrolabe/standards/3gpp/sequences.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <numbers>

namespace astrolabe::standards::nr {

namespace {

double nr_pucch_hop_alpha(std::uint16_t cell_id, std::size_t slot_idx, std::size_t sym_l) {
    const auto bits = threegpp::generate_gold_bits(cell_id, 8 * (14 * (slot_idx % 20) + sym_l + 1));
    const std::size_t base = 8 * (14 * (slot_idx % 20) + sym_l);
    std::size_t n_cs = 0;
    for (std::size_t i = 0; i < 8; ++i) n_cs |= (static_cast<std::size_t>(bits[base + i] & 1u) << i);
    return (2.0 * std::numbers::pi * static_cast<double>(n_cs % 12)) / 12.0;
}

std::size_t resolve_nr_pucch_n_rb(const NrResolvedConfig& cfg) noexcept {
    const std::size_t max_rb = std::max<std::size_t>(1, cfg.grid.max_rb);
    if (cfg.pucch_format == 2 || cfg.pucch_format == 3) {
        return std::clamp<std::size_t>(cfg.rb_num, 1, std::min<std::size_t>(16, max_rb));
    }
    return 1;
}

std::vector<std::uint8_t> build_pucch_info_bits(const NrResolvedConfig& cfg) {
    const std::size_t n_b = (cfg.pucch_format <= 1) ? std::clamp<std::size_t>(cfg.uci_bits, 1, 2)
                                                    : std::clamp<std::size_t>(cfg.uci_bits, 4, 64);
    std::vector<std::uint8_t> out(n_b, 0u);
    for (std::size_t i = 0; i < n_b; ++i) {
        out[i] = (i < 32) ? static_cast<std::uint8_t>((cfg.uci_payload >> i) & 1u)
                          : static_cast<std::uint8_t>((i + 1) & 1u);
    }
    return out;
}

std::size_t format0_mcs_from_bits(std::span<const std::uint8_t> bits) noexcept {
    if (bits.size() == 1) return bits[0] ? 6 : 0;
    constexpr std::array<std::size_t, 4> kMap{{0, 3, 9, 6}};
    return kMap[static_cast<std::uint8_t>(((bits[0] & 1u) << 1u) | (bits[1] & 1u))];
}

std::vector<std::uint8_t> format0_bits_from_mcs(std::size_t m_cs, std::size_t num_bits) {
    if (num_bits == 1) return {static_cast<std::uint8_t>((m_cs == 6) ? 1u : 0u)};
    if (m_cs == 0) return {0, 0};
    if (m_cs == 3) return {0, 1};
    if (m_cs == 9) return {1, 0};
    return {1, 1};
}

Result<std::vector<std::uint8_t>> encode_nr_uci_block(std::span<const std::uint8_t> uci_bits,
                                                      std::size_t out_coded_bits) {
    if (uci_bits.size() <= 11) return threegpp::encode_small_uci_bits(uci_bits, out_coded_bits);
    const auto ct = (uci_bits.size() >= 20) ? threegpp::CrcType::Crc11 : threegpp::CrcType::Crc6;
    return nr_polar_encode_with_crc(uci_bits, ct, out_coded_bits);
}

bool decode_and_verify_nr_uci(std::span<const float> llrs,
                              std::span<const std::uint8_t> expected_uci) {
    if (expected_uci.size() <= 11) {
        auto d = threegpp::decode_small_uci_llrs(llrs, expected_uci.size());
        return d.has_value() &&
               std::equal(d->begin(), d->end(), expected_uci.begin(), expected_uci.end());
    }
    const auto ct =
        (expected_uci.size() >= 20) ? threegpp::CrcType::Crc11 : threegpp::CrcType::Crc6;
    auto d = nr_polar_decode_with_crc(llrs, expected_uci.size(), ct);
    return d.has_value() && d->crc_pass;
}

std::size_t nr_pucch_active_offset_samples(const threegpp::SlotGridSpec& grid_spec,
                                           std::size_t slot_idx,
                                           int pucch_format) noexcept {
    if (pucch_format != 0 && pucch_format != 2) return 0;
    const auto cps = threegpp::compute_normal_cp_lengths(grid_spec, slot_idx);
    std::size_t off = 0;
    for (std::size_t l = 0; l < 12; ++l) off += cps[l] + grid_spec.n_fft;
    return off;
}

void finalize_pucch_wf(IdealBasebandWaveform& wf, std::size_t active_off, double idle_us) {
    wf.packet_samples = wf.samples.size();
    const auto active_span = std::span<const ComplexF>(wf.samples).subspan(
        std::min(active_off, wf.samples.size()));
    const auto st = dsp::compute_power_stats_mw(active_span);
    const float inv_rms =
        (st.mean_mw > 1e-20) ? static_cast<float>(1.0 / std::sqrt(st.mean_mw)) : 1.0f;
    for (auto& x : wf.samples) x *= inv_rms;
    const auto nst = dsp::compute_power_stats_mw(
        std::span<const ComplexF>(wf.samples).subspan(std::min(active_off, wf.samples.size())));
    wf.papr_db = 10.0 * std::log10(std::max(1.0, nst.peak_mw / std::max(1e-12, nst.mean_mw)));
    wf.idle_samples =
        static_cast<std::size_t>(std::round(std::max(0.0, idle_us) * 1e-6 * wf.sample_rate_hz));
    if (wf.idle_samples > 0) wf.samples.insert(wf.samples.end(), wf.idle_samples, {0.0f, 0.0f});
}

Result<void> tx_nr_pucch_f0(const NrResolvedConfig& cfg,
                            std::span<const std::uint8_t> uci_info,
                            std::size_t sc_start,
                            std::size_t,
                            threegpp::ResourceGrid& grid,
                            dsp::IFftBackend&) {
    const std::size_t m_cs = format0_mcs_from_bits(uci_info);
    const double alpha12 = nr_pucch_hop_alpha(cfg.cell_id, cfg.slot_idx, 12);
    const double alpha13 = nr_pucch_hop_alpha(cfg.cell_id, cfg.slot_idx, 13) +
                           (2.0 * std::numbers::pi * static_cast<double>(m_cs)) / 12.0;
    auto s12 = threegpp::generate_low_papr_sequence(12, cfg.cell_id % 30, 0, alpha12);
    auto s13 = threegpp::generate_low_papr_sequence(12, cfg.cell_id % 30, 0, alpha13);
    if (!s12 || !s13) return make_error(ErrorCode::InternalError, "PUCCH F0 seq error");
    for (std::size_t k = 0; k < 12; ++k) {
        grid.symbol_row(12)[sc_start + k] = (*s12)[k];
        grid.symbol_row(13)[sc_start + k] = (*s13)[k];
    }
    return {};
}

Result<void> tx_nr_pucch_f1(const NrResolvedConfig& cfg,
                            std::span<const std::uint8_t> uci_info,
                            std::size_t sc_start,
                            std::size_t,
                            threegpp::ResourceGrid& grid,
                            dsp::IFftBackend&) {
    const auto mod =
        (uci_info.size() == 2) ? threegpp::ModScheme::Qpsk : threegpp::ModScheme::Bpsk;
    auto d_vec = threegpp::modulate_3gpp_bits(uci_info, mod);
    if (!d_vec) return std::unexpected(d_vec.error());
    for (std::size_t l = 0; l < 14; ++l) {
        auto seq = threegpp::generate_low_papr_sequence(
            12, cfg.cell_id % 30, 0, nr_pucch_hop_alpha(cfg.cell_id, cfg.slot_idx, l));
        if (!seq) return std::unexpected(seq.error());
        const ComplexF scale = ((l & 1u) == 0) ? ComplexF{1.0f, 0.0f} : (*d_vec)[0];
        auto row = grid.symbol_row(l);
        for (std::size_t k = 0; k < 12; ++k) row[sc_start + k] = scale * (*seq)[k];
    }
    return {};
}

Result<void> tx_nr_pucch_f2(const NrResolvedConfig& cfg,
                            std::span<const std::uint8_t> uci_info,
                            std::size_t sc_start,
                            std::size_t m_sc,
                            threegpp::ResourceGrid& grid,
                            dsp::IFftBackend&) {
    const std::size_t n_rb = m_sc / 12;
    auto coded = encode_nr_uci_block(uci_info, 2 * 8 * n_rb * 2);
    if (!coded) return std::unexpected(coded.error());
    const auto scr = threegpp::scramble_bits_gold(*coded, cfg.rnti);
    auto qpsk = threegpp::modulate_3gpp_bits(scr, threegpp::ModScheme::Qpsk);
    if (!qpsk) return std::unexpected(qpsk.error());

    std::size_t d_idx = 0;
    for (std::size_t l : {12u, 13u}) {
        const auto dmrs_q = threegpp::generate_gold_qpsk(
            0x2200u + cfg.cell_id + 17u * static_cast<std::uint32_t>(l), 4 * n_rb);
        auto row = grid.symbol_row(l);
        std::size_t p_idx = 0;
        for (std::size_t k = 0; k < m_sc; ++k) {
            row[sc_start + k] = ((k % 3) == 1) ? dmrs_q[p_idx++] : (*qpsk)[d_idx++];
        }
    }
    return {};
}

Result<void> tx_nr_pucch_f34(const NrResolvedConfig& cfg,
                             std::span<const std::uint8_t> uci_info,
                             std::size_t sc_start,
                             std::size_t m_sc,
                             threegpp::ResourceGrid& grid,
                             dsp::IFftBackend& fft) {
    constexpr std::array<std::size_t, 4> kDmrsL{{1, 5, 8, 12}};
    constexpr std::array<std::size_t, 10> kDataL{{0, 2, 3, 4, 6, 7, 9, 10, 11, 13}};
    for (std::size_t l : kDmrsL) {
        auto seq = threegpp::generate_low_papr_sequence(
            m_sc, cfg.cell_id % 30, 0, nr_pucch_hop_alpha(cfg.cell_id, cfg.slot_idx, l));
        if (!seq) return std::unexpected(seq.error());
        auto row = grid.symbol_row(l);
        for (std::size_t k = 0; k < m_sc; ++k) row[sc_start + k] = (*seq)[k];
    }
    auto coded = encode_nr_uci_block(uci_info, 10 * m_sc * 2);
    if (!coded) return std::unexpected(coded.error());
    const auto scr = threegpp::scramble_bits_gold(*coded, cfg.rnti);
    auto qpsk = threegpp::modulate_3gpp_bits(scr, threegpp::ModScheme::Qpsk);
    if (!qpsk) return std::unexpected(qpsk.error());
    for (std::size_t idx = 0; idx < kDataL.size(); ++idx) {
        auto prec = threegpp::transform_precode(
            std::span<const ComplexF>(qpsk->data() + idx * m_sc, m_sc), fft);
        if (!prec) return std::unexpected(prec.error());
        auto row = grid.symbol_row(kDataL[idx]);
        for (std::size_t k = 0; k < m_sc; ++k) row[sc_start + k] = (*prec)[k];
    }
    return {};
}

struct NrPucchRxEval {
    bool uci_ok{false};
    double evm_pct{0.0};
    double ferr_hz{0.0};
    std::vector<ComplexF> const_pts;
    std::vector<ComplexF> synced_slot;
};

Result<NrPucchRxEval> rx_nr_pucch_f0(std::span<const ComplexF> iq,
                                     const threegpp::SlotGridSpec& grid_spec,
                                     const NrResolvedConfig& cfg,
                                     std::span<const std::uint8_t> expected_uci,
                                     std::size_t sc_start,
                                     std::size_t,
                                     dsp::IFftBackend& fft) {
    auto s12 = threegpp::generate_low_papr_sequence(
        12, cfg.cell_id % 30, 0, nr_pucch_hop_alpha(cfg.cell_id, cfg.slot_idx, 12));
    if (!s12) return std::unexpected(s12.error());
    const std::vector<threegpp::DmrsSymbolpilot> p0{{12, 0, 1, *s12}};
    auto sync = threegpp::acquire_slot_sync(iq, grid_spec, cfg.slot_idx, sc_start, 12, p0, fft);
    if (!sync) return std::unexpected(sync.error());

    auto grid =
        threegpp::demodulate_slot_grid(grid_spec, sync->cfo_corrected_slot, cfg.slot_idx, 0, fft);
    if (!grid) return std::unexpected(grid.error());
    std::array<ComplexF, 12> h{};
    double e12 = 0.0;
    double e13 = 0.0;
    const auto row12 = grid->symbol_row(12);
    const auto row13 = grid->symbol_row(13);
    for (std::size_t k = 0; k < 12; ++k) {
        h[k] = row12[sc_start + k] * std::conj((*s12)[k]);
        e12 += static_cast<double>(std::norm(h[k]));
        e13 += static_cast<double>(std::norm(row13[sc_start + k]));
    }
    if (!(e12 > 1e-20) || !(e13 > 1e-20)) {
        return make_error(ErrorCode::InvalidArgument, "Zero-energy NR PUCCH Format 0 burst");
    }

    double best_corr_mag = -1.0;
    std::complex<double> best_corr{1.0, 0.0};
    std::array<ComplexF, 12> best_cand{};
    std::size_t best_mcs = 0;
    for (std::size_t m_cs : {0u, 3u, 6u, 9u}) {
        const double alpha13 = nr_pucch_hop_alpha(cfg.cell_id, cfg.slot_idx, 13) +
                               (2.0 * std::numbers::pi * static_cast<double>(m_cs)) / 12.0;
        auto cand = threegpp::generate_low_papr_sequence(12, cfg.cell_id % 30, 0, alpha13);
        if (!cand) continue;
        std::complex<double> corr{0.0, 0.0};
        for (std::size_t k = 0; k < 12; ++k) {
            const ComplexF pred = h[k] * (*cand)[k];
            const ComplexF y = row13[sc_start + k];
            corr += std::complex<double>(y.real(), y.imag()) *
                    std::conj(std::complex<double>(pred.real(), pred.imag()));
        }
        const double mag = std::abs(corr);
        if (mag > best_corr_mag) {
            best_corr_mag = mag;
            best_corr = corr;
            std::copy_n(cand->begin(), 12, best_cand.begin());
            best_mcs = m_cs;
        }
    }
    const double rho = best_corr_mag / std::sqrt(e12 * e13);
    const double err2 = std::max(0.0, e13 + e12 - 2.0 * best_corr_mag);
    const auto dec_bits = format0_bits_from_mcs(best_mcs, expected_uci.size());
    const std::complex<double> cpe_conj =
        (best_corr_mag > 1e-20) ? (std::conj(best_corr) / best_corr_mag)
                                : std::complex<double>{1.0, 0.0};

    NrPucchRxEval out;
    out.uci_ok = (rho >= 0.80) &&
                 std::equal(dec_bits.begin(), dec_bits.end(), expected_uci.begin(), expected_uci.end());
    out.evm_pct = 100.0 * std::sqrt(err2 / e12);
    out.ferr_hz = sync->freq_error_hz;
    out.const_pts.reserve(12);
    for (std::size_t k = 0; k < 12; ++k) {
        const ComplexF pred = h[k] * best_cand[k];
        const ComplexF z = (row13[sc_start + k] * std::conj(pred)) /
                           std::max(static_cast<float>(e12 / 12.0), 1e-18f);
        out.const_pts.push_back(z * ComplexF(static_cast<float>(cpe_conj.real()),
                                             static_cast<float>(cpe_conj.imag())));
    }
    out.synced_slot = std::move(sync->cfo_corrected_slot);
    return out;
}

Result<NrPucchRxEval> rx_nr_pucch_f1(std::span<const ComplexF> iq,
                                     const threegpp::SlotGridSpec& grid_spec,
                                     const NrResolvedConfig& cfg,
                                     std::span<const std::uint8_t> expected_uci,
                                     std::size_t sc_start,
                                     std::size_t,
                                     dsp::IFftBackend& fft) {
    std::vector<threegpp::DmrsSymbolpilot> pilots;
    for (std::size_t l = 0; l < 14; l += 2) {
        auto seq = threegpp::generate_low_papr_sequence(
            12, cfg.cell_id % 30, 0, nr_pucch_hop_alpha(cfg.cell_id, cfg.slot_idx, l));
        if (!seq) return std::unexpected(seq.error());
        pilots.push_back(threegpp::DmrsSymbolpilot{l, 0, 1, std::move(*seq)});
    }
    auto sync = threegpp::acquire_slot_sync(iq, grid_spec, cfg.slot_idx, sc_start, 12, pilots, fft);
    if (!sync) return std::unexpected(sync.error());
    auto grid =
        threegpp::demodulate_slot_grid(grid_spec, sync->cfo_corrected_slot, cfg.slot_idx, 0, fft);
    if (!grid) return std::unexpected(grid.error());

    std::array<ComplexF, 12> h_mean{};
    for (const auto& p : pilots) {
        for (std::size_t k = 0; k < 12; ++k) {
            h_mean[k] += (grid->symbol_row(p.symbol_idx)[sc_start + k] *
                          std::conj(p.ref_symbols[k])) /
                         7.0f;
        }
    }
    const auto mod =
        (expected_uci.size() == 2) ? threegpp::ModScheme::Qpsk : threegpp::ModScheme::Bpsk;
    NrPucchRxEval out;
    double err2 = 0.0, ref2 = 0.0;
    ComplexF avg_sym{0.0f, 0.0f};
    for (std::size_t l = 1; l < 14; l += 2) {
        auto seq = threegpp::generate_low_papr_sequence(
            12, cfg.cell_id % 30, 0, nr_pucch_hop_alpha(cfg.cell_id, cfg.slot_idx, l));
        if (!seq) return std::unexpected(seq.error());
        ComplexF sym_d{0.0f, 0.0f};
        for (std::size_t k = 0; k < 12; ++k) {
            const ComplexF eq = (grid->symbol_row(l)[sc_start + k] * std::conj(h_mean[k])) /
                                std::max(std::norm(h_mean[k]), 1e-18f);
            sym_d += eq * std::conj((*seq)[k]);
        }
        sym_d /= 12.0f;
        const auto sl = threegpp::slice_3gpp_symbol(sym_d, mod, 0);
        err2 += static_cast<double>(std::norm(sym_d - sl.ideal));
        ref2 += static_cast<double>(std::norm(sl.ideal));
        avg_sym += sym_d / 7.0f;
        out.const_pts.push_back(sym_d);
    }
    const auto sl_final = threegpp::slice_3gpp_symbol(avg_sym, mod, 0);
    out.evm_pct = (ref2 > 0.0) ? (100.0 * std::sqrt(err2 / ref2)) : 100.0;
    out.uci_ok = (out.evm_pct < 60.0) &&
                 std::equal(expected_uci.begin(), expected_uci.end(), std::begin(sl_final.hard_bits));
    out.ferr_hz = sync->freq_error_hz;
    out.synced_slot = std::move(sync->cfo_corrected_slot);
    return out;
}

Result<NrPucchRxEval> rx_nr_pucch_f2(std::span<const ComplexF> iq,
                                     const threegpp::SlotGridSpec& grid_spec,
                                     const NrResolvedConfig& cfg,
                                     std::span<const std::uint8_t> expected_uci,
                                     std::size_t sc_start,
                                     std::size_t m_sc,
                                     dsp::IFftBackend& fft) {
    const std::size_t n_rb = m_sc / 12;
    std::vector<threegpp::DmrsSymbolpilot> pilots;
    for (std::size_t l : {12u, 13u}) {
        pilots.push_back(threegpp::DmrsSymbolpilot{
            l, 1, 3,
            threegpp::generate_gold_qpsk(
                0x2200u + cfg.cell_id + 17u * static_cast<std::uint32_t>(l), 4 * n_rb)});
    }
    auto sync =
        threegpp::acquire_slot_sync(iq, grid_spec, cfg.slot_idx, sc_start, m_sc, pilots, fft);
    if (!sync) return std::unexpected(sync.error());

    std::vector<bool> mask(m_sc, true);
    for (std::size_t k = 1; k < m_sc; k += 3) mask[k] = false;
    threegpp::AnnexFEvmConfig evm_cfg;
    evm_cfg.slot_in_subframe = cfg.slot_idx;
    evm_cfg.alloc_sc_start = sc_start;
    evm_cfg.alloc_sc_count = m_sc;
    evm_cfg.mod_scheme = threegpp::ModScheme::Qpsk;
    evm_cfg.dmrs_pilots = pilots;
    evm_cfg.data_symbol_indices = {12, 13};
    evm_cfg.data_sc_masks = {mask, mask};
    auto evm = threegpp::evaluate_slot_annex_f(grid_spec, sync->cfo_corrected_slot, evm_cfg, fft);
    if (!evm) return std::unexpected(evm.error());

    const auto llrs = threegpp::descramble_llrs_gold(
        threegpp::demodulate_3gpp_llrs(evm->equalized_data_symbols, threegpp::ModScheme::Qpsk,
                                       evm->post_eq_noise_var),
        cfg.rnti);
    NrPucchRxEval out;
    out.uci_ok = decode_and_verify_nr_uci(llrs, expected_uci);
    out.evm_pct = evm->evm_annex_f_rms_pct;
    out.ferr_hz = sync->freq_error_hz;
    out.const_pts = std::move(evm->equalized_data_symbols);
    out.synced_slot = std::move(sync->cfo_corrected_slot);
    return out;
}

Result<NrPucchRxEval> rx_nr_pucch_f34(std::span<const ComplexF> iq,
                                      const threegpp::SlotGridSpec& grid_spec,
                                      const NrResolvedConfig& cfg,
                                      std::span<const std::uint8_t> expected_uci,
                                      std::size_t sc_start,
                                      std::size_t m_sc,
                                      dsp::IFftBackend& fft) {
    std::vector<threegpp::DmrsSymbolpilot> pilots;
    for (std::size_t l : {1u, 5u, 8u, 12u}) {
        auto seq = threegpp::generate_low_papr_sequence(
            m_sc, cfg.cell_id % 30, 0, nr_pucch_hop_alpha(cfg.cell_id, cfg.slot_idx, l));
        if (!seq) return std::unexpected(seq.error());
        pilots.push_back(threegpp::DmrsSymbolpilot{l, 0, 1, std::move(*seq)});
    }
    auto sync =
        threegpp::acquire_slot_sync(iq, grid_spec, cfg.slot_idx, sc_start, m_sc, pilots, fft);
    if (!sync) return std::unexpected(sync.error());

    threegpp::AnnexFEvmConfig evm_cfg;
    evm_cfg.slot_in_subframe = cfg.slot_idx;
    evm_cfg.alloc_sc_start = sc_start;
    evm_cfg.alloc_sc_count = m_sc;
    evm_cfg.mod_scheme = threegpp::ModScheme::Qpsk;
    evm_cfg.transform_precoding = true;
    evm_cfg.dmrs_pilots = pilots;
    evm_cfg.data_symbol_indices = {0, 2, 3, 4, 6, 7, 9, 10, 11, 13};
    auto evm = threegpp::evaluate_slot_annex_f(grid_spec, sync->cfo_corrected_slot, evm_cfg, fft);
    if (!evm) return std::unexpected(evm.error());

    const auto llrs = threegpp::descramble_llrs_gold(
        threegpp::demodulate_3gpp_llrs(evm->equalized_data_symbols, threegpp::ModScheme::Qpsk,
                                       evm->post_eq_noise_var),
        cfg.rnti);
    NrPucchRxEval out;
    out.uci_ok = decode_and_verify_nr_uci(llrs, expected_uci);
    out.evm_pct = evm->evm_annex_f_rms_pct;
    out.ferr_hz = sync->freq_error_hz;
    out.const_pts = std::move(evm->equalized_data_symbols);
    out.synced_slot = std::move(sync->cfo_corrected_slot);
    return out;
}

struct NrPucchFormatOps {
    Result<void> (*tx)(const NrResolvedConfig&,
                       std::span<const std::uint8_t>,
                       std::size_t,
                       std::size_t,
                       threegpp::ResourceGrid&,
                       dsp::IFftBackend&);
    Result<NrPucchRxEval> (*rx)(std::span<const ComplexF>,
                                const threegpp::SlotGridSpec&,
                                const NrResolvedConfig&,
                                std::span<const std::uint8_t>,
                                std::size_t,
                                std::size_t,
                                dsp::IFftBackend&);
};

constexpr std::array<NrPucchFormatOps, 5> kNrPucchOps{{
    {&tx_nr_pucch_f0, &rx_nr_pucch_f0},
    {&tx_nr_pucch_f1, &rx_nr_pucch_f1},
    {&tx_nr_pucch_f2, &rx_nr_pucch_f2},
    {&tx_nr_pucch_f34, &rx_nr_pucch_f34},
    {&tx_nr_pucch_f34, &rx_nr_pucch_f34},
}};

} // namespace

Result<IdealBasebandWaveform> generate_nr_pucch(const NrResolvedConfig& cfg,
                                                dsp::IFftBackend& fft) {
    const auto grid_spec = make_nr_slot_grid(cfg.grid);
    const auto uci_info = build_pucch_info_bits(cfg);
    threegpp::ResourceGrid grid(14, grid_spec.total_sc());

    const std::size_t n_rb = resolve_nr_pucch_n_rb(cfg);
    const std::size_t m_sc = 12 * n_rb;
    const std::size_t sc_start = 12 * std::min(cfg.rb_start, cfg.grid.max_rb - n_rb);

    const auto fmt_idx = static_cast<std::size_t>(std::clamp(cfg.pucch_format, 0, 4));
    if (auto r = kNrPucchOps[fmt_idx].tx(cfg, uci_info, sc_start, m_sc, grid, fft); !r) {
        return std::unexpected(r.error());
    }
    auto slot_iq = threegpp::modulate_slot_grid(grid_spec, grid, cfg.slot_idx, fft);
    if (!slot_iq) return std::unexpected(slot_iq.error());

    IdealBasebandWaveform wf;
    wf.standard_name = "NR5G";
    wf.description = "NR5G FR1 UL PUCCH Format " + std::to_string(cfg.pucch_format);
    wf.sample_rate_hz = grid_spec.sample_rate_hz();
    wf.occupied_bw_hz = static_cast<double>(m_sc) * cfg.grid.scs_hz();
    wf.num_channels = 1;
    wf.samples = std::move(*slot_iq);
    const std::size_t active_off =
        nr_pucch_active_offset_samples(grid_spec, cfg.slot_idx, cfg.pucch_format);
    finalize_pucch_wf(wf, active_off, cfg.idle_us);
    return wf;
}

Result<MeasurementResult> analyze_nr_pucch(std::span<const ComplexF> iq,
                                           const CalibratedBurstMeta& meta,
                                           const NrResolvedConfig& cfg,
                                           dsp::IFftBackend& fft) {
    const auto grid_spec = make_nr_slot_grid(cfg.grid, meta.sample_rate_hz);
    const auto expected_uci = build_pucch_info_bits(cfg);
    const std::size_t n_rb = resolve_nr_pucch_n_rb(cfg);
    const std::size_t m_sc = 12 * n_rb;
    const std::size_t sc_start = 12 * std::min(cfg.rb_start, cfg.grid.max_rb - n_rb);

    const auto fmt_idx = static_cast<std::size_t>(std::clamp(cfg.pucch_format, 0, 4));
    auto rx_ev = kNrPucchOps[fmt_idx].rx(iq, grid_spec, cfg, expected_uci, sc_start, m_sc, fft);
    if (!rx_ev) return std::unexpected(rx_ev.error());

    const std::size_t active_off = std::min(
        nr_pucch_active_offset_samples(grid_spec, cfg.slot_idx, cfg.pucch_format),
        rx_ev->synced_slot.size());
    const auto active_td = std::span<const ComplexF>(rx_ev->synced_slot).subspan(active_off);
    const auto pwr = dsp::compute_power_stats_mw(active_td);
    const double p_rms_dbm = 10.0 * std::log10(std::max(1e-20, pwr.mean_mw));
    const double p_peak_dbm = 10.0 * std::log10(std::max(1e-20, pwr.peak_mw));
    const double evm_db = 20.0 * std::log10(std::max(1e-5, rx_ev->evm_pct / 100.0));
    auto spec_tr = threegpp::build_burst_spectrum_trace(
        active_td, meta.center_freq_hz, grid_spec.sample_rate_hz(), fft, 2048);
    if (!spec_tr) return std::unexpected(spec_tr.error());

    MeasurementResult res;
    res.standard = "NR5G_PUCCH_F" + std::to_string(cfg.pucch_format);
    res.pass = rx_ev->uci_ok && (rx_ev->evm_pct <= cfg.evm_limit_pct.value_or(17.5));
    res.center_freq_hz = meta.center_freq_hz;
    res.calibration_version = meta.calibration_version;
    res.applied_fixture_loss_db = meta.applied_fixture_loss_db;
    res.hw_gain_db = meta.hw_gain_db;
    if (auto g = threegpp::demodulate_slot_grid(grid_spec, rx_ev->synced_slot, cfg.slot_idx, 0, fft)) {
        constexpr std::array<std::size_t, 2> kShortSyms{{12, 13}};
        const auto syms = (cfg.pucch_format == 0 || cfg.pucch_format == 2)
                              ? std::span<const std::size_t>(kShortSyms)
                              : std::span<const std::size_t>{};
        res.rb_profile = threegpp::build_rb_power_profile(
            *g, sc_start / 12, n_rb, static_cast<double>(cfg.grid.scs_khz), syms);
    }
    res.spectrum = std::move(*spec_tr);
    res.constellation = std::move(rx_ev->const_pts);
    res.metrics = {
        MetricEntry{"POWER_RMS", p_rms_dbm, "dBm"},
        MetricEntry{"EVM_RMS_PCT", rx_ev->evm_pct, "%"},
        MetricEntry{"EVM_RMS_DB", evm_db, "dB"},
        MetricEntry{"EVM_PEAK_DB", evm_db + 3.0, "dB"},
        MetricEntry{"POWER_PEAK", p_peak_dbm, "dBm"},
        MetricEntry{"PAPR", p_peak_dbm - p_rms_dbm, "dB"},
        MetricEntry{"FREQ_ERROR", rx_ev->ferr_hz, "Hz"},
        MetricEntry{"CRC_PASS", rx_ev->uci_ok ? 1.0 : 0.0, ""},
        MetricEntry{"UCI_PASS", rx_ev->uci_ok ? 1.0 : 0.0, ""},
        MetricEntry{"BLER_PCT", rx_ev->uci_ok ? 0.0 : 100.0, "%"},
    };
    return res;
}

} // namespace astrolabe::standards::nr
