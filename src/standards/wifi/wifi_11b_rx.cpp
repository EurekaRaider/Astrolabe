#include "wifi_11b.hpp"
#include "wifi_coding.hpp"

#include <astrolabe/core/string_utils.hpp>
#include <astrolabe/dsp/fir_filter.hpp>
#include <astrolabe/dsp/simd_ops.hpp>
#include <astrolabe/dsp/spectrum_stitcher.hpp>

#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <numbers>
#include <span>
#include <utility>
#include <vector>

namespace astrolabe::standards::wifi {

namespace {

using namespace b11_detail;

struct PhaseEvalCandidate {
    double evm_rms{1e9};
    double evm_rms_1000{1e9};
    double evm_peak{1e9};
    double cfo_hz{0.0};
    double phase_rms_deg{0.0};
    double phase_peak_deg{0.0};
    double barker_coh{0.0};
    Decoded11bPacket pkt{};
    std::vector<ComplexF> const_pts;
};

[[nodiscard]] std::pair<std::size_t, std::size_t> detect_11b_burst(std::span<const ComplexF> iq,
                                                                   double fs_hz) {
    const std::size_t n = iq.size();
    if (n < 64) return {0, n};
    const std::size_t win = std::min<std::size_t>(32, n / 4);
    std::vector<float> env(n, 0.0f);
    double run = 0.0;
    float pk = 0.0f;
    for (std::size_t i = 0; i < n; ++i) {
        run += std::norm(iq[i]);
        if (i >= win) run -= std::norm(iq[i - win]);
        const auto avg = static_cast<float>(run / static_cast<double>(std::min(i + 1, win)));
        env[i] = avg;
        if (avg > pk) pk = avg;
    }
    if (!std::isfinite(pk) || pk <= 1e-20f) return {0, 0};
    const float th = pk * 0.03162f;
    const auto max_gap = static_cast<std::size_t>(std::max(16.0, std::round(5e-6 * fs_hz)));
    std::size_t best_s = 0, best_e = 0, cur_s = n, cur_e = 0, gap = 0;
    for (std::size_t i = 0; i < n; ++i) {
        if (env[i] >= th) {
            if (cur_s == n) cur_s = (i >= win - 1) ? (i - (win - 1)) : 0;
            cur_e = i + 1;
            gap = 0;
            if (cur_e - cur_s > best_e - best_s) {
                best_s = cur_s;
                best_e = cur_e;
            }
        } else if (cur_s < n && ++gap > max_gap) {
            cur_s = n;
            gap = 0;
        }
    }
    if (best_e == 0) return {0, n};
    while (best_e > best_s + 1 && std::norm(iq[best_e - 1]) < th * 0.05f) --best_e;
    return (best_e > best_s + 32) ? std::make_pair(best_s, best_e)
                                  : std::make_pair(std::size_t{0}, std::size_t{0});
}

[[nodiscard]] double estimate_4th_power_slope_cfo_hz(std::span<const ComplexF> chips,
                                                     std::size_t max_blk_chips) {
    if (chips.size() < 32) return 0.0;
    const std::size_t min_blocks = (chips.size() + max_blk_chips - 1) / max_blk_chips;
    const std::size_t n_blocks =
        std::clamp<std::size_t>(std::max<std::size_t>(chips.size() / 64, min_blocks), 8, 256);
    const std::size_t blk_len =
        std::max<std::size_t>(1, std::min(chips.size() / n_blocks, max_blk_chips));
    const std::size_t eff_blocks = std::min(n_blocks, chips.size() / blk_len);
    if (eff_blocks < 2) return 0.0;

    std::vector<double> blk_ang;
    blk_ang.reserve(eff_blocks);
    for (std::size_t b = 0; b < eff_blocks; ++b) {
        double sr = 0.0;
        double si = 0.0;
        for (std::size_t j = 0; j < blk_len; ++j) {
            const ComplexF c = chips[b * blk_len + j];
            const ComplexF c2 = c * c;
            const ComplexF c4 = c2 * c2;
            sr += c4.real();
            si += c4.imag();
        }
        double ang = std::atan2(si, sr);
        if (!blk_ang.empty()) ang = blk_ang.back() + wrap_pi(ang - blk_ang.back());
        blk_ang.push_back(ang);
    }
    const double m_bar = 0.5 * static_cast<double>(eff_blocks - 1);
    double num = 0.0;
    double den = 0.0;
    for (std::size_t m = 0; m < eff_blocks; ++m) {
        const double dm = static_cast<double>(m) - m_bar;
        num += dm * blk_ang[m];
        den += dm * dm;
    }
    const double slope_4x = (den > 1e-12) ? (num / den) : 0.0;
    return (slope_4x / 4.0) /
           (2.0 * std::numbers::pi * (static_cast<double>(blk_len) / kChipRateHz));
}

[[nodiscard]] std::pair<double, std::size_t> find_barker11_coherence_and_offset(
    std::span<const ComplexF> all_chips,
    std::size_t trim_chips) noexcept {
    const auto trimmed = all_chips.subspan(trim_chips);
    const std::size_t win_chips = std::min<std::size_t>(trimmed.size(), 264);
    if (win_chips < 33) return {0.0, 0};

    double best_coh = 0.0;
    std::size_t best_local_off = 0;
    for (std::size_t off = 0; off < 11; ++off) {
        const std::size_t n_sym = std::min<std::size_t>(12, (win_chips - off) / 11);
        if (n_sym < 2) continue;
        double coh_sum = 0.0;
        for (std::size_t s = 0; s < n_sym; ++s) {
            std::complex<double> acc{0.0, 0.0};
            double pwr = 0.0;
            for (std::size_t j = 0; j < 11; ++j) {
                const ComplexF c = trimmed[off + s * 11 + j];
                acc += std::complex<double>(c.real(), c.imag()) *
                       static_cast<double>(kBarker11[j]);
                pwr += static_cast<double>(std::norm(c));
            }
            if (pwr > 1e-20) coh_sum += std::abs(acc) / std::sqrt(11.0 * pwr);
        }
        const double coh = coh_sum / static_cast<double>(n_sym);
        if (coh > best_coh) {
            best_coh = coh;
            best_local_off = off;
        }
    }
    return {best_coh, (trim_chips + best_local_off) % 11};
}

[[nodiscard]] ComplexF estimate_11b_carrier_phase_rotator(std::span<const ComplexF> all_chips,
                                                          std::size_t eval_start,
                                                          std::size_t eval_end,
                                                          std::size_t bpsk_end_chip) noexcept {
    // Resolve BPSK I-axis orientation modulo pi on the 1 Mbps DBPSK preamble before 4th-power refinement.
    const std::size_t bpsk_hi =
        std::clamp(bpsk_end_chip, std::min(eval_end, eval_start + 66), eval_end);
    double s2r = 0.0;
    double s2i = 0.0;
    for (std::size_t k = eval_start; k < bpsk_hi; ++k) {
        const ComplexF c2 = all_chips[k] * all_chips[k];
        s2r += c2.real();
        s2i += c2.imag();
    }
    const double theta_bpsk_rad = 0.5 * std::atan2(s2i, s2r);
    const ComplexF rot_bpsk(static_cast<float>(std::cos(-theta_bpsk_rad)),
                            static_cast<float>(std::sin(-theta_bpsk_rad)));

    double s4r = 0.0;
    double s4i = 0.0;
    for (std::size_t k = eval_start; k < eval_end; ++k) {
        const ComplexF u = all_chips[k] * rot_bpsk;
        const ComplexF u2 = u * u;
        const ComplexF u4 = u2 * u2;
        s4r += u4.real();
        s4i += u4.imag();
    }
    const double theta0_rad = theta_bpsk_rad + 0.25 * std::atan2(s4i, s4r);
    return ComplexF(static_cast<float>(std::cos(-theta0_rad)),
                    static_cast<float>(std::sin(-theta0_rad)));
}

[[nodiscard]] ComplexF slice_11b_ideal_chip(ComplexF z, bool force_bpsk) noexcept {
    if (force_bpsk || std::abs(z.real()) >= std::abs(z.imag())) {
        return ComplexF(z.real() >= 0.0f ? 1.0f : -1.0f, 0.0f);
    }
    return ComplexF(0.0f, z.imag() >= 0.0f ? 1.0f : -1.0f);
}

void evaluate_11b_chip_evm(std::span<const ComplexF> all_chips,
                           std::size_t trim_chips,
                           const Decoded11bPacket& pkt,
                           PhaseEvalCandidate& cand) {
    const std::size_t eval_start = trim_chips;
    const std::size_t eval_end =
        (pkt.hdr_crc_ok && pkt.data_end_chip > eval_start + 32)
            ? std::min(pkt.data_end_chip, all_chips.size() - 6)
            : (all_chips.size() - trim_chips);
    const std::size_t n_eval = (eval_end > eval_start) ? (eval_end - eval_start) : 1;
    const ComplexF rot0 =
        estimate_11b_carrier_phase_rotator(all_chips, eval_start, eval_end, pkt.bpsk_end_chip);

    double evm_sq_sum = 0.0, evm_pk = 0.0, ph_sq_sum = 0.0, ph_pk = 0.0;
    // IEEE Std 802.11-2020 §16.3.7.8: HR/DSSS modulation accuracy is worst 1000-chip RMS EVM <= 0.35.
    const std::size_t win_len = std::min<std::size_t>(1000, n_eval);
    std::array<double, 1000> win_ring{};
    double win_sq_sum = 0.0, max_win_sq_sum = 0.0;
    const std::size_t trace_start =
        (pkt.hdr_crc_ok && pkt.data_start_chip < eval_end) ? pkt.data_start_chip : eval_start;
    cand.const_pts.clear();
    cand.const_pts.reserve(512);

    for (std::size_t k = eval_start; k < eval_end; ++k) {
        const ComplexF z = all_chips[k] * rot0;
        if (k >= trace_start && cand.const_pts.size() < 512) cand.const_pts.push_back(z);
        const ComplexF ideal = slice_11b_ideal_chip(z, k < pkt.bpsk_end_chip);
        const double err = static_cast<double>(std::abs(z - ideal));
        const double err2 = err * err;
        evm_sq_sum += err2;
        evm_pk = std::max(evm_pk, err);

        const std::size_t idx = k - eval_start;
        if (idx >= win_len) win_sq_sum -= win_ring[idx % win_len];
        win_ring[idx % win_len] = err2;
        win_sq_sum += err2;
        if (idx + 1 >= win_len) max_win_sq_sum = std::max(max_win_sq_sum, win_sq_sum);

        const ComplexF prod = z * std::conj(ideal);
        const double perr_deg =
            std::abs(std::atan2(static_cast<double>(prod.imag()),
                                static_cast<double>(prod.real()))) *
            (180.0 / std::numbers::pi);
        ph_sq_sum += perr_deg * perr_deg;
        ph_pk = std::max(ph_pk, perr_deg);
    }

    cand.evm_rms = std::sqrt(evm_sq_sum / static_cast<double>(n_eval));
    cand.evm_rms_1000 = std::sqrt(max_win_sq_sum / static_cast<double>(win_len));
    cand.evm_peak = evm_pk;
    cand.phase_rms_deg = std::sqrt(ph_sq_sum / static_cast<double>(n_eval));
    cand.phase_peak_deg = ph_pk;
}

[[nodiscard]] Result<double> validate_11b_rx_params(const ParameterMap& params) {
    if (auto it = params.find("scrambler"); it != params.end()) {
        auto sc = parse_int(it->second);
        if (!sc || *sc < 1 || *sc > 127) {
            return make_error(ErrorCode::InvalidArgument,
                              "802.11b scrambler seed must be in 1..127");
        }
    }
    if (auto it = params.find("preamble"); it != params.end()) {
        const std::string p = to_upper(trim(it->second));
        if (p != "LONG" && p != "SHORT" && p != "AUTO") {
            return make_error(ErrorCode::InvalidArgument,
                              "802.11b preamble must be 'long', 'short', or 'auto'");
        }
    }
    if (auto it = params.find("rate"); it != params.end()) {
        auto r = parse_double(it->second);
        if (!r || !std::isfinite(*r) ||
            (std::abs(*r - 1.0) > 1e-3 && std::abs(*r - 2.0) > 1e-3 &&
             std::abs(*r - 5.5) > 1e-3 && std::abs(*r - 11.0) > 1e-3)) {
            return make_error(ErrorCode::InvalidArgument,
                              "802.11b rate must be 1, 2, 5.5, or 11 Mbps");
        }
        return *r;
    }
    if (auto it = params.find("mcs"); it != params.end()) {
        auto m = parse_int(it->second);
        if (!m || *m < 0 || *m > 3) {
            return make_error(ErrorCode::InvalidArgument, "802.11b MCS index must be 0..3");
        }
        static constexpr std::array<double, 4> kRates{{1.0, 2.0, 5.5, 11.0}};
        return kRates[static_cast<std::size_t>(*m)];
    }
    return 0.0;
}

void compute_11b_spectrum_and_mask(std::span<const ComplexF> iq,
                                   double center_freq_hz,
                                   double fs_hz,
                                   dsp::IFftBackend& fft,
                                   SpectrumTrace& trace,
                                   SpectralMaskEval& mask_eval) {
    const auto fft_clamped =
        static_cast<std::size_t>(std::clamp(1.5 * fs_hz / 100e3, 512.0, 4096.0));
    const std::size_t fft_size = std::bit_ceil(fft_clamped);
    auto psd_res = dsp::SegmentedSpectrumStitcher::compute_segment_psd_dbm(
        iq, center_freq_hz, fs_hz, fft_size, fft);
    if (!psd_res) return;
    trace.start_freq_hz = center_freq_hz - 0.5 * fs_hz;
    trace.bin_spacing_hz = psd_res->bin_spacing_hz;
    trace.rbw_hz = (psd_res->rbw_hz > 0.0) ? psd_res->rbw_hz : (1.5 * psd_res->bin_spacing_hz);
    trace.power_dbm = psd_res->power_dbm;
    mask_eval =
        evaluate_wifi_spectral_mask(trace, center_freq_hz, WifiStandard::Dot11b, WifiBandwidth::Bw20);
    trace.mask_segments = build_wifi_spectral_mask_overlay(
        center_freq_hz, mask_eval.reference_peak_dbm, WifiStandard::Dot11b, WifiBandwidth::Bw20);
}

[[nodiscard]] std::vector<std::size_t> select_top_11b_phases(std::span<const ComplexF> mf,
                                                             std::size_t sps,
                                                             std::size_t trim_chips) {
    const std::size_t total_chips = mf.size() / sps;
    const std::size_t pre_chips = std::min<std::size_t>(total_chips, trim_chips + 264);
    struct PhaseScore {
        std::size_t ph{0};
        double score{0.0};
    };
    std::vector<PhaseScore> scored;
    scored.reserve(sps);
    std::vector<ComplexF> pre_buf(pre_chips);
    for (std::size_t ph = 0; ph < sps; ++ph) {
        double pwr_sum = 0.0;
        for (std::size_t k = 0; k < pre_chips; ++k) {
            pre_buf[k] = mf[k * sps + ph];
            if (k >= trim_chips) pwr_sum += static_cast<double>(std::norm(pre_buf[k]));
        }
        const auto [coh, _] = find_barker11_coherence_and_offset(pre_buf, trim_chips);
        if (coh >= 0.60) {
            scored.push_back(PhaseScore{ph, coh * std::sqrt(std::max(1.0e-20, pwr_sum))});
        }
    }
    std::sort(scored.begin(), scored.end(),
              [](const PhaseScore& a, const PhaseScore& b) { return a.score > b.score; });
    if (scored.size() > 2) scored.resize(2);
    std::vector<std::size_t> out;
    out.reserve(scored.size());
    for (const auto& s : scored) out.push_back(s.ph);
    return out;
}

[[nodiscard]] PhaseEvalCandidate search_best_11b_sample_phase(std::span<const ComplexF> mf,
                                                              std::size_t sps,
                                                              std::size_t trim_chips) {
    const std::size_t total_chips = mf.size() / sps;
    const std::size_t usable_chips = total_chips - 2 * trim_chips;
    const auto candidates = select_top_11b_phases(mf, sps, trim_chips);

    PhaseEvalCandidate best;
    std::vector<ComplexF> all_chips(total_chips);

    for (std::size_t ph : candidates) {
        for (std::size_t k = 0; k < total_chips; ++k) all_chips[k] = mf[k * sps + ph];
        double sum_p = 0.0;
        for (std::size_t k = 0; k < usable_chips; ++k) {
            sum_p += static_cast<double>(std::norm(all_chips[trim_chips + k]));
        }
        const auto inv_rms =
            static_cast<float>(1.0 / std::sqrt(std::max(1e-20, sum_p / usable_chips)));
        for (auto& c : all_chips) c *= inv_rms;

        const auto interior = std::span<const ComplexF>(all_chips).subspan(trim_chips, usable_chips);
        const double cfo_coarse_hz = estimate_4th_power_slope_cfo_hz(interior, 16);
        dsp::frequency_shift_inplace(all_chips,
                                     -2.0 * std::numbers::pi * cfo_coarse_hz / kChipRateHz);
        const double cfo_fine_hz = estimate_4th_power_slope_cfo_hz(interior, 128);
        dsp::frequency_shift_inplace(all_chips,
                                     -2.0 * std::numbers::pi * cfo_fine_hz / kChipRateHz);

        const auto [barker_coh, barker_off] =
            find_barker11_coherence_and_offset(all_chips, trim_chips);
        if (barker_coh < 0.65) continue;

        PhaseEvalCandidate cand;
        cand.cfo_hz = cfo_coarse_hz + cfo_fine_hz;
        cand.barker_coh = barker_coh;
        cand.pkt = sync_sfd_and_decode_packet(all_chips, barker_off);
        evaluate_11b_chip_evm(all_chips, trim_chips, cand.pkt, cand);

        const int cand_rank = (cand.pkt.hdr_crc_ok ? 1 : 0) + (cand.pkt.payload_crc_ok ? 1 : 0);
        const int best_rank = (best.pkt.hdr_crc_ok ? 1 : 0) + (best.pkt.payload_crc_ok ? 1 : 0);
        if (best.barker_coh < 0.65 || cand_rank > best_rank ||
            (cand_rank == best_rank && cand.evm_rms < best.evm_rms)) {
            best = std::move(cand);
        }
    }
    return best;
}

[[nodiscard]] MeasurementResult build_11b_measurement_result(const CalibratedBurstMeta& meta,
                                                             double expected_rate_mbps,
                                                             double rms_dbm,
                                                             double peak_dbm,
                                                             PhaseEvalCandidate&& best,
                                                             SpectrumTrace&& trace,
                                                             const SpectralMaskEval& mask_eval) {
    const bool finite_ok = std::isfinite(best.evm_rms) && std::isfinite(best.evm_peak) &&
                           std::isfinite(best.phase_rms_deg) && (best.evm_rms < 1e8);
    const double evm_rms_db = finite_ok ? (20.0 * std::log10(std::max(1e-6, best.evm_rms))) : 0.0;
    const double evm_peak_db = finite_ok ? (20.0 * std::log10(std::max(1e-6, best.evm_peak))) : 0.0;
    const bool rate_ok =
        (expected_rate_mbps <= 0.0) || (std::abs(best.pkt.rate_mbps - expected_rate_mbps) < 0.1);

    MeasurementResult res;
    res.standard = "WIFI_11B";
    res.pass = finite_ok && best.pkt.hdr_crc_ok && best.pkt.payload_crc_ok && rate_ok &&
               (best.evm_rms_1000 * 100.0 <= 35.0) && mask_eval.pass;
    res.calibration_version = meta.calibration_version;
    res.spectrum = std::move(trace);
    res.constellation = std::move(best.const_pts);
    res.metrics = {
        MetricEntry{"POWER_RMS", rms_dbm, "dBm"},
        MetricEntry{"POWER_PEAK", peak_dbm, "dBm"},
        MetricEntry{"EVM_RMS_DB", evm_rms_db, "dB"},
        MetricEntry{"EVM_RMS_PCT", best.evm_rms * 100.0, "%"},
        MetricEntry{"EVM_PEAK_DB", evm_peak_db, "dB"},
        MetricEntry{"FREQ_ERROR", best.cfo_hz, "Hz"},
        MetricEntry{"PHASE_ERROR_RMS", best.phase_rms_deg, "deg"},
        MetricEntry{"PHASE_ERROR_PEAK", best.phase_peak_deg, "deg"},
        MetricEntry{"MASK_PASS", mask_eval.pass ? 1.0 : 0.0, ""},
        MetricEntry{"MASK_MARGIN", mask_eval.worst_margin_db, "dB"},
        MetricEntry{"DETECTED_RATE_MBPS", best.pkt.rate_mbps, "Mbps"},
        MetricEntry{"SIG_CRC_PASS", best.pkt.hdr_crc_ok ? 1.0 : 0.0, ""},
        MetricEntry{"PAYLOAD_CRC_PASS", best.pkt.payload_crc_ok ? 1.0 : 0.0, ""},
    };
    return res;
}

} // namespace

Result<MeasurementResult> demodulate_11b_burst(const CalibratedIqBurst& burst,
                                               const ParameterMap& params,
                                               dsp::IFftBackend& fft) {
    auto exp_rate_res = validate_11b_rx_params(params);
    if (!exp_rate_res) return std::unexpected(exp_rate_res.error());
    const auto full_iq = burst.channel_view(0);
    const double fs_hz = burst.meta.sample_rate_hz;
    if (full_iq.size() < 256 || !std::isfinite(fs_hz) || fs_hz < 22.0e6 || fs_hz > 176.0e6 ||
        std::abs(std::remainder(fs_hz, kChipRateHz)) > 10.0) {
        return make_error(
            ErrorCode::InvalidArgument,
            "802.11b demod requires sample rate = integer multiple of 11 MHz in [22, 176] MHz");
    }
    if (!dsp::all_finite_iq(full_iq)) {
        return make_error(ErrorCode::InvalidArgument, "Non-finite samples in 802.11b burst");
    }
    const auto sps = static_cast<std::size_t>(std::round(fs_hz / kChipRateHz));
    const auto [b_start, b_end] = detect_11b_burst(full_iq, fs_hz);
    const auto iq = full_iq.subspan(b_start, b_end - b_start);
    if (iq.size() < 64 * sps) {
        return make_error(ErrorCode::InvalidArgument, "802.11b burst too short");
    }

    const auto pstats =
        dsp::compute_power_stats_mw(iq.subspan(iq.size() / 10, (iq.size() * 8) / 10));
    const double rms_dbm = 10.0 * std::log10(std::max(1e-20, pstats.mean_mw));
    const double peak_dbm = 10.0 * std::log10(std::max(1e-20, pstats.peak_mw));

    SpectrumTrace trace;
    SpectralMaskEval mask_eval;
    compute_11b_spectrum_and_mask(iq, burst.meta.center_freq_hz, fs_hz, fft, trace, mask_eval);

    const auto mf = dsp::convolve_same_real_fir(iq, dsp::build_rrc_taps(sps, 0.35, 12));
    constexpr std::size_t kTrimChips = 16;
    if (mf.size() / sps <= 2 * kTrimChips + 32) {
        return make_error(ErrorCode::InvalidArgument,
                          "802.11b burst too short after matched filter");
    }
    auto best = search_best_11b_sample_phase(mf, sps, kTrimChips);
    if (best.barker_coh < 0.65) {
        return make_error(ErrorCode::InvalidArgument,
                          "No valid IEEE 802.11b Barker-11 PLCP preamble detected");
    }
    return build_11b_measurement_result(burst.meta, *exp_rate_res, rms_dbm, peak_dbm,
                                        std::move(best), std::move(trace), mask_eval);
}

} // namespace astrolabe::standards::wifi
