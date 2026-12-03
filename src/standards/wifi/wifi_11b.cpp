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
#include <numbers>
#include <vector>

namespace astrolabe::standards::wifi {

namespace {

constexpr double kChipRateHz = 11.0e6;
constexpr std::array<float, 11> kBarker11 = {
    1.0f, -1.0f, 1.0f, 1.0f, -1.0f, 1.0f, 1.0f, 1.0f, -1.0f, -1.0f, -1.0f
};

double map_dibit_phase(std::uint8_t b0, std::uint8_t b1) noexcept {
    const int idx = ((b0 & 1) << 1) | (b1 & 1);
    switch (idx) {
    case 0: return 0.0;
    case 1: return 0.5 * std::numbers::pi;
    case 3: return std::numbers::pi;
    case 2: return -0.5 * std::numbers::pi;
    default: return 0.0;
    }
}

void append_bits_lsb(std::vector<std::uint8_t>& dst, std::uint32_t v, std::size_t n) {
    for (std::size_t i = 0; i < n; ++i) {
        dst.push_back(static_cast<std::uint8_t>((v >> i) & 1u));
    }
}

void scramble_11b_bits(std::vector<std::uint8_t>& bits, std::uint8_t seed = 0x6Cu) noexcept {
    std::uint8_t reg = seed & 0x7Fu;
    for (auto& b : bits) {
        const auto out = static_cast<std::uint8_t>((b ^ (reg >> 3) ^ (reg >> 6)) & 1u);
        reg = static_cast<std::uint8_t>(((reg << 1) | out) & 0x7Fu);
        b = out;
    }
}

std::pair<std::size_t, std::size_t> detect_11b_burst(std::span<const ComplexF> iq, double fs) {
    const std::size_t n = iq.size();
    if (n < 64) return {0, n};
    const std::size_t win = std::min<std::size_t>(32, n / 4);
    std::vector<float> env(n, 0.0f);
    double run = 0.0;
    float pk = 0.0f;
    for (std::size_t i = 0; i < n; ++i) {
        const float p = iq[i].real() * iq[i].real() + iq[i].imag() * iq[i].imag();
        run += p;
        if (i >= win) {
            const auto& old = iq[i - win];
            run -= (old.real() * old.real() + old.imag() * old.imag());
        }
        const auto avg = static_cast<float>(run / static_cast<double>(std::min(i + 1, win)));
        env[i] = avg;
        if (avg > pk) pk = avg;
    }
    if (!std::isfinite(pk) || pk <= 1e-20f) return {0, 0};
    const float th = pk * 0.03162f;
    std::size_t s = 0;
    while (s < n && env[s] < th) ++s;
    if (s >= n) return {0, n};

    const auto max_gap = static_cast<std::size_t>(std::max(16.0, std::round(5e-6 * fs)));
    std::size_t e = s;
    std::size_t gap = 0;
    for (std::size_t i = s; i < n; ++i) {
        if (env[i] >= th) {
            e = i + 1;
            gap = 0;
        } else if (++gap > max_gap) {
            break;
        }
    }
    return (e > s + 32) ? std::make_pair(s, e) : std::make_pair(std::size_t{0}, std::size_t{0});
}

double estimate_4th_power_slope_cfo_hz(std::span<const ComplexF> chips,
                                       std::size_t max_blk_chips) {
    if (chips.size() < 32) return 0.0;
    const std::size_t min_blocks = (chips.size() + max_blk_chips - 1) / max_blk_chips;
    const std::size_t n_blocks =
        std::clamp<std::size_t>(std::max<std::size_t>(chips.size() / 64, min_blocks), 8, 256);
    const std::size_t blk_len = std::max<std::size_t>(1, std::min(chips.size() / n_blocks, max_blk_chips));
    const std::size_t eff_blocks = std::min(n_blocks, chips.size() / blk_len);
    if (eff_blocks < 2) return 0.0;

    std::vector<double> blk_ang;
    blk_ang.reserve(eff_blocks);
    for (std::size_t b = 0; b < eff_blocks; ++b) {
        double sr = 0.0, si = 0.0;
        for (std::size_t j = 0; j < blk_len; ++j) {
            const ComplexF c = chips[b * blk_len + j];
            const ComplexF c2 = c * c;
            const ComplexF c4 = c2 * c2;
            sr += c4.real();
            si += c4.imag();
        }
        double ang = std::atan2(si, sr);
        if (!blk_ang.empty()) {
            ang = blk_ang.back() + wrap_pi(ang - blk_ang.back());
        }
        blk_ang.push_back(ang);
    }
    const double m_bar = 0.5 * static_cast<double>(eff_blocks - 1);
    double num = 0.0, den = 0.0;
    for (std::size_t m = 0; m < eff_blocks; ++m) {
        const double dm = static_cast<double>(m) - m_bar;
        num += dm * blk_ang[m];
        den += dm * dm;
    }
    const double slope_4x = (den > 1e-12) ? (num / den) : 0.0;
    return (slope_4x / 4.0) / (2.0 * std::numbers::pi * (static_cast<double>(blk_len) / kChipRateHz));
}

double compute_barker11_preamble_coherence(std::span<const ComplexF> chips) noexcept {
    const std::size_t win_chips = std::min<std::size_t>(chips.size(), 264);
    if (win_chips < 33) return 0.0;
    double best_coh = 0.0;
    for (std::size_t off = 0; off < 11; ++off) {
        const std::size_t n_sym = std::min<std::size_t>(12, (win_chips - off) / 11);
        if (n_sym < 2) continue;
        double coh_sum = 0.0;
        for (std::size_t s = 0; s < n_sym; ++s) {
            std::complex<double> acc{0.0, 0.0};
            double pwr = 0.0;
            for (std::size_t j = 0; j < 11; ++j) {
                const ComplexF c = chips[off + s * 11 + j];
                acc += std::complex<double>(c.real(), c.imag()) *
                       static_cast<double>(kBarker11[j]);
                pwr += static_cast<double>(std::norm(c));
            }
            if (pwr > 1e-20) coh_sum += std::abs(acc) / std::sqrt(11.0 * pwr);
        }
        best_coh = std::max(best_coh, coh_sum / static_cast<double>(n_sym));
    }
    return best_coh;
}

} // namespace

Result<IdealBasebandWaveform> generate_11b_waveform(const ParameterMap& params) {
    double rate_mbps = 11.0;
    if (auto it = params.find("rate"); it != params.end()) {
        auto r = parse_double(it->second);
        if (!r) return std::unexpected(r.error());
        rate_mbps = *r;
    } else if (auto it2 = params.find("mcs"); it2 != params.end()) {
        auto m = parse_int(it2->second);
        if (!m) return std::unexpected(m.error());
        static constexpr double kRates[4] = {1.0, 2.0, 5.5, 11.0};
        rate_mbps = kRates[std::clamp(*m, 0, 3)];
    }
    if (!std::isfinite(rate_mbps) ||
        (std::abs(rate_mbps - 1.0) > 1e-3 && std::abs(rate_mbps - 2.0) > 1e-3 &&
         std::abs(rate_mbps - 5.5) > 1e-3 && std::abs(rate_mbps - 11.0) > 1e-3)) {
        return make_error(ErrorCode::InvalidArgument,
                          "802.11b rate must be 1, 2, 5.5, or 11 Mbps");
    }

    std::size_t psdu_bytes = 128;
    if (auto it = params.find("len"); it != params.end()) {
        auto r = parse_size(it->second);
        if (!r) return std::unexpected(r.error());
        psdu_bytes = *r;
    }
    if (psdu_bytes == 0 || psdu_bytes > 4095) {
        return make_error(ErrorCode::InvalidArgument, "802.11b PSDU length must be 1..4095 bytes");
    }

    double idle_us = 50.0;
    if (auto it = params.find("idle_us"); it != params.end()) {
        auto r = parse_double(it->second);
        if (!r) return std::unexpected(r.error());
        idle_us = *r;
    }
    if (!std::isfinite(idle_us) || idle_us < 0.0 || idle_us > 100000.0) {
        return make_error(ErrorCode::InvalidArgument, "802.11b idle_us must be in [0, 100000]");
    }

    double fs = 44.0e6;
    if (auto it = params.find("srate"); it != params.end()) {
        auto r = parse_double(it->second);
        if (!r) return std::unexpected(r.error());
        fs = *r;
    }
    if (!std::isfinite(fs) || fs < 22.0e6 || fs > 176.0e6 ||
        std::abs(std::remainder(fs, kChipRateHz)) > 1.0) {
        return make_error(ErrorCode::InvalidArgument,
                          "802.11b sample rate must be an integer multiple of 11 MHz in [22, 176] MHz");
    }
    const auto sps = static_cast<std::size_t>(std::round(fs / kChipRateHz));

    std::vector<std::uint8_t> plcp_bits;
    plcp_bits.reserve(120);
    for (int i = 0; i < 56; ++i) plcp_bits.push_back(0);
    append_bits_lsb(plcp_bits, 0x05CFu, 16);

    std::vector<std::uint8_t> hdr;
    const auto sig_field = static_cast<std::uint8_t>(std::round(rate_mbps * 10.0));
    append_bits_lsb(hdr, sig_field, 8);
    append_bits_lsb(hdr, 0x04u, 8);
    const auto len_us = static_cast<std::uint16_t>(
        std::ceil(static_cast<double>((psdu_bytes + 4) * 8) / rate_mbps));
    append_bits_lsb(hdr, len_us, 16);
    const std::uint16_t crc16 = compute_11b_crc16(hdr);
    append_bits_lsb(hdr, crc16, 16);
    plcp_bits.insert(plcp_bits.end(), hdr.begin(), hdr.end());

    std::vector<std::uint8_t> psdu(psdu_bytes);
    std::uint16_t lfsr = 0x1A5u;
    for (std::size_t i = 0; i < psdu_bytes; ++i) {
        psdu[i] = static_cast<std::uint8_t>(lfsr & 0xFFu);
        const std::uint16_t fb = ((lfsr >> 0) ^ (lfsr >> 2) ^ (lfsr >> 3) ^ (lfsr >> 5)) & 1u;
        lfsr = static_cast<std::uint16_t>((lfsr >> 1) | (fb << 15));
    }
    const std::uint32_t fcs = compute_fcs32(psdu);
    for (int b = 0; b < 4; ++b) psdu.push_back(static_cast<std::uint8_t>((fcs >> (8 * b)) & 0xFFu));

    std::vector<std::uint8_t> data_bits;
    data_bits.reserve(psdu.size() * 8);
    for (std::uint8_t byte : psdu) append_bits_lsb(data_bits, byte, 8);

    std::vector<std::uint8_t> all_bits = plcp_bits;
    all_bits.insert(all_bits.end(), data_bits.begin(), data_bits.end());
    scramble_11b_bits(all_bits);

    std::vector<ComplexF> chips;
    double cur_phase = 0.0;
    auto push_barker_dbpsk = [&](std::uint8_t bit) {
        if (bit) cur_phase = wrap_pi(cur_phase + std::numbers::pi);
        const ComplexF sym(static_cast<float>(std::cos(cur_phase)),
                           static_cast<float>(std::sin(cur_phase)));
        for (float c : kBarker11) chips.push_back(sym * c);
    };

    for (std::size_t i = 0; i < plcp_bits.size(); ++i) {
        push_barker_dbpsk(all_bits[i]);
    }

    std::size_t idx = plcp_bits.size();
    if (rate_mbps <= 1.5) {
        for (; idx < all_bits.size(); ++idx) push_barker_dbpsk(all_bits[idx]);
    } else if (rate_mbps <= 2.5) {
        for (; idx + 1 < all_bits.size(); idx += 2) {
            cur_phase = wrap_pi(cur_phase + map_dibit_phase(all_bits[idx], all_bits[idx + 1]));
            const ComplexF sym(static_cast<float>(std::cos(cur_phase)),
                               static_cast<float>(std::sin(cur_phase)));
            for (float c : kBarker11) chips.push_back(sym * c);
        }
    } else {
        const bool is_11m = (rate_mbps > 8.0);
        const std::size_t step = is_11m ? 8 : 4;
        std::size_t sym_idx = 0;
        for (; idx + step <= all_bits.size(); idx += step, ++sym_idx) {
            double dphi1 = map_dibit_phase(all_bits[idx], all_bits[idx + 1]);
            if (sym_idx & 1u) dphi1 = wrap_pi(dphi1 + std::numbers::pi);
            cur_phase = wrap_pi(cur_phase + dphi1);
            const double p1 = cur_phase;
            double p2 = 0.0, p3 = 0.0, p4 = 0.0;
            if (is_11m) {
                p2 = map_dibit_phase(all_bits[idx + 2], all_bits[idx + 3]);
                p3 = map_dibit_phase(all_bits[idx + 4], all_bits[idx + 5]);
                p4 = map_dibit_phase(all_bits[idx + 6], all_bits[idx + 7]);
            } else {
                p2 = all_bits[idx + 2] * std::numbers::pi + 0.5 * std::numbers::pi;
                p4 = all_bits[idx + 3] * std::numbers::pi;
            }
            const std::array<double, 8> c_ang = {
                p1 + p2 + p3 + p4, p1 + p3 + p4, p1 + p2 + p4, p1 + p4 + std::numbers::pi,
                p1 + p2 + p3,      p1 + p3,      p1 + p2 + std::numbers::pi, p1,
            };
            for (double a : c_ang) {
                chips.emplace_back(static_cast<float>(std::cos(a)),
                                   static_cast<float>(std::sin(a)));
            }
        }
    }

    std::vector<ComplexF> upsampled(chips.size() * sps, ComplexF{0.0f, 0.0f});
    const float g = std::sqrt(static_cast<float>(sps));
    for (std::size_t k = 0; k < chips.size(); ++k) upsampled[k * sps] = chips[k] * g;
    const auto rrc = dsp::build_rrc_taps(sps, 0.35, 12);
    auto active = dsp::convolve_same_real_fir(upsampled, rrc);

    const auto stats = dsp::compute_power_stats_mw(active);
    if (stats.mean_mw > 1e-12) {
        const auto inv = static_cast<float>(1.0 / std::sqrt(stats.mean_mw));
        for (auto& s : active) s *= inv;
    }
    const auto norm_stats = dsp::compute_power_stats_mw(active);
    const double papr =
        10.0 * std::log10(std::max(1.0, norm_stats.peak_mw / std::max(1e-12, norm_stats.mean_mw)));
    const auto idle_samples =
        static_cast<std::size_t>(std::max(0.0, std::round(idle_us * 1e-6 * fs)));

    IdealBasebandWaveform wf;
    wf.standard_name = "WIFI_11B";
    wf.description = "IEEE 802.11b " + std::to_string(rate_mbps) + " Mbps (" +
                     std::to_string(psdu_bytes) + "B)";
    wf.sample_rate_hz = fs;
    wf.occupied_bw_hz = 22.0e6;
    wf.papr_db = papr;
    wf.num_channels = 1;
    wf.packet_samples = active.size();
    wf.idle_samples = idle_samples;
    wf.samples = std::move(active);
    if (idle_samples > 0) {
        wf.samples.insert(wf.samples.end(), idle_samples, ComplexF{0.0f, 0.0f});
    }
    return wf;
}

Result<MeasurementResult> demodulate_11b_burst(const CalibratedIqBurst& burst,
                                               const ParameterMap& /*params*/,
                                               dsp::IFftBackend& fft) {
    const auto full_iq = burst.channel_view(0);
    const double fs = burst.meta.sample_rate_hz;
    if (full_iq.size() < 256 || !std::isfinite(fs) || fs < 22.0e6 || fs > 176.0e6 ||
        std::abs(std::remainder(fs, kChipRateHz)) > 10.0) {
        return make_error(
            ErrorCode::InvalidArgument,
            "802.11b demod requires sample rate = integer multiple of 11 MHz in [22, 176] MHz");
    }
    for (const auto& s : full_iq) {
        if (!std::isfinite(s.real()) || !std::isfinite(s.imag())) {
            return make_error(ErrorCode::InvalidArgument, "Non-finite samples in 802.11b burst");
        }
    }
    const auto sps = static_cast<std::size_t>(std::round(fs / kChipRateHz));
    const auto [b_start, b_end] = detect_11b_burst(full_iq, fs);
    const auto iq = full_iq.subspan(b_start, b_end - b_start);
    if (iq.size() < 64 * sps) {
        return make_error(ErrorCode::InvalidArgument, "802.11b burst too short");
    }

    const auto pstats = dsp::compute_power_stats_mw(iq.subspan(iq.size() / 10, (iq.size() * 8) / 10));
    const double rms_dbm = 10.0 * std::log10(std::max(1e-20, pstats.mean_mw));
    const double peak_dbm = 10.0 * std::log10(std::max(1e-20, pstats.peak_mw));

    const auto fft_clamped =
        static_cast<std::size_t>(std::clamp(1.5 * fs / 100e3, 512.0, 4096.0));
    const std::size_t fft_size = std::bit_ceil(fft_clamped);
    auto psd_res = dsp::SegmentedSpectrumStitcher::compute_segment_psd_dbm(
        iq, burst.meta.center_freq_hz, fs, fft_size, fft);
    SpectrumTrace trace;
    SpectralMaskEval mask_eval;
    if (psd_res) {
        trace.start_freq_hz = burst.meta.center_freq_hz - 0.5 * fs;
        trace.bin_spacing_hz = psd_res->bin_spacing_hz;
        trace.rbw_hz = 1.5 * psd_res->bin_spacing_hz;
        trace.power_dbm = psd_res->power_dbm;
        mask_eval = evaluate_wifi_spectral_mask(
            trace, burst.meta.center_freq_hz, WifiStandard::Dot11b, WifiBandwidth::Bw20);
        trace.mask_segments = build_wifi_spectral_mask_overlay(
            burst.meta.center_freq_hz, mask_eval.reference_peak_dbm, WifiStandard::Dot11b,
            WifiBandwidth::Bw20);
    }

    const auto rrc = dsp::build_rrc_taps(sps, 0.35, 12);
    const auto mf = dsp::convolve_same_real_fir(iq, rrc);
    const std::size_t trim_chips = 16;
    const std::size_t total_chips = mf.size() / sps;
    if (total_chips <= 2 * trim_chips + 32) {
        return make_error(ErrorCode::InvalidArgument, "802.11b burst too short after matched filter");
    }
    const std::size_t usable_chips = total_chips - 2 * trim_chips;

    double best_evm_rms = 1e9;
    double best_evm_peak = 1e9;
    double best_cfo_hz = 0.0;
    double best_phase_rms_deg = 0.0;
    double best_phase_peak_deg = 0.0;
    double best_barker_coh = 0.0;
    std::vector<ComplexF> best_const;
    std::vector<ComplexF> chips(usable_chips);

    for (std::size_t ph = 0; ph < sps; ++ph) {
        double sum_p = 0.0;
        for (std::size_t k = 0; k < usable_chips; ++k) {
            const ComplexF c = mf[(trim_chips + k) * sps + ph];
            chips[k] = c;
            sum_p += static_cast<double>(c.real()) * c.real() +
                     static_cast<double>(c.imag()) * c.imag();
        }
        const auto inv_rms =
            static_cast<float>(1.0 / std::sqrt(std::max(1e-20, sum_p / usable_chips)));
        for (auto& c : chips) c *= inv_rms;

        // Two-pass 4th-power CFO estimation: coarse (16-chip blocks => +/-85.9 kHz unambiguous,
        // covering +/-25 ppm @ 2.484 GHz = +/-62.1 kHz) followed by fine (128-chip blocks).
        const double cfo_coarse_hz = estimate_4th_power_slope_cfo_hz(chips, 16);
        dsp::frequency_shift_inplace(chips, -2.0 * std::numbers::pi * cfo_coarse_hz / kChipRateHz);
        const double cfo_fine_hz = estimate_4th_power_slope_cfo_hz(chips, 128);
        dsp::frequency_shift_inplace(chips, -2.0 * std::numbers::pi * cfo_fine_hz / kChipRateHz);
        const double cfo_hz = cfo_coarse_hz + cfo_fine_hz;
        const double barker_coh = compute_barker11_preamble_coherence(chips);

        double s4r = 0.0, s4i = 0.0;
        for (std::size_t k = 0; k < usable_chips; ++k) {
            const ComplexF c2 = chips[k] * chips[k];
            const ComplexF c4 = c2 * c2;
            s4r += c4.real();
            s4i += c4.imag();
        }
        const double theta0 = 0.25 * std::atan2(s4i, s4r);
        const ComplexF rot0(static_cast<float>(std::cos(-theta0)),
                            static_cast<float>(std::sin(-theta0)));

        double evm_sq_sum = 0.0;
        double evm_pk = 0.0;
        double ph_sq_sum = 0.0;
        double ph_pk = 0.0;
        std::vector<ComplexF> const_pts;
        const_pts.reserve(std::min<std::size_t>(usable_chips, 512));

        for (std::size_t k = 0; k < usable_chips; ++k) {
            const ComplexF z = chips[k] * rot0;
            if (const_pts.size() < 512) const_pts.push_back(z);

            ComplexF ideal;
            if (std::abs(z.real()) >= std::abs(z.imag())) {
                ideal = ComplexF(z.real() >= 0.0f ? 1.0f : -1.0f, 0.0f);
            } else {
                ideal = ComplexF(0.0f, z.imag() >= 0.0f ? 1.0f : -1.0f);
            }
            const double err = static_cast<double>(std::abs(z - ideal));
            evm_sq_sum += err * err;
            if (err > evm_pk) evm_pk = err;

            const ComplexF prod = z * std::conj(ideal);
            const double perr_deg =
                std::abs(std::atan2(static_cast<double>(prod.imag()),
                                    static_cast<double>(prod.real()))) *
                (180.0 / std::numbers::pi);
            ph_sq_sum += perr_deg * perr_deg;
            if (perr_deg > ph_pk) ph_pk = perr_deg;
        }

        const double evm_rms = std::sqrt(evm_sq_sum / static_cast<double>(usable_chips));
        if (barker_coh >= 0.65 && evm_rms < best_evm_rms) {
            best_evm_rms = evm_rms;
            best_evm_peak = evm_pk;
            best_cfo_hz = cfo_hz;
            best_phase_rms_deg = std::sqrt(ph_sq_sum / static_cast<double>(usable_chips));
            best_phase_peak_deg = ph_pk;
            best_barker_coh = barker_coh;
            best_const = std::move(const_pts);
        }
    }

    if (best_barker_coh < 0.65) {
        return make_error(ErrorCode::InvalidArgument,
                          "No valid IEEE 802.11b Barker-11 PLCP preamble detected");
    }

    const bool finite_ok = std::isfinite(best_evm_rms) && std::isfinite(best_evm_peak) &&
                           std::isfinite(best_phase_rms_deg) && (best_evm_rms < 1e8);
    const double evm_rms_db = finite_ok ? (20.0 * std::log10(std::max(1e-6, best_evm_rms))) : 0.0;
    const double evm_peak_db = finite_ok ? (20.0 * std::log10(std::max(1e-6, best_evm_peak))) : 0.0;
    const double evm_rms_pct = best_evm_rms * 100.0;

    MeasurementResult res;
    res.standard = "WIFI_11B";
    res.pass = finite_ok && (best_evm_peak * 100.0 <= 35.0) && mask_eval.pass;
    res.calibration_version = burst.meta.calibration_version;
    res.spectrum = std::move(trace);
    res.constellation = std::move(best_const);
    res.metrics = {
        MetricEntry{"POWER_RMS", rms_dbm, "dBm"},
        MetricEntry{"POWER_PEAK", peak_dbm, "dBm"},
        MetricEntry{"EVM_RMS_DB", evm_rms_db, "dB"},
        MetricEntry{"EVM_RMS_PCT", evm_rms_pct, "%"},
        MetricEntry{"EVM_PEAK_DB", evm_peak_db, "dB"},
        MetricEntry{"FREQ_ERROR", best_cfo_hz, "Hz"},
        MetricEntry{"PHASE_ERROR_RMS", best_phase_rms_deg, "deg"},
        MetricEntry{"PHASE_ERROR_PEAK", best_phase_peak_deg, "deg"},
        MetricEntry{"MASK_PASS", mask_eval.pass ? 1.0 : 0.0, ""},
        MetricEntry{"MASK_MARGIN", mask_eval.worst_margin_db, "dB"},
    };
    return res;
}

} // namespace astrolabe::standards::wifi
