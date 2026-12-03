#include "wifi_ofdm_rx_internal.hpp"

#include <astrolabe/core/string_utils.hpp>
#include <astrolabe/dsp/simd_ops.hpp>
#include <astrolabe/dsp/spectrum_stitcher.hpp>

#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <numbers>
#include <vector>

namespace astrolabe::standards::wifi {


using namespace rx_detail;

Result<MeasurementResult> demodulate_ofdm_burst(const CalibratedIqBurst& burst,
                                                const ParameterMap& params,
                                                dsp::IFftBackend& fft) {
    using namespace detail;

    const std::size_t n_rx = burst.meta.num_channels;
    const double fs = burst.meta.sample_rate_hz;
    if (n_rx == 0 || n_rx > 4 || !std::isfinite(fs) || fs < 20e6 || fs > 640e6) {
        return make_error(ErrorCode::InvalidArgument,
                          "OFDM demod requires 1..4 RX channels and finite sample rate in [20, 640] MSps");
    }

    const auto n_fft = static_cast<std::size_t>(std::round(fs / kSubcarrierSpacingHz));
    if (n_fft < 64 || !std::has_single_bit(n_fft) ||
        std::abs(fs - static_cast<double>(n_fft) * kSubcarrierSpacingHz) > 1e3) {
        return make_error(ErrorCode::InvalidArgument,
                          "OFDM sample rate must yield an exact power-of-2 FFT size >= 64 (20/40/80/160/320 MSps)");
    }
    const std::size_t n_cp_long = n_fft / 4;

    const double max_bw_hz = std::min(320e6, fs);
    int bw_hint_mhz = static_cast<int>(
        std::round(std::min(max_bw_hz,
                            (std::isfinite(burst.meta.bandwidth_hz) && burst.meta.bandwidth_hz > 0.0)
                                ? burst.meta.bandwidth_hz
                                : fs) /
                   1e6));
    if (auto it = params.find("bw"); it != params.end()) {
        if (auto b = parse_int(it->second)) bw_hint_mhz = *b;
    }
    bw_hint_mhz = std::min(bw_hint_mhz, static_cast<int>(std::round(max_bw_hz / 1e6)));
    WifiBandwidth bw_hint = WifiBandwidth::Bw20;
    if (bw_hint_mhz >= 280 && fs >= 320e6 - 1.0) bw_hint = WifiBandwidth::Bw320;
    else if (bw_hint_mhz >= 140 && fs >= 160e6 - 1.0) bw_hint = WifiBandwidth::Bw160;
    else if (bw_hint_mhz >= 70 && fs >= 80e6 - 1.0) bw_hint = WifiBandwidth::Bw80;
    else if (bw_hint_mhz >= 35 && fs >= 40e6 - 1.0) bw_hint = WifiBandwidth::Bw40;
    const int n_sb_hint = static_cast<int>(bw_hint) / 20;

    auto sync_res = synchronize_and_estimate_legacy_channel(burst, n_fft, n_sb_hint, fft);
    if (!sync_res) return std::unexpected(sync_res.error());
    auto sync = std::move(*sync_res);

    auto fmt_res = detect_and_decode_sig_headers(sync, params, bw_hint, n_fft, fft);
    if (!fmt_res) return std::unexpected(fmt_res.error());
    const DetectedPpduFormat fmt = *fmt_res;

    if (fmt.std != WifiStandard::Dot11ag && fmt.xltf_start == 0) {
        return make_error(ErrorCode::InvalidArgument,
                          "Failed to decode HT/VHT/HE/EHT SIG preamble for " +
                              wifi_standard_to_string(fmt.std));
    }
    if (fmt.n_sts > n_rx) {
        return make_error(ErrorCode::InvalidArgument,
                          "Received MIMO packet has more spatial streams (" +
                              std::to_string(fmt.n_sts) + ") than RX antennas (" +
                              std::to_string(n_rx) + ")");
    }

    auto layout_res = get_ofdm_layout(fmt.std, fmt.bw, fmt.ru_tones, fmt.ru_idx);
    if (!layout_res) return std::unexpected(layout_res.error());
    const OfdmLayout layout = *layout_res;
    if (layout.nominal_fs_hz > fs + 1.0) {
        return make_error(ErrorCode::InvalidArgument,
                          "Detected Wi-Fi bandwidth exceeds capture sample rate");
    }
    const bool is_he_eht = (fmt.std == WifiStandard::Dot11ax || fmt.std == WifiStandard::Dot11be);

    auto mcs_res = lookup_ofdm_mcs(fmt.std, fmt.mcs);
    if (!mcs_res) return std::unexpected(mcs_res.error());
    const McsSpec mcs_spec = *mcs_res;

    const double active_norm = static_cast<double>(layout.active_indices.size());
    const std::size_t n_ltf = (fmt.n_sts == 1) ? 1 : (fmt.n_sts == 2 ? 2 : 4);
    const std::size_t n_fft_data = is_he_eht ? (n_fft * 4) : n_fft;
    const std::size_t n_cp_data =
        is_he_eht ? (fmt.gi_code == 0 ? (n_fft_data / 16)
                                      : (fmt.gi_code == 2 ? (n_fft_data / 4) : (n_fft_data / 8)))
                  : (fmt.short_gi ? (n_fft_data / 8) : n_cp_long);
    const std::size_t n_cp_ltf = is_he_eht ? n_cp_data : n_cp_long;
    const std::size_t ltf_step =
        is_he_eht ? (fmt.ltf_mult == 1 ? 4 : (fmt.ltf_mult == 2 ? 2 : 1)) : 1;
    const std::size_t sym_len_ltf = (n_fft_data / ltf_step) + n_cp_ltf;
    const std::size_t data_start =
        is_he_eht ? (fmt.xltf_start + n_ltf * sym_len_ltf) : fmt.data_start;
    const std::size_t sym_len_data = n_fft_data + n_cp_data;

    auto ch_est = estimate_mimo_channel_and_weights(
        fmt.std, fmt.bw, layout, n_rx, fmt.n_sts, n_ltf, fmt.ltf_mult, fmt.xltf_start, n_fft_data,
        n_cp_ltf, sync.rx_corr, sync.h_leg, fft);
    if (!ch_est) return std::unexpected(ch_est.error());
    const auto& eq_w = ch_est->eq_w;
    const double flatness_db = ch_est->flatness_db;

    if (data_start + sym_len_data > sync.pkt_len) {
        return make_error(ErrorCode::InvalidArgument, "No complete OFDM data symbols in burst");
    }
    std::size_t num_data_syms = (sync.pkt_len - data_start) / sym_len_data;
    if (fmt.expected_data_syms > 0 && fmt.expected_data_syms < num_data_syms) {
        num_data_syms = fmt.expected_data_syms;
    }
    num_data_syms = std::min<std::size_t>(num_data_syms, 2048);

    const std::size_t pilot_sym_offset =
        (fmt.std == WifiStandard::Dot11ag) ? 1
        : (fmt.std == WifiStandard::Dot11n ? 3 : (4 + (is_he_eht ? fmt.extra_sig_syms : 0)));

    std::vector<std::vector<ComplexF>> y_sym(n_rx, std::vector<ComplexF>(n_fft_data));
    auto eq_subcarrier = [&](int k) noexcept -> std::array<ComplexF, 4> {
        const std::size_t b = sc_to_fft_bin(k, n_fft_data);
        std::array<ComplexF, 4> out{};
        for (std::size_t s = 0; s < fmt.n_sts; ++s) {
            ComplexF acc{0.0f, 0.0f};
            for (std::size_t r = 0; r < n_rx; ++r) acc += eq_w[b][s][r] * y_sym[r][b];
            out[s] = acc;
        }
        return out;
    };

    std::array<double, 4> stream_err_sq{};
    std::array<double, 4> stream_ref_sq{};
    double total_err_sq = 0.0, total_ref_sq = 0.0, peak_evm = 0.0;
    double phase_err_sq_sum = 0.0, phase_err_peak_deg = 0.0;
    std::size_t total_const_pts = 0;
    double dc_power_acc = 0.0, active_power_acc = 0.0;
    std::vector<double> sco_slopes;
    sco_slopes.reserve(num_data_syms);
    std::vector<ComplexF> constellation_trace;
    constellation_trace.reserve(1024);

    const float fft_inv_scale =
        static_cast<float>(std::sqrt(std::max(1.0, active_norm)) / static_cast<double>(n_fft_data));
    const std::size_t n_pilots = layout.pilot_indices.size();
    std::vector<double> p_k(n_pilots), p_ang(n_pilots);
    std::vector<std::array<ComplexF, 4>> eq_pilots(n_pilots);

    const std::size_t n_sd = layout.data_indices.size();
    const std::size_t stream_sym_bits = n_sd * mcs_spec.bits_per_sc;
    const std::size_t bits_per_sym_all_streams = stream_sym_bits * fmt.n_sts;
    std::vector<std::uint8_t> rx_coded_bits(num_data_syms * bits_per_sym_all_streams, 0);
    std::array<std::vector<std::uint8_t>, 4> sym_stream_bits;
    for (std::size_t s = 0; s < fmt.n_sts; ++s) sym_stream_bits[s].resize(stream_sym_bits, 0);

    for (std::size_t l = 0; l < num_data_syms; ++l) {
        const std::size_t sym_fft_start = data_start + l * sym_len_data + n_cp_data;
        for (std::size_t r = 0; r < n_rx; ++r) {
            if (sym_fft_start + n_fft_data > sync.rx_corr[r].size()) {
                return make_error(ErrorCode::InvalidArgument, "OFDM symbol exceeds burst length");
            }
            if (auto fr = fft.forward(
                    std::span<const ComplexF>(sync.rx_corr[r].data() + sym_fft_start, n_fft_data),
                    y_sym[r]);
                !fr) {
                return std::unexpected(fr.error());
            }
            for (auto& v : y_sym[r]) v *= fft_inv_scale;
            dc_power_acc += std::norm(y_sym[r][0]);
            for (int k : layout.data_indices) {
                active_power_acc += std::norm(y_sym[r][sc_to_fft_bin(k, n_fft_data)]);
            }
        }

        for (std::size_t p = 0; p < n_pilots; ++p) {
            eq_pilots[p] = eq_subcarrier(layout.pilot_indices[p]);
            p_k[p] = static_cast<double>(layout.pilot_indices[p]);
        }

        std::array<double, 4> cpe{}, sco{};
        for (std::size_t s = 0; s < fmt.n_sts; ++s) {
            std::complex<double> cpe_acc{0.0, 0.0};
            for (std::size_t p = 0; p < n_pilots; ++p) {
                const auto eq_p = eq_pilots[p][s];
                const float ref_p =
                    ieee_data_pilot_sign(fmt.std, n_pilots, l, p, pilot_sym_offset);
                const std::complex<double> prod(eq_p.real() * ref_p, eq_p.imag() * ref_p);
                cpe_acc += prod;
                p_ang[p] = std::atan2(prod.imag(), prod.real());
            }
            cpe[s] = std::atan2(cpe_acc.imag(), cpe_acc.real());
            double num = 0.0, den = 0.0;
            for (std::size_t p = 0; p < p_k.size(); ++p) {
                const double res_ang = wrap_pi(p_ang[p] - cpe[s]);
                num += p_k[p] * res_ang;
                den += p_k[p] * p_k[p];
            }
            sco[s] = (den > 1e-12) ? (num / den) : 0.0;
        }
        sco_slopes.push_back(sco[0]);

        for (std::size_t d = 0; d < n_sd; ++d) {
            const int k = layout.data_indices[d];
            const auto eq_d = eq_subcarrier(k);
            const std::size_t bpos = d * mcs_spec.bits_per_sc;
            for (std::size_t s = 0; s < fmt.n_sts; ++s) {
                const double ph_corr = -(cpe[s] + sco[s] * static_cast<double>(k));
                const ComplexF z = eq_d[s] * ComplexF(static_cast<float>(std::cos(ph_corr)),
                                                      static_cast<float>(std::sin(ph_corr)));
                if (constellation_trace.size() < 1024 && s == 0) {
                    constellation_trace.push_back(z);
                }
                const std::uint32_t grp = demap_qam_bits(mcs_spec.mod, z);
                for (std::size_t b = 0; b < mcs_spec.bits_per_sc; ++b) {
                    sym_stream_bits[s][bpos + b] = static_cast<std::uint8_t>((grp >> b) & 1u);
                }
                const ComplexF ideal = slice_qam_symbol(mcs_spec.mod, z);
                const double err2 = static_cast<double>(std::norm(z - ideal));
                const double ref2 = static_cast<double>(std::norm(ideal));

                stream_err_sq[s] += err2;
                stream_ref_sq[s] += ref2;
                total_err_sq += err2;
                total_ref_sq += ref2;
                peak_evm = std::max(peak_evm, std::sqrt(err2 / std::max(1e-12, ref2)));

                const ComplexF prod = z * std::conj(ideal);
                const double perr_deg =
                    std::abs(std::atan2(static_cast<double>(prod.imag()),
                                        static_cast<double>(prod.real()))) *
                    (180.0 / std::numbers::pi);
                phase_err_sq_sum += perr_deg * perr_deg;
                phase_err_peak_deg = std::max(phase_err_peak_deg, perr_deg);
                ++total_const_pts;
            }
        }
        std::array<std::vector<std::uint8_t>, 4> deintl_streams;
        for (std::size_t s = 0; s < fmt.n_sts; ++s) {
            if (!fmt.ldpc) {
                deintl_streams[s] =
                    bcc_deinterleave_symbol(sym_stream_bits[s], n_sd, mcs_spec.bits_per_sc, s);
            } else if (is_he_eht) {
                deintl_streams[s] =
                    ldpc_tone_map_symbol(sym_stream_bits[s], n_sd, mcs_spec.bits_per_sc, true);
            } else {
                deintl_streams[s] = sym_stream_bits[s];
            }
        }
        stream_deparse_symbol(
            deintl_streams, fmt.n_sts, n_sd, mcs_spec.bits_per_sc,
            std::span<std::uint8_t>(rx_coded_bits.data() + l * bits_per_sym_all_streams,
                                    bits_per_sym_all_streams));
    }

    const bool can_check_payload =
        (fmt.std == WifiStandard::Dot11ac || fmt.std == WifiStandard::Dot11ax ||
         fmt.std == WifiStandard::Dot11be || fmt.psdu_bytes >= 5);
    bool payload_crc_ok = false;
    if (can_check_payload) {
        payload_crc_ok = verify_ofdm_payload_fcs(
            rx_coded_bits, mcs_spec.rate, fmt.ldpc, fmt.psdu_bytes, n_sd, mcs_spec.bits_per_sc,
            fmt.n_sts, num_data_syms, fmt.ldpc_extra_sym, fmt.pre_fec_factor,
            is_he_eht && !fmt.is_he_tb);
        if (!payload_crc_ok && fmt.is_he_tb && fmt.ldpc && num_data_syms > 1) {
            payload_crc_ok = verify_ofdm_payload_fcs(
                rx_coded_bits, mcs_spec.rate, fmt.ldpc, fmt.psdu_bytes, n_sd, mcs_spec.bits_per_sc,
                fmt.n_sts, num_data_syms, /*ldpc_extra_sym=*/true, fmt.pre_fec_factor, false);
        }
    }

    double clk_err_ppm = 0.0;
    if (sco_slopes.size() >= 4) {
        const double m_bar = 0.5 * static_cast<double>(sco_slopes.size() - 1);
        double num = 0.0, den = 0.0;
        for (std::size_t l = 0; l < sco_slopes.size(); ++l) {
            const double dl = static_cast<double>(l) - m_bar;
            num += dl * sco_slopes[l];
            den += dl * dl;
        }
        const double dslope_per_sym = (den > 1e-12) ? (num / den) : 0.0;
        const double sym_dur_s = static_cast<double>(sym_len_data) / fs;
        clk_err_ppm =
            (dslope_per_sym / (2.0 * std::numbers::pi * layout.subcarrier_spacing_hz * sym_dur_s)) * 1e6;
    }

    const double evm_rms = std::sqrt(total_err_sq / std::max(1e-18, total_ref_sq));
    const double phase_rms_deg =
        std::sqrt(phase_err_sq_sum / std::max<std::size_t>(1, total_const_pts));
    const bool metrics_finite = std::isfinite(evm_rms) && std::isfinite(peak_evm) &&
                                std::isfinite(phase_rms_deg) && std::isfinite(sync.total_cfo_hz) &&
                                std::isfinite(flatness_db);
    const double evm_rms_db = metrics_finite ? (20.0 * std::log10(std::max(1e-8, evm_rms))) : 0.0;
    const double evm_rms_pct = evm_rms * 100.0;
    const double evm_peak_db = metrics_finite ? (20.0 * std::log10(std::max(1e-8, peak_evm))) : 0.0;
    const double avg_tone_pwr =
        active_power_acc / std::max<std::size_t>(1, n_rx * num_data_syms * n_sd);
    const double lo_leakage_db =
        10.0 * std::log10(std::max(1e-12, (dc_power_acc / std::max<std::size_t>(1, n_rx * num_data_syms)) /
                                              std::max(1e-12, avg_tone_pwr)));

    const auto psd_clamped =
        static_cast<std::size_t>(std::clamp(1.5 * fs / 100e3, 512.0, 8192.0));
    const std::size_t psd_fft = std::bit_ceil(psd_clamped);
    auto psd_res = dsp::SegmentedSpectrumStitcher::compute_segment_psd_dbm(
        burst.channel_view(0).subspan(sync.pkt_s, sync.pkt_len), burst.meta.center_freq_hz, fs,
        psd_fft, fft);
    SpectrumTrace trace;
    SpectralMaskEval mask_eval;
    if (psd_res) {
        trace.start_freq_hz = burst.meta.center_freq_hz - 0.5 * fs;
        trace.bin_spacing_hz = psd_res->bin_spacing_hz;
        trace.rbw_hz = 1.5 * psd_res->bin_spacing_hz;
        trace.power_dbm = psd_res->power_dbm;
        mask_eval = evaluate_wifi_spectral_mask(trace, burst.meta.center_freq_hz, fmt.std, fmt.bw);
        trace.mask_segments = build_wifi_spectral_mask_overlay(
            burst.meta.center_freq_hz, mask_eval.reference_peak_dbm, fmt.std, fmt.bw);
    }

    double evm_limit_db = -5.0;
    switch (mcs_spec.mod) {
    case WifiModulation::Bpsk: evm_limit_db = -5.0; break;
    case WifiModulation::Qpsk: evm_limit_db = -10.0; break;
    case WifiModulation::Qam16: evm_limit_db = -16.0; break;
    case WifiModulation::Qam64: evm_limit_db = -25.0; break;
    case WifiModulation::Qam256: evm_limit_db = -32.0; break;
    case WifiModulation::Qam1024: evm_limit_db = -35.0; break;
    case WifiModulation::Qam4096: evm_limit_db = -38.0; break;
    }

    MeasurementResult res;
    res.standard = "WIFI_" + wifi_standard_to_string(fmt.std);
    res.pass = metrics_finite && fmt.sig_crc_ok && (!can_check_payload || payload_crc_ok) &&
               (evm_rms_db <= evm_limit_db) && mask_eval.pass;
    res.calibration_version = burst.meta.calibration_version;
    res.spectrum = std::move(trace);
    res.constellation = std::move(constellation_trace);
    res.metrics = {
        MetricEntry{"POWER_RMS", sync.avg_rx_rms_dbm, "dBm"},
        MetricEntry{"POWER_PEAK", sync.peak_rx_dbm, "dBm"},
        MetricEntry{"EVM_RMS_DB", evm_rms_db, "dB"},
        MetricEntry{"EVM_RMS_PCT", evm_rms_pct, "%"},
        MetricEntry{"EVM_PEAK_DB", evm_peak_db, "dB"},
        MetricEntry{"FREQ_ERROR", sync.total_cfo_hz, "Hz"},
        MetricEntry{"CLK_ERROR_PPM", clk_err_ppm, "ppm"},
        MetricEntry{"PHASE_ERROR_RMS", phase_rms_deg, "deg"},
        MetricEntry{"PHASE_ERROR_PEAK", phase_err_peak_deg, "deg"},
        MetricEntry{"MASK_PASS", mask_eval.pass ? 1.0 : 0.0, ""},
        MetricEntry{"MASK_MARGIN", mask_eval.worst_margin_db, "dB"},
        MetricEntry{"SPECTRAL_FLATNESS", flatness_db, "dB"},
        MetricEntry{"LO_LEAKAGE", lo_leakage_db, "dB"},
        MetricEntry{"DETECTED_BW_MHZ", static_cast<double>(static_cast<int>(fmt.bw)), "MHz"},
        MetricEntry{"DETECTED_MCS", static_cast<double>(fmt.mcs), ""},
        MetricEntry{"DETECTED_NSS", static_cast<double>(fmt.n_sts), ""},
        MetricEntry{"SIG_CRC_PASS", fmt.sig_crc_ok ? 1.0 : 0.0, ""},
        MetricEntry{"PAYLOAD_CRC_PASS", payload_crc_ok ? 1.0 : 0.0, ""},
    };
    for (std::size_t s = 0; s < fmt.n_sts; ++s) {
        const double s_evm = 20.0 * std::log10(
            std::max(1e-6, std::sqrt(stream_err_sq[s] / std::max(1e-18, stream_ref_sq[s]))));
        res.metrics.push_back(MetricEntry{"EVM_STREAM" + std::to_string(s) + "_DB", s_evm, "dB"});
    }
    return res;
}

} // namespace astrolabe::standards::wifi
