#include "wifi_ofdm_rx_internal.hpp"
#include "wifi_qam.hpp"

#include <astrolabe/dsp/simd_ops.hpp>
#include <astrolabe/dsp/spectrum_stitcher.hpp>

#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <numbers>
#include <string>
#include <vector>

namespace astrolabe::standards::wifi {

namespace {

using namespace detail;
using namespace rx_detail;

struct RxDemodAccum {
    std::array<double, 4> stream_err_sq{};
    std::array<std::size_t, 4> stream_pts{};
    std::array<double, 4> prev_sco_rad{};
    double total_err_sq{0.0};
    double peak_evm{0.0};
    double phase_err_sq_sum{0.0};
    double phase_err_peak_deg{0.0};
    std::size_t total_const_pts{0};
    double dc_power_acc{0.0};
    double active_power_acc{0.0};
    std::vector<double> sco_slopes_rad;
    std::vector<ComplexF> constellation_trace;
};

[[nodiscard]] Result<void> fft_and_measure_symbol_power(
    const SyncAndLsigState& sync,
    const OfdmLayout& layout,
    std::size_t sym_fft_start,
    std::size_t n_fft_data,
    float fft_inv_scale,
    dsp::IFftBackend& fft,
    std::vector<std::vector<ComplexF>>& y_sym,
    RxDemodAccum& acc) {
    for (std::size_t r = 0; r < sync.rx_corr.size(); ++r) {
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
        acc.dc_power_acc += std::norm(y_sym[r][0]);
        for (int k : layout.data_indices) {
            acc.active_power_acc += std::norm(y_sym[r][sc_to_fft_bin(k, n_fft_data)]);
        }
    }
    return {};
}

void demap_and_accumulate_symbol_data(
    const DetectedPpduFormat& fmt,
    const OfdmLayout& layout,
    const McsSpec& mcs_spec,
    std::size_t n_fft_data,
    std::size_t n_rx,
    const std::vector<std::array<std::array<ComplexF, 4>, 4>>& eq_w,
    const std::vector<std::vector<ComplexF>>& y_sym,
    const std::array<double, 4>& cpe_rad,
    const std::array<double, 4>& sco_rad,
    std::array<std::vector<std::uint8_t>, 4>& sym_stream_bits,
    RxDemodAccum& acc) {
    const std::size_t n_sd = layout.data_indices.size();
    for (std::size_t d = 0; d < n_sd; ++d) {
        const int k = layout.data_indices[d];
        const auto eq_d = equalize_subcarrier(k, n_fft_data, n_rx, fmt.n_sts, eq_w, y_sym);
        const std::size_t bpos = d * mcs_spec.bits_per_sc;
        for (std::size_t s = 0; s < fmt.n_sts; ++s) {
            const double ph_corr_rad = -(cpe_rad[s] + sco_rad[s] * static_cast<double>(k));
            const ComplexF z = eq_d[s] * ComplexF(static_cast<float>(std::cos(ph_corr_rad)),
                                                  static_cast<float>(std::sin(ph_corr_rad)));
            if (acc.constellation_trace.size() < 1024 && s == 0) {
                acc.constellation_trace.push_back(z);
            }
            const std::uint32_t grp = demap_qam_bits(mcs_spec.mod, z);
            for (std::size_t b = 0; b < mcs_spec.bits_per_sc; ++b) {
                sym_stream_bits[s][bpos + b] = static_cast<std::uint8_t>((grp >> b) & 1u);
            }

            // IEEE Std 802.11 Eq. (17-29) / (27-122): normalize RMS & Peak EVM to P_0 = 1.0!
            const ComplexF ideal = slice_qam_symbol(mcs_spec.mod, z);
            const double err2 = static_cast<double>(std::norm(z - ideal));
            acc.stream_err_sq[s] += err2;
            acc.stream_pts[s] += 1;
            acc.total_err_sq += err2;
            acc.peak_evm = std::max(acc.peak_evm, std::sqrt(err2));

            const ComplexF prod = z * std::conj(ideal);
            const double perr_deg =
                std::abs(std::atan2(static_cast<double>(prod.imag()),
                                    static_cast<double>(prod.real()))) *
                (180.0 / std::numbers::pi);
            acc.phase_err_sq_sum += perr_deg * perr_deg;
            acc.phase_err_peak_deg = std::max(acc.phase_err_peak_deg, perr_deg);
            ++acc.total_const_pts;
        }
    }
}

void deinterleave_and_deparse_symbol(
    const DetectedPpduFormat& fmt,
    bool is_he_eht,
    std::size_t n_sd,
    std::size_t n_bpsc,
    const std::array<std::vector<std::uint8_t>, 4>& sym_stream_bits,
    std::array<std::vector<std::uint8_t>, 4>& deintl_streams,
    std::span<std::uint8_t> out_sym) {
    if (!fmt.ldpc) {
        for (std::size_t s = 0; s < fmt.n_sts; ++s) {
            bcc_deinterleave_symbol_into(sym_stream_bits[s], n_sd, n_bpsc, s, deintl_streams[s]);
        }
        stream_deparse_symbol(deintl_streams, fmt.n_sts, n_sd, n_bpsc, out_sym);
        return;
    }
    if (is_he_eht) {
        for (std::size_t s = 0; s < fmt.n_sts; ++s) {
            ldpc_tone_map_symbol_into(sym_stream_bits[s], n_sd, n_bpsc, true, deintl_streams[s]);
        }
        stream_deparse_symbol(deintl_streams, fmt.n_sts, n_sd, n_bpsc, out_sym);
        return;
    }
    stream_deparse_symbol(sym_stream_bits, fmt.n_sts, n_sd, n_bpsc, out_sym);
}

[[nodiscard]] Result<void> demodulate_all_data_symbols(
    const SyncAndLsigState& sync,
    const DetectedPpduFormat& fmt,
    const OfdmLayout& layout,
    const McsSpec& mcs_spec,
    const RxSymbolGeometry& geom,
    const std::vector<std::array<std::array<ComplexF, 4>, 4>>& eq_w,
    dsp::IFftBackend& fft,
    std::vector<std::uint8_t>& rx_coded_bits,
    RxDemodAccum& acc) {
    const std::size_t n_rx = sync.rx_corr.size();
    const std::size_t n_sd = layout.data_indices.size();
    const std::size_t n_pilots = layout.pilot_indices.size();
    const std::size_t stream_sym_bits = n_sd * mcs_spec.bits_per_sc;
    const std::size_t bits_per_sym = stream_sym_bits * fmt.n_sts;
    const std::size_t pilot_extra = (geom.is_he_eht && !fmt.is_he_tb) ? fmt.extra_sig_syms : 0;
    const std::size_t pilot_sym_offset =
        (fmt.std == WifiStandard::Dot11ag) ? 1
                                           : (fmt.std == WifiStandard::Dot11n ? 3 : (4 + pilot_extra));
    const float fft_inv_scale = static_cast<float>(
        std::sqrt(std::max(1.0, static_cast<double>(layout.active_indices.size()))) /
        static_cast<double>(geom.n_fft_data));

    std::vector<std::vector<ComplexF>> y_sym(n_rx, std::vector<ComplexF>(geom.n_fft_data));
    std::vector<std::array<ComplexF, 4>> eq_pilots(n_pilots);
    std::vector<double> p_ang(n_pilots, 0.0);
    std::vector<double> res_ang(n_pilots, 0.0);

    rx_coded_bits.assign(geom.num_data_syms * bits_per_sym, 0);
    std::array<std::vector<std::uint8_t>, 4> sym_stream_bits;
    std::array<std::vector<std::uint8_t>, 4> deintl_streams;
    for (std::size_t s = 0; s < fmt.n_sts; ++s) {
        sym_stream_bits[s].resize(stream_sym_bits, 0);
        deintl_streams[s].resize(stream_sym_bits, 0);
    }
    acc.sco_slopes_rad.reserve(geom.num_data_syms);
    acc.constellation_trace.reserve(1024);

    for (std::size_t l = 0; l < geom.num_data_syms; ++l) {
        const std::size_t sym_fft_start = geom.data_start + l * geom.sym_len_data + geom.n_cp_data;
        if (auto fr = fft_and_measure_symbol_power(sync, layout, sym_fft_start, geom.n_fft_data,
                                                   fft_inv_scale, fft, y_sym, acc);
            !fr) {
            return fr;
        }
        for (std::size_t p = 0; p < n_pilots; ++p) {
            eq_pilots[p] = equalize_subcarrier(layout.pilot_indices[p], geom.n_fft_data, n_rx,
                                               fmt.n_sts, eq_w, y_sym);
        }
        std::array<double, 4> cpe_rad{};
        std::array<double, 4> sco_rad{};
        estimate_unwrapped_pilot_cpe_and_sco(fmt, layout, l, pilot_sym_offset, eq_pilots, p_ang,
                                             res_ang, acc.prev_sco_rad, cpe_rad, sco_rad);
        acc.sco_slopes_rad.push_back(sco_rad[0]);

        demap_and_accumulate_symbol_data(fmt, layout, mcs_spec, geom.n_fft_data, n_rx, eq_w, y_sym,
                                         cpe_rad, sco_rad, sym_stream_bits, acc);
        deinterleave_and_deparse_symbol(
            fmt, geom.is_he_eht, n_sd, mcs_spec.bits_per_sc, sym_stream_bits, deintl_streams,
            std::span<std::uint8_t>(rx_coded_bits.data() + l * bits_per_sym, bits_per_sym));
    }
    return {};
}

[[nodiscard]] double ieee_evm_limit_db(const McsSpec& spec) noexcept {
    // IEEE Std 802.11-2020 Tables 17-17, 19-25, 21-26; 802.11ax-2021 Table 27-49; P802.11be Table 36-70
    switch (spec.mod) {
    case WifiModulation::Bpsk: return (spec.rate == WifiCodeRate::R3_4) ? -8.0 : -5.0;
    case WifiModulation::Qpsk: return (spec.rate == WifiCodeRate::R3_4) ? -13.0 : -10.0;
    case WifiModulation::Qam16: return (spec.rate == WifiCodeRate::R3_4) ? -19.0 : -16.0;
    case WifiModulation::Qam64:
        if (spec.rate == WifiCodeRate::R2_3) return -22.0;
        if (spec.rate == WifiCodeRate::R3_4) return -25.0;
        return -27.0;
    case WifiModulation::Qam256: return (spec.rate == WifiCodeRate::R3_4) ? -30.0 : -32.0;
    case WifiModulation::Qam1024: return -35.0;
    case WifiModulation::Qam4096: return -38.0;
    }
    return -5.0;
}

void build_ofdm_spectrum_and_mask(const CalibratedIqBurst& burst,
                                  const SyncAndLsigState& sync,
                                  const DetectedPpduFormat& fmt,
                                  dsp::IFftBackend& fft,
                                  SpectrumTrace& out_trace,
                                  SpectralMaskEval& out_mask) {
    const double fs_hz = burst.meta.sample_rate_hz;
    const auto psd_clamped =
        static_cast<std::size_t>(std::clamp(1.5 * fs_hz / 100.0e3, 512.0, 8192.0));
    const std::size_t psd_fft = std::bit_ceil(psd_clamped);
    auto psd_res = dsp::SegmentedSpectrumStitcher::compute_segment_psd_dbm(
        burst.channel_view(0).subspan(sync.pkt_s, sync.pkt_len), burst.meta.center_freq_hz, fs_hz,
        psd_fft, fft);
    if (!psd_res) return;

    out_trace.start_freq_hz = burst.meta.center_freq_hz - 0.5 * fs_hz;
    out_trace.bin_spacing_hz = psd_res->bin_spacing_hz;
    out_trace.rbw_hz = 1.5 * psd_res->bin_spacing_hz;
    out_trace.power_dbm = std::move(psd_res->power_dbm);
    out_mask = evaluate_wifi_spectral_mask(out_trace, burst.meta.center_freq_hz, fmt.std, fmt.bw);
    out_trace.mask_segments = build_wifi_spectral_mask_overlay(
        burst.meta.center_freq_hz, out_mask.reference_peak_dbm, fmt.std, fmt.bw);
}

[[nodiscard]] MeasurementResult build_ofdm_measurement_result(
    const CalibratedIqBurst& burst,
    const SyncAndLsigState& sync,
    const DetectedPpduFormat& fmt,
    const OfdmLayout& layout,
    const McsSpec& mcs_spec,
    const RxSymbolGeometry& geom,
    const RxDemodAccum& acc,
    double flatness_db,
    bool can_check_payload,
    bool payload_crc_ok,
    dsp::IFftBackend& fft) {
    const double fs_hz = burst.meta.sample_rate_hz;
    const std::size_t n_rx = burst.meta.num_channels;
    const std::size_t n_sd = layout.data_indices.size();

    const double total_ref_sq = static_cast<double>(acc.total_const_pts);
    const double evm_rms = std::sqrt(acc.total_err_sq / std::max(1.0, total_ref_sq));
    const double phase_rms_deg =
        std::sqrt(acc.phase_err_sq_sum / std::max<std::size_t>(1, acc.total_const_pts));
    const bool metrics_finite = std::isfinite(evm_rms) && std::isfinite(acc.peak_evm) &&
                                std::isfinite(phase_rms_deg) && std::isfinite(sync.total_cfo_hz) &&
                                std::isfinite(flatness_db);
    const double evm_rms_db = metrics_finite ? (20.0 * std::log10(std::max(1.0e-8, evm_rms))) : 0.0;
    const double evm_rms_pct = metrics_finite ? (evm_rms * 100.0) : 0.0;
    const double evm_peak_db =
        metrics_finite ? (20.0 * std::log10(std::max(1.0e-8, acc.peak_evm))) : 0.0;
    const double clk_err_ppm = estimate_clock_error_ppm(
        acc.sco_slopes_rad, geom.sym_len_data, fs_hz, layout.subcarrier_spacing_hz);
    const double avg_tone_pwr =
        acc.active_power_acc / std::max<std::size_t>(1, n_rx * geom.num_data_syms * n_sd);
    const double lo_leakage_db = 10.0 * std::log10(std::max(
        1.0e-12, (acc.dc_power_acc / std::max<std::size_t>(1, n_rx * geom.num_data_syms)) /
                     std::max(1.0e-12, avg_tone_pwr)));

    SpectrumTrace trace;
    SpectralMaskEval mask_eval;
    build_ofdm_spectrum_and_mask(burst, sync, fmt, fft, trace, mask_eval);

    MeasurementResult res;
    res.standard = "WIFI_" + wifi_standard_to_string(fmt.std);
    res.pass = metrics_finite && fmt.sig_crc_ok && (!can_check_payload || payload_crc_ok) &&
               (evm_rms_db <= ieee_evm_limit_db(mcs_spec)) && mask_eval.pass;
    res.calibration_version = burst.meta.calibration_version;
    res.spectrum = std::move(trace);
    res.constellation = acc.constellation_trace;
    res.metrics = {
        MetricEntry{"POWER_RMS", sync.avg_rx_rms_dbm, "dBm"},
        MetricEntry{"POWER_PEAK", sync.peak_rx_dbm, "dBm"},
        MetricEntry{"EVM_RMS_DB", evm_rms_db, "dB"},
        MetricEntry{"EVM_RMS_PCT", evm_rms_pct, "%"},
        MetricEntry{"EVM_PEAK_DB", evm_peak_db, "dB"},
        MetricEntry{"FREQ_ERROR", sync.total_cfo_hz, "Hz"},
        MetricEntry{"CLK_ERROR_PPM", clk_err_ppm, "ppm"},
        MetricEntry{"PHASE_ERROR_RMS", metrics_finite ? phase_rms_deg : 0.0, "deg"},
        MetricEntry{"PHASE_ERROR_PEAK", metrics_finite ? acc.phase_err_peak_deg : 0.0, "deg"},
        MetricEntry{"MASK_PASS", mask_eval.pass ? 1.0 : 0.0, ""},
        MetricEntry{"MASK_MARGIN", mask_eval.worst_margin_db, "dB"},
        MetricEntry{"SPECTRAL_FLATNESS", metrics_finite ? flatness_db : 0.0, "dB"},
        MetricEntry{"LO_LEAKAGE", metrics_finite ? lo_leakage_db : 0.0, "dB"},
        MetricEntry{"DETECTED_BW_MHZ", static_cast<double>(static_cast<int>(fmt.bw)), "MHz"},
        MetricEntry{"DETECTED_MCS", static_cast<double>(fmt.mcs), ""},
        MetricEntry{"DETECTED_NSS", static_cast<double>(fmt.n_sts), ""},
        MetricEntry{"SIG_CRC_PASS", fmt.sig_crc_ok ? 1.0 : 0.0, ""},
        MetricEntry{"PAYLOAD_CRC_PASS", payload_crc_ok ? 1.0 : 0.0, ""},
    };
    for (std::size_t s = 0; s < fmt.n_sts; ++s) {
        const double raw_s_evm = std::sqrt(
            acc.stream_err_sq[s] / static_cast<double>(std::max<std::size_t>(1, acc.stream_pts[s])));
        const double s_evm_db =
            std::isfinite(raw_s_evm) ? (20.0 * std::log10(std::max(1.0e-6, raw_s_evm))) : 0.0;
        res.metrics.push_back(
            MetricEntry{"EVM_STREAM" + std::to_string(s) + "_DB", s_evm_db, "dB"});
    }
    return res;
}

} // namespace

Result<MeasurementResult> demodulate_ofdm_burst(const CalibratedIqBurst& burst,
                                                const ParameterMap& params,
                                                dsp::IFftBackend& fft) {
    if (auto pv = validate_rx_optional_params(params); !pv) return std::unexpected(pv.error());

    const std::size_t n_rx = burst.meta.num_channels;
    const double fs_hz = burst.meta.sample_rate_hz;
    if (n_rx == 0 || n_rx > 4 || !std::isfinite(fs_hz) || fs_hz < 20.0e6 || fs_hz > 640.0e6) {
        return make_error(
            ErrorCode::InvalidArgument,
            "OFDM demod requires 1..4 RX channels and finite sample rate in [20, 640] MSps");
    }
    const auto n_fft = static_cast<std::size_t>(std::round(fs_hz / kSubcarrierSpacingHz));
    if (n_fft < 64 || !std::has_single_bit(n_fft) ||
        std::abs(fs_hz - static_cast<double>(n_fft) * kSubcarrierSpacingHz) > 1.0e3) {
        return make_error(
            ErrorCode::InvalidArgument,
            "OFDM sample rate must yield an exact power-of-2 FFT size >= 64 (20/40/80/160/320 MSps)");
    }

    bool lock_bw = false;
    auto bw_hint_res = resolve_rx_bw_hint(burst, params, fs_hz, lock_bw);
    if (!bw_hint_res) return std::unexpected(bw_hint_res.error());
    auto sync_res = synchronize_and_estimate_legacy_channel(
        burst, n_fft, static_cast<int>(*bw_hint_res) / 20, fft, lock_bw);
    if (!sync_res) return std::unexpected(sync_res.error());
    auto sync = std::move(*sync_res);

    auto det_bw_res = parse_wifi_bandwidth(sync.detected_n_sb * 20);
    auto fmt_res = detect_and_decode_sig_headers(
        sync, params, det_bw_res ? *det_bw_res : *bw_hint_res, n_fft, fft);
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
    if (layout_res->nominal_fs_hz > fs_hz + 1.0) {
        return make_error(ErrorCode::InvalidArgument,
                          "Detected Wi-Fi bandwidth exceeds capture sample rate");
    }
    auto mcs_res = lookup_ofdm_mcs(fmt.std, fmt.mcs);
    if (!mcs_res) return std::unexpected(mcs_res.error());
    auto geom_res = compute_rx_symbol_geometry(fmt, n_fft, sync.pkt_len);
    if (!geom_res) return std::unexpected(geom_res.error());

    auto ch_est = estimate_mimo_channel_and_weights(
        fmt.std, fmt.bw, *layout_res, n_rx, fmt.n_sts, geom_res->n_ltf, fmt.ltf_mult,
        fmt.xltf_start, geom_res->n_fft_data, geom_res->n_cp_ltf, sync.rx_corr, sync.h_leg, fft);
    if (!ch_est) return std::unexpected(ch_est.error());

    std::vector<std::uint8_t> rx_coded_bits;
    RxDemodAccum acc;
    if (auto dr = demodulate_all_data_symbols(sync, fmt, *layout_res, *mcs_res, *geom_res,
                                              ch_est->eq_w, fft, rx_coded_bits, acc);
        !dr) {
        return std::unexpected(dr.error());
    }

    const bool can_check_payload =
        (fmt.std == WifiStandard::Dot11ac || fmt.std == WifiStandard::Dot11ax ||
         fmt.std == WifiStandard::Dot11be || fmt.psdu_bytes >= 5);
    bool payload_crc_ok = false;
    const std::size_t n_sd = layout_res->data_indices.size();
    if (can_check_payload) {
        payload_crc_ok = verify_ofdm_payload_fcs(
            rx_coded_bits, mcs_res->rate, fmt.ldpc, fmt.psdu_bytes, n_sd, mcs_res->bits_per_sc,
            fmt.n_sts, geom_res->num_data_syms, fmt.ldpc_extra_sym, fmt.pre_fec_factor,
            geom_res->is_he_eht && !fmt.is_he_tb);
        if (!payload_crc_ok && fmt.is_he_tb && fmt.ldpc && geom_res->num_data_syms > 1) {
            payload_crc_ok = verify_ofdm_payload_fcs(
                rx_coded_bits, mcs_res->rate, fmt.ldpc, fmt.psdu_bytes, n_sd, mcs_res->bits_per_sc,
                fmt.n_sts, geom_res->num_data_syms, /*ldpc_extra_sym=*/true, fmt.pre_fec_factor,
                false);
        }
    }
    return build_ofdm_measurement_result(burst, sync, fmt, *layout_res, *mcs_res, *geom_res, acc,
                                         ch_est->flatness_db, can_check_payload, payload_crc_ok,
                                         fft);
}

} // namespace astrolabe::standards::wifi
