#include "wifi_ofdm_internal.hpp"
#include "wifi_ofdm_tx_preamble.hpp"
#include "wifi_qam.hpp"

#include <astrolabe/dsp/simd_ops.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

namespace astrolabe::standards::wifi {

namespace {

using namespace detail;

struct EncodedTxSigHeaders {
    std::vector<std::uint8_t> lsig_coded;
    std::vector<std::uint8_t> htsig_coded;
    std::vector<std::uint8_t> vhtsiga_coded;
    std::vector<std::uint8_t> vhtsigb_coded;
    std::vector<std::uint8_t> hesiga_coded;
    std::vector<std::uint8_t> hesigb_coded;
    std::vector<std::uint8_t> usig_coded;
    std::vector<std::uint8_t> ehtsig_coded;
    std::size_t extra_sig_syms{0};
};

[[nodiscard]] std::size_t compute_tx_ndbps(const OfdmTxConfig& cfg) noexcept {
    const std::size_t n_cbps =
        cfg.layout.data_indices.size() * cfg.mcs_spec.bits_per_sc * cfg.n_sts;
    std::size_t r_num = 1;
    std::size_t r_den = 2;
    switch (cfg.mcs_spec.rate) {
    case WifiCodeRate::R1_2: r_num = 1; r_den = 2; break;
    case WifiCodeRate::R2_3: r_num = 2; r_den = 3; break;
    case WifiCodeRate::R3_4: r_num = 3; r_den = 4; break;
    case WifiCodeRate::R5_6: r_num = 5; r_den = 6; break;
    }
    return std::max<std::size_t>(1, (n_cbps * r_num) / r_den);
}

[[nodiscard]] std::vector<std::uint8_t> build_tx_psdu_and_info_bits(
    const OfdmTxConfig& cfg,
    std::size_t& out_psdu_bytes_total) {
    std::vector<std::uint8_t> raw_body(cfg.psdu_bytes);
    std::uint32_t lfsr = 0xACE1u;
    for (std::size_t i = 0; i < cfg.psdu_bytes; ++i) {
        raw_body[i] = static_cast<std::uint8_t>(lfsr & 0xFFu);
        lfsr = (lfsr >> 1) ^ ((lfsr & 1u) ? 0xB400u : 0u);
    }

    const bool ampdu_std =
        (cfg.std != WifiStandard::Dot11ag && cfg.std != WifiStandard::Dot11n);
    std::vector<std::uint8_t> psdu;
    if (!ampdu_std) {
        psdu = std::move(raw_body);
        const std::uint32_t fcs = compute_fcs32(psdu);
        for (int b = 0; b < 4; ++b) {
            psdu.push_back(static_cast<std::uint8_t>((fcs >> (8 * b)) & 0xFFu));
        }
    } else {
        const std::size_t min_syms = cfg.is_he_eht ? 4 : 8;
        psdu = build_ampdu_psdu(raw_body, (min_syms * compute_tx_ndbps(cfg)) / 8);
    }
    out_psdu_bytes_total = psdu.size();

    std::vector<std::uint8_t> info_bits(16, 0);
    info_bits.reserve(16 + psdu.size() * 8 + 64);
    for (std::uint8_t byte : psdu) {
        for (int b = 0; b < 8; ++b) info_bits.push_back((byte >> b) & 1u);
    }
    return info_bits;
}

[[nodiscard]] std::vector<std::uint8_t> encode_tx_coded_payload(const OfdmTxConfig& cfg,
                                                                std::vector<std::uint8_t>& info_bits,
                                                                std::size_t& out_num_data_syms,
                                                                bool& out_ldpc_extra_sym,
                                                                int& out_pre_fec_factor) {
    const std::size_t n_sd = cfg.layout.data_indices.size();
    const std::size_t n_cbps = n_sd * cfg.mcs_spec.bits_per_sc * cfg.n_sts;
    const bool ampdu_std =
        (cfg.std != WifiStandard::Dot11ag && cfg.std != WifiStandard::Dot11n);

    std::vector<std::uint8_t> coded_bits;
    out_ldpc_extra_sym = false;
    out_pre_fec_factor = 4;

    if (cfg.use_ldpc && cfg.std != WifiStandard::Dot11ag) {
        const bool he_short_mode = ampdu_std && cfg.is_he_eht && !cfg.is_he_tb;
        std::size_t n_sym_init = 0;
        if (ampdu_std) {
            const std::size_t padded_pld = compute_pre_fec_padded_bits(
                info_bits.size(), n_sd, cfg.mcs_spec.bits_per_sc, cfg.n_sts, cfg.mcs_spec.rate,
                he_short_mode, out_pre_fec_factor, n_sym_init);
            info_bits.resize(padded_pld, 0u);
        }
        scramble_ofdm_bits(info_bits, cfg.scrambler_seed);
        const std::size_t n_cbps_short =
            he_short_mode ? lookup_he_eht_ncbps_short(n_sd, cfg.mcs_spec.bits_per_sc, cfg.n_sts)
                          : 0;
        const auto rm = compute_ieee_ldpc_params(info_bits.size(), n_cbps, cfg.mcs_spec.rate,
                                                 ampdu_std ? n_sym_init : 0, out_pre_fec_factor,
                                                 n_cbps_short);
        coded_bits = ldpc_encode_rate_matched(info_bits, rm, cfg.mcs_spec.rate);
        out_ldpc_extra_sym = rm.ldpc_extra_sym;
        out_pre_fec_factor = rm.pre_fec_factor_final;
        out_num_data_syms =
            ampdu_std ? rm.num_data_syms : std::max<std::size_t>(4, rm.num_data_syms);
    } else {
        const std::size_t tail_pos = info_bits.size();
        const std::size_t n_dbps = compute_tx_ndbps(cfg);
        const std::size_t n_es = compute_ieee_bcc_nes(cfg.std, n_sd, cfg.mcs_spec.bits_per_sc,
                                                      cfg.n_sts, cfg.mcs_spec.rate);
        const std::size_t tail_bits = 6 * n_es;
        const std::size_t min_bcc_syms = ampdu_std ? (cfg.is_he_eht ? 4 : 8) : 4;
        out_num_data_syms =
            std::max<std::size_t>(min_bcc_syms, (tail_pos + tail_bits + n_dbps - 1) / n_dbps);
        info_bits.resize(out_num_data_syms * n_dbps, 0u);
        scramble_ofdm_bits(info_bits, cfg.scrambler_seed);
        // IEEE 802.11a/g (§17.3.5.3) & 11n (§19.3.11.2): [SERVICE|PSDU|TAIL|PAD];
        // IEEE 802.11ac/ax/be (§21.3.10.2 / §27.3.12.2): [SERVICE|A-MPDU|PAD|TAIL(6*N_ES)].
        const std::size_t zero_off = ampdu_std ? (info_bits.size() - tail_bits) : tail_pos;
        std::fill_n(info_bits.begin() + static_cast<std::ptrdiff_t>(zero_off), tail_bits,
                    std::uint8_t{0});
        const std::size_t s_blk = std::max<std::size_t>(1, cfg.mcs_spec.bits_per_sc / 2);
        coded_bits = bcc_encode_multi_es(info_bits, cfg.mcs_spec.rate, n_es, s_blk);
    }

    const std::size_t target_coded_bits = out_num_data_syms * n_cbps;
    if (coded_bits.size() < target_coded_bits) {
        std::vector<std::uint8_t> pad(target_coded_bits - coded_bits.size(), 0);
        scramble_ofdm_bits(pad, 0x3Bu);
        coded_bits.insert(coded_bits.end(), pad.begin(), pad.end());
    }
    return coded_bits;
}

void populate_he_tx_sigs(const OfdmTxConfig& cfg,
                         bool ldpc_extra_sym,
                         int pre_fec_factor,
                         EncodedTxSigHeaders& sigs) {
    if (cfg.is_he_tb) {
        sigs.extra_sig_syms = 1;
        sigs.hesiga_coded = bcc_encode(encode_hesiga_tb_bits(cfg.bw), WifiCodeRate::R1_2);
    } else if (cfg.is_he_mu) {
        const int sigb_ru =
            cfg.has_partial_ru
                ? cfg.ru_tones
                : (cfg.bw == WifiBandwidth::Bw20 ? 242 : (cfg.bw == WifiBandwidth::Bw40 ? 484 : 996));
        sigs.hesigb_coded = encode_hesigb_coded_bits(cfg.bw, cfg.mcs, cfg.n_sts, cfg.use_ldpc,
                                                     sigb_ru, cfg.ru_index, sigs.extra_sig_syms);
        sigs.hesiga_coded = bcc_encode(
            encode_hesiga_mu_bits(cfg.bw, cfg.n_ltf, cfg.gi_code, sigs.extra_sig_syms,
                                  ldpc_extra_sym, pre_fec_factor, cfg.ltf_mult),
            WifiCodeRate::R1_2);
    } else {
        sigs.hesiga_coded = bcc_encode(
            encode_hesiga_su_bits(cfg.bw, cfg.mcs, cfg.n_sts, cfg.gi_code, cfg.use_ldpc,
                                  ldpc_extra_sym, pre_fec_factor, cfg.ltf_mult),
            WifiCodeRate::R1_2);
    }
}

[[nodiscard]] EncodedTxSigHeaders build_tx_sig_headers(const OfdmTxConfig& cfg,
                                                       std::size_t psdu_total_bytes,
                                                       std::size_t num_data_syms,
                                                       bool ldpc_extra_sym,
                                                       int pre_fec_factor) {
    EncodedTxSigHeaders sigs;
    if (cfg.std == WifiStandard::Dot11n) {
        const int ht_mcs = (cfg.mcs < 8 && cfg.n_sts > 1)
                               ? (cfg.mcs + static_cast<int>((cfg.n_sts - 1) * 8))
                               : cfg.mcs;
        sigs.htsig_coded = bcc_encode(
            encode_htsig_bits(ht_mcs, cfg.bw, static_cast<std::uint16_t>(psdu_total_bytes),
                              cfg.use_ldpc, cfg.short_gi),
            WifiCodeRate::R1_2);
    } else if (cfg.std == WifiStandard::Dot11ac) {
        const bool sgi_disambig = cfg.short_gi && ((num_data_syms % 10) == 9);
        sigs.vhtsiga_coded = bcc_encode(
            encode_vhtsiga_bits(cfg.bw, cfg.n_sts, cfg.mcs, cfg.use_ldpc, cfg.short_gi,
                                sgi_disambig, cfg.partial_aid, ldpc_extra_sym),
            WifiCodeRate::R1_2);
        sigs.vhtsigb_coded =
            bcc_encode(encode_vhtsigb_bits(cfg.bw, psdu_total_bytes), WifiCodeRate::R1_2);
    } else if (cfg.std == WifiStandard::Dot11ax) {
        populate_he_tx_sigs(cfg, ldpc_extra_sym, pre_fec_factor, sigs);
    } else if (cfg.std == WifiStandard::Dot11be) {
        sigs.ehtsig_coded = encode_ehtsig_coded_bits(
            cfg.bw, cfg.mcs, cfg.n_sts, cfg.n_ltf, cfg.gi_code, cfg.use_ldpc,
            cfg.has_partial_ru ? cfg.ru_tones : 0, cfg.ru_index, sigs.extra_sig_syms,
            ldpc_extra_sym, pre_fec_factor, cfg.ltf_mult);
        sigs.usig_coded = bcc_encode(
            encode_usig_bits(cfg.bw, cfg.has_partial_ru, sigs.extra_sig_syms), WifiCodeRate::R1_2);
    }

    const std::uint16_t lsig_len =
        compute_ppdu_lsig_length(cfg.std, psdu_total_bytes, cfg.n_ltf, num_data_syms, cfg.short_gi,
                                 cfg.gi_code, sigs.extra_sig_syms, cfg.is_he_mu, cfg.ltf_mult);
    sigs.lsig_coded = bcc_encode(
        encode_lsig_bits(cfg.std == WifiStandard::Dot11ag ? cfg.mcs : 0, lsig_len),
        WifiCodeRate::R1_2);
    return sigs;
}

[[nodiscard]] std::vector<ComplexF> precompute_stream_csd_phasors(WifiStandard std,
                                                                  WifiBandwidth bw,
                                                                  std::span<const int> tones,
                                                                  double csd_ns,
                                                                  double scs_hz) {
    std::vector<ComplexF> out(tones.size());
    for (std::size_t i = 0; i < tones.size(); ++i) {
        out[i] = apply_csd_tone(ht_vht_subband_gamma(std, bw, tones[i]), tones[i], csd_ns, scs_hz);
    }
    return out;
}

[[nodiscard]] OfdmTxPreambleInput make_tx_preamble_input(const OfdmTxConfig& cfg,
                                                         const EncodedTxSigHeaders& sigs) noexcept {
    return OfdmTxPreambleInput{
        .std = cfg.std,
        .bw = cfg.bw,
        .layout = &cfg.layout,
        .is_he_eht = cfg.is_he_eht,
        .is_he_mu = cfg.is_he_mu,
        .is_he_tb = cfg.is_he_tb,
        .n_ltf = cfg.n_ltf,
        .ltf_mult = cfg.ltf_mult,
        .n_fft = cfg.n_fft,
        .n_fft_data = cfg.n_fft_data,
        .n_cp_long = cfg.n_cp_long,
        .n_cp_he_ltf = cfg.n_cp_he_ltf,
        .n_subbands = cfg.n_subbands,
        .extra_sig_syms = sigs.extra_sig_syms,
        .lsig_coded = sigs.lsig_coded,
        .htsig_coded = sigs.htsig_coded,
        .vhtsiga_coded = sigs.vhtsiga_coded,
        .vhtsigb_coded = sigs.vhtsigb_coded,
        .hesiga_coded = sigs.hesiga_coded,
        .hesigb_coded = sigs.hesigb_coded,
        .usig_coded = sigs.usig_coded,
        .ehtsig_coded = sigs.ehtsig_coded,
    };
}

void extract_stream_symbol_bits(std::span<const std::uint8_t> sym_coded,
                                std::size_t n_sts,
                                std::size_t stream_idx,
                                std::size_t stream_bits,
                                std::size_t n_bpsc,
                                std::vector<std::uint8_t>& out) noexcept {
    if (n_sts <= 1) {
        std::copy_n(sym_coded.begin(), stream_bits, out.begin());
        return;
    }
    const std::size_t s_blk = std::max<std::size_t>(1, n_bpsc / 2);
    const std::size_t n_blocks = stream_bits / s_blk;
    for (std::size_t blk = 0; blk < n_blocks; ++blk) {
        const std::size_t src_base = (blk * n_sts + stream_idx) * s_blk;
        const std::size_t dst_base = blk * s_blk;
        for (std::size_t b = 0; b < s_blk; ++b) {
            out[dst_base + b] = sym_coded[src_base + b] & 1u;
        }
    }
}

void populate_data_symbol_bins(const OfdmTxConfig& cfg,
                               std::size_t sym_idx,
                               std::size_t pilot_sym_offset,
                               std::size_t stream_idx,
                               std::span<const std::uint8_t> mapped_bits,
                               std::span<const std::size_t> data_fft_bins,
                               std::span<const std::size_t> pilot_fft_bins,
                               std::span<const ComplexF> data_csd,
                               std::span<const ComplexF> pilot_csd,
                               std::vector<ComplexF>& bins) noexcept {
    const std::size_t n_sd = cfg.layout.data_indices.size();
    const std::size_t n_pilots = cfg.layout.pilot_indices.size();
    std::fill(bins.begin(), bins.end(), ComplexF{0.0f, 0.0f});
    for (std::size_t d = 0; d < n_sd; ++d) {
        std::uint32_t grp = 0;
        const std::size_t bpos = d * cfg.mcs_spec.bits_per_sc;
        for (std::size_t b = 0; b < cfg.mcs_spec.bits_per_sc; ++b) {
            grp |= (static_cast<std::uint32_t>(mapped_bits[bpos + b] & 1u) << b);
        }
        bins[data_fft_bins[d]] = map_qam_symbol(cfg.mcs_spec.mod, grp) * data_csd[d];
    }
    for (std::size_t p = 0; p < n_pilots; ++p) {
        const float pv = ieee_data_pilot_sign(cfg.std, n_pilots, sym_idx, p, pilot_sym_offset,
                                              cfg.n_sts, stream_idx);
        bins[pilot_fft_bins[p]] = pilot_csd[p] * pv;
    }
}

[[nodiscard]] Result<void> append_stream_data_symbols(
    const OfdmTxConfig& cfg,
    std::size_t stream_idx,
    double csd_ns,
    std::size_t num_data_syms,
    std::size_t extra_sig_syms,
    std::span<const std::uint8_t> coded_bits,
    std::span<const std::size_t> data_fft_bins,
    std::span<const std::size_t> pilot_fft_bins,
    std::vector<ComplexF>& out_td,
    dsp::IFftBackend& fft) {
    const std::size_t n_sd = cfg.layout.data_indices.size();
    const std::size_t stream_sym_bits = n_sd * cfg.mcs_spec.bits_per_sc;
    const std::size_t n_cbps = stream_sym_bits * cfg.n_sts;
    const bool is_vht = (cfg.std == WifiStandard::Dot11ac);
    const bool multi_seg = (n_sd == 3920) || (n_sd == 1960) || (is_vht && n_sd == 468);
    const double active_norm = static_cast<double>(cfg.layout.active_indices.size());
    const std::size_t pilot_extra = (cfg.is_he_eht && !cfg.is_he_tb) ? extra_sig_syms : 0;
    const std::size_t pilot_sym_offset =
        (cfg.std == WifiStandard::Dot11ag) ? 1
                                           : (cfg.std == WifiStandard::Dot11n ? 3 : (4 + pilot_extra));
    const auto data_csd = precompute_stream_csd_phasors(
        cfg.std, cfg.bw, cfg.layout.data_indices, csd_ns, cfg.layout.subcarrier_spacing_hz);
    const auto pilot_csd = precompute_stream_csd_phasors(
        cfg.std, cfg.bw, cfg.layout.pilot_indices, csd_ns, cfg.layout.subcarrier_spacing_hz);

    std::vector<ComplexF> bins(cfg.n_fft_data);
    std::vector<ComplexF> td_scratch(cfg.n_fft_data);
    std::vector<std::uint8_t> raw_sym_bits(stream_sym_bits);
    std::vector<std::uint8_t> seg_bits(stream_sym_bits);
    std::vector<std::uint8_t> mapped_bits(stream_sym_bits);

    for (std::size_t l = 0; l < num_data_syms; ++l) {
        const auto coded_sym = coded_bits.subspan(l * n_cbps, n_cbps);
        std::span<const std::uint8_t> sym_bits = coded_sym;
        if (cfg.n_sts > 1) {
            extract_stream_symbol_bits(coded_sym, cfg.n_sts, stream_idx, stream_sym_bits,
                                       cfg.mcs_spec.bits_per_sc, raw_sym_bits);
            sym_bits = raw_sym_bits;
        }
        if (multi_seg) {
            segment_parse_stream_bits(sym_bits, n_sd, cfg.mcs_spec.bits_per_sc, seg_bits, is_vht);
            sym_bits = seg_bits;
        }
        if (!cfg.use_ldpc) {
            bcc_interleave_symbol_into(sym_bits, n_sd, cfg.mcs_spec.bits_per_sc, stream_idx,
                                       mapped_bits);
            sym_bits = mapped_bits;
        } else if (cfg.is_he_eht || is_vht) {
            ldpc_tone_map_symbol_into(sym_bits, n_sd, cfg.mcs_spec.bits_per_sc, false, mapped_bits,
                                      is_vht);
            sym_bits = mapped_bits;
        }
        populate_data_symbol_bins(cfg, l, pilot_sym_offset, stream_idx, sym_bits, data_fft_bins,
                                  pilot_fft_bins, data_csd, pilot_csd, bins);
        if (auto r = append_ofdm_symbol_from_bins(bins, cfg.n_cp_data, active_norm, td_scratch,
                                                  out_td, fft);
            !r) {
            return r;
        }
    }
    return {};
}

[[nodiscard]] IdealBasebandWaveform pack_normalized_ofdm_waveform(
    const OfdmTxConfig& cfg,
    std::vector<std::vector<ComplexF>>& stream_td) {
    const std::size_t pkt_samples = stream_td[0].size();
    const auto idle_samples = static_cast<std::size_t>(
        std::max(0.0, std::round(cfg.idle_us * 1.0e-6 * cfg.sample_rate_hz)));
    const std::size_t total_per_ch = pkt_samples + idle_samples;

    IdealBasebandWaveform wf;
    wf.standard_name = "WIFI_" + wifi_standard_to_string(cfg.std);
    wf.description = "IEEE 802." + wifi_standard_to_string(cfg.std) + " " +
                     std::to_string(cfg.bw_mhz) + "MHz MCS" + std::to_string(cfg.mcs) + " " +
                     std::to_string(cfg.n_sts) + "SS";
    wf.sample_rate_hz = cfg.sample_rate_hz;
    wf.occupied_bw_hz = cfg.layout.nominal_fs_hz;
    wf.num_channels = cfg.n_sts;
    wf.packet_samples = pkt_samples;
    wf.idle_samples = idle_samples;
    wf.samples.assign(cfg.n_sts * total_per_ch, ComplexF{0.0f, 0.0f});

    double max_papr_db = 0.0;
    for (std::size_t s = 0; s < cfg.n_sts; ++s) {
        const auto st = dsp::compute_power_stats_mw(stream_td[s]);
        const float inv =
            (st.mean_mw > 1.0e-12) ? static_cast<float>(1.0 / std::sqrt(st.mean_mw)) : 1.0f;
        for (auto& v : stream_td[s]) v *= inv;
        const auto nst = dsp::compute_power_stats_mw(stream_td[s]);
        max_papr_db = std::max(
            max_papr_db, 10.0 * std::log10(std::max(1.0, nst.peak_mw / std::max(1.0e-12, nst.mean_mw))));
        std::copy(stream_td[s].begin(), stream_td[s].end(),
                  wf.samples.begin() + static_cast<std::ptrdiff_t>(s * total_per_ch));
    }
    wf.papr_db = max_papr_db;
    return wf;
}

[[nodiscard]] Result<void> validate_ofdm_tx_airtime_and_memory(const OfdmTxConfig& cfg,
                                                               std::size_t num_data_syms,
                                                               std::size_t extra_sig_syms,
                                                               std::size_t reserve_samples) {
    // IEEE 802.11 aPPDUMaxTime = 5484 us (L-SIG LENGTH max 4095/4094/4093 before silent clamping).
    if (cfg.std != WifiStandard::Dot11ag) {
        double total_us = 0.0;
        if (cfg.std == WifiStandard::Dot11n || cfg.std == WifiStandard::Dot11ac) {
            const double pre_us =
                ((cfg.std == WifiStandard::Dot11ac) ? 16.0 : 12.0) + 4.0 * static_cast<double>(cfg.n_ltf);
            total_us = pre_us + static_cast<double>(num_data_syms) * (cfg.short_gi ? 3.6 : 4.0);
        } else {
            const double t_cp = (cfg.gi_code == 0) ? 0.8 : (cfg.gi_code == 2 ? 3.2 : 1.6);
            const double t_ltf = (cfg.ltf_mult == 1 ? 3.2 : (cfg.ltf_mult == 2 ? 6.4 : 12.8)) + t_cp;
            total_us = 16.0 + 4.0 * static_cast<double>(extra_sig_syms) +
                       t_ltf * static_cast<double>(cfg.n_ltf) +
                       static_cast<double>(num_data_syms) * (12.8 + t_cp);
        }
        if (total_us > 5484.0 + 1.0e-6) {
            return make_error(ErrorCode::InvalidArgument,
                              "Wi-Fi PPDU air time exceeds IEEE aPPDUMaxTime (5484 us)");
        }
    }
    constexpr std::size_t kMaxTxSamples = 33554432u; // 32 Mi complex samples cap across all streams
    const auto idle_samps = static_cast<std::size_t>(
        std::max(0.0, std::round(cfg.idle_us * 1.0e-6 * cfg.sample_rate_hz)));
    if (reserve_samples > kMaxTxSamples || idle_samps > kMaxTxSamples ||
        (reserve_samples + idle_samps) > (kMaxTxSamples / std::max<std::size_t>(1, cfg.n_sts))) {
        return make_error(ErrorCode::InvalidArgument,
                          "Requested Wi-Fi TX waveform exceeds 32 Mi sample memory limit");
    }
    return {};
}

} // namespace

Result<IdealBasebandWaveform> generate_ofdm_waveform(const ParameterMap& params,
                                                     dsp::IFftBackend& fft) {
    auto cfg_res = parse_and_validate_ofdm_tx_config(params);
    if (!cfg_res) return std::unexpected(cfg_res.error());
    const OfdmTxConfig cfg = std::move(*cfg_res);

    std::size_t psdu_total_bytes = 0;
    auto info_bits = build_tx_psdu_and_info_bits(cfg, psdu_total_bytes);

    std::size_t num_data_syms = 1;
    bool ldpc_extra_sym = false;
    int pre_fec_factor = 4;
    const auto coded_bits = encode_tx_coded_payload(cfg, info_bits, num_data_syms, ldpc_extra_sym,
                                                    pre_fec_factor);
    const auto sigs =
        build_tx_sig_headers(cfg, psdu_total_bytes, num_data_syms, ldpc_extra_sym, pre_fec_factor);

    const std::size_t reserve_samples =
        (12 + sigs.extra_sig_syms) * (cfg.n_fft + cfg.n_cp_long) +
        cfg.n_ltf * (cfg.n_fft_data + cfg.n_cp_he_ltf) +
        num_data_syms * (cfg.n_fft_data + cfg.n_cp_data);
    if (auto lim = validate_ofdm_tx_airtime_and_memory(cfg, num_data_syms, sigs.extra_sig_syms,
                                                       reserve_samples);
        !lim) {
        return std::unexpected(lim.error());
    }

    const std::size_t n_sd = cfg.layout.data_indices.size();
    const std::size_t n_pilots = cfg.layout.pilot_indices.size();
    std::vector<std::size_t> data_fft_bins(n_sd);
    for (std::size_t d = 0; d < n_sd; ++d) {
        data_fft_bins[d] = sc_to_fft_bin(cfg.layout.data_indices[d], cfg.n_fft_data);
    }
    std::vector<std::size_t> pilot_fft_bins(n_pilots);
    for (std::size_t p = 0; p < n_pilots; ++p) {
        pilot_fft_bins[p] = sc_to_fft_bin(cfg.layout.pilot_indices[p], cfg.n_fft_data);
    }

    const OfdmTxPreambleInput pre_in = make_tx_preamble_input(cfg, sigs);
    std::vector<std::vector<ComplexF>> stream_td(cfg.n_sts);
    for (std::size_t s = 0; s < cfg.n_sts; ++s) {
        const double legacy_csd_ns = ieee_legacy_csd_ns(cfg.n_sts, s);
        const double csd_ns = ieee_csd_ns(cfg.n_sts, s);
        stream_td[s].reserve(reserve_samples);
        if (auto pre =
                append_ofdm_tx_preamble(stream_td[s], pre_in, s, legacy_csd_ns, csd_ns, fft);
            !pre) {
            return std::unexpected(pre.error());
        }
        if (auto dr = append_stream_data_symbols(cfg, s, csd_ns, num_data_syms, sigs.extra_sig_syms,
                                                 coded_bits, data_fft_bins, pilot_fft_bins,
                                                 stream_td[s], fft);
            !dr) {
            return std::unexpected(dr.error());
        }
    }
    return pack_normalized_ofdm_waveform(cfg, stream_td);
}

} // namespace astrolabe::standards::wifi
